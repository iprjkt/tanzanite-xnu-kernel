/*
 * MT6789 (tanzanite) MUSB-HDRC USB 2.0 High-Speed Composite Gadget Driver:
 *   - Function 0 (IAD, Interfaces 0..1): CDC-ECM Ethernet -> en1 (via hakios_net_attach_unit)
 *   - Function 1 (IAD, Interfaces 2..3): CDC-ACM Serial   -> /dev/hakios-usb-tty + built-in monitor
 *
 * Hardware (verified from tanzanite FDT, clk-mt6789.ko, phy-mtk-tphy.ko, and musb_hdrc.ko):
 *   - MUSB-HDRC MAC: 0x11200000 (size 0x10000), GICv3 SPI INTID 160 (level-high)
 *   - USB 2.0 PHY:   0x11f40000 (generic-tphy-v2, U2 common bank at +0x300 = 0x11f40300)
 *   - Clocks:        apmixed USBPLL (0x3c4/0x3cc), topckgen usb_sel (clr 0xa8 bit 31, upd 0x08 bit 8),
 *                    infracfg_ao ifrao_ssusb (clr 0xa8 bit 0)
 *   - MediaTek MUSB quirk: INTRTX (0x02), INTRRX (0x04), and INTRUSB (0x0a) are Write-1-to-Clear,
 *     and Level-1 interrupt routing uses USB_L1INTS (0xa0) / USB_L1INTM (0xa4).
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/hakios_net.h>
#include <sys/kpi_mbuf.h>
#include <sys/mtk_emmc.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include "hakios_board.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge,
    void (*handler)(void *context, uint32_t intid), void *context);
extern void gic_v3_spi_mask(uint32_t intid);
extern void gic_v3_spi_unmask(uint32_t intid);
extern void loader_return(void);

#define USB_SPI_INTID           160u            /* GICv3 SPI 128 + 32 = 160, level-high */

/* MT6789 clock registers (from clk-mt6789.ko & clk-mt6789-bus.ko) */
#define APMIXED_USBPLL_CON0     0x3c4u
#define APMIXED_USBPLL_CON2     0x3ccu
#define TOPCKGEN_CLK_CFG_UPD    0x008u
#define TOPCKGEN_USB_SEL_CLR    0x0a8u
#define INFRACFG_CG2_CLR        0x0a8u

/* MediaTek generic-tphy-v2 U2 common bank (+0x300 from usb_phy base 0x11f40000) */
#define TPHY_U2_OFF             0x300u
#define U3P_USBPHYACR6          0x018u
#define U3P_U2PHYACR4           0x020u
#define U3P_U2PHYDTM0           0x068u
#define U3P_U2PHYDTM1           0x06cu

/* MediaTek MUSB-HDRC registers (0x11200000) */
#define MUSB_FADDR              0x00u
#define MUSB_POWER              0x01u
#define MUSB_INTRTX             0x02u           /* 16-bit W1C on MTK */
#define MUSB_INTRRX             0x04u           /* 16-bit W1C on MTK */
#define MUSB_INTRTXE            0x06u           /* 16-bit */
#define MUSB_INTRRXE            0x08u           /* 16-bit */
#define MUSB_INTRUSB            0x0au           /* 8-bit W1C on MTK */
#define MUSB_INTRUSBE           0x0bu           /* 8-bit */
#define MUSB_FRAME              0x0cu           /* 16-bit */
#define MUSB_INDEX              0x0eu           /* 8-bit */
#define MUSB_FIFO_BASE          0x20u           /* + ep * 4 */
#define MUSB_DEVCTL             0x60u
#define MUSB_TXFIFOSZ           0x62u
#define MUSB_RXFIFOSZ           0x63u
#define MUSB_TXFIFOADD          0x64u           /* 16-bit, in 8-byte units */
#define MUSB_RXFIFOADD          0x66u           /* 16-bit, in 8-byte units */
#define MUSB_SWRST              0x74u           /* 8-bit MTK software reset */
#define MUSB_L1INTS             0xa0u           /* 32-bit MTK Level-1 IRQ status */
#define MUSB_L1INTM             0xa4u           /* 32-bit MTK Level-1 IRQ mask */
#define MUSB_DMA_CNTL(ch)       (0x204u + (ch) * 0x10u)

/* Flat indexed endpoint register window: 0x100 + ep * 0x10 */
#define MUSB_EP_BASE(ep)        (0x100u + (ep) * 0x10u)
#define MUSB_TXMAXP             0x00u
#define MUSB_CSR0               0x02u
#define MUSB_TXCSR              0x02u
#define MUSB_RXMAXP             0x04u
#define MUSB_RXCSR              0x06u
#define MUSB_COUNT0             0x08u
#define MUSB_RXCOUNT            0x08u

/* MUSB_POWER bits */
#define POWER_SUSPENDM          0x02u
#define POWER_RESUME            0x04u
#define POWER_RESET             0x08u
#define POWER_HSMODE            0x10u
#define POWER_HSENAB            0x20u
#define POWER_SOFTCONN          0x40u

/* MUSB_INTRUSB / MUSB_INTRUSBE bits */
#define INTRUSB_SUSPEND         0x01u
#define INTRUSB_RESUME          0x02u
#define INTRUSB_RESET           0x04u
#define INTRUSB_DISCON          0x20u

/* MUSB_CSR0 bits (peripheral mode) */
#define CSR0_RXPKTRDY           0x0001u
#define CSR0_TXPKTRDY           0x0002u
#define CSR0_SENTSTALL          0x0004u
#define CSR0_DATAEND            0x0008u
#define CSR0_SETUPEND           0x0010u
#define CSR0_SENDSTALL          0x0020u
#define CSR0_SERVICEDRXPKTRDY   0x0040u
#define CSR0_SERVICEDSETUPEND   0x0080u

/* MUSB_TXCSR bits */
#define TXCSR_TXPKTRDY          0x0001u
#define TXCSR_FIFONOTEMPTY      0x0002u
#define TXCSR_FLUSHFIFO         0x0008u
#define TXCSR_CLRDATATOG        0x0040u
#define TXCSR_MODE_TX           0x2000u

/* MUSB_RXCSR bits */
#define RXCSR_RXPKTRDY          0x0001u
#define RXCSR_FLUSHFIFO         0x0010u
#define RXCSR_CLRDATATOG        0x0080u

/* Endpoint assignments */
#define EP_ECM_INT              1u              /* 0x81 IN  64 B interrupt */
#define EP_ECM_DATA             2u              /* 0x82 IN / 0x02 OUT bulk */
#define EP_ACM_INT              3u              /* 0x83 IN  64 B interrupt */
#define EP_ACM_DATA             4u              /* 0x84 IN / 0x04 OUT bulk */

/* USB standard / CDC requests */
#define USB_REQ_GET_STATUS      0x00u
#define USB_REQ_CLEAR_FEATURE   0x01u
#define USB_REQ_SET_FEATURE     0x03u
#define USB_REQ_SET_ADDRESS     0x05u
#define USB_REQ_GET_DESCRIPTOR  0x06u
#define USB_REQ_GET_CONFIG      0x08u
#define USB_REQ_SET_CONFIG      0x09u
#define USB_REQ_GET_INTERFACE   0x0au
#define USB_REQ_SET_INTERFACE   0x0bu

#define USB_DT_DEVICE           0x01u
#define USB_DT_CONFIG           0x02u
#define USB_DT_STRING           0x03u
#define USB_DT_QUALIFIER        0x06u
#define USB_DT_OTHER_SPEED      0x07u

#define CDC_SET_LINE_CODING     0x20u
#define CDC_GET_LINE_CODING     0x21u
#define CDC_SET_CTRL_LINE_STATE 0x22u
#define CDC_SET_ETH_PKT_FILTER  0x43u

/* boot-arg mtk_usb=1: enable MT6789 MUSB-HDRC USB 2.0 HS composite gadget (CDC-ECM en1 + CDC-ACM /dev/hakios-usb-tty) */
static uint32_t mtk_usb_enabled;

static vm_offset_t usb_regs;
static vm_offset_t usb_phy_u2;
static int usb_event;
static int usb_tty_cmajor = -1;
static struct hakios_net_if *usb_nif;

static LCK_GRP_DECLARE(usb_lck_grp, "hakios-usb");
static LCK_MTX_DECLARE(usb_lock, &usb_lck_grp);

/* USB device state */
enum ep0_phase { EP0_IDLE = 0, EP0_DATA_IN, EP0_DATA_OUT, EP0_SET_ADDR };
static enum ep0_phase ep0_state;
static uint8_t ep0_buf[256];
static uint16_t ep0_len, ep0_off;
static bool ep0_zlp;
static uint8_t ep0_out_want, ep0_out_got;
static uint8_t usb_pending_addr;
static uint8_t usb_addr, usb_config, usb_ecm_alt;
static bool usb_highspeed;
static uint16_t usb_bulk_mps = 64;
static bool usb_ecm_notify_pending;
static uint8_t acm_line_coding[7] = { 0x00, 0xc2, 0x01, 0x00, 0x00, 0x00, 0x08 }; /* 115200 8N1 */
static uint16_t acm_ctrl_lines;
static bool acm_last_cr;
static bool usb_ecm_ip_ready;

/* CDC-ECM TX/RX staging */
#define ECM_TX_SLOTS            16u
#define ECM_BUF_SIZE            1536u
static uint8_t ecm_tx_ring[ECM_TX_SLOTS][ECM_BUF_SIZE];
static uint16_t ecm_tx_len[ECM_TX_SLOTS];
static uint32_t ecm_tx_head, ecm_tx_tail;
static uint16_t ecm_tx_off;
static bool ecm_tx_need_zlp;

static uint8_t ecm_rx_buf[ECM_BUF_SIZE];
static uint16_t ecm_rx_len;

/* CDC-ACM TX/RX byte ring buffers (for /dev/hakios-usb-tty and built-in monitor) */
#define ACM_RING_SIZE           8192u
#define ACM_RING_MASK           (ACM_RING_SIZE - 1u)
static uint8_t acm_tx_ring[ACM_RING_SIZE];
static uint32_t acm_tx_head, acm_tx_tail;
static uint8_t acm_rx_ring[ACM_RING_SIZE];
static uint32_t acm_rx_head, acm_rx_tail;
static int acm_tty_opens;
static int acm_rx_wait;
static char acm_cmd_line[128];
static uint32_t acm_cmd_len;

/* Telemetry counters */
static uint64_t usb_irqs, usb_resets, usb_setups;
static uint64_t usb_ecm_tx_frames, usb_ecm_rx_frames, usb_ecm_tx_drops;
static uint64_t usb_acm_tx_bytes, usb_acm_rx_bytes;

/* ---- MMIO helpers ---- */

static inline uint8_t  u_rd8(uint32_t r)  { return *(volatile uint8_t  *)(usb_regs + r); }
static inline uint16_t u_rd16(uint32_t r) { return *(volatile uint16_t *)(usb_regs + r); }
static inline uint32_t u_rd32(uint32_t r) { return *(volatile uint32_t *)(usb_regs + r); }
static inline void u_wr8(uint32_t r, uint8_t v)   { *(volatile uint8_t  *)(usb_regs + r) = v; }
static inline void u_wr16(uint32_t r, uint16_t v) { *(volatile uint16_t *)(usb_regs + r) = v; }
static inline void u_wr32(uint32_t r, uint32_t v) { *(volatile uint32_t *)(usb_regs + r) = v; }

static inline uint32_t phy_rd(uint32_t r) { return *(volatile uint32_t *)(usb_phy_u2 + r); }
static inline void phy_wr(uint32_t r, uint32_t v) { *(volatile uint32_t *)(usb_phy_u2 + r) = v; }

static void
fifo_write(uint8_t ep, const uint8_t *src, uint16_t len)
{
	uint32_t reg = MUSB_FIFO_BASE + (uint32_t)ep * 4u;
	uint16_t i = 0;

	while (i + 4u <= len) {
		uint32_t w;
		memcpy(&w, src + i, 4u);
		u_wr32(reg, w);
		i += 4u;
	}
	while (i < len) {
		u_wr8(reg, src[i++]);
	}
}

static void
fifo_read(uint8_t ep, uint8_t *dst, uint16_t len)
{
	uint32_t reg = MUSB_FIFO_BASE + (uint32_t)ep * 4u;
	uint16_t i = 0;

	while (i + 4u <= len) {
		uint32_t w = u_rd32(reg);
		memcpy(dst + i, &w, 4u);
		i += 4u;
	}
	while (i < len) {
		dst[i++] = u_rd8(reg);
	}
}

/* ---- USB 2.0 Composite Descriptors (IAD: CDC-ECM + CDC-ACM) ---- */

static const uint8_t usb_dev_desc[18] = {
	18, USB_DT_DEVICE,
	0x00, 0x02,             /* bcdUSB 2.00 */
	0xef, 0x02, 0x01,       /* Misc / Common / IAD */
	64,                     /* bMaxPacketSize0 */
	0x6b, 0x1d,             /* idVendor  0x1d6b (Linux Foundation) */
	0x04, 0x01,             /* idProduct 0x0104 (Multifunction Composite Gadget) */
	0x00, 0x01,             /* bcdDevice 1.00 */
	1, 2, 3,                /* iManufacturer, iProduct, iSerialNumber */
	1                       /* bNumConfigurations */
};

static const uint8_t usb_qual_desc[10] = {
	10, USB_DT_QUALIFIER,
	0x00, 0x02,
	0xef, 0x02, 0x01,
	64,
	1, 0
};

static uint16_t
build_config_desc(uint8_t *out, uint8_t desc_type, uint16_t bulk_mps)
{
	const uint8_t mps_lo = (uint8_t)(bulk_mps & 0xffu);
	const uint8_t mps_hi = (uint8_t)(bulk_mps >> 8);
	const uint8_t tmpl[] = {
		/* Configuration Descriptor (9) */
		9, desc_type, 0, 0, 4, 1, 0, 0xc0, 250,

		/* IAD 0: CDC-ECM Ethernet (Interfaces 0..1) (8) */
		8, 0x0b, 0, 2, 0x02, 0x06, 0x00, 0,
		/* Interface 0 Alt 0: CDC-ECM Control (9) */
		9, 0x04, 0, 0, 1, 0x02, 0x06, 0x00, 0,
		/* CDC Header Functional (5) */
		5, 0x24, 0x00, 0x10, 0x01,
		/* CDC Union Functional: master=0, slave=1 (5) */
		5, 0x24, 0x06, 0, 1,
		/* CDC Ethernet Networking Functional: iMAC=4, MTU=1514 (0x05ea) (13) */
		13, 0x24, 0x0f, 4, 0, 0, 0, 0, 0xea, 0x05, 0, 0, 0,
		/* EP1 IN: Interrupt 64 B (7) */
		7, 0x05, 0x80 | EP_ECM_INT, 0x03, 64, 0, 9,
		/* Interface 1 Alt 0: CDC-ECM Data Idle (9) */
		9, 0x04, 1, 0, 0, 0x0a, 0x00, 0x00, 0,
		/* Interface 1 Alt 1: CDC-ECM Data Active (9) */
		9, 0x04, 1, 1, 2, 0x0a, 0x00, 0x00, 0,
		/* EP2 IN: Bulk (7) */
		7, 0x05, 0x80 | EP_ECM_DATA, 0x02, mps_lo, mps_hi, 0,
		/* EP2 OUT: Bulk (7) */
		7, 0x05, EP_ECM_DATA, 0x02, mps_lo, mps_hi, 0,

		/* IAD 1: CDC-ACM Serial (Interfaces 2..3) (8) */
		8, 0x0b, 2, 2, 0x02, 0x02, 0x01, 0,
		/* Interface 2 Alt 0: CDC-ACM Control (9) */
		9, 0x04, 2, 0, 1, 0x02, 0x02, 0x01, 0,
		/* CDC Header Functional (5) */
		5, 0x24, 0x00, 0x10, 0x01,
		/* CDC Call Management Functional: data=3 (5) */
		5, 0x24, 0x01, 0x00, 3,
		/* CDC ACM Functional: line coding + ctrl line state (4) */
		4, 0x24, 0x02, 0x02,
		/* CDC Union Functional: master=2, slave=3 (5) */
		5, 0x24, 0x06, 2, 3,
		/* EP3 IN: Interrupt 64 B (7) */
		7, 0x05, 0x80 | EP_ACM_INT, 0x03, 64, 0, 9,
		/* Interface 3 Alt 0: CDC-ACM Data (9) */
		9, 0x04, 3, 0, 2, 0x0a, 0x00, 0x00, 0,
		/* EP4 IN: Bulk (7) */
		7, 0x05, 0x80 | EP_ACM_DATA, 0x02, mps_lo, mps_hi, 0,
		/* EP4 OUT: Bulk (7) */
		7, 0x05, EP_ACM_DATA, 0x02, mps_lo, mps_hi, 0,
	};
	uint16_t total = (uint16_t)sizeof(tmpl);

	memcpy(out, tmpl, total);
	out[2] = (uint8_t)(total & 0xffu);
	out[3] = (uint8_t)(total >> 8);
	return total;
}

static uint16_t
build_string_desc(uint8_t *out, uint8_t index)
{
	static const char *const strs[] = {
		NULL,
		"HakiOS",
		"HakiOS Composite USB (ECM+ACM)",
		"HAKIOS-MT6789",
		"021122334455",         /* host-side CDC-ECM MAC */
	};

	if (index == 0) {
		out[0] = 4;
		out[1] = USB_DT_STRING;
		out[2] = 0x09;
		out[3] = 0x04;          /* en-US */
		return 4;
	}
	if (index >= sizeof(strs) / sizeof(strs[0]) || strs[index] == NULL) {
		return 0;
	}
	const char *s = strs[index];
	size_t n = strlen(s);

	if (2 + n * 2 > 254) {
		n = 126;
	}
	out[0] = (uint8_t)(2 + n * 2);
	out[1] = USB_DT_STRING;
	for (size_t i = 0; i < n; i++) {
		out[2 + i * 2] = (uint8_t)s[i];
		out[3 + i * 2] = 0;
	}
	return (uint16_t)(2 + n * 2);
}

/* ---- CDC-ACM TX ring helper & built-in monitor ---- */

static void
acm_tx_enqueue_locked(const char *data, size_t len)
{
	for (size_t i = 0; i < len; i++) {
		uint32_t next = (acm_tx_head + 1u) & ACM_RING_MASK;

		if (next == acm_tx_tail) {
			break;          /* drop oldest-unwritten tail if ring full */
		}
		acm_tx_ring[acm_tx_head] = (uint8_t)data[i];
		acm_tx_head = next;
	}
}

static void
acm_puts_locked(const char *s)
{
	acm_tx_enqueue_locked(s, strlen(s));
}

static void
acm_handle_monitor_byte_locked(uint8_t c, bool *want_reboot)
{
	char resp[256];

	if (c == '\n' && acm_last_cr) {
		acm_last_cr = false;
		return;
	}
	acm_last_cr = (c == '\r');

	if (c == '\r' || c == '\n') {
		acm_puts_locked("\r\n");
		acm_cmd_line[acm_cmd_len] = '\0';
		if (acm_cmd_len == 0) {
			/* empty line */
		} else if (strcmp(acm_cmd_line, "help") == 0) {
			acm_puts_locked("HakiOS MT6789 USB Console (CDC-ACM + CDC-ECM en1)\r\n"
			    "commands: help, ping, status, net, reboot\r\n");
		} else if (strcmp(acm_cmd_line, "ping") == 0) {
			acm_puts_locked("pong\r\n");
		} else if (strcmp(acm_cmd_line, "status") == 0) {
			snprintf(resp, sizeof(resp),
			    "usb: %s addr=%u cfg=%u ecm_alt=%u dtr=%u irqs=%llu resets=%llu setups=%llu\r\n"
			    "ecm: tx=%llu rx=%llu drops=%llu | acm: tx=%llu B rx=%llu B\r\n",
			    usb_highspeed ? "HS(480M)" : "FS(12M)", usb_addr, usb_config, usb_ecm_alt,
			    (unsigned)(acm_ctrl_lines & 1u), usb_irqs, usb_resets, usb_setups,
			    usb_ecm_tx_frames, usb_ecm_rx_frames, usb_ecm_tx_drops,
			    usb_acm_tx_bytes, usb_acm_rx_bytes);
			acm_puts_locked(resp);
		} else if (strcmp(acm_cmd_line, "net") == 0) {
			snprintf(resp, sizeof(resp),
			    "en1: CDC-ECM MAC 02:11:22:33:44:56 (host 02:11:22:33:44:55), "
			    "IPv4 192.168.7.2/24, link %s\r\n",
			    (usb_config == 1 && usb_ecm_alt == 1) ? "UP" : "DOWN");
			acm_puts_locked(resp);
		} else if (strcmp(acm_cmd_line, "reboot") == 0) {
			acm_puts_locked("saving /private/var and returning to loader...\r\n");
			*want_reboot = true;
		} else {
			snprintf(resp, sizeof(resp), "unknown command '%s' (try 'help')\r\n", acm_cmd_line);
			acm_puts_locked(resp);
		}
		acm_cmd_len = 0;
		acm_puts_locked("hakios> ");
		return;
	}
	if (c == 0x7f || c == 0x08) {
		if (acm_cmd_len > 0) {
			acm_cmd_len--;
			acm_puts_locked("\b \b");
		}
		return;
	}
	if (c >= 0x20 && c < 0x7f && acm_cmd_len + 1u < sizeof(acm_cmd_line)) {
		char echo[2] = { (char)c, '\0' };
		acm_cmd_line[acm_cmd_len++] = (char)c;
		acm_puts_locked(echo);
	}
}

/* ---- MUSB FIFO & endpoint setup ---- */

static void
musb_setup_endpoints(void)
{
	/*
	 * Dynamic FIFO layout inside MUSB's 8 KiB FIFO RAM (offsets in 8-byte units):
	 *   EP0      : offset 0   (64 B, fixed)
	 *   EP1 IN   : offset 8   (64 B, sz=3)   CDC-ECM interrupt
	 *   EP2 IN   : offset 16  (512 B, sz=6)  CDC-ECM bulk TX
	 *   EP2 OUT  : offset 80  (512 B, sz=6)  CDC-ECM bulk RX
	 *   EP3 IN   : offset 144 (64 B, sz=3)   CDC-ACM interrupt
	 *   EP4 IN   : offset 152 (512 B, sz=6)  CDC-ACM bulk TX
	 *   EP4 OUT  : offset 216 (512 B, sz=6)  CDC-ACM bulk RX
	 */
	const struct {
		uint8_t  ep;
		uint16_t tx_mps, rx_mps;
		uint8_t  tx_sz, rx_sz;
		uint16_t tx_add, rx_add;
	} eps[] = {
		{ EP_ECM_INT,  64,           0,            3, 0,   8,   0 },
		{ EP_ECM_DATA, usb_bulk_mps, usb_bulk_mps, 6, 6,  16,  80 },
		{ EP_ACM_INT,  64,           0,            3, 0, 144,   0 },
		{ EP_ACM_DATA, usb_bulk_mps, usb_bulk_mps, 6, 6, 152, 216 },
	};

	for (size_t i = 0; i < sizeof(eps) / sizeof(eps[0]); i++) {
		uint32_t base = MUSB_EP_BASE(eps[i].ep);

		u_wr8(MUSB_INDEX, eps[i].ep);
		if (eps[i].tx_mps) {
			u_wr8(MUSB_TXFIFOSZ, eps[i].tx_sz);
			u_wr16(MUSB_TXFIFOADD, eps[i].tx_add);
			u_wr16(base + MUSB_TXMAXP, eps[i].tx_mps);
			u_wr16(base + MUSB_TXCSR, TXCSR_MODE_TX | TXCSR_CLRDATATOG | TXCSR_FLUSHFIFO);
			u_wr16(base + MUSB_TXCSR, TXCSR_MODE_TX | TXCSR_CLRDATATOG);
		}
		if (eps[i].rx_mps) {
			u_wr8(MUSB_RXFIFOSZ, eps[i].rx_sz);
			u_wr16(MUSB_RXFIFOADD, eps[i].rx_add);
			u_wr16(base + MUSB_RXMAXP, eps[i].rx_mps);
			u_wr16(base + MUSB_RXCSR, RXCSR_CLRDATATOG | RXCSR_FLUSHFIFO);
			u_wr16(base + MUSB_RXCSR, RXCSR_CLRDATATOG);
		}
	}
	u_wr8(MUSB_INDEX, 0);
}

static void
musb_on_bus_reset(bool *link_down_out)
{
	uint8_t pwr = u_rd8(MUSB_POWER);

	usb_resets++;
	usb_highspeed = (pwr & POWER_HSMODE) != 0;
	usb_bulk_mps = usb_highspeed ? 512u : 64u;
	ep0_state = EP0_IDLE;
	ep0_len = ep0_off = 0;
	ep0_zlp = false;
	usb_pending_addr = 0;
	usb_addr = 0;
	usb_config = 0;
	if (usb_ecm_alt != 0) {
		*link_down_out = true;
	}
	usb_ecm_alt = 0;
	usb_ecm_notify_pending = false;
	acm_ctrl_lines = 0;
	acm_last_cr = false;
	acm_cmd_len = 0;
	ecm_tx_head = ecm_tx_tail = 0;
	ecm_tx_off = 0;
	ecm_tx_need_zlp = false;
	ecm_rx_len = 0;

	u_wr8(MUSB_FADDR, 0);
	musb_setup_endpoints();

	u_wr16(MUSB_INTRTXE, (1u << 0) | (1u << EP_ECM_INT) | (1u << EP_ECM_DATA) |
	    (1u << EP_ACM_INT) | (1u << EP_ACM_DATA));
	u_wr16(MUSB_INTRRXE, (1u << EP_ECM_DATA) | (1u << EP_ACM_DATA));
	u_wr8(MUSB_INTRUSBE, INTRUSB_RESET | INTRUSB_SUSPEND | INTRUSB_RESUME | INTRUSB_DISCON);
	u_wr32(MUSB_L1INTM, 0x07u);
}

/* ---- EP0 Control Transfers ---- */

static void
ep0_send_chunk(void)
{
	uint16_t rem = ep0_len - ep0_off;
	uint16_t take = rem > 64u ? 64u : rem;
	uint16_t csr = CSR0_TXPKTRDY;

	if (take > 0) {
		fifo_write(0, ep0_buf + ep0_off, take);
		ep0_off += take;
	}
	if (ep0_off == ep0_len) {
		if (take == 64u && ep0_zlp) {
			ep0_zlp = false;        /* one more ZLP needed next IRQ */
			ep0_state = EP0_DATA_IN;
		} else {
			csr |= CSR0_DATAEND;
			ep0_state = EP0_IDLE;
		}
	} else {
		ep0_state = EP0_DATA_IN;
	}
	u_wr16(MUSB_EP_BASE(0) + MUSB_CSR0, csr);
}

static void
ep0_start_in(uint16_t resp_len, uint16_t wLength)
{
	ep0_len = resp_len < wLength ? resp_len : wLength;
	ep0_off = 0;
	ep0_zlp = (resp_len < wLength) && ((ep0_len % 64u) == 0);
	u_wr16(MUSB_EP_BASE(0) + MUSB_CSR0, CSR0_SERVICEDRXPKTRDY);
	ep0_send_chunk();
}

static void
ep0_handle_setup(int *link_change_out)
{
	uint8_t s[8];
	uint8_t bmReq, bReq;
	uint16_t wVal, wIdx, wLen;
	uint16_t n;

	fifo_read(0, s, 8u);
	bmReq = s[0];
	bReq  = s[1];
	wVal  = (uint16_t)s[2] | ((uint16_t)s[3] << 8);
	wIdx  = (uint16_t)s[4] | ((uint16_t)s[5] << 8);
	wLen  = (uint16_t)s[6] | ((uint16_t)s[7] << 8);
	usb_setups++;

	/* Standard Device / Interface / Endpoint requests */
	if ((bmReq & 0x60u) == 0x00u) {
		switch (bReq) {
		case USB_REQ_GET_STATUS:
			ep0_buf[0] = (bmReq & 0x1fu) == 0 ? 0x01u : 0x00u; /* self-powered */
			ep0_buf[1] = 0x00u;
			ep0_start_in(2, wLen);
			return;

		case USB_REQ_CLEAR_FEATURE:
		case USB_REQ_SET_FEATURE:
			u_wr16(MUSB_EP_BASE(0) + MUSB_CSR0, CSR0_SERVICEDRXPKTRDY | CSR0_DATAEND);
			ep0_state = EP0_IDLE;
			return;

		case USB_REQ_SET_ADDRESS:
			usb_pending_addr = (uint8_t)(wVal & 0x7fu);
			ep0_state = EP0_SET_ADDR;
			u_wr16(MUSB_EP_BASE(0) + MUSB_CSR0, CSR0_SERVICEDRXPKTRDY | CSR0_DATAEND);
			return;

		case USB_REQ_GET_DESCRIPTOR: {
			uint8_t dtype = (uint8_t)(wVal >> 8);
			uint8_t dindex = (uint8_t)(wVal & 0xffu);

			if (dtype == USB_DT_DEVICE) {
				memcpy(ep0_buf, usb_dev_desc, sizeof(usb_dev_desc));
				ep0_start_in(sizeof(usb_dev_desc), wLen);
				return;
			}
			if (dtype == USB_DT_QUALIFIER) {
				memcpy(ep0_buf, usb_qual_desc, sizeof(usb_qual_desc));
				ep0_start_in(sizeof(usb_qual_desc), wLen);
				return;
			}
			if (dtype == USB_DT_CONFIG) {
				n = build_config_desc(ep0_buf, USB_DT_CONFIG, usb_bulk_mps);
				ep0_start_in(n, wLen);
				return;
			}
			if (dtype == USB_DT_OTHER_SPEED) {
				n = build_config_desc(ep0_buf, USB_DT_OTHER_SPEED, usb_highspeed ? 64u : 512u);
				ep0_start_in(n, wLen);
				return;
			}
			if (dtype == USB_DT_STRING) {
				n = build_string_desc(ep0_buf, dindex);
				if (n > 0) {
					ep0_start_in(n, wLen);
					return;
				}
			}
			break;
		}

		case USB_REQ_GET_CONFIG:
			ep0_buf[0] = usb_config;
			ep0_start_in(1, wLen);
			return;

		case USB_REQ_SET_CONFIG:
			usb_config = (uint8_t)(wVal & 0xffu);
			musb_setup_endpoints();
			if (usb_config != 1 && usb_ecm_alt != 0) {
				usb_ecm_alt = 0;
				*link_change_out = -1;
			}
			printf("usb: configured (%u, %s, bulk %u B)\n",
			    usb_config, usb_highspeed ? "High-Speed" : "Full-Speed", usb_bulk_mps);
			u_wr16(MUSB_EP_BASE(0) + MUSB_CSR0, CSR0_SERVICEDRXPKTRDY | CSR0_DATAEND);
			ep0_state = EP0_IDLE;
			return;

		case USB_REQ_GET_INTERFACE:
			ep0_buf[0] = (wIdx == 1u) ? usb_ecm_alt : 0u;
			ep0_start_in(1, wLen);
			return;

		case USB_REQ_SET_INTERFACE:
			if (wIdx == 1u) {
				uint8_t new_alt = (uint8_t)(wVal & 0xffu);
				if (new_alt != usb_ecm_alt) {
					usb_ecm_alt = new_alt;
					*link_change_out = (usb_config == 1 && usb_ecm_alt == 1) ? 1 : -1;
					if (*link_change_out > 0) {
						usb_ecm_notify_pending = true;
					}
				}
			}
			u_wr16(MUSB_EP_BASE(0) + MUSB_CSR0, CSR0_SERVICEDRXPKTRDY | CSR0_DATAEND);
			ep0_state = EP0_IDLE;
			return;
		}
	}

	/* CDC Class Requests (ECM & ACM) */
	if ((bmReq & 0x60u) == 0x20u) {
		switch (bReq) {
		case CDC_SET_ETH_PKT_FILTER:
			u_wr16(MUSB_EP_BASE(0) + MUSB_CSR0, CSR0_SERVICEDRXPKTRDY | CSR0_DATAEND);
			ep0_state = EP0_IDLE;
			return;

		case CDC_GET_LINE_CODING:
			memcpy(ep0_buf, acm_line_coding, sizeof(acm_line_coding));
			ep0_start_in(sizeof(acm_line_coding), wLen);
			return;

		case CDC_SET_LINE_CODING:
			if (wLen > 0) {
				ep0_out_want = wLen > sizeof(acm_line_coding) ? (uint8_t)sizeof(acm_line_coding) : (uint8_t)wLen;
				ep0_out_got = 0;
				ep0_state = EP0_DATA_OUT;
				u_wr16(MUSB_EP_BASE(0) + MUSB_CSR0, CSR0_SERVICEDRXPKTRDY);
			} else {
				u_wr16(MUSB_EP_BASE(0) + MUSB_CSR0, CSR0_SERVICEDRXPKTRDY | CSR0_DATAEND);
				ep0_state = EP0_IDLE;
			}
			return;

		case CDC_SET_CTRL_LINE_STATE:
			acm_ctrl_lines = wVal;
			acm_cmd_len = 0;
			acm_last_cr = false;
			u_wr16(MUSB_EP_BASE(0) + MUSB_CSR0, CSR0_SERVICEDRXPKTRDY | CSR0_DATAEND);
			ep0_state = EP0_IDLE;
			return;
		}
	}

	/* Unsupported request -> STALL */
	u_wr16(MUSB_EP_BASE(0) + MUSB_CSR0, CSR0_SERVICEDRXPKTRDY | CSR0_SENDSTALL);
	ep0_state = EP0_IDLE;
}

static void
musb_service_ep0(int *link_change_out)
{
	uint32_t base = MUSB_EP_BASE(0);
	uint16_t csr = u_rd16(base + MUSB_CSR0);

	if (csr & CSR0_SENTSTALL) {
		u_wr16(base + MUSB_CSR0, csr & ~CSR0_SENTSTALL);
		ep0_state = EP0_IDLE;
		csr = u_rd16(base + MUSB_CSR0);
	}
	if (csr & CSR0_SETUPEND) {
		u_wr16(base + MUSB_CSR0, CSR0_SERVICEDSETUPEND);
		ep0_state = EP0_IDLE;
		csr = u_rd16(base + MUSB_CSR0);
	}

	if (ep0_state == EP0_SET_ADDR) {
		usb_addr = usb_pending_addr;
		u_wr8(MUSB_FADDR, usb_addr);
		ep0_state = EP0_IDLE;
	}

	if (ep0_state == EP0_DATA_IN) {
		if (!(csr & CSR0_TXPKTRDY)) {
			ep0_send_chunk();
		}
		return;
	}

	if (ep0_state == EP0_DATA_OUT) {
		if (csr & CSR0_RXPKTRDY) {
			uint16_t cnt = u_rd16(base + MUSB_COUNT0) & 0x7fu;
			uint8_t tmp[64];

			if (cnt > sizeof(tmp)) {
				cnt = sizeof(tmp);
			}
			fifo_read(0, tmp, cnt);
			for (uint16_t i = 0; i < cnt && ep0_out_got < ep0_out_want; i++) {
				acm_line_coding[ep0_out_got++] = tmp[i];
			}
			u_wr16(base + MUSB_CSR0, CSR0_SERVICEDRXPKTRDY | CSR0_DATAEND);
			ep0_state = EP0_IDLE;
		}
		return;
	}

	if (csr & CSR0_RXPKTRDY) {
		uint16_t cnt = u_rd16(base + MUSB_COUNT0) & 0x7fu;

		if (cnt == 8u) {
			ep0_handle_setup(link_change_out);
		} else {
			uint8_t junk[64];
			if (cnt > sizeof(junk)) {
				cnt = sizeof(junk);
			}
			fifo_read(0, junk, cnt);
			u_wr16(base + MUSB_CSR0, CSR0_SERVICEDRXPKTRDY | CSR0_SENDSTALL);
		}
	}
}

/* ---- Data Plane Servicing (under usb_lock) ---- */

static void
musb_pump_ecm_notify(void)
{
	uint32_t base = MUSB_EP_BASE(EP_ECM_INT);
	uint16_t csr;
	static const uint8_t connected[8] = { 0xa1, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 };

	if (!usb_ecm_notify_pending || usb_config != 1 || usb_ecm_alt != 1) {
		return;
	}
	csr = u_rd16(base + MUSB_TXCSR);
	if (csr & TXCSR_TXPKTRDY) {
		return;
	}
	fifo_write(EP_ECM_INT, connected, sizeof(connected));
	u_wr16(base + MUSB_TXCSR, TXCSR_MODE_TX | TXCSR_TXPKTRDY);
	usb_ecm_notify_pending = false;
}

static void
musb_pump_ecm_tx(void)
{
	uint32_t base = MUSB_EP_BASE(EP_ECM_DATA);
	uint16_t csr;

	if (usb_config != 1 || usb_ecm_alt != 1) {
		return;
	}
	csr = u_rd16(base + MUSB_TXCSR);
	if (csr & TXCSR_TXPKTRDY) {
		return;
	}
	if (ecm_tx_need_zlp) {
		ecm_tx_need_zlp = false;
		u_wr16(base + MUSB_TXCSR, TXCSR_MODE_TX | TXCSR_TXPKTRDY);
		return;
	}
	if (ecm_tx_tail == ecm_tx_head) {
		return;
	}
	uint32_t slot = ecm_tx_tail % ECM_TX_SLOTS;
	uint16_t flen = ecm_tx_len[slot];
	uint16_t rem = flen - ecm_tx_off;
	uint16_t take = rem > usb_bulk_mps ? usb_bulk_mps : rem;

	fifo_write(EP_ECM_DATA, ecm_tx_ring[slot] + ecm_tx_off, take);
	ecm_tx_off += take;
	if (ecm_tx_off >= flen) {
		if (take == usb_bulk_mps) {
			ecm_tx_need_zlp = true; /* exact multiple of MPS: terminate frame with ZLP */
		}
		ecm_tx_tail++;
		ecm_tx_off = 0;
		usb_ecm_tx_frames++;
	}
	u_wr16(base + MUSB_TXCSR, TXCSR_MODE_TX | TXCSR_TXPKTRDY);
}

static bool
musb_drain_ecm_rx(uint8_t *frame_out, uint16_t *len_out)
{
	uint32_t base = MUSB_EP_BASE(EP_ECM_DATA);
	uint16_t csr = u_rd16(base + MUSB_RXCSR);

	if (!(csr & RXCSR_RXPKTRDY)) {
		return false;
	}
	uint16_t cnt = u_rd16(base + MUSB_RXCOUNT) & 0x1fffu;

	if (cnt > usb_bulk_mps) {
		cnt = usb_bulk_mps;
	}
	if (ecm_rx_len + cnt <= ECM_BUF_SIZE) {
		if (cnt > 0) {
			fifo_read(EP_ECM_DATA, ecm_rx_buf + ecm_rx_len, cnt);
			ecm_rx_len += cnt;
		}
	} else {
		/* oversized frame: drain FIFO and discard */
		uint8_t trash[512];
		if (cnt > sizeof(trash)) {
			cnt = sizeof(trash);
		}
		fifo_read(EP_ECM_DATA, trash, cnt);
		ecm_rx_len = 0;
		u_wr16(base + MUSB_RXCSR, csr & ~RXCSR_RXPKTRDY);
		return false;
	}
	u_wr16(base + MUSB_RXCSR, csr & ~RXCSR_RXPKTRDY);

	if (cnt < usb_bulk_mps || ecm_rx_len >= HAKIOS_NET_FRAME_MAX) {
		uint16_t got = ecm_rx_len;
		ecm_rx_len = 0;
		if (got >= 14u && got <= HAKIOS_NET_FRAME_MAX) {
			memcpy(frame_out, ecm_rx_buf, got);
			*len_out = got;
			usb_ecm_rx_frames++;
			return true;
		}
	}
	return false;
}

static void
musb_pump_acm_tx(void)
{
	uint32_t base = MUSB_EP_BASE(EP_ACM_DATA);
	uint16_t csr;
	uint8_t chunk[512];
	uint16_t n = 0;

	if (usb_config != 1 || acm_tx_tail == acm_tx_head) {
		return;
	}
	csr = u_rd16(base + MUSB_TXCSR);
	if (csr & TXCSR_TXPKTRDY) {
		return;
	}
	while (acm_tx_tail != acm_tx_head && n < usb_bulk_mps && n < sizeof(chunk)) {
		chunk[n++] = acm_tx_ring[acm_tx_tail];
		acm_tx_tail = (acm_tx_tail + 1u) & ACM_RING_MASK;
	}
	if (n > 0) {
		fifo_write(EP_ACM_DATA, chunk, n);
		u_wr16(base + MUSB_TXCSR, TXCSR_MODE_TX | TXCSR_TXPKTRDY);
		usb_acm_tx_bytes += n;
	}
}

static void
musb_drain_acm_rx(bool *wake_tty_out, bool *want_reboot_out)
{
	uint32_t base = MUSB_EP_BASE(EP_ACM_DATA);
	uint16_t csr = u_rd16(base + MUSB_RXCSR);

	if (!(csr & RXCSR_RXPKTRDY)) {
		return;
	}
	uint16_t cnt = u_rd16(base + MUSB_RXCOUNT) & 0x1fffu;
	uint8_t tmp[512];

	if (cnt > sizeof(tmp)) {
		cnt = sizeof(tmp);
	}
	fifo_read(EP_ACM_DATA, tmp, cnt);
	u_wr16(base + MUSB_RXCSR, csr & ~RXCSR_RXPKTRDY);
	usb_acm_rx_bytes += cnt;

	if (acm_tty_opens > 0) {
		for (uint16_t i = 0; i < cnt; i++) {
			uint32_t next = (acm_rx_head + 1u) & ACM_RING_MASK;
			if (next == acm_rx_tail) {
				break;
			}
			acm_rx_ring[acm_rx_head] = tmp[i];
			acm_rx_head = next;
		}
		*wake_tty_out = true;
	} else {
		for (uint16_t i = 0; i < cnt; i++) {
			acm_handle_monitor_byte_locked(tmp[i], want_reboot_out);
		}
	}
}

/* ---- IRQ & Worker Thread ---- */

static void
usb_irq_handler(__unused void *context, uint32_t intid)
{
	usb_irqs++;
	gic_v3_spi_mask(intid);
	thread_wakeup(&usb_event);
}

static void
usb_worker(__unused void *parameter, __unused wait_result_t result)
{
	uint8_t rx_frame[ECM_BUF_SIZE];

	for (;;) {
		bool link_down = false, wake_tty = false, want_reboot = false;
		int link_change = 0;
		uint16_t rx_frame_len = 0;
		bool got_frame = false;

		lck_mtx_lock(&usb_lock);
		for (int iter = 0; iter < 32; iter++) {
			uint8_t intrusb = u_rd8(MUSB_INTRUSB) & u_rd8(MUSB_INTRUSBE);
			uint16_t intrtx = u_rd16(MUSB_INTRTX) & u_rd16(MUSB_INTRTXE);
			uint16_t intrrx = u_rd16(MUSB_INTRRX) & u_rd16(MUSB_INTRRXE);

			__asm__ volatile("dsb sy" ::: "memory");
			if (intrrx) {
				u_wr16(MUSB_INTRRX, intrrx);
			}
			if (intrtx) {
				u_wr16(MUSB_INTRTX, intrtx);
			}
			if (intrusb) {
				u_wr8(MUSB_INTRUSB, intrusb);
			}

			if (intrusb & INTRUSB_RESET) {
				musb_on_bus_reset(&link_down);
			}
			if (intrusb & INTRUSB_DISCON) {
				if (usb_ecm_alt != 0) {
					usb_ecm_alt = 0;
					link_down = true;
				}
				usb_config = 0;
			}
			if ((intrtx & (1u << 0)) ||
			    (u_rd16(MUSB_EP_BASE(0) + MUSB_CSR0) &
			    (CSR0_RXPKTRDY | CSR0_SENTSTALL | CSR0_SETUPEND))) {
				musb_service_ep0(&link_change);
			}

			musb_pump_ecm_notify();
			musb_pump_ecm_tx();
			musb_pump_acm_tx();

			if (!got_frame && musb_drain_ecm_rx(rx_frame, &rx_frame_len)) {
				got_frame = true;
			}
			musb_drain_acm_rx(&wake_tty, &want_reboot);

			if (!intrusb && !intrtx && !intrrx) {
				break;
			}
			if (got_frame) {
				break;  /* deliver frame outside lock immediately */
			}
		}
		lck_mtx_unlock(&usb_lock);

		if (link_down || link_change < 0) {
			hakios_net_link_state_if(usb_nif, false);
		} else if (link_change > 0) {
			hakios_net_link_state_if(usb_nif, true);
			if (!usb_ecm_ip_ready) {
				usb_ecm_ip_ready = true;
				hakios_net_configure_if(usb_nif, 0xc0a80702u, 0xffffff00u);
			}
		}
		if (got_frame) {
			hakios_net_input_if(usb_nif, rx_frame, rx_frame_len);
			continue;
		}
		if (wake_tty) {
			thread_wakeup(&acm_rx_wait);
		}
		if (want_reboot) {
			delay_for_interval(100, NSEC_PER_MSEC);
			hakios_var_save_on_return();
			loader_return();
		}

		assert_wait_timeout(&usb_event, THREAD_UNINT, 5, NSEC_PER_MSEC);
		gic_v3_spi_unmask(USB_SPI_INTID);
		thread_block(THREAD_CONTINUE_NULL);
	}
}

/* ---- hakios_net_link (CDC-ECM en1) ---- */

static bool
usb_ecm_transmit(mbuf_t packet, size_t length)
{
	if (length == 0 || length > HAKIOS_NET_FRAME_MAX) {
		return false;
	}
	lck_mtx_lock(&usb_lock);
	if (usb_config != 1 || usb_ecm_alt != 1 || (ecm_tx_head - ecm_tx_tail) >= ECM_TX_SLOTS) {
		usb_ecm_tx_drops++;
		lck_mtx_unlock(&usb_lock);
		return false;
	}
	uint32_t slot = ecm_tx_head % ECM_TX_SLOTS;

	if (mbuf_copydata(packet, 0, length, ecm_tx_ring[slot]) != 0) {
		usb_ecm_tx_drops++;
		lck_mtx_unlock(&usb_lock);
		return false;
	}
	ecm_tx_len[slot] = (uint16_t)length;
	ecm_tx_head++;
	musb_pump_ecm_tx();
	lck_mtx_unlock(&usb_lock);
	thread_wakeup(&usb_event);
	return true;
}

static const struct hakios_net_link usb_ecm_link = {
	.name     = "mt6789-usb-ecm",
	.address  = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x56 },
	.wireless = false,
	.up       = false,
	.transmit = usb_ecm_transmit,
	.poll     = NULL,
};

/* ---- /dev/hakios-usb-tty (CDC-ACM character device) ---- */

static int
usb_tty_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	lck_mtx_lock(&usb_lock);
	acm_tty_opens++;
	lck_mtx_unlock(&usb_lock);
	return 0;
}

static int
usb_tty_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	lck_mtx_lock(&usb_lock);
	if (acm_tty_opens > 0) {
		acm_tty_opens--;
	}
	lck_mtx_unlock(&usb_lock);
	return 0;
}

static int
usb_tty_read(__unused dev_t dev, struct uio *uio, int ioflag)
{
	uint8_t tmp[512];
	size_t n = 0;

	lck_mtx_lock(&usb_lock);
	while (acm_rx_tail == acm_rx_head) {
		if (ioflag & IO_NDELAY) {
			lck_mtx_unlock(&usb_lock);
			return EWOULDBLOCK;
		}
		int r = lck_mtx_sleep(&usb_lock, LCK_SLEEP_DEFAULT, &acm_rx_wait, THREAD_ABORTSAFE);
		if (r == THREAD_INTERRUPTED) {
			lck_mtx_unlock(&usb_lock);
			return EINTR;
		}
	}
	while (acm_rx_tail != acm_rx_head && n < sizeof(tmp) && (user_ssize_t)n < uio_resid(uio)) {
		tmp[n++] = acm_rx_ring[acm_rx_tail];
		acm_rx_tail = (acm_rx_tail + 1u) & ACM_RING_MASK;
	}
	lck_mtx_unlock(&usb_lock);
	return n > 0 ? uiomove((const char *)tmp, (int)n, uio) : 0;
}

static int
usb_tty_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint8_t tmp[512];
	int error = 0;

	while (uio_resid(uio) > 0 && error == 0) {
		int take = uio_resid(uio) > (user_ssize_t)sizeof(tmp) ? (int)sizeof(tmp) : (int)uio_resid(uio);

		error = uiomove((const char *)tmp, take, uio);
		if (error == 0) {
			lck_mtx_lock(&usb_lock);
			acm_tx_enqueue_locked((const char *)tmp, (size_t)take);
			musb_pump_acm_tx();
			lck_mtx_unlock(&usb_lock);
			thread_wakeup(&usb_event);
		}
	}
	return error;
}

static const struct cdevsw usb_tty_cdevsw = {
	.d_open       = usb_tty_open,
	.d_close      = usb_tty_close,
	.d_read       = usb_tty_read,
	.d_write      = usb_tty_write,
	.d_ioctl      = eno_ioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = 0,
};

/* ---- MT6789 Clocks, PHY (generic-tphy-v2), and MUSB Bring-up ---- */

static bool
usb_hw_init(void)
{
	const struct hakios_board *b = hakios_board();
	vm_offset_t topck, infra, apmix, phy_base;
	uint32_t v;

	topck = ml_io_map((vm_offset_t)b->blocks.topckgen, 0x1000);
	infra = ml_io_map((vm_offset_t)b->blocks.infracfg_ao, 0x1000);
	apmix = ml_io_map((vm_offset_t)b->blocks.apmixed, 0x1000);
	phy_base = ml_io_map((vm_offset_t)b->blocks.usb_phy, 0x1000);
	usb_regs = ml_io_map((vm_offset_t)b->blocks.usb0, 0x1000);
	if (!topck || !infra || !apmix || !phy_base || !usb_regs) {
		printf("usb: ml_io_map failed\n");
		return false;
	}
	usb_phy_u2 = phy_base + TPHY_U2_OFF;

	/* 1. Enable MT6789 USBPLL (apmixed 0x3c4/0x3cc), usb_sel (topckgen 0xa8/0x08), ifrao_ssusb (infra 0xa8) */
	v = *(volatile uint32_t *)(apmix + APMIXED_USBPLL_CON2);
	*(volatile uint32_t *)(apmix + APMIXED_USBPLL_CON2) = v | 1u;   /* PWR_ON */
	delay(5);
	*(volatile uint32_t *)(apmix + APMIXED_USBPLL_CON2) = (v | 1u) & ~2u; /* ISO_EN=0 */
	delay(5);
	*(volatile uint32_t *)(apmix + APMIXED_USBPLL_CON0) |= 1u;      /* EN */
	delay(50);

	*(volatile uint32_t *)(topck + TOPCKGEN_USB_SEL_CLR) = (1u << 31);
	*(volatile uint32_t *)(topck + TOPCKGEN_CLK_CFG_UPD) = (1u << 8);
	*(volatile uint32_t *)(infra + INFRACFG_CG2_CLR) = (1u << 0);
	__asm__ volatile("dsb sy" ::: "memory");
	delay(100);

	/* 2. Power on generic-tphy-v2 U2 PHY in peripheral mode (from phy-mtk-tphy.ko) */
	phy_wr(U3P_U2PHYDTM0, phy_rd(U3P_U2PHYDTM0) | (1u << 18));      /* FORCE_SUSPENDM */
	phy_wr(U3P_U2PHYDTM0, phy_rd(U3P_U2PHYDTM0) & ~(1u << 3));      /* RG_SUSPENDM=0 */
	phy_wr(U3P_U2PHYDTM0, phy_rd(U3P_U2PHYDTM0) | (1u << 3));       /* RG_SUSPENDM=1 */
	delay(1000);
	phy_wr(U3P_U2PHYDTM0, phy_rd(U3P_U2PHYDTM0) & ~(1u << 18));
	phy_wr(U3P_U2PHYDTM0, phy_rd(U3P_U2PHYDTM0) & ~(1u << 3));
	phy_wr(U3P_U2PHYDTM0, phy_rd(U3P_U2PHYDTM0) & ~(1u << 26));     /* FORCE_UART_EN=0 */
	phy_wr(U3P_U2PHYDTM1, phy_rd(U3P_U2PHYDTM1) & ~(1u << 16));     /* RG_UART_EN=0 */
	phy_wr(U3P_U2PHYACR4, phy_rd(U3P_U2PHYACR4) & ~0x300u);
	phy_wr(U3P_U2PHYDTM0, phy_rd(U3P_U2PHYDTM0) & 0xff41c30bu);     /* normal UTMI mode */
	phy_wr(U3P_USBPHYACR6, phy_rd(U3P_USBPHYACR6) & ~(1u << 23));   /* BC11_SW_EN=0 */
	/* Force B-device peripheral mode: FORCE_IDDIG (bit 9) | RG_IDDIG (bit 1) */
	phy_wr(U3P_U2PHYDTM1, phy_rd(U3P_U2PHYDTM1) | 0x202u);
	__asm__ volatile("dsb sy" ::: "memory");
	delay(1000);

	/* 3. Disconnect & soft-reset MUSB-HDRC (from musb_platform_reset in musb_hdrc.ko) */
	u_wr8(MUSB_POWER, 0x00u);
	for (uint32_t ch = 0; ch < 8u; ch++) {
		u_wr32(MUSB_DMA_CNTL(ch), 0u);
	}
	u_wr32(MUSB_DMA_CNTL(0), u_rd32(MUSB_DMA_CNTL(0)) | 0x4600u);
	u_wr8(MUSB_SWRST, u_rd8(MUSB_SWRST) | 0x03u);
	__asm__ volatile("dsb sy" ::: "memory");
	delay(20 * 1000);       /* 20 ms SE0 disconnect so host sees a fresh plug-in */

	/* 4. Clear stale interrupts & configure endpoints */
	u_wr32(MUSB_L1INTM, 0u);
	u_wr8(MUSB_INTRUSBE, 0u);
	u_wr16(MUSB_INTRTXE, 0u);
	u_wr16(MUSB_INTRRXE, 0u);
	u_wr16(MUSB_INTRTX, 0xffffu);
	u_wr16(MUSB_INTRRX, 0xffffu);
	u_wr8(MUSB_INTRUSB, 0xffu);
	u_wr8(MUSB_FADDR, 0u);

	usb_highspeed = false;
	usb_bulk_mps = 64u;
	musb_setup_endpoints();

	u_wr16(MUSB_INTRTXE, (1u << 0) | (1u << EP_ECM_INT) | (1u << EP_ECM_DATA) |
	    (1u << EP_ACM_INT) | (1u << EP_ACM_DATA));
	u_wr16(MUSB_INTRRXE, (1u << EP_ECM_DATA) | (1u << EP_ACM_DATA));
	u_wr8(MUSB_INTRUSBE, INTRUSB_RESET | INTRUSB_SUSPEND | INTRUSB_RESUME | INTRUSB_DISCON);
	u_wr32(MUSB_L1INTM, 0x07u);
	__asm__ volatile("dsb sy" ::: "memory");

	/* 5. Attach GICv3 SPI 160 and pull up D+ for High-Speed enumeration */
	if (gic_v3_spi_attach(USB_SPI_INTID, false, usb_irq_handler, NULL) != KERN_SUCCESS) {
		printf("usb: gic_v3_spi_attach(%u) failed (continuing with 5 ms poll fallback)\n", USB_SPI_INTID);
	}
	u_wr8(MUSB_POWER, POWER_HSENAB | POWER_SOFTCONN);
	__asm__ volatile("dsb sy" ::: "memory");

	printf("usb: MT6789 MUSB-HDRC ready at %#llx (PHY %#llx, SPI %u) pwr=%#x devctl=%#x dtm0=%#x dtm1=%#x\n",
	    (unsigned long long)b->blocks.usb0, (unsigned long long)b->blocks.usb_phy, USB_SPI_INTID,
	    u_rd8(MUSB_POWER), u_rd8(MUSB_DEVCTL), phy_rd(U3P_U2PHYDTM0), phy_rd(U3P_U2PHYDTM1));
	return true;
}

void
mtk_usb_init(void)
{
	thread_t thread;

	if (!hakios_board_wants(HAKIOS_HAS_USB_MUSB, "mtk_usb=1")) {
		return;
	}
	mtk_usb_enabled = 1;
	usb_nif = hakios_net_attach_unit(1, &usb_ecm_link);
	if (usb_nif == NULL) {
		printf("usb: could not attach en1\n");
	}
	usb_tty_cmajor = cdevsw_add(-1, &usb_tty_cdevsw);
	if (usb_tty_cmajor >= 0) {
		if (devfs_make_node(makedev(usb_tty_cmajor, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666,
		    "hakios-usb-tty") == NULL) {
			printf("usb: could not create /dev/hakios-usb-tty\n");
		}
	}
	if (!usb_hw_init()) {
		return;
	}
	if (kernel_thread_start(usb_worker, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

static int
usb_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char line[220];

	snprintf(line, sizeof(line),
	    "usb: %s addr=%u cfg=%u ecm_alt=%u dtr=%u irqs=%llu resets=%llu setups=%llu "
	    "ecm_tx=%llu ecm_rx=%llu acm_tx=%llu acm_rx=%llu",
	    !mtk_usb_enabled ? "off" : usb_highspeed ? "HS" : "FS",
	    usb_addr, usb_config, usb_ecm_alt, (unsigned)(acm_ctrl_lines & 1u),
	    usb_irqs, usb_resets, usb_setups,
	    usb_ecm_tx_frames, usb_ecm_rx_frames, usb_acm_tx_bytes, usb_acm_rx_bytes);
	return SYSCTL_OUT(req, line, strlen(line) + 1);
}

SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, usb, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, usb_sysctl, "A",
    "MT6789 MUSB-HDRC composite USB gadget status");
