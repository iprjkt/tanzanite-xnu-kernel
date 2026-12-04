/*
 * FocalTech FT3519T touchscreen driver over MediaTek MT6983-compatible I2C0 (MT6789 / tanzanite),
 * feeding /dev/hakios-touch (sys/hakios_input.h). Active with boot-arg touchscreen=2 on boards
 * listing "touch-ft3519t".
 *
 * Verified on tanzanite (Xiaomi Redmi Note 14 4G, MT6789):
 *   - I2C0 controller @ 0x11e00000 (mediatek,mt6983-i2c: 16-bit regs, SLAVE_ADDR1 @ 0x94, 16-byte FIFO)
 *   - I2C0 APDMA @ 0x10217080 (62-byte single-transaction touch report reads with 4G addr extension)
 *   - Clock gates: imp_iic_wrap_w @ 0x11e02000 (0xe04 bit 0), infracfg_ao @ 0x10001000 (0xd4 bit 31, 0x84 bit 12)
 *   - EINT controller @ 0x1000b000 (mediatek,mt6983-eint: RAW_STAT 0xa00, ACK 0x040, falling edge on EINT9)
 *   - I2C0 pins: SCL0 = GPIO130, SDA0 = GPIO131 (mode 1)
 *   - Touch GPIOs: avdd = GPIO53, iovdd = GPIO157, reset = GPIO152, irq = GPIO9 (EINT9)
 *   - FocalTech FT3519T @ 7-bit 0x38 (8-bit 0x70): IC ID 0x5452 (0xA3/0x9F), FW 0x2d, VID 0x48
 *   - Report format: FocalTech V4.2 at reg 0x01 (62 bytes: 2-byte header + 10 x 6 bytes/point,
 *     15-bit X and 16-bit Y at 16x subpixel resolution: 0..17279 x 0..38399 for 1080x2400).
 *     Matches ft3519t.ko's fts_irq_handler: falling-edge EINT9 -> 62B read at 0x01, 9B at 0xe1, 1B at 0x9b.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/hakios_input.h>
#include "hakios_board.h"
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);

#define I2C0_PHYS           ((vm_offset_t)hakios_board()->blocks.i2c0)
#define IMPW_PHYS           ((vm_offset_t)hakios_board()->blocks.imp_iic_wrap_w)
#define INFRA_PHYS          ((vm_offset_t)hakios_board()->blocks.infracfg_ao)
#define GPIO_PHYS           ((vm_offset_t)hakios_board()->blocks.gpio)
#define EINT_PHYS           ((vm_offset_t)hakios_board()->blocks.eint)
#define APDMA_I2C0_PAGE     ((vm_offset_t)(hakios_board()->blocks.ap_dma_btif_tx & ~0xfffULL))
#define APDMA_I2C0_OFF      0x080u /* /soc/i2c@11e00000 reg 1 = 0x10217080 */
#define PANEL_W             hakios_board()->display.width
#define PANEL_H             hakios_board()->display.height

/* MediaTek mt6983-i2c (mt_i2c_regs_v2 with slave_addr_ver=1 -> SLAVE_ADDR1 @ 0x94) */
#define I2C_DATA_PORT       0x00u
#define I2C_INTR_MASK       0x08u
#define I2C_INTR_STAT       0x0cu
#define I2C_CONTROL         0x10u
#define I2C_TRANSFER_LEN    0x14u
#define I2C_TRANSAC_LEN     0x18u
#define I2C_DELAY_LEN       0x1cu
#define I2C_TIMING          0x20u
#define I2C_START           0x24u
#define I2C_EXT_CONF        0x28u
#define I2C_LTIMING         0x2cu
#define I2C_HS              0x30u
#define I2C_IO_CONFIG       0x34u
#define I2C_FIFO_ADDR_CLR   0x38u
#define I2C_TRANSFER_LEN_AUX 0x44u
#define I2C_CLOCK_DIV       0x48u
#define I2C_SOFTRESET       0x50u
#define I2C_SCL_MIS_COMP    0x90u
#define I2C_SLAVE_ADDR1     0x94u

#define I2C_CTL_WR          ((1u << 3) | (1u << 5))                                     /* CLK_EXT|ACKERR */
#define I2C_CTL_WRRD        ((1u << 1) | (1u << 3) | (1u << 4) | (1u << 5))             /* RS|CLK_EXT|DIR_CHANGE|ACKERR */
#define I2C_CTL_DMA_SYNC    0x0304u /* DMA_EN (0x04) | DMAACK_EN (0x100) | ASYNC_MODE (0x200) per mt6983_compat */
#define I2C_DMA_CON_WRRD    0x0214u /* ASYNC_MODE (0x04) | SKIP_CONFIG (0x10) | DIR_CHANGE (0x200) per dma_sync=1 */
#define I2C_STAT_COMP       (1u << 0)
#define I2C_STAT_ERR_MASK   0x000eu
#define I2C_TIMING_FAST     0x0120u /* ~236 kHz @ 31.2 MHz (<= 400 kHz even at 52 MHz) */
#define I2C_TIMING_SAFE     0x0528u /* ~60 kHz fallback */

/* MediaTek I2C APDMA channel (verified from i2c-mt65xx.ko @ 0x10217080) */
#define DMA_INT_FLAG        0x00u
#define DMA_INT_EN          0x04u
#define DMA_EN              0x08u
#define DMA_RST             0x0cu
#define DMA_CON             0x18u
#define DMA_TX_MEM_ADDR     0x1cu
#define DMA_RX_MEM_ADDR     0x20u
#define DMA_TX_LEN          0x24u
#define DMA_RX_LEN          0x28u
#define DMA_TX_4G_MODE      0x54u
#define DMA_RX_4G_MODE      0x58u

/* MediaTek mt6983-eint (mtk_generic_eint_regs, Instance 0 @ 0x1000b000, 1:1 pin bits) */
#define EINT_STAT           0x000u
#define EINT_ACK            0x040u
#define EINT_MASK_SET       0x0c0u
#define EINT_SENS_CLR       0x1c0u /* 0 = edge triggered */
#define EINT_SOFT_SET       0x240u
#define EINT_SOFT_CLR       0x280u
#define EINT_POL_CLR        0x380u /* 0 = falling edge */
#define EINT_DOM_EN         0x400u
#define EINT_RAW_STAT       0xa00u

#define FTS_ADDR_8BIT       0x70u /* 0x38 << 1 */
#define FTS_REG_REPORT      0x01u
#define FTS_REG_CTRL        0x86u
#define FTS_REG_CHARGER     0x8bu /* 1 = USB/AC charger noise-immunity mode */
#define FTS_REG_FLOW_CNT    0x91u /* ESD heartbeat counter */
#define FTS_REG_PALM_EN     0x9au /* 5 = enabled on awake (matches ft3519t.ko fts_ts_resume) */
#define FTS_REG_PALM_STAT   0x9bu
#define FTS_REG_CHIP_ID_L   0x9fu
#define FTS_REG_CHIP_ID_H   0xa3u
#define FTS_REG_FW_VER      0xa6u
#define FTS_REG_VENDOR_ID   0xa8u
#define FTS_REG_FOD_DATA    0xe1u

#define FTS_PIN_IRQ         9u
#define FTS_EINT_BIT        (1u << FTS_PIN_IRQ)
#define FTS_PIN_AVDD        53u
#define FTS_PIN_SCL0        130u
#define FTS_PIN_SDA0        131u
#define FTS_PIN_RESET       152u
#define FTS_PIN_IOVDD       157u

#define FTS_MAX_FINGERS     10u
#define FTS_TOUCH_SIZE      62u /* 2-byte header + 10 * 6 bytes/point (exact ft3519t.ko size) */
#define FTS_SAFETY_IDLE_US  800000u /* safety release only if no EINT edge for 800 ms */

/* Match MiniIOMobileFramebuffer.cpp / mtk_tcm.c fbfit scaling when fbfit != 0 */
#define PICTURE_H           (PANEL_W * 2436u / 1125u)
#define PICTURE_TOP         ((PANEL_H - PICTURE_H) / 2u)
#define PICTURE_W           (PANEL_H * 1125u / 2436u)
#define PICTURE_CROP        ((PICTURE_W - PANEL_W) / 2u)

static vm_offset_t i2c0, impw, infra, gpio, eint, apdma;
static uint32_t fbfit;
static uint16_t i2c_timing_cur = I2C_TIMING_FAST;
static bool finger_down[FTS_MAX_FINGERS];
static uint32_t finger_x[FTS_MAX_FINGERS], finger_y[FTS_MAX_FINGERS];
static unsigned fts_edges, fts_reports, fts_touches, fts_ups, fts_timeouts, fts_errors;
static uint16_t dma_last_st;

/* 64-byte aligned static DMA buffers for single-transaction 62-byte I2C reads */
static uint8_t dma_tx_buf[64] __attribute__((aligned(64)));
static uint8_t dma_rx_buf[128] __attribute__((aligned(64)));

static inline uint32_t
rd32(vm_offset_t base, uint32_t off)
{
	return *(volatile uint32_t *)(base + off);
}

static inline void
wr32(vm_offset_t base, uint32_t off, uint32_t v)
{
	*(volatile uint32_t *)(base + off) = v;
}

static inline uint16_t
rd16(vm_offset_t base, uint32_t off)
{
	return *(volatile uint16_t *)(base + off);
}

static inline void
wr16(vm_offset_t base, uint32_t off, uint16_t v)
{
	*(volatile uint16_t *)(base + off) = v;
}

static void
cache_clean_inv(const void *addr, size_t len)
{
	uintptr_t p = (uintptr_t)addr & ~63UL;
	uintptr_t end = ((uintptr_t)addr + len + 63UL) & ~63UL;

	__asm__ volatile ("dsb sy" ::: "memory");
	for (; p < end; p += 64) {
		__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
gpio_mode(uint32_t pin, uint32_t mode)
{
	uint32_t reg = 0x300u + (pin / 8u) * 0x10u;
	uint32_t shift = (pin % 8u) * 4u;
	uint32_t v = rd32(gpio, reg);

	v = (v & ~(0xfu << shift)) | ((mode & 0x7u) << shift);
	wr32(gpio, reg, v);
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
gpio_out(uint32_t pin, bool high)
{
	uint32_t bank = (pin / 32u) * 0x10u;
	uint32_t bit = 1u << (pin % 32u);

	wr32(gpio, 0x004u + bank, bit);
	wr32(gpio, (high ? 0x104u : 0x108u) + bank, bit);
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
gpio_in(uint32_t pin)
{
	uint32_t bank = (pin / 32u) * 0x10u;
	uint32_t bit = 1u << (pin % 32u);

	wr32(gpio, 0x008u + bank, bit);
	__asm__ volatile ("dsb sy" ::: "memory");
}

static inline bool
gpio_get(uint32_t pin)
{
	uint32_t bank = (pin / 32u) * 0x10u;
	return ((rd32(gpio, 0x200u + bank) >> (pin % 32u)) & 1u) != 0;
}

static bool
fts_eint_init(void)
{
	if (eint == 0) {
		return false;
	}
	/* Mask GIC delivery, configure EINT9 as falling-edge, enable domain 0, and self-test RAW_STAT */
	wr32(eint, EINT_MASK_SET, FTS_EINT_BIT);
	wr32(eint, EINT_SENS_CLR, FTS_EINT_BIT);
	wr32(eint, EINT_POL_CLR, FTS_EINT_BIT);
	wr32(eint, EINT_DOM_EN, rd32(eint, EINT_DOM_EN) | FTS_EINT_BIT);
	wr32(eint, EINT_ACK, FTS_EINT_BIT);
	__asm__ volatile ("dsb sy" ::: "memory");

	wr32(eint, EINT_SOFT_SET, FTS_EINT_BIT);
	__asm__ volatile ("dsb sy" ::: "memory");
	bool latched = (rd32(eint, EINT_RAW_STAT) & FTS_EINT_BIT) != 0;
	wr32(eint, EINT_SOFT_CLR, FTS_EINT_BIT);
	wr32(eint, EINT_ACK, FTS_EINT_BIT);
	__asm__ volatile ("dsb sy" ::: "memory");
	return latched;
}

static void
fts_i2c_init_hw(uint16_t timing)
{
	i2c_timing_cur = timing;
	wr32(impw, 0xe04u, 1u); /* ungate impw_ap_clock_i2c0 */
	if (infra != 0) {
		/* Ungate ifrao_ap_dma (0xd4 bit 31) and ifrao_apdma_pseudo (0x84 bit 12) */
		wr32(infra, 0x0d4u, 1u << 31);
		wr32(infra, 0x084u, 1u << 12);
	}
	__asm__ volatile ("dsb sy" ::: "memory");

	wr16(i2c0, I2C_SOFTRESET, 1u);
	delay(50);
	wr16(i2c0, I2C_SOFTRESET, 0u);
	wr16(i2c0, I2C_IO_CONFIG, 0x0003u); /* open drain */
	wr16(i2c0, I2C_CLOCK_DIV, 0x0000u);
	wr16(i2c0, I2C_TIMING, timing);
	wr16(i2c0, I2C_LTIMING, timing);
	wr16(i2c0, I2C_EXT_CONF, 0x1801u);
	wr16(i2c0, I2C_HS, 0x0000u);
	wr16(i2c0, I2C_SCL_MIS_COMP, 0x0000u);
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* Single polled FIFO register write (2 bytes: reg, val). */
static bool
fts_i2c_write(uint8_t reg, uint8_t val)
{
	wr16(i2c0, I2C_INTR_STAT, 0x03ffu);
	wr16(i2c0, I2C_FIFO_ADDR_CLR, 1u);
	wr16(i2c0, I2C_INTR_MASK, 0u);
	wr16(i2c0, I2C_CONTROL, I2C_CTL_WR);
	wr16(i2c0, I2C_SLAVE_ADDR1, FTS_ADDR_8BIT);
	wr16(i2c0, I2C_TRANSFER_LEN, 2u);
	wr16(i2c0, I2C_TRANSAC_LEN, 1u);
	wr16(i2c0, I2C_DELAY_LEN, 2u);
	*(volatile uint8_t *)(i2c0 + I2C_DATA_PORT) = reg;
	*(volatile uint8_t *)(i2c0 + I2C_DATA_PORT) = val;
	__asm__ volatile ("dsb sy" ::: "memory");
	wr16(i2c0, I2C_START, 1u);

	uint16_t st = 0;
	for (uint32_t spin = 0; spin < 200000u; spin++) {
		st = rd16(i2c0, I2C_INTR_STAT);
		if (st & (I2C_STAT_COMP | I2C_STAT_ERR_MASK)) {
			break;
		}
	}
	wr16(i2c0, I2C_INTR_STAT, st);
	return (st & (I2C_STAT_COMP | I2C_STAT_ERR_MASK)) == I2C_STAT_COMP;
}

/* Single polled FIFO write-then-read transaction (rxlen <= 16). */
static bool
fts_i2c_read(uint8_t reg, uint8_t *rx, uint32_t rxlen)
{
	if (rxlen == 0 || rxlen > 16u) {
		return false;
	}
	wr16(i2c0, I2C_INTR_STAT, 0x03ffu);
	wr16(i2c0, I2C_FIFO_ADDR_CLR, 1u);
	wr16(i2c0, I2C_INTR_MASK, 0u);
	wr16(i2c0, I2C_CONTROL, I2C_CTL_WRRD);
	wr16(i2c0, I2C_SLAVE_ADDR1, FTS_ADDR_8BIT);
	wr16(i2c0, I2C_TRANSFER_LEN, 1u);
	wr16(i2c0, I2C_TRANSFER_LEN_AUX, (uint16_t)rxlen);
	wr16(i2c0, I2C_TRANSAC_LEN, 2u);
	wr16(i2c0, I2C_DELAY_LEN, 2u);
	*(volatile uint8_t *)(i2c0 + I2C_DATA_PORT) = reg;
	__asm__ volatile ("dsb sy" ::: "memory");
	wr16(i2c0, I2C_START, 1u);

	uint16_t st = 0;
	for (uint32_t spin = 0; spin < 200000u; spin++) {
		st = rd16(i2c0, I2C_INTR_STAT);
		if (st & (I2C_STAT_COMP | I2C_STAT_ERR_MASK)) {
			break;
		}
	}
	wr16(i2c0, I2C_INTR_STAT, st);
	if ((st & (I2C_STAT_COMP | I2C_STAT_ERR_MASK)) != I2C_STAT_COMP) {
		return false;
	}
	for (uint32_t i = 0; i < rxlen; i++) {
		rx[i] = *(volatile uint8_t *)(i2c0 + I2C_DATA_PORT);
	}
	return true;
}

/* Single-transaction APDMA write-then-read (for 62-byte touch buffer reads, matching i2c-mt65xx.ko). */
static bool
fts_i2c_read_dma(uint8_t reg, uint8_t *rx, uint32_t rxlen)
{
	if (apdma == 0 || rxlen == 0 || rxlen > sizeof(dma_rx_buf)) {
		return false;
	}
	uint64_t tx_pa = kvtophys((vm_offset_t)dma_tx_buf);
	uint64_t rx_pa = kvtophys((vm_offset_t)dma_rx_buf);
	if (tx_pa == 0 || rx_pa == 0) {
		return false;
	}

	dma_tx_buf[0] = reg;
	memset(dma_rx_buf, 0xff, rxlen);
	cache_clean_inv(dma_tx_buf, 64);
	cache_clean_inv(dma_rx_buf, rxlen);

	wr16(i2c0, I2C_INTR_STAT, 0x03ffu);
	wr16(i2c0, I2C_FIFO_ADDR_CLR, 1u);
	wr16(i2c0, I2C_INTR_MASK, 0u);
	wr16(i2c0, I2C_CONTROL, I2C_CTL_WRRD | I2C_CTL_DMA_SYNC);
	wr16(i2c0, I2C_SLAVE_ADDR1, FTS_ADDR_8BIT);
	wr16(i2c0, I2C_TRANSFER_LEN, 1u);
	wr16(i2c0, I2C_TRANSFER_LEN_AUX, (uint16_t)rxlen);
	wr16(i2c0, I2C_TRANSAC_LEN, 2u);
	wr16(i2c0, I2C_DELAY_LEN, 2u);

	wr32(apdma, DMA_EN, 0u);
	wr32(apdma, DMA_INT_EN, 0u);
	wr32(apdma, DMA_INT_FLAG, 0u);
	wr32(apdma, DMA_CON, I2C_DMA_CON_WRRD);
	wr32(apdma, DMA_TX_4G_MODE, (uint32_t)(tx_pa >> 32));
	wr32(apdma, DMA_RX_4G_MODE, (uint32_t)(rx_pa >> 32));
	wr32(apdma, DMA_TX_MEM_ADDR, (uint32_t)tx_pa);
	wr32(apdma, DMA_RX_MEM_ADDR, (uint32_t)rx_pa);
	wr32(apdma, DMA_TX_LEN, 1u);
	wr32(apdma, DMA_RX_LEN, rxlen);
	__asm__ volatile ("dsb sy" ::: "memory");
	wr32(apdma, DMA_EN, 1u);
	__asm__ volatile ("dsb sy" ::: "memory");
	wr16(i2c0, I2C_START, 1u);

	uint16_t st = 0;
	for (uint32_t spin = 0; spin < 400000u; spin++) {
		st = rd16(i2c0, I2C_INTR_STAT);
		if (st & (I2C_STAT_COMP | I2C_STAT_ERR_MASK)) {
			break;
		}
	}
	dma_last_st = st;
	wr16(i2c0, I2C_INTR_STAT, st);
	wr32(apdma, DMA_INT_FLAG, 0u);
	if ((st & (I2C_STAT_COMP | I2C_STAT_ERR_MASK)) != I2C_STAT_COMP) {
		wr32(apdma, DMA_RST, 1u);
		delay(10);
		wr32(apdma, DMA_RST, 0u);
		return false;
	}
	for (uint32_t spin = 0; spin < 50000u && (rd32(apdma, DMA_EN) & 1u); spin++) {
		__asm__ volatile ("yield" ::: "memory");
	}
	cache_clean_inv(dma_rx_buf, rxlen);
	memcpy(rx, dma_rx_buf, rxlen);
	return true;
}

static uint32_t
fts_norm_x(uint32_t x16)
{
	uint32_t max_x16 = PANEL_W * 16u - 1u;

	if (x16 > max_x16) {
		x16 = max_x16;
	}
	if (fbfit == 2u) {
		uint32_t px = x16 >> 4;
		return (px + PICTURE_CROP) * 65535u / (PICTURE_W - 1u);
	}
	return (uint32_t)((uint64_t)x16 * 65535ULL / max_x16);
}

static uint32_t
fts_norm_y(uint32_t y16)
{
	uint32_t max_y16 = PANEL_H * 16u - 1u;

	if (y16 > max_y16) {
		y16 = max_y16;
	}
	if (fbfit == 1u) {
		uint32_t py = y16 >> 4;
		if (py <= PICTURE_TOP) {
			return 0;
		}
		py -= PICTURE_TOP;
		return py >= PICTURE_H ? 65535u : py * 65535u / (PICTURE_H - 1u);
	}
	return (uint32_t)((uint64_t)y16 * 65535ULL / max_y16);
}

static uint32_t
fts_active_count(void)
{
	uint32_t n = 0;

	for (uint32_t id = 0; id < FTS_MAX_FINGERS; id++) {
		if (finger_down[id]) {
			n++;
		}
	}
	return n;
}

static void
fts_release_all(bool log)
{
	for (uint32_t id = 0; id < FTS_MAX_FINGERS; id++) {
		if (finger_down[id]) {
			hakios_touch_post(HAKIOS_TOUCH_UP, id, finger_x[id], finger_y[id]);
			finger_down[id] = false;
			if (log) {
				printf("fts: up id=%u (%u, %u)\n", id, finger_x[id], finger_y[id]);
			}
		}
	}
}

static void
fts_process(const uint8_t *buf, uint32_t npts, bool log)
{
	bool seen[FTS_MAX_FINGERS] = { false };
	uint32_t ptype = (buf[1] >> 4) & 0x0fu;
	uint32_t count = buf[1] & 0x0fu;

	/* Ignore non-standard packet types and bogus counts > FTS_MAX_FINGERS (matches ft3519t.ko) */
	if (ptype != 0u || count > FTS_MAX_FINGERS) {
		return;
	}
	if (count == 0u) {
		if (fts_active_count() > 0) {
			fts_ups++;
		}
		fts_release_all(log);
		return;
	}
	for (uint32_t i = 0; i < npts; i++) {
		const uint8_t *p = &buf[2u + i * 6u];
		if (p[2] > 0x9fu) {
			break;
		}
		uint32_t event = (p[0] >> 6) & 3u;
		uint32_t id = (p[2] >> 4) & 0xfu;
		if (id >= FTS_MAX_FINGERS) {
			continue;
		}
		/* 0 = DOWN, 2 = CONTACT; 1 = UP, 3 = NONE */
		if (event != 0u && event != 2u) {
			continue;
		}
		/* Exact FT3519T (IC 0x5452) V4.2 15-bit X & 16-bit Y subpixel decoding */
		uint32_t x16 = ((uint32_t)(p[0] & 0x0fu) << 11)
		             | ((uint32_t)p[1] << 3)
		             | (((uint32_t)(p[4] >> 6) & 0x3u) << 1)
		             | ((uint32_t)(p[0] >> 5) & 0x1u);
		uint32_t y16 = ((uint32_t)(p[2] & 0x0fu) << 12)
		             | ((uint32_t)p[3] << 4)
		             | (((uint32_t)(p[4] >> 4) & 0x3u) << 2)
		             | (((uint32_t)(p[0] >> 4) & 0x1u) << 1)
		             | ((uint32_t)(p[5] >> 7) & 0x1u);
		uint32_t nx = fts_norm_x(x16);
		uint32_t ny = fts_norm_y(y16);

		seen[id] = true;
		if (!finger_down[id]) {
			finger_x[id] = nx;
			finger_y[id] = ny;
			finger_down[id] = true;
			fts_touches++;
			hakios_touch_post(HAKIOS_TOUCH_DOWN, id, nx, ny);
			if (log) {
				printf("fts: down id=%u px=(%u, %u) norm=(%u, %u) raw=%02x%02x %02x%02x%02x%02x%02x%02x\n",
				    id, x16 >> 4, y16 >> 4, nx, ny,
				    buf[0], buf[1], p[0], p[1], p[2], p[3], p[4], p[5]);
			}
		} else if (nx != finger_x[id] || ny != finger_y[id]) {
			finger_x[id] = nx;
			finger_y[id] = ny;
			fts_touches++;
			hakios_touch_post(HAKIOS_TOUCH_MOVE, id, nx, ny);
		}
	}
	for (uint32_t id = 0; id < FTS_MAX_FINGERS; id++) {
		if (finger_down[id] && !seen[id]) {
			hakios_touch_post(HAKIOS_TOUCH_UP, id, finger_x[id], finger_y[id]);
			finger_down[id] = false;
			fts_ups++;
			if (log) {
				printf("fts: up id=%u (%u, %u)\n", id, finger_x[id], finger_y[id]);
			}
		}
	}
	fts_reports++;
}

static void
fts_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t poll_us = 2000, log = 0;
	uint8_t idh = 0, idl = 0, fw = 0, vid = 0;
	uint8_t r86 = 0xff, r88 = 0xff, r8b = 0xff, r91 = 0xff, r9a = 0xff, ra4 = 0xff, ra5 = 0xff;
	uint32_t consec_err = 0, idle_us = 0;

	PE_parse_boot_argn("touch_poll_us", &poll_us, sizeof(poll_us));
	PE_parse_boot_argn("touchlog", &log, sizeof(log));
	PE_parse_boot_argn("fbfit", &fbfit, sizeof(fbfit));
	if (poll_us < 1000 || poll_us > 100000) {
		poll_us = 2000;
	}

	i2c0 = ml_io_map(I2C0_PHYS, 0x1000);
	impw = ml_io_map(IMPW_PHYS, 0x1000);
	if (INFRA_PHYS != 0) {
		infra = ml_io_map(INFRA_PHYS, 0x1000);
	}
	gpio = ml_io_map(GPIO_PHYS, 0x1000);
	if (EINT_PHYS != 0) {
		eint = ml_io_map(EINT_PHYS, 0x1000);
	}
	if (APDMA_I2C0_PAGE != 0) {
		apdma = ml_io_map(APDMA_I2C0_PAGE, 0x1000) + APDMA_I2C0_OFF;
	}

	/* Power on avdd (GPIO53), iovdd (GPIO157), pulse reset (GPIO152) and wait 250 ms for baseline calibration */
	gpio_mode(FTS_PIN_AVDD, 0);  gpio_out(FTS_PIN_AVDD, true);
	gpio_mode(FTS_PIN_IOVDD, 0); gpio_out(FTS_PIN_IOVDD, true);
	gpio_mode(FTS_PIN_IRQ, 0);   gpio_in(FTS_PIN_IRQ);
	gpio_mode(FTS_PIN_RESET, 0); gpio_out(FTS_PIN_RESET, false);
	delay_for_interval(10, NSEC_PER_MSEC);
	gpio_out(FTS_PIN_RESET, true);
	delay_for_interval(250, NSEC_PER_MSEC);

	gpio_mode(FTS_PIN_SCL0, 1);
	gpio_mode(FTS_PIN_SDA0, 1);
	fts_i2c_init_hw(I2C_TIMING_FAST);

	bool ok = fts_i2c_read(FTS_REG_CHIP_ID_H, &idh, 1) &&
	          fts_i2c_read(FTS_REG_CHIP_ID_L, &idl, 1);
	if (!ok) {
		fts_i2c_init_hw(I2C_TIMING_SAFE);
		ok = fts_i2c_read(FTS_REG_CHIP_ID_H, &idh, 1) &&
		     fts_i2c_read(FTS_REG_CHIP_ID_L, &idl, 1);
	}
	(void)fts_i2c_read(FTS_REG_FW_VER, &fw, 1);
	(void)fts_i2c_read(FTS_REG_VENDOR_ID, &vid, 1);
	if (ok) {
		/* Match Android awake registers: charger mode (0x8b=1), palm enable (0x9a=5); leave 0x86 default */
		(void)fts_i2c_write(FTS_REG_CHARGER, 1u);
		(void)fts_i2c_write(FTS_REG_PALM_EN, 5u);
		(void)fts_i2c_read(FTS_REG_CTRL, &r86, 1);
		(void)fts_i2c_read(0x88u, &r88, 1);
		(void)fts_i2c_read(FTS_REG_CHARGER, &r8b, 1);
		(void)fts_i2c_read(FTS_REG_FLOW_CNT, &r91, 1);
		(void)fts_i2c_read(FTS_REG_PALM_EN, &r9a, 1);
		(void)fts_i2c_read(0xa4u, &ra4, 1);
		(void)fts_i2c_read(0xa5u, &ra5, 1);
	}

	uint8_t probe_buf[FTS_TOUCH_SIZE];
	bool use_dma = ok && fts_i2c_read_dma(FTS_REG_REPORT, probe_buf, FTS_TOUCH_SIZE);
	bool use_eint = fts_eint_init();
	printf("fts: FocalTech FT3519T probe %s: IC 0x%02x%02x fw 0x%02x vid 0x%02x i2c 0x%04x dma=%s(st=%#x) eint=%s (poll %u us)\n",
	    ok ? "OK" : "FAILED", idh, idl, fw, vid, i2c_timing_cur, use_dma ? "OK" : "FIFO", dma_last_st,
	    use_eint ? "OK" : "POLL", poll_us);
	printf("fts: regs 86=%02x 88=%02x 8b=%02x 91=%02x 9a=%02x a4=%02x a5=%02x irq=%u\n",
	    r86, r88, r8b, r91, r9a, ra4, ra5, gpio_get(FTS_PIN_IRQ) ? 1u : 0u);

	for (unsigned tick = 1;; tick++) {
		bool do_read = !use_eint;
		if (use_eint) {
			/* True falling-edge EINT9 only (matches Android Type=edge_low — never hammer on static low) */
			if ((rd32(eint, EINT_RAW_STAT) & FTS_EINT_BIT) != 0) {
				wr32(eint, EINT_ACK, FTS_EINT_BIT);
				__asm__ volatile ("dsb sy" ::: "memory");
				fts_edges++;
				idle_us = 0;
				do_read = true;
			} else if (fts_active_count() > 0) {
				idle_us += poll_us;
				if (idle_us >= FTS_SAFETY_IDLE_US) {
					fts_timeouts++;
					if (log) {
						printf("fts: idle timeout (%u ms), releasing\n", idle_us / 1000u);
					}
					fts_release_all(log != 0);
					idle_us = 0;
				}
			}
		}

		if (do_read) {
			uint8_t buf[FTS_TOUCH_SIZE];
			uint8_t fod[9], palm = 0;
			uint32_t have = 0;
			bool rd_ok = false;

			if (use_dma) {
				rd_ok = fts_i2c_read_dma(FTS_REG_REPORT, buf, FTS_TOUCH_SIZE);
				if (rd_ok) {
					have = FTS_MAX_FINGERS;
				}
			} else {
				rd_ok = fts_i2c_read(FTS_REG_REPORT, buf, 14);
				if (rd_ok) {
					have = 2u;
					uint32_t count = buf[1] & 0x0fu;
					uint32_t active = fts_active_count();
					if ((count > 2u && count <= FTS_MAX_FINGERS) || active > 2u) {
						if (fts_i2c_read(FTS_REG_REPORT + 14u, &buf[14], 12)) {
							have = 4u;
							if ((count > 4u || active > 4u) &&
							    fts_i2c_read(FTS_REG_REPORT + 26u, &buf[26], 6)) {
								have = 5u;
							}
						}
					}
				}
			}

			if (!rd_ok) {
				fts_errors++;
				if (++consec_err >= 10) {
					fts_i2c_init_hw(i2c_timing_cur);
					consec_err = 0;
				}
			} else {
				consec_err = 0;
				/* Follow ft3519t.ko fts_irq_handler tail reads (0xe1 9B + 0x9b 1B) */
				(void)fts_i2c_read(FTS_REG_FOD_DATA, fod, 9);
				(void)fts_i2c_read(FTS_REG_PALM_STAT, &palm, 1);

				bool idle = true;
				for (uint32_t i = 0; i < 14; i++) {
					if (buf[i] != 0xffu) {
						idle = false;
						break;
					}
				}
				if (idle) {
					fts_release_all(log != 0);
				} else {
					fts_process(buf, have, log != 0);
				}
			}
		}

		if (tick % (60 * (1000000 / poll_us)) == 0) {
			uint8_t flow = 0xff;
			(void)fts_i2c_read(FTS_REG_FLOW_CNT, &flow, 1);
			printf("fts: so far %u edges, %u reports, %u samples, %u ups, %u timeouts, %u errs, 91=%02x irq=%u\n",
			    fts_edges, fts_reports, fts_touches, fts_ups, fts_timeouts, fts_errors,
			    flow, gpio_get(FTS_PIN_IRQ) ? 1u : 0u);
		}
		delay_for_interval(poll_us, NSEC_PER_USEC);
	}
}

void
mtk_fts_init(void)
{
	uint32_t which = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("touchscreen", &which, sizeof(which)) || which != 2) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_TOUCH_FT3519T)) {
		return;
	}
	if (kernel_thread_start(fts_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		printf("fts: cannot start touch thread\n");
	}
}
