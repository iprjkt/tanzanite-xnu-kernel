/*
 * MediaTek MT6789 (tanzanite / Redmi Note 14 4G) multi-sensor camera M1 bring-up driver:
 * refcounted GPIO power sequencing, 24 MHz TOPCKGEN CAMTG MCLK generation, IMP_IIC_WRAP_EN
 * camera I2C (i2c2/i2c4/i2c8) controller setup, and read-only sensor + EEPROM chip_id probe.
 *
 * Hardware (verified from tanzanite live /sys/firmware/fdt, pinctrl-mt6789.c, clk-mt6789*.c):
 *   - cam0 (Rear Main 108MP, S5KHM6):  i2c2 @ 0x11eb0000 (GPIO134/135 mode 1, impen bit 0)
 *       VCAMIO=GPIO159 (shared), VCAMA=GPIO151, VCAMD=GPIO15, RST=GPIO20, MCLK=GPIO128 (CMMCLK2/CAMTG3)
 *       Sensor 7-bit 0x10 (8-bit 0x20), reg16 0x0000 -> 0x1ad6; EEPROM 0x50
 *   - cam1 (Front 20MP, OV20B40):      i2c4 @ 0x11eb1000 (GPIO138/139 mode 1, impen bit 1)
 *       VCAMIO=GPIO159 (shared), VCAMA=GPIO19 (shared), VCAMD=GPIO153, RST=GPIO16, MCLK=GPIO126 (CMMCLK0/CAMTG)
 *       Sensor 7-bit 0x10/0x36, reg16 0x300a -> 0x5620; EEPROM 0x51
 *   - cam2 (Rear Depth 2MP, OV02F1B):  i2c4 @ 0x11eb1000 (GPIO138/139 mode 1, impen bit 1)
 *       VCAMIO=GPIO159 (shared), VCAMA=GPIO19 (shared), RST=GPIO22, MCLK=GPIO129 (CMMCLK3/CAMTG4)
 *       Sensor 7-bit 0x3c/0x3d (8-bit 0x78/0x7a), reg8 0x02/0x03 or reg16 0x300a; EEPROM 0x52
 *   - cam3 (Rear Macro 2MP, SC202V):   i2c8 @ 0x11eb2000 (GPIO146/147 mode 1, impen bit 2)
 *       VCAMIO=GPIO159 (shared), VCAMA=GPIO19 (shared), RST=GPIO18, MCLK=GPIO127 (CMMCLK1/CAMTG2)
 *       Sensor 7-bit 0x36 (8-bit 0x6c), reg16 0x3107 -> 0xeb52..0xeb54; EEPROM 0x53
 *
 * Thermal & power safety:
 *   - Completely inert unless boot-arg mtk_cam=1 is passed (default 0).
 *   - Powers ONE slot at a time, probes chip_id + EEPROM, then cleanly drives RST low, gates
 *     MCLK off, and drops every power rail (refcounted) back to 0 so zero leakage/heat remains.
 *   - Publishes the summary on read-only sysctl kern.hakios.cam_probe and kern.hakios.cam_mask.
 *
 * Boot-args:
 *   - mtk_cam=1      run MT6789 camera M1 power/MCLK/I2C sensor probe on boot, then power all rails off
 *   - mtk_cam_scan=1 additionally scan 7-bit I2C addresses 0x08..0x77 on each slot's bus during probe
 */
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/hakios_input.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include "hakios_board.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void hakios_host_keep_add(const char *format, ...) __printflike(1, 2);
extern void delay(int usec);

#define cam_say(...) hakios_host_keep_add("mtk-cam: " __VA_ARGS__)

/* ---- MT6789 TOPCKGEN (0x10000000) & INFRACFG_AO (0x10001000) & IMP_IIC_WRAP_EN (0x11eb4000) ---- */
#define TOP_CLK_CFG_UPDATE      0x0004u /* CAMTG(19), CAMTG2(20), CAMTG3(21), CAMTG4(22) */
#define TOP_CLK_CFG_UPDATE1     0x0008u /* I2C_SEL(10) */
#define TOP_CLK_CFG_4_SET       0x0054u /* CAMTG  [26:24], pdn bit 31 */
#define TOP_CLK_CFG_4_CLR       0x0058u
#define TOP_CLK_CFG_5_SET       0x0064u /* CAMTG2 [2:0]/7, CAMTG3 [10:8]/15, CAMTG4 [18:16]/23 */
#define TOP_CLK_CFG_5_CLR       0x0068u
#define TOP_CLK_CFG_10_CLR      0x00b8u /* i2c_sel pdn bit 15 */
#define TOP_CAMTG_MUX_24M       1u      /* univpll_192m_d8 = 24 MHz */

#define INFRA_CG_CLR_I2C        0x0084u /* ifrao_i2c_pseudo bit 11 */
#define IMPEN_CG_CLR            0x0e04u /* i2c2 bit 0, i2c4 bit 1, i2c8 bit 2 */

/* ---- MT6983-compatible I2C registers (same layout proven on MT6789 i2c0/i2c5/i2c6) ---- */
#define CAM_I2C_DATA_PORT       0x00u
#define CAM_I2C_INTR_MASK       0x08u
#define CAM_I2C_INTR_STAT       0x0cu
#define CAM_I2C_CONTROL         0x10u
#define CAM_I2C_TRANSFER_LEN    0x14u
#define CAM_I2C_TRANSAC_LEN     0x18u
#define CAM_I2C_DELAY_LEN       0x1cu
#define CAM_I2C_TIMING          0x20u
#define CAM_I2C_START           0x24u
#define CAM_I2C_EXT_CONF        0x28u
#define CAM_I2C_LTIMING         0x2cu
#define CAM_I2C_HS              0x30u
#define CAM_I2C_IO_CONFIG       0x34u
#define CAM_I2C_FIFO_ADDR_CLR   0x38u
#define CAM_I2C_TRANSFER_AUX    0x44u
#define CAM_I2C_CLOCK_DIV       0x48u
#define CAM_I2C_SOFTRESET       0x50u
#define CAM_I2C_SCL_MIS_COMP    0x90u
#define CAM_I2C_SLAVE_ADDR1     0x94u

#define CAM_I2C_CTL_WRRD        ((1u << 1) | (1u << 3) | (1u << 4) | (1u << 5))
#define CAM_I2C_STAT_COMP       (1u << 0)
#define CAM_I2C_STAT_ERR_MASK   0x000eu
#define CAM_I2C_TIMING_SAFE     0x0528u /* ~60 kHz robust open-drain */

/* ---- MT6789 camera I2C GPIO pins (pinctrl-mtk-mt6789.h, mode 1) ---- */
#define GPIO_I2C2_SCL           134u
#define GPIO_I2C2_SDA           135u
#define GPIO_I2C4_SCL           138u
#define GPIO_I2C4_SDA           139u
#define GPIO_I2C8_SCL           146u
#define GPIO_I2C8_SDA           147u

/* ---- Refcounted power rails (tanzanite-overlay.dts) ---- */
enum cam_rail_id {
	CAM_RAIL_NONE       = -1,
	CAM_RAIL_VCAMIO     = 0, /* GPIO 159 (shared cam0..3) */
	CAM_RAIL_VCAMA_MAIN = 1, /* GPIO 151 (cam0) */
	CAM_RAIL_VCAMA_SUB  = 2, /* GPIO 19  (shared cam1..3) */
	CAM_RAIL_VCAMD_MAIN = 3, /* GPIO 15  (cam0) */
	CAM_RAIL_VCAMD_SUB  = 4, /* GPIO 153 (cam1) */
	CAM_RAIL_COUNT      = 5,
};

static const uint32_t cam_rail_gpio[CAM_RAIL_COUNT] = {
	[CAM_RAIL_VCAMIO]     = 159u,
	[CAM_RAIL_VCAMA_MAIN] = 151u,
	[CAM_RAIL_VCAMA_SUB]  = 19u,
	[CAM_RAIL_VCAMD_MAIN] = 15u,
	[CAM_RAIL_VCAMD_SUB]  = 153u,
};

static uint32_t cam_rail_refcnt[CAM_RAIL_COUNT];

enum cam_bus_id {
	CAM_BUS_I2C2 = 0,
	CAM_BUS_I2C4 = 1,
	CAM_BUS_I2C8 = 2,
	CAM_BUS_COUNT = 3,
};

struct cam_mclk_cfg {
	uint32_t gpio_pin;
	uint32_t set_off;
	uint32_t clr_off;
	uint32_t mux_shift;
	uint32_t pdn_bit;
	uint32_t upd_bit;
};

struct cam_slot_cfg {
	const char *name;
	const char *sensor;
	enum cam_bus_id bus;
	enum cam_rail_id vcamio;
	enum cam_rail_id vcama;
	enum cam_rail_id vcamd;
	uint32_t rst_gpio;
	struct cam_mclk_cfg mclk;
	uint8_t addrs[4];       /* 7-bit candidate sensor addresses, 0-terminated */
	uint16_t id_reg;
	uint8_t id_reg_bytes;   /* 1 or 2 */
	uint16_t alt_id_reg;    /* optional 16-bit fallback register (0 = none) */
	uint8_t eeprom_addr;    /* 7-bit EEPROM address */
};

static const struct cam_slot_cfg cam_slots[4] = {
	{
		.name = "cam0", .sensor = "s5khm6", .bus = CAM_BUS_I2C2,
		.vcamio = CAM_RAIL_VCAMIO, .vcama = CAM_RAIL_VCAMA_MAIN, .vcamd = CAM_RAIL_VCAMD_MAIN,
		.rst_gpio = 20u,
		.mclk = { 128u, TOP_CLK_CFG_5_SET, TOP_CLK_CFG_5_CLR, 8u, 15u, 21u }, /* CMMCLK2 -> CAMTG3 */
		.addrs = { 0x10u, 0x2du, 0x36u, 0x1au },
		.id_reg = 0x0000u, .id_reg_bytes = 2u, .alt_id_reg = 0u,
		.eeprom_addr = 0x50u,
	},
	{
		.name = "cam1", .sensor = "ov20b40", .bus = CAM_BUS_I2C4,
		.vcamio = CAM_RAIL_VCAMIO, .vcama = CAM_RAIL_VCAMA_SUB, .vcamd = CAM_RAIL_VCAMD_SUB,
		.rst_gpio = 16u,
		.mclk = { 126u, TOP_CLK_CFG_4_SET, TOP_CLK_CFG_4_CLR, 24u, 31u, 19u }, /* CMMCLK0 -> CAMTG */
		.addrs = { 0x10u, 0x36u, 0x1au, 0x21u },
		.id_reg = 0x300au, .id_reg_bytes = 2u, .alt_id_reg = 0u,
		.eeprom_addr = 0x51u,
	},
	{
		.name = "cam2", .sensor = "ov02f1b", .bus = CAM_BUS_I2C4,
		.vcamio = CAM_RAIL_VCAMIO, .vcama = CAM_RAIL_VCAMA_SUB, .vcamd = CAM_RAIL_NONE,
		.rst_gpio = 22u,
		.mclk = { 129u, TOP_CLK_CFG_5_SET, TOP_CLK_CFG_5_CLR, 16u, 23u, 22u }, /* CMMCLK3 -> CAMTG4 */
		.addrs = { 0x3cu, 0x3du, 0x36u, 0u },
		.id_reg = 0x0002u, .id_reg_bytes = 1u, .alt_id_reg = 0x300au,
		.eeprom_addr = 0x52u,
	},
	{
		.name = "cam3", .sensor = "sc202v", .bus = CAM_BUS_I2C8,
		.vcamio = CAM_RAIL_VCAMIO, .vcama = CAM_RAIL_VCAMA_SUB, .vcamd = CAM_RAIL_NONE,
		.rst_gpio = 18u,
		.mclk = { 127u, TOP_CLK_CFG_5_SET, TOP_CLK_CFG_5_CLR, 0u, 7u, 20u }, /* CMMCLK1 -> CAMTG2 */
		.addrs = { 0x36u, 0x30u, 0x10u, 0u },
		.id_reg = 0x3107u, .id_reg_bytes = 2u, .alt_id_reg = 0u,
		.eeprom_addr = 0x53u,
	},
};

struct cam_probe_result {
	bool found;
	uint8_t addr7;
	uint16_t chip_id;
	bool eeprom_ok;
	uint16_t last_i2c_st;
};

static vm_offset_t c_topckgen, c_infra, c_gpio, c_impen;
static vm_offset_t c_i2c[CAM_BUS_COUNT];
static struct cam_probe_result cam_results[4];
static uint32_t cam_detected_mask;
static char cam_probe_summary[256] = "disabled";

/* ---- MMIO primitives (redirected to model hooks under HAKIOS_MMIO_TEST) ---- */
#ifdef HAKIOS_MMIO_TEST
extern uint32_t cam_test_rd32(vm_offset_t base, uint32_t off);
extern void cam_test_wr32(vm_offset_t base, uint32_t off, uint32_t v);
extern uint16_t cam_test_rd16(vm_offset_t base, uint32_t off);
extern void cam_test_wr16(vm_offset_t base, uint32_t off, uint16_t v);
extern uint8_t cam_test_rd8(vm_offset_t base, uint32_t off);
extern void cam_test_wr8(vm_offset_t base, uint32_t off, uint8_t v);

static inline uint32_t cam_rd32(vm_offset_t b, uint32_t o) { return cam_test_rd32(b, o); }
static inline void cam_wr32(vm_offset_t b, uint32_t o, uint32_t v) { cam_test_wr32(b, o, v); }
static inline uint16_t cam_rd16(vm_offset_t b, uint32_t o) { return cam_test_rd16(b, o); }
static inline void cam_wr16(vm_offset_t b, uint32_t o, uint16_t v) { cam_test_wr16(b, o, v); }
static inline uint8_t cam_rd8(vm_offset_t b, uint32_t o) { return cam_test_rd8(b, o); }
static inline void cam_wr8(vm_offset_t b, uint32_t o, uint8_t v) { cam_test_wr8(b, o, v); }
static inline void cam_dsb(void) {}
#else
static inline uint32_t cam_rd32(vm_offset_t b, uint32_t o) { return *(volatile uint32_t *)(b + o); }
static inline void cam_wr32(vm_offset_t b, uint32_t o, uint32_t v) { *(volatile uint32_t *)(b + o) = v; }
static inline uint16_t cam_rd16(vm_offset_t b, uint32_t o) { return *(volatile uint16_t *)(b + o); }
static inline void cam_wr16(vm_offset_t b, uint32_t o, uint16_t v) { *(volatile uint16_t *)(b + o) = v; }
static inline uint8_t cam_rd8(vm_offset_t b, uint32_t o) { return *(volatile uint8_t *)(b + o); }
static inline void cam_wr8(vm_offset_t b, uint32_t o, uint8_t v) { *(volatile uint8_t *)(b + o) = v; }
static inline void cam_dsb(void) { __asm__ volatile ("dsb sy" ::: "memory"); }
#endif

/* ---- GPIO helpers (MT6789 gpio@10005000: DIR 0x000, DOUT 0x100, MODE 0x300) ---- */
static void
cam_gpio_mode(uint32_t pin, uint32_t mode)
{
	uint32_t reg = 0x300u + (pin / 8u) * 0x10u;
	uint32_t shift = (pin % 8u) * 4u;
	uint32_t v = cam_rd32(c_gpio, reg);

	v = (v & ~(0xfu << shift)) | ((mode & 0x7u) << shift);
	cam_wr32(c_gpio, reg, v);
	cam_dsb();
}

static void
cam_gpio_out(uint32_t pin, bool high)
{
	uint32_t bank = (pin / 32u) * 0x10u;
	uint32_t bit = 1u << (pin % 32u);

	cam_gpio_mode(pin, 0u);
	cam_wr32(c_gpio, (high ? 0x104u : 0x108u) + bank, bit);
	cam_wr32(c_gpio, 0x004u + bank, bit);
	cam_dsb();
}

/* ---- Refcounted shared power rails ---- */
static void
cam_rail_get(enum cam_rail_id rail)
{
	if (rail < 0 || rail >= CAM_RAIL_COUNT) {
		return;
	}
	if (cam_rail_refcnt[rail] == 0u) {
		cam_gpio_out(cam_rail_gpio[rail], true);
	}
	cam_rail_refcnt[rail]++;
}

static void
cam_rail_put(enum cam_rail_id rail)
{
	if (rail < 0 || rail >= CAM_RAIL_COUNT || cam_rail_refcnt[rail] == 0u) {
		return;
	}
	cam_rail_refcnt[rail]--;
	if (cam_rail_refcnt[rail] == 0u) {
		cam_gpio_out(cam_rail_gpio[rail], false);
	}
}

/* ---- 24 MHz MCLK via TOPCKGEN CAMTG* + GPIO func 1 ---- */
static void
cam_mclk_set(const struct cam_mclk_cfg *m, bool enable)
{
	if (enable) {
		/* Clear mux field and power-down bit, select 24 MHz (univpll_192m_d8 = 1), update. */
		cam_wr32(c_topckgen, m->clr_off, (0x7u << m->mux_shift) | (1u << m->pdn_bit));
		cam_wr32(c_topckgen, m->set_off, TOP_CAMTG_MUX_24M << m->mux_shift);
		cam_wr32(c_topckgen, TOP_CLK_CFG_UPDATE, 1u << m->upd_bit);
		cam_dsb();
		delay(50);
		cam_gpio_mode(m->gpio_pin, 1u);
	} else {
		/* Return pin to GPIO output low, then gate CAMTG clock. */
		cam_gpio_out(m->gpio_pin, false);
		cam_wr32(c_topckgen, m->set_off, 1u << m->pdn_bit);
		cam_wr32(c_topckgen, TOP_CLK_CFG_UPDATE, 1u << m->upd_bit);
		cam_dsb();
	}
}

/* ---- MT6983-compatible camera I2C engine (i2c2, i2c4, i2c8) ---- */
static void
cam_i2c_reset_bus(vm_offset_t base)
{
	cam_wr16(base, CAM_I2C_SOFTRESET, 1u);
	delay(50);
	cam_wr16(base, CAM_I2C_SOFTRESET, 0u);
	cam_wr16(base, CAM_I2C_IO_CONFIG, 0x0003u);
	cam_wr16(base, CAM_I2C_CLOCK_DIV, 0x0000u);
	cam_wr16(base, CAM_I2C_TIMING, CAM_I2C_TIMING_SAFE);
	cam_wr16(base, CAM_I2C_LTIMING, CAM_I2C_TIMING_SAFE);
	cam_wr16(base, CAM_I2C_EXT_CONF, 0x1801u);
	cam_wr16(base, CAM_I2C_HS, 0x0000u);
	cam_wr16(base, CAM_I2C_SCL_MIS_COMP, 0x0000u);
	cam_dsb();
}

static void
cam_i2c_init_all(void)
{
	cam_gpio_mode(GPIO_I2C2_SCL, 1u);
	cam_gpio_mode(GPIO_I2C2_SDA, 1u);
	cam_gpio_mode(GPIO_I2C4_SCL, 1u);
	cam_gpio_mode(GPIO_I2C4_SDA, 1u);
	cam_gpio_mode(GPIO_I2C8_SCL, 1u);
	cam_gpio_mode(GPIO_I2C8_SDA, 1u);

	/* Ungate topckgen i2c_sel (CLK_CFG_10 bit 15, upd1 bit 10) */
	cam_wr32(c_topckgen, TOP_CLK_CFG_10_CLR, 1u << 15);
	cam_wr32(c_topckgen, TOP_CLK_CFG_UPDATE1, 1u << 10);
	/* Ungate infracfg_ao ifrao_i2c_pseudo (CLR 0x084 bit 11) */
	cam_wr32(c_infra, INFRA_CG_CLR_I2C, 1u << 11);
	/* Ungate imp_iic_wrap_en i2c2 (bit 0), i2c4 (bit 1), i2c8 (bit 2) */
	cam_wr32(c_impen, IMPEN_CG_CLR, (1u << 0) | (1u << 1) | (1u << 2));
	cam_dsb();
	delay(50);

	for (unsigned i = 0; i < CAM_BUS_COUNT; i++) {
		cam_i2c_reset_bus(c_i2c[i]);
	}
}

static bool
cam_i2c_read(enum cam_bus_id bus, uint8_t addr7, uint16_t reg, uint8_t reg_bytes,
    uint8_t *out, uint8_t out_len, uint16_t *st_out)
{
	if (bus >= CAM_BUS_COUNT || (reg_bytes != 1u && reg_bytes != 2u) || out_len == 0u || out_len > 4u) {
		return false;
	}
	vm_offset_t base = c_i2c[bus];

	cam_wr16(base, CAM_I2C_INTR_STAT, 0x03ffu);
	cam_wr16(base, CAM_I2C_FIFO_ADDR_CLR, 1u);
	cam_wr16(base, CAM_I2C_INTR_MASK, 0u);
	cam_wr16(base, CAM_I2C_CONTROL, CAM_I2C_CTL_WRRD);
	cam_wr16(base, CAM_I2C_SLAVE_ADDR1, (uint16_t)(addr7 << 1));
	cam_wr16(base, CAM_I2C_TRANSFER_LEN, reg_bytes);
	cam_wr16(base, CAM_I2C_TRANSFER_AUX, out_len);
	cam_wr16(base, CAM_I2C_TRANSAC_LEN, 2u);
	cam_wr16(base, CAM_I2C_DELAY_LEN, 2u);

	if (reg_bytes == 2u) {
		cam_wr8(base, CAM_I2C_DATA_PORT, (uint8_t)(reg >> 8));
		cam_wr8(base, CAM_I2C_DATA_PORT, (uint8_t)(reg & 0xffu));
	} else {
		cam_wr8(base, CAM_I2C_DATA_PORT, (uint8_t)(reg & 0xffu));
	}
	cam_dsb();
	cam_wr16(base, CAM_I2C_START, 1u);

	for (uint32_t spin = 0; spin < 50000u; spin++) {
		uint16_t st = cam_rd16(base, CAM_I2C_INTR_STAT);
		if (st & (CAM_I2C_STAT_COMP | CAM_I2C_STAT_ERR_MASK)) {
			if (st_out != NULL) {
				*st_out = st;
			}
			bool ok = (st & CAM_I2C_STAT_ERR_MASK) == 0u;
			if (ok) {
				for (uint8_t i = 0; i < out_len; i++) {
					out[i] = cam_rd8(base, CAM_I2C_DATA_PORT);
				}
			}
			cam_wr16(base, CAM_I2C_INTR_STAT, 0x03ffu);
			if (!ok) {
				cam_i2c_reset_bus(base);
			}
			return ok;
		}
		delay(1);
	}

	if (st_out != NULL) {
		*st_out = 0xffffu;
	}
	cam_i2c_reset_bus(base);
	return false;
}

/* ---- Slot power sequencing & chip_id probe ---- */
static void
cam_slot_power_on(const struct cam_slot_cfg *s)
{
	cam_gpio_out(s->rst_gpio, false);
	cam_rail_get(s->vcamio);
	delay(1000);
	cam_rail_get(s->vcama);
	delay(1000);
	cam_rail_get(s->vcamd);
	delay(3000);
	cam_mclk_set(&s->mclk, true);
	delay(2000);
	cam_gpio_out(s->rst_gpio, true);
	delay(10000);
}

static void
cam_slot_power_off(const struct cam_slot_cfg *s)
{
	cam_gpio_out(s->rst_gpio, false);
	delay(1000);
	cam_mclk_set(&s->mclk, false);
	delay(1000);
	cam_rail_put(s->vcamd);
	cam_rail_put(s->vcama);
	cam_rail_put(s->vcamio);
}

static void
cam_scan_bus(const struct cam_slot_cfg *s)
{
	char hits[96];
	size_t pos = 0;
	unsigned count = 0;

	hits[0] = '\0';
	for (uint8_t a = 0x08u; a <= 0x77u; a++) {
		uint8_t b = 0;
		uint16_t st = 0;
		if (cam_i2c_read(s->bus, a, 0x0000u, 1u, &b, 1u, &st)) {
			if (pos + 8 < sizeof(hits)) {
				int n = snprintf(hits + pos, sizeof(hits) - pos, "%s%#02x", count ? "," : "", a);
				if (n > 0) {
					pos += (size_t)n;
				}
			}
			count++;
		}
	}
	cam_say("%s scan(bus=%u): %u hit(s)%s%s", s->name, (unsigned)s->bus, count, count ? " " : "", hits);
}

static void
cam_probe_slot(unsigned idx, bool force_scan)
{
	const struct cam_slot_cfg *s = &cam_slots[idx];
	struct cam_probe_result *r = &cam_results[idx];

	r->found = false;
	r->addr7 = 0;
	r->chip_id = 0;
	r->eeprom_ok = false;
	r->last_i2c_st = 0;

	cam_say("%s (%s): power on", s->name, s->sensor);
	cam_slot_power_on(s);

	/* Probe candidate sensor 7-bit addresses */
	for (unsigned i = 0; i < 4u && s->addrs[i] != 0u; i++) {
		uint8_t a = s->addrs[i];
		uint8_t buf[2] = { 0, 0 };
		uint16_t st = 0;

		if (cam_i2c_read(s->bus, a, s->id_reg, s->id_reg_bytes, buf, 2u, &st)) {
			uint16_t id = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
			if (id != 0x0000u && id != 0xffffu) {
				r->found = true;
				r->addr7 = a;
				r->chip_id = id;
				r->last_i2c_st = st;
				break;
			}
		}
		r->last_i2c_st = st;

		/* Optional 16-bit register fallback (e.g. OV02F1B variant) */
		if (s->alt_id_reg != 0u && cam_i2c_read(s->bus, a, s->alt_id_reg, 2u, buf, 2u, &st)) {
			uint16_t id = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
			if (id != 0x0000u && id != 0xffffu) {
				r->found = true;
				r->addr7 = a;
				r->chip_id = id;
				r->last_i2c_st = st;
				break;
			}
		}
	}

	/* Probe module EEPROM (read-only 1 byte at 0x0000) */
	if (s->eeprom_addr != 0u) {
		uint8_t eb = 0;
		uint16_t est = 0;
		if (cam_i2c_read(s->bus, s->eeprom_addr, 0x0000u, 2u, &eb, 1u, &est) ||
		    cam_i2c_read(s->bus, s->eeprom_addr, 0x0000u, 1u, &eb, 1u, &est)) {
			r->eeprom_ok = true;
		}
	}

	if (force_scan || !r->found) {
		cam_scan_bus(s);
	}

	cam_slot_power_off(s);

	if (r->found) {
		cam_detected_mask |= (1u << idx);
		cam_say("%s (%s): FOUND addr=%#02x chip_id=%#04x eeprom(%#02x)=%u",
		    s->name, s->sensor, r->addr7, r->chip_id, s->eeprom_addr, r->eeprom_ok ? 1u : 0u);
	} else {
		cam_say("%s (%s): miss last_st=%#x eeprom(%#02x)=%u",
		    s->name, s->sensor, r->last_i2c_st, s->eeprom_addr, r->eeprom_ok ? 1u : 0u);
	}
}

/* ---- Read-only sysctl telemetry: kern.hakios.cam_probe & kern.hakios.cam_mask ---- */
SYSCTL_DECL(_kern_hakios);

static int
sysctl_hakios_cam_probe SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	return SYSCTL_OUT(req, cam_probe_summary, strlen(cam_probe_summary) + 1u);
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, cam_probe,
    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, sysctl_hakios_cam_probe, "A",
    "MT6789 camera M1 power/MCLK/I2C sensor probe summary");

SYSCTL_UINT(_kern_hakios, OID_AUTO, cam_mask,
    CTLFLAG_RD | CTLFLAG_LOCKED,
    &cam_detected_mask, 0,
    "Bitmask of MT6789 camera slots detected at M1 probe (bit0=cam0..bit3=cam3)");

void
mtk_cam_tanzanite_init(void)
{
	uint32_t level = 0;
	uint32_t scan = 0;

	PE_parse_boot_argn("mtk_cam", &level, sizeof(level));
	if (level == 0u) {
		return;
	}
	if (!hakios_board_wants(HAKIOS_HAS_CAMERA_MT6789, "mtk_cam=1")) {
		snprintf(cam_probe_summary, sizeof(cam_probe_summary), "unsupported-board");
		return;
	}
	PE_parse_boot_argn("mtk_cam_scan", &scan, sizeof(scan));

	const struct hakios_board *b = hakios_board();
	c_topckgen       = ml_io_map((vm_offset_t)b->blocks.topckgen, 0x1000);
	c_infra          = ml_io_map((vm_offset_t)b->blocks.infracfg_ao, 0x1000);
	c_gpio           = ml_io_map((vm_offset_t)b->blocks.gpio, 0x1000);
	c_impen          = ml_io_map((vm_offset_t)b->blocks.imp_iic_wrap_en, 0x1000);
	c_i2c[CAM_BUS_I2C2] = ml_io_map((vm_offset_t)b->blocks.i2c2, 0x1000);
	c_i2c[CAM_BUS_I2C4] = ml_io_map((vm_offset_t)b->blocks.i2c4, 0x1000);
	c_i2c[CAM_BUS_I2C8] = ml_io_map((vm_offset_t)b->blocks.i2c8, 0x1000);

	if (!c_topckgen || !c_infra || !c_gpio || !c_impen ||
	    !c_i2c[CAM_BUS_I2C2] || !c_i2c[CAM_BUS_I2C4] || !c_i2c[CAM_BUS_I2C8]) {
		cam_say("ml_io_map failed");
		snprintf(cam_probe_summary, sizeof(cam_probe_summary), "map-error");
		return;
	}

	cam_detected_mask = 0u;
	cam_say("M1 init: ungating i2c2/i2c4/i2c8 (scan=%u)", scan);
	cam_i2c_init_all();

	for (unsigned i = 0; i < 4u; i++) {
		cam_probe_slot(i, scan != 0u);
	}

	snprintf(cam_probe_summary, sizeof(cam_probe_summary),
	    "mask=%#x cam0=%#04x@%#02x(ee=%u) cam1=%#04x@%#02x(ee=%u) cam2=%#04x@%#02x(ee=%u) cam3=%#04x@%#02x(ee=%u)",
	    cam_detected_mask,
	    cam_results[0].chip_id, cam_results[0].addr7, cam_results[0].eeprom_ok ? 1u : 0u,
	    cam_results[1].chip_id, cam_results[1].addr7, cam_results[1].eeprom_ok ? 1u : 0u,
	    cam_results[2].chip_id, cam_results[2].addr7, cam_results[2].eeprom_ok ? 1u : 0u,
	    cam_results[3].chip_id, cam_results[3].addr7, cam_results[3].eeprom_ok ? 1u : 0u);

	cam_say("M1 done: %s", cam_probe_summary);
}
