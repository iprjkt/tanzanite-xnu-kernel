/*
 * Host unit tests for kernel/overlay/bsd/dev/mtk_cam_tanzanite.c:
 *   - off_by_default: without mtk_cam=1, zero MMIO accesses occur.
 *   - wrong_board: board without HAKIOS_HAS_CAMERA_MT6789 refuses safely without MMIO.
 *   - shared_rail_refcount: shared VCAMIO/VCAMA rails stay high across overlapping users and drop on last put.
 *   - probe_all_four_and_power_down: models MT6789 GPIO, TOPCKGEN CAMTG, IMP_IIC_WRAP_EN, and i2c2/4/8
 *       returning real tanzanite chip IDs (S5KHM6 0x1ad6, OV20B40 0x5620, OV02F1B 0x002b, SC202V 0xeb52)
 *       and EEPROMs (0x50..0x53), then verifies all power/reset GPIOs are LOW and all MCLKs are gated OFF.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fakekernel.h"
#include "hakios_board.h"
#define HAKIOS_MMIO_TEST 1

extern void loader_log_putc(char c);

static void
to_log(const char *format, ...)
{
	char line[512];
	va_list ap;

	va_start(ap, format);
	vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	for (const char *c = line; *c != '\0'; c++) {
		loader_log_putc(*c);
	}
}

void
hakios_host_keep_add(const char *format, ...)
{
	char line[512];
	va_list ap;

	va_start(ap, format);
	vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	to_log("%s\n", line);
}

/* ---- Minimal MT6789 MMIO hardware model ---- */
#define BASE_TOPCKGEN   0x10000000ULL
#define BASE_INFRA      0x10001000ULL
#define BASE_GPIO       0x10005000ULL
#define BASE_I2C2       0x11eb0000ULL
#define BASE_I2C4       0x11eb1000ULL
#define BASE_I2C8       0x11eb2000ULL
#define BASE_IMPEN      0x11eb4000ULL

static unsigned mmio_ops;
static uint32_t gpio_dir[6];
static uint32_t gpio_dout[6];
static uint32_t gpio_mode_reg[24];
static uint32_t top_clk_cfg4 = (1u << 31); /* CAMTG gated by default */
static uint32_t top_clk_cfg5 = (1u << 7) | (1u << 15) | (1u << 23); /* CAMTG2..4 gated */
static uint32_t top_clk_cfg10 = (1u << 15);
static uint32_t infra_cg = (1u << 11);
static uint32_t impen_cg = 0x7u;

struct i2c_model {
	uint16_t slave_addr;
	uint16_t tx_len;
	uint16_t rx_len;
	uint16_t intr_stat;
	uint8_t tx_buf[8];
	uint8_t tx_pos;
	uint8_t rx_buf[8];
	uint8_t rx_pos;
};

static struct i2c_model i2c_m[3];

static bool
gpio_is_high(uint32_t pin)
{
	uint32_t bank = pin / 32u;
	uint32_t bit = 1u << (pin % 32u);
	return ((gpio_dir[bank] & bit) != 0u) && ((gpio_dout[bank] & bit) != 0u);
}

static uint32_t
gpio_get_mode(uint32_t pin)
{
	return (gpio_mode_reg[pin / 8u] >> ((pin % 8u) * 4u)) & 0x7u;
}

static bool
mclk_is_active(unsigned slot)
{
	switch (slot) {
	case 0: return gpio_get_mode(128u) == 1u && ((top_clk_cfg5 & (1u << 15)) == 0u) && (((top_clk_cfg5 >> 8) & 7u) == 1u);
	case 1: return gpio_get_mode(126u) == 1u && ((top_clk_cfg4 & (1u << 31)) == 0u) && (((top_clk_cfg4 >> 24) & 7u) == 1u);
	case 2: return gpio_get_mode(129u) == 1u && ((top_clk_cfg5 & (1u << 23)) == 0u) && (((top_clk_cfg5 >> 16) & 7u) == 1u);
	case 3: return gpio_get_mode(127u) == 1u && ((top_clk_cfg5 & (1u << 7)) == 0u) && ((top_clk_cfg5 & 7u) == 1u);
	default: return false;
	}
}

static int
i2c_idx_for_base(vm_offset_t base)
{
	if (base == BASE_I2C2) return 0;
	if (base == BASE_I2C4) return 1;
	if (base == BASE_I2C8) return 2;
	return -1;
}

static void
i2c_execute(int bus, struct i2c_model *m)
{
	uint8_t addr7 = (uint8_t)(m->slave_addr >> 1);
	uint16_t reg = (m->tx_len == 2u) ? (uint16_t)(((uint16_t)m->tx_buf[0] << 8) | m->tx_buf[1]) : m->tx_buf[0];

	m->rx_pos = 0;
	/* Must have clocks ungated */
	if ((top_clk_cfg10 & (1u << 15)) || (infra_cg & (1u << 11)) || (impen_cg & (1u << bus))) {
		m->intr_stat = 0x0002u; /* NACK/error */
		return;
	}

	/* cam0: S5KHM6 @ i2c2 0x10 + EEPROM 0x50 */
	if (bus == 0 && gpio_is_high(159u) && gpio_is_high(151u) && gpio_is_high(15u)) {
		if (addr7 == 0x10u && gpio_is_high(20u) && mclk_is_active(0) && m->tx_len == 2u && reg == 0x0000u) {
			m->rx_buf[0] = 0x1au;
			m->rx_buf[1] = 0xd6u;
			m->intr_stat = 0x0001u;
			return;
		}
		if (addr7 == 0x50u) {
			m->rx_buf[0] = 0x42u;
			m->intr_stat = 0x0001u;
			return;
		}
	}
	/* cam1: OV20B40 @ i2c4 0x36 + EEPROM 0x51 */
	if (bus == 1 && gpio_is_high(159u) && gpio_is_high(19u) && gpio_is_high(153u)) {
		if (addr7 == 0x36u && gpio_is_high(16u) && mclk_is_active(1) && m->tx_len == 2u && reg == 0x300au) {
			m->rx_buf[0] = 0x56u;
			m->rx_buf[1] = 0x20u;
			m->intr_stat = 0x0001u;
			return;
		}
		if (addr7 == 0x51u) {
			m->rx_buf[0] = 0x11u;
			m->intr_stat = 0x0001u;
			return;
		}
	}
	/* cam2: OV02F1B @ i2c4 0x3c + EEPROM 0x52 */
	if (bus == 1 && gpio_is_high(159u) && gpio_is_high(19u)) {
		if (addr7 == 0x3cu && gpio_is_high(22u) && mclk_is_active(2) && m->tx_len == 1u && reg == 0x0002u) {
			m->rx_buf[0] = 0x00u;
			m->rx_buf[1] = 0x2bu;
			m->intr_stat = 0x0001u;
			return;
		}
		if (addr7 == 0x52u) {
			m->rx_buf[0] = 0x22u;
			m->intr_stat = 0x0001u;
			return;
		}
	}
	/* cam3: SC202V @ i2c8 0x36 + EEPROM 0x53 */
	if (bus == 2 && gpio_is_high(159u) && gpio_is_high(19u)) {
		if (addr7 == 0x36u && gpio_is_high(18u) && mclk_is_active(3) && m->tx_len == 2u && reg == 0x3107u) {
			m->rx_buf[0] = 0xebu;
			m->rx_buf[1] = 0x52u;
			m->intr_stat = 0x0001u;
			return;
		}
		if (addr7 == 0x53u) {
			m->rx_buf[0] = 0x33u;
			m->intr_stat = 0x0001u;
			return;
		}
	}
	m->intr_stat = 0x0002u; /* ACKERR */
}

uint32_t
cam_test_rd32(vm_offset_t base, uint32_t off)
{
	mmio_ops++;
	if (base == BASE_GPIO && off >= 0x300u && off < 0x480u) {
		return gpio_mode_reg[(off - 0x300u) / 0x10u];
	}
	return 0u;
}

void
cam_test_wr32(vm_offset_t base, uint32_t off, uint32_t v)
{
	mmio_ops++;
	if (base == BASE_GPIO) {
		if (off >= 0x300u && off < 0x480u) {
			gpio_mode_reg[(off - 0x300u) / 0x10u] = v;
		} else if (off < 0x060u) {
			uint32_t bank = off / 0x10u;
			if ((off % 0x10u) == 0x4u) gpio_dir[bank] |= v;
			else if ((off % 0x10u) == 0x8u) gpio_dir[bank] &= ~v;
		} else if (off >= 0x100u && off < 0x160u) {
			uint32_t bank = (off - 0x100u) / 0x10u;
			if ((off % 0x10u) == 0x4u) gpio_dout[bank] |= v;
			else if ((off % 0x10u) == 0x8u) gpio_dout[bank] &= ~v;
		}
	} else if (base == BASE_TOPCKGEN) {
		if (off == 0x0054u) top_clk_cfg4 |= v;
		else if (off == 0x0058u) top_clk_cfg4 &= ~v;
		else if (off == 0x0064u) top_clk_cfg5 |= v;
		else if (off == 0x0068u) top_clk_cfg5 &= ~v;
		else if (off == 0x00b8u) top_clk_cfg10 &= ~v;
	} else if (base == BASE_INFRA) {
		if (off == 0x0084u) infra_cg &= ~v;
	} else if (base == BASE_IMPEN) {
		if (off == 0x0e04u) impen_cg &= ~v;
	}
}

uint16_t
cam_test_rd16(vm_offset_t base, uint32_t off)
{
	mmio_ops++;
	int idx = i2c_idx_for_base(base);
	if (idx >= 0 && off == 0x0cu) {
		return i2c_m[idx].intr_stat;
	}
	return 0u;
}

void
cam_test_wr16(vm_offset_t base, uint32_t off, uint16_t v)
{
	mmio_ops++;
	int idx = i2c_idx_for_base(base);
	if (idx < 0) return;
	struct i2c_model *m = &i2c_m[idx];
	if (off == 0x0cu) m->intr_stat &= (uint16_t)~v;
	else if (off == 0x38u) { m->tx_pos = 0; m->rx_pos = 0; }
	else if (off == 0x14u) m->tx_len = v;
	else if (off == 0x44u) m->rx_len = v;
	else if (off == 0x94u) m->slave_addr = v;
	else if (off == 0x24u && (v & 1u)) i2c_execute(idx, m);
}

uint8_t
cam_test_rd8(vm_offset_t base, uint32_t off)
{
	mmio_ops++;
	int idx = i2c_idx_for_base(base);
	if (idx >= 0 && off == 0x00u && i2c_m[idx].rx_pos < sizeof(i2c_m[idx].rx_buf)) {
		return i2c_m[idx].rx_buf[i2c_m[idx].rx_pos++];
	}
	return 0u;
}

void
cam_test_wr8(vm_offset_t base, uint32_t off, uint8_t v)
{
	mmio_ops++;
	int idx = i2c_idx_for_base(base);
	if (idx >= 0 && off == 0x00u && i2c_m[idx].tx_pos < sizeof(i2c_m[idx].tx_buf)) {
		i2c_m[idx].tx_buf[i2c_m[idx].tx_pos++] = v;
	}
}

vm_offset_t
ml_io_map(vm_offset_t phys, vm_size_t size)
{
	(void)size;
	return phys;
}

/* Mock board descriptor so this test does not depend on phone-a's feature list. */
static struct hakios_board mock_board = {
	.name = "tanzanite-test",
	.description = "Test MT6789 Board",
	.soc = "mt6789",
	.features = HAKIOS_HAS_CAMERA_MT6789,
	.blocks = {
		.topckgen = BASE_TOPCKGEN,
		.infracfg_ao = BASE_INFRA,
		.gpio = BASE_GPIO,
		.i2c2 = BASE_I2C2,
		.i2c4 = BASE_I2C4,
		.i2c8 = BASE_I2C8,
		.imp_iic_wrap_en = BASE_IMPEN,
	},
};

const struct hakios_board *hakios_board(void) { return &mock_board; }
bool hakios_board_has(uint32_t f) { return (mock_board.features & f) == f; }
bool hakios_board_wants(uint32_t f, const char *d) { (void)d; return hakios_board_has(f); }

#define printf to_log
#undef __printflike
#define __printflike(a, b) __attribute__((format(__printf__, a, b)))
#include "mtk_cam_tanzanite.c"
#undef printf

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } } while (0)

static void
off_by_default(void)
{
	mtk_cam_tanzanite_init();
	CHECK(mmio_ops == 0u, "expected 0 MMIO ops when mtk_cam unset, got %u", mmio_ops);
	CHECK(cam_detected_mask == 0u, "mask should stay 0");
	CHECK(strcmp(cam_probe_summary, "disabled") == 0, "summary=%s", cam_probe_summary);
}

static void
wrong_board(void)
{
	mock_board.features = 0u;
	boot_args = "mtk_cam=1";
	mtk_cam_tanzanite_init();
	CHECK(mmio_ops == 0u, "expected 0 MMIO ops on unsupported board, got %u", mmio_ops);
	CHECK(strcmp(cam_probe_summary, "unsupported-board") == 0, "summary=%s", cam_probe_summary);
}

static void
shared_rail_refcount(void)
{
	c_gpio = BASE_GPIO;
	CHECK(!gpio_is_high(159u), "VCAMIO starts low");
	cam_rail_get(CAM_RAIL_VCAMIO);
	CHECK(gpio_is_high(159u) && cam_rail_refcnt[CAM_RAIL_VCAMIO] == 1u, "first get powers high");
	cam_rail_get(CAM_RAIL_VCAMIO);
	CHECK(gpio_is_high(159u) && cam_rail_refcnt[CAM_RAIL_VCAMIO] == 2u, "second get increments refcnt");
	cam_rail_put(CAM_RAIL_VCAMIO);
	CHECK(gpio_is_high(159u) && cam_rail_refcnt[CAM_RAIL_VCAMIO] == 1u, "first put keeps shared rail high");
	cam_rail_put(CAM_RAIL_VCAMIO);
	CHECK(!gpio_is_high(159u) && cam_rail_refcnt[CAM_RAIL_VCAMIO] == 0u, "last put drops rail low");
	cam_rail_put(CAM_RAIL_VCAMIO);
	CHECK(cam_rail_refcnt[CAM_RAIL_VCAMIO] == 0u, "extra put does not underflow");
}

static void
probe_all_four_and_power_down(void)
{
	boot_args = "mtk_cam=1";
	mtk_cam_tanzanite_init();

	CHECK(cam_detected_mask == 0xfu, "expected mask=0xf, got %#x (%s)", cam_detected_mask, cam_probe_summary);
	CHECK(cam_results[0].found && cam_results[0].addr7 == 0x10u && cam_results[0].chip_id == 0x1ad6u && cam_results[0].eeprom_ok, "cam0 S5KHM6");
	CHECK(cam_results[1].found && cam_results[1].addr7 == 0x36u && cam_results[1].chip_id == 0x5620u && cam_results[1].eeprom_ok, "cam1 OV20B40");
	CHECK(cam_results[2].found && cam_results[2].addr7 == 0x3cu && cam_results[2].chip_id == 0x002bu && cam_results[2].eeprom_ok, "cam2 OV02F1B");
	CHECK(cam_results[3].found && cam_results[3].addr7 == 0x36u && cam_results[3].chip_id == 0xeb52u && cam_results[3].eeprom_ok, "cam3 SC202V");

	/* Every rail refcount must be 0 and every power/reset GPIO LOW after probe. */
	for (unsigned r = 0; r < CAM_RAIL_COUNT; r++) {
		CHECK(cam_rail_refcnt[r] == 0u, "rail %u refcnt=%u", r, cam_rail_refcnt[r]);
		CHECK(!gpio_is_high(cam_rail_gpio[r]), "rail %u GPIO %u still high", r, cam_rail_gpio[r]);
	}
	uint32_t rsts[4] = { 20u, 16u, 22u, 18u };
	for (unsigned i = 0; i < 4u; i++) {
		CHECK(!gpio_is_high(rsts[i]), "cam%u RST GPIO %u still high", i, rsts[i]);
		CHECK(!mclk_is_active(i), "cam%u MCLK still active after power down", i);
	}
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*fn)(void); } scenarios[] = {
		{ "off_by_default", off_by_default },
		{ "wrong_board", wrong_board },
		{ "shared_rail_refcount", shared_rail_refcount },
		{ "probe_all_four_and_power_down", probe_all_four_and_power_down },
	};
	if (argc < 2) {
		for (size_t i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (size_t i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].fn();
			if (!failures) {
				printf("%-32s ok\n", scenarios[i].name);
			}
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "unknown scenario: %s\n", argv[1]);
	return 2;
}
