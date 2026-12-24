/*
 * MediaTek MT6789 hardware flashlight (torch) driver for tanzanite (Xiaomi Redmi Note 14 4G),
 * exposing /dev/hakios-torch for mediaserverd (libhakios-media.dylib / AVFlashlight / Control Center).
 *
 * Hardware (verified from tanzanite live /sys/firmware/fdt & subpmic_charger):
 *   - Node: /soc/i2c@11017000/subpmic_core@61/subpmic_chg (SouthChip SC6601 / SC6601A)
 *   - Bus:  MT6789 I2C5 @ 0x11017000 (mediatek,mt6983-i2c, imp_iic_wrap_c bit 1, GPIO140/141 mode 1)
 *   - Addr: 7-bit 0x61 (bank 0)
 *   - Device ID (reg 0x00): 0x61, 0x62, or 0x66
 *   - Torch control (reg 0x80): bit 5 (0x20) = LED1 torch enable, bit 4 (0x10) = LED2 torch enable
 *   - Torch current (reg 0x84 LED1, 0x85 LED2, bits[6:0]): 25 mA + reg * 12.5 mA (25..500 mA)
 *   - LED flag (reg 0x8a): bit 5 cleared on enable
 *
 * Protocol (/dev/hakios-torch):
 *   - write(): uint32_t level in 0..1000 (thousandths of max torch current); 0 turns LED off.
 *   - read():  uint32_t current lit level in 0..1000.
 *
 * Boot-args:
 *   - torch=N        (N != 0, e.g. torch=3): enable driver on boards listing "torch-sc6601"
 *   - torch_max_s=N  auto-off thermal safety timeout in seconds (default 180; 0 disables)
 *   - torch_max_ma=N max continuous torch current in mA (default 200; clamped to 25..350 mA)
 *   - torch_mask=M   LED channel bitmask (default 1 = LED1; 2 = LED2, 3 = LED1|LED2)
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/hakios_audio.h>
#include <sys/proc.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include "hakios_board.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

/* MT6983-compatible I2C5 @ 0x11017000 (imp_iic_wrap_c bit 1, GPIO140 SCL5 / GPIO141 SDA5 mode 1) */
#define TOP_CLK_CFG_UPDATE      0x008u
#define I2C_DATA_PORT           0x00u
#define I2C_INTR_MASK           0x08u
#define I2C_INTR_STAT           0x0cu
#define I2C_CONTROL             0x10u
#define I2C_TRANSFER_LEN        0x14u
#define I2C_TRANSAC_LEN         0x18u
#define I2C_DELAY_LEN           0x1cu
#define I2C_TIMING              0x20u
#define I2C_START               0x24u
#define I2C_EXT_CONF            0x28u
#define I2C_LTIMING             0x2cu
#define I2C_HS                  0x30u
#define I2C_IO_CONFIG           0x34u
#define I2C_FIFO_ADDR_CLR       0x38u
#define I2C_TRANSFER_LEN_AUX    0x44u
#define I2C_CLOCK_DIV           0x48u
#define I2C_SOFTRESET           0x50u
#define I2C_SCL_MIS_COMP        0x90u
#define I2C_SLAVE_ADDR1         0x94u
#define I2C_CTL_WR              ((1u << 3) | (1u << 5))
#define I2C_CTL_WRRD            ((1u << 1) | (1u << 3) | (1u << 4) | (1u << 5))
#define I2C_STAT_COMP           (1u << 0)
#define I2C_STAT_ERR_MASK       0x000eu
#define I2C_TIMING_SAFE         0x0528u /* ~60 kHz robust open-drain */

#define GPIO_I2C5_SCL           140u
#define GPIO_I2C5_SDA           141u

/* SouthChip SC6601 / SC6601A sub-PMIC LED registers (bank 0 @ 7-bit 0x61) */
#define SC6601_I2C_ADDR         0x61u
#define SC6601_REG_DEV_ID       0x00u   /* valid IDs: 0x61, 0x62, 0x66 */
#define SC6601_REG_LED_CTRL     0x80u   /* bit 5: LED1 torch enable; bit 4: LED2 torch enable */
#define SC6601_LED1_TORCH_EN    (1u << 5)
#define SC6601_LED2_TORCH_EN    (1u << 4)
#define SC6601_REG_LED1_TORCH   0x84u   /* bits[6:0]: (mA - 25) / 12.5 */
#define SC6601_REG_LED2_TORCH   0x85u   /* bits[6:0]: (mA - 25) / 12.5 */
#define SC6601_REG_LED_FLAG     0x8au   /* bit 5 cleared on enable */

#define SC6601_TORCH_MIN_MA     25u
#define SC6601_TORCH_DEFAULT_MA 200u    /* bright & thermally safe continuous torch */
#define SC6601_TORCH_CAP_MA     350u
#define TORCH_DEFAULT_MAX_S     180u

static LCK_GRP_DECLARE(mtk_torch_lck_grp, "mtk-torch");
static LCK_MTX_DECLARE(torch_lock, &mtk_torch_lck_grp);

static vm_offset_t t_topckgen, t_infra, t_gpio, t_i2c5, t_impc;
static uint16_t i2c5_last_st;
static bool torch_ready;
static uint32_t torch_level;            /* current lit level: 0..1000 */
static uint32_t torch_max_s = TORCH_DEFAULT_MAX_S;
static uint32_t torch_max_ma = SC6601_TORCH_DEFAULT_MA;
static uint32_t torch_chan_mask = 0x01u; /* LED1 (index 1, verified on tanzanite) */
static thread_call_t torch_timeout_call;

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
gpio_mode(uint32_t pin, uint32_t mode)
{
	uint32_t reg = 0x300u + (pin / 8u) * 0x10u;
	uint32_t shift = (pin % 8u) * 4u;
	uint32_t v = rd32(t_gpio, reg);

	v = (v & ~(0xfu << shift)) | ((mode & 0x7u) << shift);
	wr32(t_gpio, reg, v);
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
i2c5_init(void)
{
	gpio_mode(GPIO_I2C5_SCL, 1);
	gpio_mode(GPIO_I2C5_SDA, 1);

	/* Ungate topckgen i2c_sel (CLK_CFG_10 bit 15, upd bit 10) */
	wr32(t_topckgen, 0x0b8u, 1u << 15);
	wr32(t_topckgen, TOP_CLK_CFG_UPDATE, 1u << 10);
	/* Ungate infracfg_ao ifrao_i2c_pseudo (CLR 0x084 bit 11) */
	wr32(t_infra, 0x084u, 1u << 11);
	/* Ungate impc_ap_clock_i2c5 (CLR 0xe04 bit 1 of imp_iic_wrap_c @ 0x1101b000) */
	wr32(t_impc, 0xe04u, 1u << 1);
	__asm__ volatile ("dsb sy" ::: "memory");
	delay(50);

	wr16(t_i2c5, I2C_SOFTRESET, 1u);
	delay(50);
	wr16(t_i2c5, I2C_SOFTRESET, 0u);
	wr16(t_i2c5, I2C_IO_CONFIG, 0x0003u);
	wr16(t_i2c5, I2C_CLOCK_DIV, 0x0000u);
	wr16(t_i2c5, I2C_TIMING, I2C_TIMING_SAFE);
	wr16(t_i2c5, I2C_LTIMING, I2C_TIMING_SAFE);
	wr16(t_i2c5, I2C_EXT_CONF, 0x1801u);
	wr16(t_i2c5, I2C_HS, 0x0000u);
	wr16(t_i2c5, I2C_SCL_MIS_COMP, 0x0000u);
	__asm__ volatile ("dsb sy" ::: "memory");
}

static bool
i2c5_write_reg(uint8_t addr7, uint8_t reg, uint8_t val)
{
	wr16(t_i2c5, I2C_INTR_STAT, 0x03ffu);
	wr16(t_i2c5, I2C_FIFO_ADDR_CLR, 1u);
	wr16(t_i2c5, I2C_INTR_MASK, 0u);
	wr16(t_i2c5, I2C_CONTROL, I2C_CTL_WR);
	wr16(t_i2c5, I2C_SLAVE_ADDR1, (uint16_t)(addr7 << 1));
	wr16(t_i2c5, I2C_TRANSFER_LEN, 2u);
	wr16(t_i2c5, I2C_TRANSAC_LEN, 1u);
	wr16(t_i2c5, I2C_DELAY_LEN, 2u);
	*(volatile uint8_t *)(t_i2c5 + I2C_DATA_PORT) = reg;
	*(volatile uint8_t *)(t_i2c5 + I2C_DATA_PORT) = val;
	__asm__ volatile ("dsb sy" ::: "memory");
	wr16(t_i2c5, I2C_START, 1u);

	for (uint32_t spin = 0; spin < 200000u; spin++) {
		uint16_t st = rd16(t_i2c5, I2C_INTR_STAT);
		if (st & (I2C_STAT_COMP | I2C_STAT_ERR_MASK)) {
			i2c5_last_st = st;
			wr16(t_i2c5, I2C_INTR_STAT, 0x03ffu);
			return (st & I2C_STAT_ERR_MASK) == 0;
		}
		delay(1);
	}
	i2c5_last_st = 0xffffu;
	wr16(t_i2c5, I2C_SOFTRESET, 1u);
	delay(20);
	wr16(t_i2c5, I2C_SOFTRESET, 0u);
	return false;
}

static bool
i2c5_read_reg(uint8_t addr7, uint8_t reg, uint8_t *out)
{
	wr16(t_i2c5, I2C_INTR_STAT, 0x03ffu);
	wr16(t_i2c5, I2C_FIFO_ADDR_CLR, 1u);
	wr16(t_i2c5, I2C_INTR_MASK, 0u);
	wr16(t_i2c5, I2C_CONTROL, I2C_CTL_WRRD);
	wr16(t_i2c5, I2C_SLAVE_ADDR1, (uint16_t)(addr7 << 1));
	wr16(t_i2c5, I2C_TRANSFER_LEN, 1u);
	wr16(t_i2c5, I2C_TRANSFER_LEN_AUX, 1u);
	wr16(t_i2c5, I2C_TRANSAC_LEN, 2u);
	wr16(t_i2c5, I2C_DELAY_LEN, 2u);
	*(volatile uint8_t *)(t_i2c5 + I2C_DATA_PORT) = reg;
	__asm__ volatile ("dsb sy" ::: "memory");
	wr16(t_i2c5, I2C_START, 1u);

	for (uint32_t spin = 0; spin < 200000u; spin++) {
		uint16_t st = rd16(t_i2c5, I2C_INTR_STAT);
		if (st & (I2C_STAT_COMP | I2C_STAT_ERR_MASK)) {
			i2c5_last_st = st;
			bool ok = (st & I2C_STAT_ERR_MASK) == 0;
			if (ok) {
				*out = *(volatile uint8_t *)(t_i2c5 + I2C_DATA_PORT);
			}
			wr16(t_i2c5, I2C_INTR_STAT, 0x03ffu);
			return ok;
		}
		delay(1);
	}
	i2c5_last_st = 0xffffu;
	wr16(t_i2c5, I2C_SOFTRESET, 1u);
	delay(20);
	wr16(t_i2c5, I2C_SOFTRESET, 0u);
	return false;
}

static bool
sc6601_update_bits(uint8_t reg, uint8_t mask, uint8_t val)
{
	uint8_t cur = 0;

	if (!i2c5_read_reg(SC6601_I2C_ADDR, reg, &cur)) {
		return false;
	}
	return i2c5_write_reg(SC6601_I2C_ADDR, reg, (uint8_t)((cur & ~mask) | (val & mask)));
}

/* With torch_lock held. */
static void
torch_apply_locked(uint32_t level, const char *reason)
{
	if (!torch_ready) {
		return;
	}
	if (level > 1000u) {
		level = 1000u;
	}
	if (level == 0) {
		if (torch_timeout_call != NULL) {
			thread_call_cancel(torch_timeout_call);
		}
		sc6601_update_bits(SC6601_REG_LED_CTRL, SC6601_LED1_TORCH_EN | SC6601_LED2_TORCH_EN, 0x00u);
		if (torch_level != 0) {
			if (reason != NULL) {
				printf("torch: off (%s)\n", reason);
			} else {
				printf("torch: off\n");
			}
		}
		torch_level = 0;
		return;
	}

	uint32_t max_ma = torch_max_ma;
	if (max_ma < SC6601_TORCH_MIN_MA) {
		max_ma = SC6601_TORCH_MIN_MA;
	}
	if (max_ma > SC6601_TORCH_CAP_MA) {
		max_ma = SC6601_TORCH_CAP_MA;
	}
	uint32_t ma = SC6601_TORCH_MIN_MA + ((level - 1u) * (max_ma - SC6601_TORCH_MIN_MA) + 500u) / 999u;
	uint8_t curr_reg = (uint8_t)(((ma * 1000u) - 25000u) / 12500u);
	if (curr_reg > 0x26u) {
		curr_reg = 0x26u;
	}

	uint8_t mask = (uint8_t)(torch_chan_mask & 0x03u);
	if (mask == 0) {
		mask = 0x01u;
	}

	bool ok = true;
	sc6601_update_bits(SC6601_REG_LED_FLAG, 0x20u, 0x00u);
	if (mask & 0x01u) {
		ok &= sc6601_update_bits(SC6601_REG_LED1_TORCH, 0x7fu, curr_reg);
	}
	if (mask & 0x02u) {
		ok &= sc6601_update_bits(SC6601_REG_LED2_TORCH, 0x7fu, curr_reg);
	}
	uint8_t en_bits = (uint8_t)(((mask & 0x01u) ? SC6601_LED1_TORCH_EN : 0u) |
	    ((mask & 0x02u) ? SC6601_LED2_TORCH_EN : 0u));
	ok &= sc6601_update_bits(SC6601_REG_LED_CTRL, SC6601_LED1_TORCH_EN | SC6601_LED2_TORCH_EN, en_bits);

	if (ok) {
		torch_level = level;
		if (torch_max_s > 0 && torch_timeout_call != NULL) {
			uint64_t deadline;
			clock_interval_to_deadline(torch_max_s, NSEC_PER_SEC, &deadline);
			thread_call_enter_delayed(torch_timeout_call, deadline);
		}
		printf("torch: lit %u/1000 (%u mA, reg=%#02x mask=%#x)\n", level, ma, curr_reg, mask);
	} else {
		printf("torch: I2C5 write failed at level %u/1000 (st=%#x)\n", level, i2c5_last_st);
	}
}

static void
torch_timeout(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	lck_mtx_lock(&torch_lock);
	if (torch_level != 0) {
		torch_apply_locked(0, "safety timeout");
	}
	lck_mtx_unlock(&torch_lock);
}

static int
torch_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	return 0;
}

static int
torch_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	return 0;
}

static int
torch_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint32_t level;

	if (uio_resid(uio) < (user_ssize_t)sizeof(level)) {
		return EINVAL;
	}
	lck_mtx_lock(&torch_lock);
	level = torch_level;
	lck_mtx_unlock(&torch_lock);
	return uiomove((caddr_t)&level, (int)sizeof(level), uio);
}

static int
torch_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint32_t level = 0;

	if (uio_resid(uio) < (user_ssize_t)sizeof(level)) {
		return EINVAL;
	}
	int error = uiomove((caddr_t)&level, (int)sizeof(level), uio);
	if (error != 0) {
		return error;
	}
	lck_mtx_lock(&torch_lock);
	torch_apply_locked(level, NULL);
	lck_mtx_unlock(&torch_lock);
	return 0;
}

static const struct cdevsw torch_cdevsw = {
	.d_open = torch_open, .d_close = torch_close, .d_read = torch_read, .d_write = torch_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

void
mtk_torch_shutdown(void)
{
	if (!torch_ready || torch_level == 0) {
		return;
	}
	sc6601_update_bits(SC6601_REG_LED_CTRL, SC6601_LED1_TORCH_EN | SC6601_LED2_TORCH_EN, 0x00u);
	torch_level = 0;
}

void
mtk_torch_init(void)
{
	uint32_t mode = 0;

	if (!PE_parse_boot_argn("torch", &mode, sizeof(mode)) || mode == 0) {
		return;
	}
	if (!hakios_board_wants(HAKIOS_HAS_TORCH_SC6601, "torch=3")) {
		return;
	}
	PE_parse_boot_argn("torch_max_s", &torch_max_s, sizeof(torch_max_s));
	PE_parse_boot_argn("torch_max_ma", &torch_max_ma, sizeof(torch_max_ma));
	PE_parse_boot_argn("torch_mask", &torch_chan_mask, sizeof(torch_chan_mask));

	const struct hakios_board *b = hakios_board();
	t_topckgen = ml_io_map((vm_offset_t)b->blocks.topckgen, 0x1000);
	t_infra    = ml_io_map((vm_offset_t)b->blocks.infracfg_ao, 0x1000);
	t_gpio     = ml_io_map((vm_offset_t)b->blocks.gpio, 0x1000);
	t_i2c5     = ml_io_map((vm_offset_t)b->blocks.i2c5, 0x1000);
	t_impc     = ml_io_map((vm_offset_t)b->blocks.imp_iic_wrap_c, 0x1000);
	if (!t_topckgen || !t_infra || !t_gpio || !t_i2c5 || !t_impc) {
		printf("mtk-torch: ml_io_map failed\n");
		return;
	}

	i2c5_init();

	uint8_t devid = 0, ctrl = 0, flag = 0;
	if (!i2c5_read_reg(SC6601_I2C_ADDR, SC6601_REG_DEV_ID, &devid)) {
		printf("mtk-torch: no ACK at I2C5 %#02x (st=%#x)\n", SC6601_I2C_ADDR, i2c5_last_st);
		return;
	}
	/* Valid SouthChip SC6601/SC6601A device IDs: 0x61, 0x62, 0x66 */
	if (devid != 0x61u && devid != 0x62u && devid != 0x66u) {
		printf("mtk-torch: unexpected ID %#02x at I2C5 %#02x\n", devid, SC6601_I2C_ADDR);
		return;
	}

	i2c5_read_reg(SC6601_I2C_ADDR, SC6601_REG_LED_CTRL, &ctrl);
	i2c5_read_reg(SC6601_I2C_ADDR, SC6601_REG_LED_FLAG, &flag);
	/* Ensure torch starts off */
	sc6601_update_bits(SC6601_REG_LED_CTRL, SC6601_LED1_TORCH_EN | SC6601_LED2_TORCH_EN, 0x00u);

	int major = cdevsw_add(-1, &torch_cdevsw);
	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-torch") == NULL) {
		printf("mtk-torch: cannot create /dev/hakios-torch\n");
		return;
	}

	torch_timeout_call = thread_call_allocate(torch_timeout, NULL);
	torch_ready = true;
	printf("mtk-torch: SC6601 @ I2C5 %#02x ready (devid=%#02x ctrl=%#02x flag=%#02x max=%umA/%us mask=%#x)\n",
	    SC6601_I2C_ADDR, devid, ctrl, flag, torch_max_ma, torch_max_s, torch_chan_mask);
}
