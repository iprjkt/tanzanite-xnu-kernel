/*
 * MediaTek MT6789 MIPI DSI0 Video-Mode Command Engine AMOLED backlight driver for HakiOS.
 *
 * Hardware (verified from tanzanite live /sys/firmware/fdt, panel-o7-38-0c-0a-dsc-vdo.ko,
 * and mediatek-drm.ko):
 *   - Panel: o7_38_0c_0a_dsc_vdo (1080x2400 DSC video-mode AMOLED, led_mode=4 CUST_LCM)
 *   - Range: 0..4095 (0x000..0xfff)
 *       * Normal mode (0..2047):    WRCTRLD {0x53, 0x28} on HBM exit, WRDISBV {0x51, hi, lo}
 *       * HBM mode    (2048..4095): WRCTRLD {0x53, 0xe8} on HBM entry, WRDISBV {0x51, hi, lo}
 *                                   with level - 2048 encoded big-endian in 11 bits
 *   - Controller: MT6789 DSI0 @ 0x14013000 (mt6789_dsi_driver_data):
 *       * DSI_START        = 0x000  (bit 16 = VM_CMD_START)
 *       * DSI_INTSTA       = 0x00c  (bit 5  = VM_CMD_DONE_INT_FLAG, W0C)
 *       * DSI_MODE_CTRL    = 0x018
 *       * DSI_VM_CMD_CON   = 0x200  (VM_CMD_EN | LONG_PKT | 0x04 | TS_VBP_EN | TS_VFP_EN)
 *       * DSI_VM_CMD_DATA0 = 0x208  (payload bytes [0..3] for DCS long write)
 *
 * Interfaces:
 *   - IOKit AppleARMBacklight (MiniIOMobileFramebuffer.cpp -> CoreBrightness / Control Center / Settings)
 *   - sysctl kern.hakios.brightness (RW 0..4095)
 *   - /dev/hakios-backlight (read uint32_t; write uint32_t or ASCII integer)
 *
 * Boot-args:
 *   - backlight=1          enable driver on boards listing "backlight-mtk-dsi"
 *   - backlight_min=N      visible minimum floor (default 24, clamped to 1..256)
 *   - backlight_allow_off=1 allow level 0 (panel dim/off); default 0 clamps 0 -> backlight_min
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/hakios_input.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include "hakios_board.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void hakios_keep(const char *fmt, ...) __printflike(1, 2);

/* MT6789 DSI0 registers (verified from mediatek-drm.ko mt6789_dsi_driver_data) */
#define DSI_START               0x000u
#define DSI_VM_CMD_START        (1u << 16)
#define DSI_INTSTA              0x00cu
#define DSI_VM_CMD_DONE_FLAG    (1u << 5)
#define DSI_MODE_CTRL           0x018u
#define DSI_VM_CMD_CON          0x200u
#define DSI_VM_CMD_DATA0        0x208u

/* DSI_VM_CMD_CON low byte (exact value 0x35 / 0x37 from mtk_dsi_host_send_vm_cmd) */
#define VM_CMD_CON_SHORT        0x35u   /* VM_CMD_EN | 0x04 | TS_VBP_EN | TS_VFP_EN */
#define VM_CMD_CON_LONG         0x37u   /* VM_CMD_CON_SHORT | LONG_PKT (0x02) */

#define MIPI_DCS_SHORT_WRITE_1P 0x15u
#define MIPI_DCS_LONG_WRITE     0x39u

#define BL_MAX_LEVEL            4095u
#define BL_HBM_THRESHOLD        2048u
#define BL_DEFAULT_MIN          24u
#define BL_DEFAULT_INIT         1200u

static LCK_GRP_DECLARE(mtk_bl_lck_grp, "mtk-backlight");
static LCK_MTX_DECLARE(bl_lock, &mtk_bl_lck_grp);

static vm_offset_t bl_dsi;
static bool bl_probed;
static bool bl_ready;
static bool bl_dev_created;
static bool bl_hbm_active;

static uint32_t bl_min_level = BL_DEFAULT_MIN;
static uint32_t bl_allow_off = 0;
static uint32_t bl_cur_level = BL_DEFAULT_INIT;
static uint32_t bl_cmd_count = 0;
static uint32_t bl_wait_event;

static inline uint32_t
dsi_rd32(uint32_t off)
{
	return *(volatile uint32_t *)(bl_dsi + off);
}

static inline void
dsi_wr32(uint32_t off, uint32_t val)
{
	*(volatile uint32_t *)(bl_dsi + off) = val;
}

static void
bl_sleep_ms(uint32_t ms)
{
	struct timespec ts;

	ts.tv_sec = ms / 1000u;
	ts.tv_nsec = (long)((ms % 1000u) * 1000000u);
	(void)msleep(&bl_wait_event, NULL, PWAIT, "mtk-bl", &ts);
}

/*
 * Transmit one 2-byte DCS short write or 3-byte DCS long write during video-mode VFP blanking.
 * Caller holds bl_lock.
 */
static int
dsi_send_vm_cmd(const uint8_t *buf, uint32_t len)
{
	uint32_t vm_con;
	uint32_t st;
	uint32_t intsta;
	uint32_t elapsed = 0;
	bool done = false;

	if (!bl_ready || bl_dsi == 0) {
		return ENXIO;
	}

	if (len == 2u) {
		vm_con = VM_CMD_CON_SHORT
		    | (MIPI_DCS_SHORT_WRITE_1P << 8)
		    | ((uint32_t)buf[0] << 16)
		    | ((uint32_t)buf[1] << 24);
		dsi_wr32(DSI_VM_CMD_CON, vm_con);
	} else if (len == 3u) {
		uint32_t d0 = (uint32_t)buf[0]
		    | ((uint32_t)buf[1] << 8)
		    | ((uint32_t)buf[2] << 16);
		dsi_wr32(DSI_VM_CMD_DATA0, d0);
		vm_con = VM_CMD_CON_LONG
		    | (MIPI_DCS_LONG_WRITE << 8)
		    | (3u << 16);
		dsi_wr32(DSI_VM_CMD_CON, vm_con);
	} else {
		return EINVAL;
	}

	__builtin_arm_dsb(0xf);

	/* Clear stale VM_CMD_DONE_INT_FLAG (bit 5, write-0-to-clear) */
	intsta = dsi_rd32(DSI_INTSTA);
	dsi_wr32(DSI_INTSTA, intsta & ~DSI_VM_CMD_DONE_FLAG);
	__builtin_arm_dsb(0xf);

	/* Pulse VM_CMD_START (0 -> 1), matching mtk_dsi_vm_start() */
	st = dsi_rd32(DSI_START);
	dsi_wr32(DSI_START, st & ~DSI_VM_CMD_START);
	__builtin_arm_dsb(0xf);
	dsi_wr32(DSI_START, st | DSI_VM_CMD_START);
	__builtin_arm_dsb(0xf);

	/* Wait up to 20 ms (~1.2 frames @ 60 Hz) for VFP transmission completion */
	for (elapsed = 0; elapsed < 20u; elapsed++) {
		intsta = dsi_rd32(DSI_INTSTA);
		if (intsta & DSI_VM_CMD_DONE_FLAG) {
			dsi_wr32(DSI_INTSTA, intsta & ~DSI_VM_CMD_DONE_FLAG);
			done = true;
			break;
		}
		bl_sleep_ms(1u);
	}

	bl_cmd_count++;
	if (bl_cmd_count <= 10u) {
		hakios_keep("mtk-backlight: vm_cmd #%u len=%u [%02x %02x %02x] done=%u (%u ms) intsta=%#x con=%#x",
		    bl_cmd_count, len, buf[0], buf[1], len > 2u ? buf[2] : 0u,
		    done ? 1u : 0u, elapsed, intsta, vm_con);
	}
	return 0;
}

bool
mtk_backlight_hw_init(void)
{
	uint32_t bl_arg = 0;
	uint32_t arg_min = 0;
	uint32_t arg_off = 0;

	if (bl_probed) {
		return bl_ready;
	}
	bl_probed = true;

	if (!PE_parse_boot_argn("backlight", &bl_arg, sizeof(bl_arg)) || bl_arg == 0) {
		return false;
	}
	if (!hakios_board_wants(HAKIOS_HAS_BACKLIGHT_MTK_DSI, "backlight=1")) {
		return false;
	}

	const struct hakios_board *b = hakios_board();
	if (b == NULL || b->blocks.disp_dsi0 == 0) {
		hakios_keep("mtk-backlight: disp_dsi0 missing in board table");
		return false;
	}

	if (PE_parse_boot_argn("backlight_min", &arg_min, sizeof(arg_min))) {
		if (arg_min < 1u) {
			arg_min = 1u;
		}
		if (arg_min > 256u) {
			arg_min = 256u;
		}
		bl_min_level = arg_min;
	}
	if (PE_parse_boot_argn("backlight_allow_off", &arg_off, sizeof(arg_off))) {
		bl_allow_off = arg_off ? 1u : 0u;
	}

	bl_dsi = ml_io_map((vm_offset_t)b->blocks.disp_dsi0, 0x1000);
	if (bl_dsi == 0) {
		hakios_keep("mtk-backlight: failed to map DSI0 @ %#llx",
		    (unsigned long long)b->blocks.disp_dsi0);
		return false;
	}

	bl_ready = true;
	hakios_keep("mtk-backlight: DSI0 @ %#llx ready (START=%#x INTSTA=%#x MODE=%#x VM_CON=%#x, min=%u max=%u allow_off=%u)",
	    (unsigned long long)b->blocks.disp_dsi0,
	    dsi_rd32(DSI_START), dsi_rd32(DSI_INTSTA),
	    dsi_rd32(DSI_MODE_CTRL), dsi_rd32(DSI_VM_CMD_CON),
	    bl_min_level, BL_MAX_LEVEL, bl_allow_off);
	return true;
}

uint32_t
mtk_backlight_min(void)
{
	return bl_min_level;
}

uint32_t
mtk_backlight_max(void)
{
	return BL_MAX_LEVEL;
}

uint32_t
mtk_backlight_get(void)
{
	return bl_cur_level;
}

int
mtk_backlight_set(uint32_t level)
{
	uint8_t wrctrld[2];
	uint8_t wrdisbv[3];
	uint32_t hw;
	int err = 0;

	if (!bl_ready && !mtk_backlight_hw_init()) {
		return ENXIO;
	}

	if (level > BL_MAX_LEVEL) {
		level = BL_MAX_LEVEL;
	}
	if (level == 0u) {
		if (!bl_allow_off) {
			level = bl_min_level;
		}
	} else if (level < bl_min_level) {
		level = bl_min_level;
	}

	lck_mtx_lock(&bl_lock);

	/* Avoid redundant DSI transactions after the first explicit write */
	if (bl_cmd_count > 0 && level == bl_cur_level) {
		lck_mtx_unlock(&bl_lock);
		return 0;
	}

	if (level >= BL_HBM_THRESHOLD) {
		if (!bl_hbm_active) {
			wrctrld[0] = 0x53u;
			wrctrld[1] = 0xe8u;     /* HBM dimming mode */
			err = dsi_send_vm_cmd(wrctrld, 2u);
			if (err == 0) {
				bl_hbm_active = true;
			}
		}
		hw = level - BL_HBM_THRESHOLD;
	} else {
		if (bl_hbm_active) {
			wrctrld[0] = 0x53u;
			wrctrld[1] = 0x28u;     /* Normal dimming mode */
			err = dsi_send_vm_cmd(wrctrld, 2u);
			if (err == 0) {
				bl_hbm_active = false;
			}
		}
		hw = level;
	}

	if (err == 0) {
		wrdisbv[0] = 0x51u;
		wrdisbv[1] = (uint8_t)((hw >> 8) & 0xffu);
		wrdisbv[2] = (uint8_t)(hw & 0xffu);
		err = dsi_send_vm_cmd(wrdisbv, 3u);
		if (err == 0) {
			bl_cur_level = level;
		}
	}

	lck_mtx_unlock(&bl_lock);
	return err;
}

/* sysctl kern.hakios.brightness (RW 0..4095) */
SYSCTL_DECL(_kern_hakios);

static int
sysctl_hakios_brightness SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int val = (int)mtk_backlight_get();
	int err = sysctl_handle_int(oidp, &val, 0, req);

	if (err != 0 || req->newptr == USER_ADDR_NULL) {
		return err;
	}
	if (val < 0) {
		val = 0;
	}
	if (val > (int)BL_MAX_LEVEL) {
		val = (int)BL_MAX_LEVEL;
	}
	return mtk_backlight_set((uint32_t)val);
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, brightness,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_ANYBODY,
    NULL, 0, sysctl_hakios_brightness, "I",
    "AMOLED display backlight level (0..4095)");

/* /dev/hakios-backlight char device */
static int
bl_open(dev_t dev __unused, int flags __unused, int devtype __unused, struct proc *p __unused)
{
	return bl_ready ? 0 : ENXIO;
}

static int
bl_close(dev_t dev __unused, int flags __unused, int devtype __unused, struct proc *p __unused)
{
	return 0;
}

static int
bl_read(dev_t dev __unused, struct uio *uio, int ioflag __unused)
{
	uint32_t cur = mtk_backlight_get();
	user_ssize_t resid = uio_resid(uio);

	if (resid == (user_ssize_t)sizeof(cur)) {
		return uiomove((caddr_t)&cur, (int)sizeof(cur), uio);
	}
	char buf[16];
	int len = snprintf(buf, sizeof(buf), "%u\n", cur);
	if (uio_offset(uio) >= len) {
		return 0;
	}
	int rem = len - (int)uio_offset(uio);
	if (rem > (int)resid) {
		rem = (int)resid;
	}
	return uiomove(buf + uio_offset(uio), rem, uio);
}

static int
bl_write(dev_t dev __unused, struct uio *uio, int ioflag __unused)
{
	user_ssize_t resid = uio_resid(uio);
	uint32_t level = 0;

	if (resid == (user_ssize_t)sizeof(level)) {
		int err = uiomove((caddr_t)&level, (int)sizeof(level), uio);
		if (err != 0) {
			return err;
		}
		return mtk_backlight_set(level);
	}

	if (resid <= 0 || resid > 32) {
		return EINVAL;
	}
	char buf[33];
	int n = (int)resid;
	int err = uiomove(buf, n, uio);
	if (err != 0) {
		return err;
	}
	buf[n] = '\0';

	bool any = false;
	for (int i = 0; i < n; i++) {
		if (buf[i] >= '0' && buf[i] <= '9') {
			level = level * 10u + (uint32_t)(buf[i] - '0');
			any = true;
		} else if (any) {
			break;
		}
	}
	if (!any) {
		return EINVAL;
	}
	return mtk_backlight_set(level);
}

static const struct cdevsw bl_cdevsw = {
	.d_open     = bl_open,
	.d_close    = bl_close,
	.d_read     = bl_read,
	.d_write    = bl_write,
	.d_ioctl    = eno_ioctl,
	.d_stop     = eno_stop,
	.d_reset    = eno_reset,
	.d_ttys     = NULL,
	.d_select   = eno_select,
	.d_mmap     = eno_mmap,
	.d_strategy = eno_strat,
	.d_type     = 0,
};

void
mtk_backlight_init(void)
{
	if (!mtk_backlight_hw_init() || bl_dev_created) {
		return;
	}
	int major = cdevsw_add(-1, &bl_cdevsw);
	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR,
	    UID_ROOT, GID_WHEEL, 0666, "hakios-backlight") == NULL) {
		hakios_keep("mtk-backlight: failed to create /dev/hakios-backlight");
		return;
	}
	bl_dev_created = true;
}
