/*
 * MediaTek MT6366 / MT6358 PMIC LDO_VIBR hardware vibration/haptic driver for HakiOS,
 * exposing /dev/hakios-haptic for mediaserverd (audio_plugin.c Actuator / CoreHaptics / UIKit).
 *
 * Hardware (verified from tanzanite live /sys/firmware/fdt & evernight-gki mt6358-regulator.c):
 *   - Node: /soc/regulator_vibrator (compatible = "regulator-vibrator", vib-supply = <&ldo_vibr>,
 *           min-volt = max-volt = 3000000 uV = 3.0 V)
 *   - PMIC: MT6366/MT6358 via pwrap (MT6789 pwrap@10026000, shared mtk_pwrap_lock())
 *   - Enable reg:  MT6358_LDO_VIBR_CON0 = 0x1d08, bit 0 (1 = on, 0 = off)
 *   - Voltage reg: MT6358_VIBR_ANA_CON0 = 0x1e44, bits [11:8] (mask 0x0f00, shift 8):
 *       idx 0 = 1.2 V, 1 = 1.3 V, 2 = 1.5 V, 4 = 1.8 V, 5 = 2.0 V, 9 = 2.8 V, 11 = 3.0 V, 13 = 3.3 V
 *
 * Protocol (/dev/hakios-haptic):
 *   - write(): mono 48 kHz signed 16-bit PCM waveform chunks from audio_plugin.c (non-blocking;
 *              PMIC I/O runs on a dedicated worker thread so mediaserverd's RT audio thread never stalls).
 *   - read():  uint32_t current motor drive voltage in mV (0 when off).
 *
 * Boot-args:
 *   - haptic=N         (N != 0, e.g. haptic=5): enable driver on boards listing "haptic-mt6358"
 *   - haptic_mv=N      max motor voltage in mV (default 3000; clamped to 1800..3000 mV)
 *   - haptic_min_ms=N  minimum crisp tap pulse from rest in ms (default 35; clamped to 15..120 ms)
 *   - haptic_max_s=N   continuous vibration safety cap in seconds (default 10; 0 disables)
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
#include <sys/hakios_audio.h>
#include <sys/hakios_input.h>
#include <sys/proc.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include "hakios_board.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

/* MT6768 PWRAP v1 & MT6789 PWRAP v2 registers */
#define PWRAP_WACS2_CMD         0xc20u
#define PWRAP_WACS2_RDATA       0xc24u
#define PWRAP_WACS2_VLDCLR      0xc28u
#define PWRAP_FSM(r)            (((r) >> 16) & 7u)

#define PWRAP89_WACS2_CMD       0x880u
#define PWRAP89_WACS2_WDATA     0x884u
#define PWRAP89_WACS2_RDATA     0x894u
#define PWRAP89_WACS2_VLDCLR    0x8a4u
#define PWRAP89_WACS2_STATUS    0x8a8u
#define PWRAP89_FSM(r)          (((r) >> 1) & 7u)

#define PWRAP_FSM_IDLE          0u
#define PWRAP_FSM_WFVLDCLR      6u

/* MT6358 / MT6366 LDO_VIBR registers (verified in evernight-gki mt6358-regulator.c) */
#define MT6358_LDO_VIBR_CON0    0x1d08u /* bit 0: RG_LDO_VIBR_EN */
#define MT6358_VIBR_ANA_CON0    0x1e44u /* bits [11:8]: RG_VIBR_VOSEL */
#define VIBR_VOSEL_MASK         0x0f00u
#define VIBR_VOSEL_SHIFT        8u

/* Discrete LDO_VIBR voltage selector indices (capped at tanzanite FDT max 3000 mV) */
#define VIBR_IDX_1800MV         4u
#define VIBR_IDX_2000MV         5u
#define VIBR_IDX_2800MV         9u
#define VIBR_IDX_3000MV         11u

#define HAPTIC_SAMPLE_RATE      48000u
#define HAPTIC_PEAK_THRESH      350     /* ~1.1% full scale: ignore quantization floor */
#define HAPTIC_KICK_MS          24u     /* initial 3.0 V ERM spin-up overdrive from rest */
#define HAPTIC_TAIL_MS          20u     /* bridge gap between consecutive 5-10 ms PCM callbacks */

static LCK_GRP_DECLARE(mtk_haptic_lck_grp, "mtk-haptic");
static LCK_MTX_DECLARE(haptic_lock, &mtk_haptic_lck_grp);

static vm_offset_t h_pwrap;
static bool h_pwrap_v2;
static bool haptic_ready;

static uint32_t haptic_max_mv = 3000u;
static uint32_t haptic_min_ms = 35u;
static uint32_t haptic_max_s = 10u;

/* Shared state between non-blocking haptic_write() and haptic_thread() (under haptic_lock) */
static bool     h_motor_on;
static uint32_t h_cur_mv;               /* currently applied voltage on LDO_VIBR (0 when off) */
static uint32_t h_target_mv;            /* requested voltage from latest active waveform */
static uint64_t h_started_at;           /* mach_absolute_time when current burst began */
static uint64_t h_kick_until;           /* mach_absolute_time until overdrive kick ends */
static uint64_t h_stop_at;              /* mach_absolute_time to turn motor off */
static uint32_t h_pulses;               /* completed/started pulse count for diagnostics */
static uint32_t h_last_peak;
static uint32_t h_wake_event;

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

static bool
pwrap_wait(uint32_t state)
{
	for (uint32_t spin = 0; spin < 100000u; spin++) {
		uint32_t fsm = h_pwrap_v2 ? PWRAP89_FSM(rd32(h_pwrap, PWRAP89_WACS2_STATUS))
		                          : PWRAP_FSM(rd32(h_pwrap, PWRAP_WACS2_RDATA));
		if (fsm == state) {
			return true;
		}
	}
	return false;
}

static bool
pmic_read(uint32_t reg, uint32_t *val)
{
	bool ok = false;

	mtk_pwrap_lock();
	if (pwrap_wait(PWRAP_FSM_IDLE)) {
		if (h_pwrap_v2) {
			wr32(h_pwrap, PWRAP89_WACS2_CMD, reg);
			if (pwrap_wait(PWRAP_FSM_WFVLDCLR)) {
				*val = rd32(h_pwrap, PWRAP89_WACS2_RDATA) & 0xffffu;
				wr32(h_pwrap, PWRAP89_WACS2_VLDCLR, 1u);
				ok = true;
			}
		} else {
			wr32(h_pwrap, PWRAP_WACS2_CMD, (reg >> 1) << 16);
			if (pwrap_wait(PWRAP_FSM_WFVLDCLR)) {
				*val = rd32(h_pwrap, PWRAP_WACS2_RDATA) & 0xffffu;
				wr32(h_pwrap, PWRAP_WACS2_VLDCLR, 1u);
				ok = true;
			}
		}
	}
	mtk_pwrap_unlock();
	return ok;
}

static bool
pmic_write(uint32_t reg, uint32_t val)
{
	bool ok = false;

	mtk_pwrap_lock();
	if (pwrap_wait(PWRAP_FSM_IDLE)) {
		if (h_pwrap_v2) {
			wr32(h_pwrap, PWRAP89_WACS2_WDATA, val & 0xffffu);
			wr32(h_pwrap, PWRAP89_WACS2_CMD, (1u << 29) | reg);
			ok = pwrap_wait(PWRAP_FSM_IDLE);
		} else {
			wr32(h_pwrap, PWRAP_WACS2_CMD, (1u << 31) | ((reg >> 1) << 16) | (val & 0xffffu));
			ok = pwrap_wait(PWRAP_FSM_IDLE);
		}
	}
	mtk_pwrap_unlock();
	return ok;
}

static bool
pmic_update(uint32_t reg, uint32_t mask, uint32_t val)
{
	uint32_t cur = 0;

	if (!pmic_read(reg, &cur)) {
		return false;
	}
	return pmic_write(reg, (cur & ~mask) | (val & mask));
}

static uint32_t
mv_to_vosel(uint32_t mv)
{
	if (mv > haptic_max_mv) {
		mv = haptic_max_mv;
	}
	if (mv >= 3000u) {
		return VIBR_IDX_3000MV;
	}
	if (mv >= 2800u) {
		return VIBR_IDX_2800MV;
	}
	if (mv >= 2000u) {
		return VIBR_IDX_2000MV;
	}
	return VIBR_IDX_1800MV;
}

static uint32_t
vosel_to_mv(uint32_t idx)
{
	switch (idx) {
	case VIBR_IDX_3000MV: return 3000u;
	case VIBR_IDX_2800MV: return 2800u;
	case VIBR_IDX_2000MV: return 2000u;
	default:              return 1800u;
	}
}

static void
vibr_hw_set(uint32_t mv)
{
	if (mv == 0) {
		(void)pmic_update(MT6358_LDO_VIBR_CON0, 0x1u, 0x0u);
		return;
	}
	uint32_t idx = mv_to_vosel(mv);
	(void)pmic_update(MT6358_VIBR_ANA_CON0, VIBR_VOSEL_MASK, idx << VIBR_VOSEL_SHIFT);
	(void)pmic_update(MT6358_LDO_VIBR_CON0, 0x1u, 0x1u);
}

static void
haptic_thread(__unused void *parameter, __unused wait_result_t result)
{
	for (;;) {
		uint32_t want_mv = 0, cur_mv;
		uint64_t next_deadline = 0;

		lck_mtx_lock(&haptic_lock);
		for (;;) {
			uint64_t now = mach_absolute_time();

			if (h_stop_at != 0 && now < h_stop_at) {
				if (now < h_kick_until) {
					want_mv = vosel_to_mv(mv_to_vosel(haptic_max_mv));
					next_deadline = h_kick_until < h_stop_at ? h_kick_until : h_stop_at;
				} else {
					want_mv = vosel_to_mv(mv_to_vosel(h_target_mv));
					next_deadline = h_stop_at;
				}
			} else {
				want_mv = 0;
				h_stop_at = 0;
				h_kick_until = 0;
				h_started_at = 0;
			}
			cur_mv = h_cur_mv;
			if (want_mv != cur_mv) {
				h_cur_mv = want_mv;
				h_motor_on = (want_mv != 0);
				break;
			}
			if (want_mv == 0) {
				(void)lck_mtx_sleep(&haptic_lock, LCK_SLEEP_DEFAULT,
				    (event_t)&h_wake_event, THREAD_UNINT);
			} else {
				(void)lck_mtx_sleep_deadline(&haptic_lock, LCK_SLEEP_DEFAULT,
				    (event_t)&h_wake_event, THREAD_UNINT, next_deadline);
			}
		}
		lck_mtx_unlock(&haptic_lock);

		/* Perform PMIC wrapper I/O outside haptic_lock so mediaserverd write() never blocks. */
		vibr_hw_set(want_mv);
	}
}

static int
haptic_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	return 0;
}

static int
haptic_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	return 0;
}

static int
haptic_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint32_t mv;

	if (uio_resid(uio) < (user_ssize_t)sizeof(mv)) {
		return EINVAL;
	}
	lck_mtx_lock(&haptic_lock);
	mv = h_cur_mv;
	lck_mtx_unlock(&haptic_lock);
	return uiomove((caddr_t)&mv, (int)sizeof(mv), uio);
}

static int
haptic_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	int16_t buf[256];
	uint32_t total_frames = 0;
	int peak = 0;

	while (uio_resid(uio) >= (user_ssize_t)sizeof(int16_t)) {
		user_ssize_t avail = uio_resid(uio);
		size_t chunk_bytes = (size_t)avail > sizeof(buf) ? sizeof(buf) : (size_t)avail;

		chunk_bytes &= ~1u;
		int err = uiomove((caddr_t)buf, (int)chunk_bytes, uio);
		if (err != 0) {
			return err;
		}
		size_t frames = chunk_bytes / sizeof(int16_t);
		total_frames += (uint32_t)frames;
		for (size_t i = 0; i < frames; i++) {
			int v = buf[i] < 0 ? -buf[i] : buf[i];
			if (v > peak) {
				peak = v;
			}
		}
	}

	if (!haptic_ready || peak < HAPTIC_PEAK_THRESH) {
		return 0;
	}

	uint32_t target_mv = peak >= 12000 ? 3000u : (peak >= 4000 ? 2800u : 2000u);
	if (target_mv > haptic_max_mv) {
		target_mv = haptic_max_mv;
	}
	uint32_t chunk_ms = (total_frames * 1000u) / HAPTIC_SAMPLE_RATE;
	if (chunk_ms < 5u) {
		chunk_ms = 5u;
	}

	uint64_t now = mach_absolute_time();
	uint64_t hold_ticks, kick_ticks, cap_ticks = 0;
	bool log_pulse = false;
	uint32_t pulse_num = 0;

	lck_mtx_lock(&haptic_lock);
	bool starting = (!h_motor_on && (h_stop_at == 0 || now >= h_stop_at));
	uint32_t hold_ms = starting
	    ? (chunk_ms + HAPTIC_TAIL_MS > haptic_min_ms ? chunk_ms + HAPTIC_TAIL_MS : haptic_min_ms)
	    : (chunk_ms + HAPTIC_TAIL_MS);

	nanoseconds_to_absolutetime((uint64_t)hold_ms * NSEC_PER_MSEC, &hold_ticks);
	uint64_t want_stop = now + hold_ticks;

	if (starting) {
		h_started_at = now;
		nanoseconds_to_absolutetime((uint64_t)HAPTIC_KICK_MS * NSEC_PER_MSEC, &kick_ticks);
		h_kick_until = now + kick_ticks;
		h_pulses++;
		pulse_num = h_pulses;
		log_pulse = (h_pulses <= 16 || (h_pulses % 64) == 0);
	}
	if (haptic_max_s > 0 && h_started_at != 0) {
		nanoseconds_to_absolutetime((uint64_t)haptic_max_s * NSEC_PER_SEC, &cap_ticks);
		if (want_stop > h_started_at + cap_ticks) {
			want_stop = h_started_at + cap_ticks;
		}
	}
	if (want_stop > h_stop_at) {
		h_stop_at = want_stop;
	}
	h_target_mv = target_mv;
	h_last_peak = (uint32_t)peak;
	lck_mtx_unlock(&haptic_lock);
	wakeup((caddr_t)&h_wake_event);

	if (log_pulse) {
		printf("mtk-haptic: pulse #%u (peak=%d, %u mV, hold=%u ms)\n",
		    pulse_num, peak, target_mv, hold_ms);
	}
	return 0;
}

static const struct cdevsw haptic_cdevsw = {
	.d_open = haptic_open, .d_close = haptic_close, .d_read = haptic_read, .d_write = haptic_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

void
mtk_haptic_shutdown(void)
{
	if (!haptic_ready || h_pwrap == 0) {
		return;
	}
	/* Best-effort direct PMIC off (loader_return runs single-core before returning to Android). */
	if (h_pwrap_v2) {
		if (pwrap_wait(PWRAP_FSM_IDLE)) {
			wr32(h_pwrap, PWRAP89_WACS2_CMD, MT6358_LDO_VIBR_CON0);
			if (pwrap_wait(PWRAP_FSM_WFVLDCLR)) {
				uint32_t cur = rd32(h_pwrap, PWRAP89_WACS2_RDATA) & 0xffffu;
				wr32(h_pwrap, PWRAP89_WACS2_VLDCLR, 1u);
				if (pwrap_wait(PWRAP_FSM_IDLE)) {
					wr32(h_pwrap, PWRAP89_WACS2_WDATA, cur & ~0x1u);
					wr32(h_pwrap, PWRAP89_WACS2_CMD, (1u << 29) | MT6358_LDO_VIBR_CON0);
					(void)pwrap_wait(PWRAP_FSM_IDLE);
				}
			}
		}
	} else {
		(void)pmic_update(MT6358_LDO_VIBR_CON0, 0x1u, 0x0u);
	}
	h_cur_mv = 0;
	h_motor_on = false;
}

void
mtk_haptic_init(void)
{
	uint32_t mode = 0;

	if (!PE_parse_boot_argn("haptic", &mode, sizeof(mode)) || mode == 0) {
		return;
	}
	if (!hakios_board_wants(HAKIOS_HAS_HAPTIC_MT6358, "haptic=5")) {
		return;
	}
	PE_parse_boot_argn("haptic_mv", &haptic_max_mv, sizeof(haptic_max_mv));
	PE_parse_boot_argn("haptic_min_ms", &haptic_min_ms, sizeof(haptic_min_ms));
	PE_parse_boot_argn("haptic_max_s", &haptic_max_s, sizeof(haptic_max_s));
	if (haptic_max_mv < 1800u) {
		haptic_max_mv = 1800u;
	} else if (haptic_max_mv > 3000u) {
		haptic_max_mv = 3000u;
	}
	if (haptic_min_ms < 15u) {
		haptic_min_ms = 15u;
	} else if (haptic_min_ms > 120u) {
		haptic_min_ms = 120u;
	}

	const struct hakios_board *b = hakios_board();
	h_pwrap_v2 = (b != NULL && b->soc != NULL && strcmp(b->soc, "mt6789") == 0);
	h_pwrap = ml_io_map((vm_offset_t)b->blocks.pwrap, 0x1000);
	if (h_pwrap == 0) {
		printf("mtk-haptic: ml_io_map(pwrap) failed\n");
		return;
	}

	uint32_t con0 = 0, ana0 = 0;
	if (!pmic_read(MT6358_LDO_VIBR_CON0, &con0) || !pmic_read(MT6358_VIBR_ANA_CON0, &ana0)) {
		printf("mtk-haptic: PMIC LDO_VIBR read failed\n");
		return;
	}
	/* Ensure motor starts off and pre-configure safe default voltage */
	(void)pmic_update(MT6358_LDO_VIBR_CON0, 0x1u, 0x0u);
	(void)pmic_update(MT6358_VIBR_ANA_CON0, VIBR_VOSEL_MASK, mv_to_vosel(haptic_max_mv) << VIBR_VOSEL_SHIFT);

	thread_t thread;
	if (kernel_thread_start(haptic_thread, NULL, &thread) != KERN_SUCCESS) {
		printf("mtk-haptic: cannot start worker thread\n");
		return;
	}
	thread_set_thread_name(thread, "mtk-haptic");
	thread_deallocate(thread);

	int major = cdevsw_add(-1, &haptic_cdevsw);
	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-haptic") == NULL) {
		printf("mtk-haptic: cannot create /dev/hakios-haptic\n");
		return;
	}

	haptic_ready = true;
	printf("mtk-haptic: MT6366/MT6358 LDO_VIBR ready (CON0=%#x ANA=%#x, max %u mV, min %u ms, cap %u s) -> /dev/hakios-haptic\n",
	    con0, ana0, haptic_max_mv, haptic_min_ms, haptic_max_s);
}
