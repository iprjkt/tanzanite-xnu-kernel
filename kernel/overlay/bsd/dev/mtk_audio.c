/*
 * MediaTek MT6789 stereo speaker audio driver for tanzanite (Xiaomi Redmi Note 14 4G),
 * acting as a sink for /dev/hakios-audio (sys/hakios_audio.h). Active with boot-arg
 * mtk_audio=1 (normal) or mtk_audio=2 (+ brief startup chime) on boards listing "audio-mt6789".
 *
 * Bare-metal playback path (no ADSP required; verified on tanzanite live hardware & modules):
 *   1. DRAM DMA ring (32 KiB contiguous, 34-bit phys via AFE_DL1_BASE/END + _MSB)
 *   2. MT6789 AFE @ 0x11210000: DL1 (48 kHz 16-bit stereo, FS=10) -> O03/O04 -> ADDA DL (MTKAIF proto 2)
 *   3. MTKAIF pins: GPIO169 (AUD_CLK_MOSI), GPIO171 (AUD_DAT_MOSI0), GPIO172 (AUD_DAT_MOSI1) mode 1
 *   4. MT6366 PMIC codec via MT6789 PWRAP @ 0x10026000 (shared mtk_pwrap_lock):
 *        VAUD28 LDO (0x1ac4) + AIF_IN + Lineout (gain 9, bottom speaker) + Handset (gain 9, top speaker)
 *   5. Dual analog-input SIPA SmartPA over MT6983-compatible I2C6 @ 0x1101a000 (imp_iic_wrap_c bit 2):
 *        - Bottom speaker (Right): sia8152x @ 7-bit 0x29 (no reset GPIO)
 *        - Top speaker (Left):     sia81x9  @ 7-bit 0x56 (reset GPIO67 active-high)
 *
 * Speaker protection: every frame passes through hakios_guard_process() (200 Hz high-pass filter,
 * 0.2s/3s/60s thermal power limiter, and -3 dB peak limiter). Both SIPA amplifiers are powered on
 * only while non-silent audio is playing and cleanly shut down after 500 ms of silence.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/hakios_audio.h>
#include <sys/hakios_input.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>
#include "hakios_board.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);

/* ---- Register Definitions -------------------------------------------------------------------- */

/* SPM AUDIO power domain (PD 11) @ spm (0x10006000) */
#define SPM_PWR_STATUS          0x16cu
#define SPM_PWR_STATUS_2ND      0x170u
#define SPM_AUDIO_PWR_CON       0x358u
#define SPM_AUDIO_BIT           (1u << 22)
#define SPM_PWR_RST_B           (1u << 0)
#define SPM_PWR_ISO             (1u << 1)
#define SPM_PWR_ON              (1u << 2)
#define SPM_PWR_ON_2ND          (1u << 3)
#define SPM_PWR_CLK_DIS         (1u << 4)
#define SPM_SRAM_PDN            (1u << 8)
#define SPM_SRAM_PDN_ACK        (1u << 12)

/* infracfg_ao @ 0x10001000 */
#define INFRA_AUD_MISC          0x074u  /* bit 29 set in mt6789_afe_runtime_resume */
#define INFRA_CG0_CLR           0x08cu  /* bit 25: ifrao_audio */
#define INFRA_CG1_CLR           0x0a8u  /* bit 4: ifrao_audio26m */
#define INFRA_TOPAXI_PROT_EN    0x710u
#define INFRA_TOPAXI_PROT_SET   0x714u
#define INFRA_TOPAXI_PROT_CLR   0x718u
#define INFRA_TOPAXI_PROT_RDY   0x724u
#define INFRA_AUD_PROT_MASK     (1u << 4)

/* topckgen @ 0x10000000 */
#define TOP_CLK_CFG_UPDATE      0x008u
#define TOP_CLK_CFG_7_CLR       0x088u  /* audio_sel: gate bit 31, mux bits 25:24 (upd bit 0) */
#define TOP_CLK_CFG_8_SET       0x094u  /* aud_intbus_sel: gate bit 7, mux bits 1:0 (upd bit 1) */
#define TOP_CLK_CFG_8_CLR       0x098u
#define TOP_CLK_CFG_15_CLR      0x108u  /* audio_h_sel: gate bit 7, mux bits 1:0 (upd bit 29) */

/* MT6789 AFE @ 0x11210000 (size 0x2000) */
#define AFE_AUDIO_TOP_CON0      0x0000u
#define AFE_DAC_CON0            0x0010u /* bit 0: AFE_ON */
#define AFE_CONN3               0x002cu /* bit 5: DL1_CH1 -> O03 */
#define AFE_CONN4               0x0030u /* bit 6: DL1_CH2 -> O04 */
#define AFE_MEMIF_BURST_CFG     0x0048u /* written 0xffffffff in runtime_resume */
#define AFE_DL1_CON0            0x004cu /* FS[27:24]=0xa (48kHz), PBUF[13:12]=3, MONO[8]=0, HD[1:0]=0 */
#define AFE_DL1_BASE_MSB        0x0050u
#define AFE_DL1_BASE            0x0054u
#define AFE_DL1_CUR_MSB         0x0058u
#define AFE_DL1_CUR             0x005cu
#define AFE_DL1_END_MSB         0x0060u
#define AFE_DL1_END             0x0064u
#define AFE_CONN_24BIT          0x006cu
#define AFE_ADDA_DL_SRC2_CON0   0x0108u /* 0x83001802 (48kHz), bit 0: DL_2_SRC_ON */
#define AFE_ADDA_DL_SRC2_CON1   0x010cu /* 0xf74f0000 unity gain */
#define AFE_ADDA_UL_DL_CON0     0x0124u /* bit 0: ADDA_AFE_ON, bit 28: ADDA_FIFO (0=on) */
#define AFE_ADDA_PREDIS_CON0    0x0260u
#define AFE_ADDA_PREDIS_CON1    0x0264u
#define AFE_ADDA_DL_MISC_8CC    0x08ccu /* bit 1 cleared in runtime_resume */
#define AFE_MEMIF_MISC_994      0x0994u /* written 0xffffffff in runtime_resume */
#define AFE_ADDA_DL_SDM_DCCOMP  0x0c50u
#define AFE_ADDA_DL_SDM_ARST    0x0c70u
#define AFE_ADDA_DL_DC_CFG0     0x0c74u
#define AFE_ADDA_MTKAIF_CFG0    0x0e00u /* 0x80010000 (MTKAIF protocol 2) */
#define AFE_AUD_PAD_TOP         0x0e40u /* 0x38 (protocol 2) */
#define AFE_MEMIF_EN            0x1b00u /* bit 4: DL1_ON */

/* MT6789 PWRAP @ 0x10026000 */
#define PWRAP89_WACS2_CMD       0x880u
#define PWRAP89_WACS2_WDATA     0x884u
#define PWRAP89_WACS2_RDATA     0x894u
#define PWRAP89_WACS2_VLDCLR    0x8a4u
#define PWRAP89_WACS2_STATUS    0x8a8u
#define PWRAP89_FSM(r)          (((r) >> 1) & 7u)
#define PWRAP_FSM_IDLE          0u
#define PWRAP_FSM_WFVLDCLR      6u

/* MT6366 PMIC audio registers (verified from snd-soc-mt6366.ko) */
#define PMIC_LDO_VAUD28_CON0    0x1ac4u

/* MT6983-compatible I2C6 @ 0x1101a000 */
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

/* SIPA SmartPA addresses & reset pin (verified from tanzanite live Android dmesg) */
#define SIPA_CH0_ADDR           0x58u   /* sipa-spk.0: sia8152x (DT 0x56 + offset 2, no reset GPIO, id 0x5c) */
#define SIPA_CH1_ADDR           0x29u   /* sipa-spk.1: sia81x9  (DT 0x29, reset GPIO67 active-high) */
#define SIPA_CH1_RST_GPIO       67u

/* I2C6 pins (mode 1, verified from pinctrl-mt6789.ko) */
#define GPIO_I2C6_SCL           142u
#define GPIO_I2C6_SDA           143u

/* MTKAIF pins (mode 1) */
#define GPIO_AUD_CLK_MOSI       169u
#define GPIO_AUD_SYNC_MOSI      170u
#define GPIO_AUD_DAT_MOSI0      171u
#define GPIO_AUD_DAT_MOSI1      172u

/* Audio buffering parameters (48 kHz 16-bit stereo = 4 bytes/frame) */
#define DMA_RING_FRAMES         8192u   /* 32 KiB (~170.7 ms) */
#define DMA_RING_BYTES          (DMA_RING_FRAMES * HAKIOS_AUDIO_FRAME)
#define SW_RING_FRAMES          16384u  /* 64 KiB (~341.3 ms) */
#define SW_RING_MASK            (SW_RING_FRAMES - 1u)
#define FEED_PERIOD_MS          5u      /* wake every 5 ms (~240 frames) */
#define DMA_LEAD_FRAMES         960u    /* target 20 ms lead ahead of hardware DMA pointer */
#define MAX_CHUNK_FRAMES        512u
#define SILENCE_THRESH          8
#define PA_WAKE_PREROLL_FRAMES  (HAKIOS_AUDIO_RATE / 10u) /* 100 ms silence pre-roll on cold PA wake */
#define PA_IDLE_OFF_FRAMES      (HAKIOS_AUDIO_RATE * 5u)  /* power off PAs after 5 s of idle silence */

/* ---- Driver State ---------------------------------------------------------------------------- */

static vm_offset_t spm, topckgen, infra, gpio, pwrap, afe, i2c6, impc;

static vm_offset_t dma_va;
static uint64_t dma_phys;
static int16_t *dma_ring;
static uint32_t dma_wr_frame;           /* next frame index in DMA ring [0, DMA_RING_FRAMES) */

static LCK_GRP_DECLARE(mtk_audio_lck_grp, "mtk-audio");
static LCK_MTX_DECLARE(ring_lock, &mtk_audio_lck_grp);
static LCK_MTX_DECLARE(i2c6_lock, &mtk_audio_lck_grp);
static bool i2c6_ready;
static int16_t sw_ring[SW_RING_FRAMES * HAKIOS_AUDIO_CHANNELS];
static uint32_t sw_rd, sw_wr;           /* monotonic frame counters */

static bool pa_is_on;
static bool sipa_ch0_present, sipa_ch1_present;
static uint32_t silent_frames;
static uint32_t pa_warm_frames;
static unsigned pa_log_count;
static uint32_t audio_mode;             /* 1 = normal, 2 = + startup chime */
static uint32_t sound_gain = 48u;       /* +6 dB pre-gain before hakios_guard (1/8 dB steps; overridable via sound_gain=) */

/* ---- MMIO & Cache Helpers -------------------------------------------------------------------- */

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
cache_clean_range(const void *addr, size_t len)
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

/* ---- MT6789 PWRAP (MT6366 PMIC Access, Shared Lock) ------------------------------------------ */

static bool
pwrap_wait(uint32_t state)
{
	for (uint32_t spin = 0; spin < 100000u; spin++) {
		if (PWRAP89_FSM(rd32(pwrap, PWRAP89_WACS2_STATUS)) == state) {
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
		wr32(pwrap, PWRAP89_WACS2_CMD, reg);
		if (pwrap_wait(PWRAP_FSM_WFVLDCLR)) {
			*val = rd32(pwrap, PWRAP89_WACS2_RDATA) & 0xffffu;
			wr32(pwrap, PWRAP89_WACS2_VLDCLR, 1u);
			ok = true;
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
		wr32(pwrap, PWRAP89_WACS2_WDATA, val & 0xffffu);
		wr32(pwrap, PWRAP89_WACS2_CMD, (1u << 29) | reg);
		ok = pwrap_wait(PWRAP_FSM_IDLE);
	}
	mtk_pwrap_unlock();
	return ok;
}

static void
pmic_update(uint32_t reg, uint32_t mask, uint32_t val)
{
	uint32_t cur = 0;

	if (pmic_read(reg, &cur)) {
		pmic_write(reg, (cur & ~mask) | (val & mask));
	}
}

/* ---- MT6983 I2C6 (SIPA SmartPA Control) ------------------------------------------------------ */

static uint16_t i2c6_last_st;

static void
i2c6_init_locked(void)
{
	if (i2c6_ready) {
		return;
	}
	const struct hakios_board *b = hakios_board();
	if (b == NULL) {
		return;
	}
	if (!topckgen && b->blocks.topckgen) {
		topckgen = ml_io_map((vm_offset_t)b->blocks.topckgen, 0x1000);
	}
	if (!infra && b->blocks.infracfg_ao) {
		infra = ml_io_map((vm_offset_t)b->blocks.infracfg_ao, 0x1000);
	}
	if (!gpio && b->blocks.gpio) {
		gpio = ml_io_map((vm_offset_t)b->blocks.gpio, 0x1000);
	}
	if (!i2c6 && b->blocks.i2c6) {
		i2c6 = ml_io_map((vm_offset_t)b->blocks.i2c6, 0x1000);
	}
	if (!impc && b->blocks.imp_iic_wrap_c) {
		impc = ml_io_map((vm_offset_t)b->blocks.imp_iic_wrap_c, 0x1000);
	}
	if (!topckgen || !infra || !gpio || !i2c6 || !impc) {
		return;
	}

	/* Configure I2C6 pinmux: GPIO142 = SCL6 (mode 1), GPIO143 = SDA6 (mode 1) */
	gpio_mode(GPIO_I2C6_SCL, 1);
	gpio_mode(GPIO_I2C6_SDA, 1);

	/* Ungate topckgen i2c_sel (CLK_CFG_10 @ 0xb0, CLR 0xb8 bit 15, upd bit 10) */
	wr32(topckgen, 0x0b8u, 1u << 15);
	wr32(topckgen, TOP_CLK_CFG_UPDATE, 1u << 10);
	/* Ungate infracfg_ao ifrao_i2c_pseudo (CLR 0x084 bit 11) — parent of impc_ap_clock_i2c6 */
	wr32(infra, 0x084u, 1u << 11);
	/* Ungate impc_ap_clock_i2c6 (CLR 0xe04 bit 2 of imp_iic_wrap_c @ 0x1101b000) */
	wr32(impc, 0xe04u, 1u << 2);
	__asm__ volatile ("dsb sy" ::: "memory");
	delay(50);

	wr16(i2c6, I2C_SOFTRESET, 1u);
	delay(50);
	wr16(i2c6, I2C_SOFTRESET, 0u);
	wr16(i2c6, I2C_IO_CONFIG, 0x0003u); /* open drain (FDT: mediatek,use-open-drain) */
	wr16(i2c6, I2C_CLOCK_DIV, 0x0000u);
	wr16(i2c6, I2C_TIMING, I2C_TIMING_SAFE);
	wr16(i2c6, I2C_LTIMING, I2C_TIMING_SAFE);
	wr16(i2c6, I2C_EXT_CONF, 0x1801u);
	wr16(i2c6, I2C_HS, 0x0000u);
	wr16(i2c6, I2C_SCL_MIS_COMP, 0x0000u);
	__asm__ volatile ("dsb sy" ::: "memory");
	i2c6_ready = true;
}

static void
i2c6_init(void)
{
	lck_mtx_lock(&i2c6_lock);
	i2c6_init_locked();
	lck_mtx_unlock(&i2c6_lock);
}

bool
mtk_i2c6_write_reg(uint8_t addr7, uint8_t reg, uint8_t val)
{
	bool ok = false;

	lck_mtx_lock(&i2c6_lock);
	i2c6_init_locked();
	if (!i2c6_ready) {
		lck_mtx_unlock(&i2c6_lock);
		return false;
	}
	wr16(i2c6, I2C_INTR_STAT, 0x03ffu);
	wr16(i2c6, I2C_FIFO_ADDR_CLR, 1u);
	wr16(i2c6, I2C_INTR_MASK, 0u);
	wr16(i2c6, I2C_CONTROL, I2C_CTL_WR);
	wr16(i2c6, I2C_SLAVE_ADDR1, (uint16_t)(addr7 << 1));
	wr16(i2c6, I2C_TRANSFER_LEN, 2u);
	wr16(i2c6, I2C_TRANSAC_LEN, 1u);
	wr16(i2c6, I2C_DELAY_LEN, 2u);
	*(volatile uint8_t *)(i2c6 + I2C_DATA_PORT) = reg;
	*(volatile uint8_t *)(i2c6 + I2C_DATA_PORT) = val;
	__asm__ volatile ("dsb sy" ::: "memory");
	wr16(i2c6, I2C_START, 1u);

	for (uint32_t spin = 0; spin < 200000u; spin++) {
		uint16_t st = rd16(i2c6, I2C_INTR_STAT);
		if (st & (I2C_STAT_COMP | I2C_STAT_ERR_MASK)) {
			wr16(i2c6, I2C_INTR_STAT, 0x03ffu);
			ok = (st & I2C_STAT_ERR_MASK) == 0;
			lck_mtx_unlock(&i2c6_lock);
			return ok;
		}
		delay(1);
	}
	wr16(i2c6, I2C_SOFTRESET, 1u);
	delay(20);
	wr16(i2c6, I2C_SOFTRESET, 0u);
	lck_mtx_unlock(&i2c6_lock);
	return false;
}

bool
mtk_i2c6_read_reg(uint8_t addr7, uint8_t reg, uint8_t *out)
{
	bool ok = false;

	lck_mtx_lock(&i2c6_lock);
	i2c6_init_locked();
	if (!i2c6_ready) {
		lck_mtx_unlock(&i2c6_lock);
		return false;
	}
	wr16(i2c6, I2C_INTR_STAT, 0x03ffu);
	wr16(i2c6, I2C_FIFO_ADDR_CLR, 1u);
	wr16(i2c6, I2C_INTR_MASK, 0u);
	wr16(i2c6, I2C_CONTROL, I2C_CTL_WRRD);
	wr16(i2c6, I2C_SLAVE_ADDR1, (uint16_t)(addr7 << 1));
	wr16(i2c6, I2C_TRANSFER_LEN, 1u);
	wr16(i2c6, I2C_TRANSFER_LEN_AUX, 1u);
	wr16(i2c6, I2C_TRANSAC_LEN, 2u);
	wr16(i2c6, I2C_DELAY_LEN, 2u);
	*(volatile uint8_t *)(i2c6 + I2C_DATA_PORT) = reg;
	__asm__ volatile ("dsb sy" ::: "memory");
	wr16(i2c6, I2C_START, 1u);

	for (uint32_t spin = 0; spin < 200000u; spin++) {
		uint16_t st = rd16(i2c6, I2C_INTR_STAT);
		if (st & (I2C_STAT_COMP | I2C_STAT_ERR_MASK)) {
			i2c6_last_st = st;
			if ((st & I2C_STAT_ERR_MASK) == 0) {
				*out = *(volatile uint8_t *)(i2c6 + I2C_DATA_PORT);
				ok = true;
			}
			wr16(i2c6, I2C_INTR_STAT, 0x03ffu);
			lck_mtx_unlock(&i2c6_lock);
			return ok;
		}
		delay(1);
	}
	i2c6_last_st = 0xffffu;
	wr16(i2c6, I2C_SOFTRESET, 1u);
	delay(20);
	wr16(i2c6, I2C_SOFTRESET, 0u);
	lck_mtx_unlock(&i2c6_lock);
	return false;
}

static bool
i2c6_write_reg(uint8_t addr7, uint8_t reg, uint8_t val)
{
	return mtk_i2c6_write_reg(addr7, reg, val);
}

static bool
i2c6_read_reg(uint8_t addr7, uint8_t reg, uint8_t *out)
{
	return mtk_i2c6_read_reg(addr7, reg, out);
}

static void
sipa_set_power(bool on)
{
	if (on == pa_is_on) {
		return;
	}
	if (on) {
		/* Channel 0 (sipa-spk.0): sia8152x @ 0x58 (no reset GPIO) */
		if (sipa_ch0_present) {
			static const uint8_t seq0[][2] = {
				{ 0x01, 0x91 }, { 0x02, 0xe9 }, { 0x04, 0x01 },
				{ 0x03, 0xa2 }, { 0x09, 0x89 }, { 0x10, 0x70 }, { 0x13, 0xc0 },
			};
			for (size_t i = 0; i < sizeof(seq0) / sizeof(seq0[0]); i++) {
				i2c6_write_reg(SIPA_CH0_ADDR, seq0[i][0], seq0[i][1]);
			}
		}
		/* Channel 1 (sipa-spk.1): sia81x9 @ 0x29 (reset GPIO67 active-high) */
		if (sipa_ch1_present) {
			gpio_mode(SIPA_CH1_RST_GPIO, 0);
			gpio_out(SIPA_CH1_RST_GPIO, true);
			delay(5000);
			static const uint8_t seq1[][2] = {
				{ 0x01, 0x7c }, { 0x02, 0x20 }, { 0x05, 0x01 }, { 0x03, 0x90 },
				{ 0x04, 0xc9 }, { 0x06, 0x28 }, { 0x07, 0x76 }, { 0x08, 0x88 },
				{ 0x09, 0x05 }, { 0x0a, 0xec }, { 0x14, 0x80 },
			};
			for (size_t i = 0; i < sizeof(seq1) / sizeof(seq1[0]); i++) {
				i2c6_write_reg(SIPA_CH1_ADDR, seq1[i][0], seq1[i][1]);
			}
		}
		pa_is_on = true;
		pa_warm_frames = 0;
		hakios_guard_attenuation(0);
	} else {
		hakios_guard_attenuation(HAKIOS_GUARD_SILENT);
		if (sipa_ch0_present) {
			i2c6_write_reg(SIPA_CH0_ADDR, 0x04, 0x00);
		}
		if (sipa_ch1_present) {
			i2c6_write_reg(SIPA_CH1_ADDR, 0x05, 0x00);
			delay(1000);
			gpio_out(SIPA_CH1_RST_GPIO, false);
		}
		pa_is_on = false;
		pa_warm_frames = 0;
	}
	if (pa_log_count < 20u) {
		pa_log_count++;
		printf("mtk-audio: SIPA amplifiers %s (ch0@0x58=%d ch1@0x29=%d)\n", on ? "ON" : "OFF",
		    sipa_ch0_present, sipa_ch1_present);
	}
}

/* ---- Power Domain, Clocks, AFE & MT6366 Codec Bring-Up --------------------------------------- */

static bool
audio_power_and_clocks(void)
{
	bool already_on = (rd32(spm, SPM_PWR_STATUS) & SPM_AUDIO_BIT) != 0 &&
	    (rd32(spm, SPM_PWR_STATUS_2ND) & SPM_AUDIO_BIT) != 0;

	if (!already_on) {
		uint32_t con = rd32(spm, SPM_AUDIO_PWR_CON);

		con |= SPM_PWR_ON;
		wr32(spm, SPM_AUDIO_PWR_CON, con);
		con |= SPM_PWR_ON_2ND;
		wr32(spm, SPM_AUDIO_PWR_CON, con);
		for (uint32_t i = 0; i < 10000u; i++) {
			if ((rd32(spm, SPM_PWR_STATUS) & SPM_AUDIO_BIT) &&
			    (rd32(spm, SPM_PWR_STATUS_2ND) & SPM_AUDIO_BIT)) {
				break;
			}
			delay(1);
		}
		con &= ~SPM_PWR_CLK_DIS;
		wr32(spm, SPM_AUDIO_PWR_CON, con);
		con &= ~SPM_PWR_ISO;
		wr32(spm, SPM_AUDIO_PWR_CON, con);
		con |= SPM_PWR_RST_B;
		wr32(spm, SPM_AUDIO_PWR_CON, con);
		con &= ~SPM_SRAM_PDN;
		wr32(spm, SPM_AUDIO_PWR_CON, con);
		for (uint32_t i = 0; i < 10000u; i++) {
			if ((rd32(spm, SPM_AUDIO_PWR_CON) & SPM_SRAM_PDN_ACK) == 0) {
				break;
			}
			delay(1);
		}
		/* Release infracfg_ao bus protection for AUDIO */
		wr32(infra, INFRA_TOPAXI_PROT_CLR, INFRA_AUD_PROT_MASK);
		for (uint32_t i = 0; i < 10000u; i++) {
			if ((rd32(infra, INFRA_TOPAXI_PROT_RDY) & INFRA_AUD_PROT_MASK) == 0) {
				break;
			}
			delay(1);
		}
	}

	/* Ungate infracfg_ao audio clocks + runtime_resume bus bit */
	wr32(infra, INFRA_CG0_CLR, 1u << 25);   /* ifrao_audio */
	wr32(infra, INFRA_CG1_CLR, 1u << 4);    /* ifrao_audio26m */
	wr32(infra, INFRA_AUD_MISC, rd32(infra, INFRA_AUD_MISC) | (1u << 29));

	/* topckgen audio muxes: audio_sel=26MHz, aud_intbus_sel=mainpll_d4_d4 (1), audio_h_sel=26MHz */
	wr32(topckgen, TOP_CLK_CFG_7_CLR, (1u << 31) | (3u << 24));
	wr32(topckgen, TOP_CLK_CFG_UPDATE, 1u << 0);
	wr32(topckgen, TOP_CLK_CFG_8_CLR, (1u << 7) | 3u);
	wr32(topckgen, TOP_CLK_CFG_8_SET, 1u);
	wr32(topckgen, TOP_CLK_CFG_UPDATE, 1u << 1);
	wr32(topckgen, TOP_CLK_CFG_15_CLR, (1u << 7) | 3u);
	wr32(topckgen, TOP_CLK_CFG_UPDATE, 1u << 29);
	__asm__ volatile ("dsb sy" ::: "memory");
	delay(100);

	/* Ungate AFE internal clock gates: clear PDN_AFE(2), PDN_DAC(25), PDN_DAC_PREDIS(26), PDN_TML(27); set bit 29 */
	uint32_t top0 = rd32(afe, AFE_AUDIO_TOP_CON0);
	top0 &= ~((1u << 2) | (1u << 25) | (1u << 26) | (1u << 27));
	top0 |= (1u << 29);
	wr32(afe, AFE_AUDIO_TOP_CON0, top0);

	/* Exact mt6789_afe_runtime_resume initialization writes */
	wr32(afe, AFE_ADDA_DL_MISC_8CC, rd32(afe, AFE_ADDA_DL_MISC_8CC) & ~2u);
	wr32(afe, AFE_MEMIF_BURST_CFG, 0xffffffffu);
	wr32(afe, AFE_MEMIF_MISC_994, 0xffffffffu);

	/* MTKAIF pins -> mode 1 (CLK, SYNC, DAT0, DAT1) */
	gpio_mode(GPIO_AUD_CLK_MOSI, 1);
	gpio_mode(GPIO_AUD_SYNC_MOSI, 1);
	gpio_mode(GPIO_AUD_DAT_MOSI0, 1);
	gpio_mode(GPIO_AUD_DAT_MOSI1, 1);
	__asm__ volatile ("dsb sy" ::: "memory");

	bool now_on = (rd32(spm, SPM_PWR_STATUS) & SPM_AUDIO_BIT) != 0;
	printf("mtk-audio: SPM PD11 %s->%s, AUDIO_TOP_CON0=%#x\n",
	    already_on ? "on" : "off", now_on ? "on" : "off", rd32(afe, AFE_AUDIO_TOP_CON0));
	return now_on;
}

static void
pmic_zcd_enable(uint32_t type)
{
	/* type: 1 = Lineout, 2 = Handset (RCV) */
	pmic_update(0x241eu, 0x0007u, type == 2u ? 2u : 0u);
	pmic_update(0x2488u, 0x0700u, 0x0100u);
	pmic_update(0x2488u, 0x00f0u, 0x0000u);
	pmic_update(0x2488u, 0x000eu, 0x000au);
	pmic_update(0x2488u, 0x0001u, 0x0001u);
}

static void
pmic_codec_init(void)
{
	uint32_t vaud = 0, afe_on = 0, ck0 = 0, top0 = 0;

	/* 1. Ensure VAUD28 2.8V audio LDO is enabled */
	pmic_read(PMIC_LDO_VAUD28_CON0, &vaud);
	if ((vaud & 1u) == 0) {
		pmic_write(PMIC_LDO_VAUD28_CON0, vaud | 1u);
		delay(1000);
		pmic_read(PMIC_LDO_VAUD28_CON0, &vaud);
	}

	/* 2. mt6358_codec_probe base audio/pad/clock configuration */
	pmic_write(0x2522u, 0x700eu);
	pmic_update(0x239eu, 0x0400u, 0x0400u);
	pmic_update(0x0030u, 0x0ff0u, 0x0ff0u);
	pmic_update(0x0088u, 0xff00u, 0x0000u);
	pmic_write(0x00e2u, 0xffffu);
	pmic_write(0x00deu, 0x0000u);
	pmic_update(0x2388u, 0x0002u, 0x0002u);
	pmic_update(0x238au, 0x0002u, 0x0002u);

	/* 3. DAPM audio supply chain (exact subseq order from mt6358_dapm_widgets + mt6358_rcv_mic_set) */
	pmic_update(0x2410u, 0x0040u, 0x0040u); /* AUDDEC_ANA_CON4 bit 6 */
	pmic_update(0x07acu, 0x2000u, 0x2000u); /* CLK_BUF (DCXO 26MHz audio clock) */
	pmic_update(0x2422u, 0x0010u, 0x0000u); /* AUDGLB (inverted: 0 = powered ON) */
	pmic_update(0x2394u, 0x0003u, 0x0001u); /* CLKSQ Audio: bit0=1, bit1=0 (mt_clksq_event) */
	delay(250);
	/* Ungate AUDNCP_CK(6), ZCD13M_CK(5), AUDIF_CK(2), AUD_CK(1) in 0x220c (inverted: 0 = ON) */
	pmic_update(0x220cu, 0x0066u, 0x0000u);
	delay(250);
	/* Ungate AUDIO_TOP_AFE_CTL(7), DAC_CTL(6), I2S_DL(3), PWR_CLK(2), TESTMODEL(1), RESV(0) in 0x2292 */
	pmic_update(0x2292u, 0x00cfu, 0x0000u);
	delay(250);
	pmic_update(0x2288u, 0x4001u, 0x0001u); /* AFE_ON (bit 0=1, bit 14=0 per mt6358_rcv_mic_set) */

	/* 4. mt_aif_in_event ON + AIF_RX enable (MTKAIF protocol 2, Lineout + Handset paths) */
	pmic_update(0x00dcu, 0x01f8u, 0x01f8u);
	pmic_write(0x00dau, 0x0249u);
	pmic_write(0x00d8u, 0x0249u);
	pmic_write(0x229au, 0x0006u);
	pmic_write(0x2296u, 0xcfa1u);   /* enables both Lineout & Handset digital paths */
	pmic_write(0x229au, 0x0003u);
	pmic_write(0x229au, 0x000bu);
	pmic_write(0x228au, 0x0001u);   /* AIF_RX */
	pmic_write(0x2290u, 0x0000u);   /* MT6358 DL FIFO/format config (per mt6358_rcv_mic_set) */

	/* 5. Shared analog DAC / NCP / LDO power-up (mt_lo_event / mt_rcv_event common block) */
	pmic_write(0x240cu, 0x4000u);
	pmic_write(0x223cu, 0x0001u);
	pmic_write(0x223eu, 0x002cu);
	pmic_write(0x223au, 0x0001u);
	pmic_write(0x2242u, 0x0003u);
	pmic_write(0x2240u, 0x0000u);
	delay(260);
	pmic_update(0x2424u, 0x1055u, 0x1055u);
	pmic_write(0x2426u, 0x0001u);
	delay(110);

	/* 6. Enable Lineout buffer (speaker path -> ch0/ch1) */
	pmic_zcd_enable(1u);
	pmic_update(0x2416u, 0x0010u, 0x0010u);
	pmic_write(0x248au, 0x0912u);
	pmic_write(0x2420u, 0x0055u);
	pmic_update(0x241eu, 0xff80u, 0x4900u);
	pmic_write(0x2420u, 0x0055u);
	pmic_update(0x2416u, 0x0100u, 0x0100u);
	pmic_write(0x241au, 0x0000u);
	pmic_write(0x241cu, 0x0000u);
	pmic_update(0x2416u, 0x0002u, 0x0002u);
	pmic_update(0x2416u, 0x0001u, 0x0001u);
	pmic_write(0x248au, 0x0489u);   /* Lineout gain = 9 (matches tanzanite Android) */
	pmic_update(0x2416u, 0x000cu, 0x0004u);

	/* 7. Enable Handset buffer */
	pmic_zcd_enable(2u);
	pmic_write(0x2414u, 0x0010u);
	pmic_write(0x2420u, 0x0055u);
	pmic_update(0x241eu, 0xff80u, 0x4900u);
	pmic_write(0x2420u, 0x0055u);
	pmic_write(0x2414u, 0x0090u);
	pmic_write(0x241au, 0x0000u);
	pmic_write(0x241cu, 0x0000u);
	pmic_write(0x2414u, 0x0092u);
	pmic_write(0x2414u, 0x0093u);
	pmic_write(0x248eu, 0x0009u);   /* Handset gain = 9 (matches tanzanite Android) */

	/* 8. Power on both stereo DAC channels & unmute (keep AUDGLB bit 4 = 0, DAC L/R 0x3000 + LO/RCV 0x000f) */
	pmic_update(0x2422u, 0x0011u, 0x0001u);
	pmic_update(0x2408u, 0x300fu, 0x300fu);
	pmic_write(0x241au, 0x0001u);

	pmic_read(0x220cu, &ck0);
	pmic_read(0x2292u, &top0);
	pmic_read(0x2288u, &afe_on);
	printf("mtk-audio: MT6366 ready (VAUD28=%#x ck=%#x top=%#x afe=%#x)\n", vaud, ck0, top0, afe_on);
}

static bool
afe_dl1_start(void)
{
	uint64_t end_phys = dma_phys + DMA_RING_BYTES - 1u;

	/* Stop DL1 before reconfiguring */
	wr32(afe, AFE_MEMIF_EN, rd32(afe, AFE_MEMIF_EN) & ~(1u << 4));
	__asm__ volatile ("dsb sy" ::: "memory");

	/* Program 34-bit DRAM ring addresses */
	wr32(afe, AFE_DL1_BASE_MSB, (uint32_t)(dma_phys >> 32));
	wr32(afe, AFE_DL1_BASE, (uint32_t)dma_phys);
	wr32(afe, AFE_DL1_END_MSB, (uint32_t)(end_phys >> 32));
	wr32(afe, AFE_DL1_END, (uint32_t)end_phys);

	/* DL1: 48 kHz (FS=10), PBUF_SIZE=3, stereo (MONO=0), 16-bit (HD_MODE=0, HD_ALIGN=0) */
	wr32(afe, AFE_DL1_CON0, (0xau << 24) | (3u << 12));

	/* Interconnect: DL1_CH1 -> O03 (AFE_CONN3 bit 5), DL1_CH2 -> O04 (AFE_CONN4 bit 6) */
	wr32(afe, AFE_CONN3, rd32(afe, AFE_CONN3) | (1u << 5));
	wr32(afe, AFE_CONN4, rd32(afe, AFE_CONN4) | (1u << 6));

	/* ADDA DL (48 kHz + MTKAIF protocol 2, verified from mtk_dai_adda_hw_params & widgets) */
	wr32(afe, AFE_ADDA_PREDIS_CON0, 0u);
	wr32(afe, AFE_ADDA_PREDIS_CON1, 0u);
	wr32(afe, AFE_ADDA_DL_SRC2_CON0, 0x83001802u);
	wr32(afe, AFE_ADDA_DL_SRC2_CON1, 0xf74f0000u);
	wr32(afe, AFE_ADDA_DL_SDM_DCCOMP, (rd32(afe, AFE_ADDA_DL_SDM_DCCOMP) & ~(0x3fu | (1u << 28))) | 0x1du);
	wr32(afe, AFE_ADDA_DL_SDM_ARST, rd32(afe, AFE_ADDA_DL_SDM_ARST) | (1u << 20));
	wr32(afe, AFE_ADDA_DL_DC_CFG0, rd32(afe, AFE_ADDA_DL_DC_CFG0) | (1u << 28));
	wr32(afe, AFE_ADDA_DL_DC_CFG0, 0x00190000u);
	wr32(afe, AFE_ADDA_DL_DC_CFG0, rd32(afe, AFE_ADDA_DL_DC_CFG0) | 0x80000000u);
	wr32(afe, AFE_ADDA_MTKAIF_CFG0, 0x80010000u);
	wr32(afe, AFE_AUD_PAD_TOP, 0x39u); /* protocol 2 (0x38) | AUD_PAD_TOP enable (bit 0) */

	/* Enable AFE, ADDA FIFO + ADDA_AFE_ON (0x0124!), ADDA DL SRC (0x0108 bit 0), and DL1 Memif */
	wr32(afe, AFE_DAC_CON0, rd32(afe, AFE_DAC_CON0) | 1u);
	wr32(afe, AFE_ADDA_UL_DL_CON0, (rd32(afe, AFE_ADDA_UL_DL_CON0) & ~(1u << 28)) | 1u);
	wr32(afe, AFE_ADDA_DL_SRC2_CON0, 0x83001803u);
	wr32(afe, AFE_MEMIF_EN, rd32(afe, AFE_MEMIF_EN) | (1u << 4));
	__asm__ volatile ("dsb sy" ::: "memory");

	/* Self-test: verify DMA pointer advances over 10 ms (~1920 bytes @ 48 kHz stereo 16-bit) */
	uint32_t cur0 = rd32(afe, AFE_DL1_CUR);
	delay(10000);
	uint32_t cur1 = rd32(afe, AFE_DL1_CUR);
	uint32_t delta = (cur1 >= cur0) ? (cur1 - cur0) : (cur1 + DMA_RING_BYTES - cur0);
	printf("mtk-audio: AFE DL1 DMA phys=%#llx (%u B) cur %#x->%#x (+%u B / 10ms) uldl=%#x pad=%#x\n",
	    dma_phys, DMA_RING_BYTES, cur0, cur1, delta, rd32(afe, AFE_ADDA_UL_DL_CON0), rd32(afe, AFE_AUD_PAD_TOP));
	return delta > 0;
}

/* ---- Software Ring Sink & Startup Chime ------------------------------------------------------ */

static uint32_t
mtk_audio_sink(const int16_t *frames, uint32_t count)
{
	uint32_t taken = 0;

	lck_mtx_lock(&ring_lock);
	uint32_t used = sw_wr - sw_rd;
	uint32_t avail = (used < SW_RING_FRAMES) ? (SW_RING_FRAMES - used) : 0u;
	taken = count < avail ? count : avail;

	uint32_t pos = sw_wr & SW_RING_MASK;
	uint32_t first = SW_RING_FRAMES - pos;
	if (first > taken) {
		first = taken;
	}
	if (first > 0) {
		memcpy(&sw_ring[pos * 2u], frames, first * HAKIOS_AUDIO_FRAME);
	}
	if (taken > first) {
		memcpy(&sw_ring[0], frames + first * 2u, (taken - first) * HAKIOS_AUDIO_FRAME);
	}
	sw_wr += taken;
	lck_mtx_unlock(&ring_lock);
	return taken;
}

/* Gentle 350 ms two-note startup chime (C5 523 Hz -> E5 659 Hz, 25% peak, pure integer) */
static void
enqueue_boot_chime(void)
{
	static const int16_t sin64[64] = {
		    0,   804,  1600,  2380,  3136,  3861,  4549,  5194,
		 5789,  6328,  6806,  7218,  7560,  7830,  8023,  8140,
		 8179,  8140,  8023,  7830,  7560,  7218,  6806,  6328,
		 5789,  5194,  4549,  3861,  3136,  2380,  1600,   804,
		    0,  -804, -1600, -2380, -3136, -3861, -4549, -5194,
		-5789, -6328, -6806, -7218, -7560, -7830, -8023, -8140,
		-8179, -8140, -8023, -7830, -7560, -7218, -6806, -6328,
		-5789, -5194, -4549, -3861, -3136, -2380, -1600,  -804,
	};
	int16_t buf[256 * 2];
	uint32_t total = (HAKIOS_AUDIO_RATE * 35u) / 100u; /* 16800 frames = 350 ms */
	uint32_t split = (HAKIOS_AUDIO_RATE * 15u) / 100u; /* 150 ms C5, 200 ms E5 */
	uint32_t phase = 0;

	for (uint32_t done = 0; done < total; ) {
		uint32_t n = total - done;
		if (n > 256u) {
			n = 256u;
		}
		for (uint32_t i = 0; i < n; i++) {
			uint32_t f = done + i;
			/* phase step in Q16 table index: freq * 64 / 48000 * 65536 */
			uint32_t step = (f < split) ? 45700u : 57577u;
			phase += step;
			int32_t s = sin64[(phase >> 16) & 63u];
			/* 10 ms fade-in at start, 20 ms fade-out at end */
			if (f < 480u) {
				s = s * (int32_t)f / 480;
			} else if (f + 960u > total) {
				s = s * (int32_t)(total - f) / 960;
			}
			buf[i * 2u] = (int16_t)s;
			buf[i * 2u + 1u] = (int16_t)s;
		}
		mtk_audio_sink(buf, n);
		done += n;
	}
	printf("mtk-audio: queued 350 ms stereo boot chime\n");
}

/* ---- Volume Scale Helper (1/8 dB steps) ------------------------------------------------------ */

static uint32_t
volume_factor_q15(uint32_t below)
{
	/* 10^(-n/160) in Q15 for n = 0..47, halved (-6 dB) per 48 steps */
	static const uint16_t tab[48] = {
		32768, 32300, 31838, 31383, 30935, 30493, 30057, 29628, 29205, 28787, 28376, 27971,
		27571, 27177, 26789, 26406, 26029, 25657, 25290, 24929, 24573, 24221, 23875, 23534,
		23198, 22866, 22540, 22218, 21900, 21587, 21279, 20975, 20675, 20380, 20089, 19802,
		19519, 19240, 18965, 18694, 18427, 18164, 17904, 17648, 17396, 17148, 16903, 16661,
	};
	uint32_t q = tab[below % 48u];
	uint32_t shifts = below / 48u;
	return shifts >= 15u ? 0u : (q >> shifts);
}

/* ---- DMA Feeder Thread ----------------------------------------------------------------------- */

static uint32_t
dma_hw_frame(void)
{
	uint32_t cur = rd32(afe, AFE_DL1_CUR);
	uint32_t base = (uint32_t)dma_phys;
	uint32_t off = (cur >= base) ? (cur - base) : 0u;
	if (off >= DMA_RING_BYTES) {
		off %= DMA_RING_BYTES;
	}
	return off / HAKIOS_AUDIO_FRAME;
}

static void
dma_write_frames(const int16_t *frames, uint32_t count)
{
	uint32_t first = DMA_RING_FRAMES - dma_wr_frame;
	if (first > count) {
		first = count;
	}
	memcpy(&dma_ring[dma_wr_frame * 2u], frames, first * HAKIOS_AUDIO_FRAME);
	cache_clean_range(&dma_ring[dma_wr_frame * 2u], first * HAKIOS_AUDIO_FRAME);
	if (count > first) {
		uint32_t rem = count - first;
		memcpy(&dma_ring[0], frames + first * 2u, rem * HAKIOS_AUDIO_FRAME);
		cache_clean_range(&dma_ring[0], rem * HAKIOS_AUDIO_FRAME);
	}
	dma_wr_frame = (dma_wr_frame + count) % DMA_RING_FRAMES;
}

static void
mtk_audio_feeder(__unused void *param, __unused wait_result_t wr)
{
	int16_t chunk[MAX_CHUNK_FRAMES * HAKIOS_AUDIO_CHANNELS];

	/* Sync initial write pointer ahead of current hardware DMA read cursor */
	dma_wr_frame = (dma_hw_frame() + DMA_LEAD_FRAMES) % DMA_RING_FRAMES;

	if (audio_mode >= 2u) {
		enqueue_boot_chime();
	}

	for (;;) {
		uint32_t hw = dma_hw_frame();
		uint32_t ahead = (dma_wr_frame + DMA_RING_FRAMES - hw) % DMA_RING_FRAMES;

		/* If we fell behind (underrun), resync safely ahead of hw pointer */
		if (ahead > DMA_RING_FRAMES - 1024u) {
			dma_wr_frame = (hw + DMA_LEAD_FRAMES) % DMA_RING_FRAMES;
			ahead = DMA_LEAD_FRAMES;
		}

		while (ahead < DMA_LEAD_FRAMES) {
			uint32_t need = DMA_LEAD_FRAMES - ahead;
			if (need > MAX_CHUNK_FRAMES) {
				need = MAX_CHUNK_FRAMES;
			}

			/* Pull available frames from software ring */
			uint32_t got = 0;
			lck_mtx_lock(&ring_lock);
			uint32_t used = sw_wr - sw_rd;
			got = need < used ? need : used;
			if (got > 0) {
				uint32_t pos = sw_rd & SW_RING_MASK;
				uint32_t first = SW_RING_FRAMES - pos;
				if (first > got) {
					first = got;
				}
				memcpy(chunk, &sw_ring[pos * 2u], first * HAKIOS_AUDIO_FRAME);
				if (got > first) {
					memcpy(chunk + first * 2u, &sw_ring[0], (got - first) * HAKIOS_AUDIO_FRAME);
				}
				sw_rd += got;
			}
			lck_mtx_unlock(&ring_lock);

			if (got < need) {
				memset(chunk + got * 2u, 0, (need - got) * HAKIOS_AUDIO_FRAME);
			}

			/* Apply system volume / mute if set via HAKIOS_AUDIO_SET_VOLUME */
			uint32_t vol_below = 0, vol_gen = 0;
			bool vol_muted = false;
			if (hakios_audio_volume(&vol_below, &vol_muted, &vol_gen)) {
				if (vol_muted) {
					memset(chunk, 0, need * HAKIOS_AUDIO_FRAME);
				} else if (vol_below > 0) {
					uint32_t scale = volume_factor_q15(vol_below);
					for (uint32_t i = 0; i < need * 2u; i++) {
						chunk[i] = (int16_t)(((int32_t)chunk[i] * (int32_t)scale) >> 15);
					}
				}
			}

			/* Detect silence vs active audio */
			uint32_t peak = 0;
			for (uint32_t i = 0; i < need * 2u; i++) {
				uint32_t a = chunk[i] < 0 ? (uint32_t)-(int32_t)chunk[i] : (uint32_t)chunk[i];
				if (a > peak) {
					peak = a;
				}
			}

			/*
			 * Wake SIPA amplifiers as soon as an active audio stream begins (got > 0,
			 * including mediaserverd's lead-in silence) or non-silent audio arrives.
			 * When muted at 0%, immediately power off SIPA amplifiers for true zero-noise
			 * hardware mute.
			 * On a cold wake-up, resync the DMA write pointer (sipa_set_power takes ~13 ms)
			 * and pre-roll up to 100 ms of silence before the first non-silent transient so
			 * short UI sounds like lock.caf (20-130 ms) never play into muted ramping PAs.
			 */
			if (vol_muted) {
				silent_frames += need;
				if (pa_is_on) {
					sipa_set_power(false);
				}
			} else if (got > 0 || peak > SILENCE_THRESH) {
				silent_frames = 0;
				if (!pa_is_on) {
					sipa_set_power(true);
					hw = dma_hw_frame();
					dma_wr_frame = (hw + DMA_LEAD_FRAMES) % DMA_RING_FRAMES;
					ahead = DMA_LEAD_FRAMES;
				}
			} else if (pa_is_on) {
				silent_frames += need;
				if (silent_frames >= PA_IDLE_OFF_FRAMES) {
					sipa_set_power(false);
				}
			}

			if (pa_is_on && peak > SILENCE_THRESH && pa_warm_frames < PA_WAKE_PREROLL_FRAMES) {
				static int16_t zeros[MAX_CHUNK_FRAMES * HAKIOS_AUDIO_CHANNELS];
				uint32_t preroll = PA_WAKE_PREROLL_FRAMES - pa_warm_frames;

				while (preroll > 0) {
					uint32_t z = preroll < MAX_CHUNK_FRAMES ? preroll : MAX_CHUNK_FRAMES;

					memset(zeros, 0, z * HAKIOS_AUDIO_FRAME);
					hakios_guard_process(zeros, z);
					dma_write_frames(zeros, z);
					ahead += z;
					pa_warm_frames += z;
					preroll -= z;
				}
			}

			/* Pass through speaker thermal/peak protection guard */
			hakios_guard_process(chunk, need);
			if (hakios_audio_recording_fed()) {
				hakios_audio_record_fed(chunk, need);
			}

			dma_write_frames(chunk, need);
			ahead += need;
			if (pa_is_on && pa_warm_frames < PA_WAKE_PREROLL_FRAMES) {
				pa_warm_frames += need;
			}
		}

		delay_for_interval(FEED_PERIOD_MS, NSEC_PER_MSEC);
	}
}

/* ---- Entry Point ----------------------------------------------------------------------------- */

void
mtk_audio_init(void)
{
	if (!PE_parse_boot_argn("mtk_audio", &audio_mode, sizeof(audio_mode)) || audio_mode == 0) {
		return;
	}
	if (!hakios_board_wants(HAKIOS_HAS_AUDIO_MT6789, "mtk_audio=1")) {
		return;
	}

	const struct hakios_board *b = hakios_board();
	spm      = ml_io_map((vm_offset_t)b->blocks.spm, 0x1000);
	topckgen = ml_io_map((vm_offset_t)b->blocks.topckgen, 0x1000);
	infra    = ml_io_map((vm_offset_t)b->blocks.infracfg_ao, 0x1000);
	gpio     = ml_io_map((vm_offset_t)b->blocks.gpio, 0x1000);
	pwrap    = ml_io_map((vm_offset_t)b->blocks.pwrap, 0x1000);
	afe      = ml_io_map((vm_offset_t)b->blocks.afe, 0x2000);
	i2c6     = ml_io_map((vm_offset_t)b->blocks.i2c6, 0x1000);
	impc     = ml_io_map((vm_offset_t)b->blocks.imp_iic_wrap_c, 0x1000);

	if (!spm || !topckgen || !infra || !gpio || !pwrap || !afe || !i2c6 || !impc) {
		printf("mtk-audio: ml_io_map failed\n");
		return;
	}

	/* Allocate 32 KiB physically contiguous DRAM ring buffer */
	if (kmem_alloc_contig(kernel_map, &dma_va, DMA_RING_BYTES, PAGE_MASK, 0, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("mtk-audio: cannot allocate %u B DMA ring\n", DMA_RING_BYTES);
		return;
	}
	dma_ring = (int16_t *)dma_va;
	dma_phys = kvtophys(dma_va);
	cache_clean_range(dma_ring, DMA_RING_BYTES);

	/* Configure speaker protection guard */
	PE_parse_boot_argn("sound_gain", &sound_gain, sizeof(sound_gain));
	hakios_guard_configure(true, sound_gain);
	hakios_guard_attenuation(HAKIOS_GUARD_SILENT);

	/* 1. Power domain, clocks, MTKAIF pinmux */
	if (!audio_power_and_clocks()) {
		printf("mtk-audio: SPM AUDIO PD11 failed to power on\n");
		return;
	}

	/* 2. MT6366 PMIC codec (Lineout + Handset) */
	pmic_codec_init();

	/* 3. Probe dual SIPA SmartPA on I2C6 (leave off until audio plays) */
	i2c6_init();
	uint8_t id0 = 0, id1 = 0;
	uint16_t st0 = 0, st1 = 0;
	/* Channel 0: sia8152x @ 0x58 (no reset GPIO) */
	sipa_ch0_present = i2c6_read_reg(SIPA_CH0_ADDR, 0x00, &id0);
	st0 = i2c6_last_st;
	/* Channel 1: sia81x9 @ 0x29 (requires reset GPIO67 high before I2C responds) */
	gpio_mode(SIPA_CH1_RST_GPIO, 0);
	gpio_out(SIPA_CH1_RST_GPIO, true);
	delay(5000);
	sipa_ch1_present = i2c6_read_reg(SIPA_CH1_ADDR, 0x00, &id1);
	st1 = i2c6_last_st;
	if (sipa_ch0_present) {
		i2c6_write_reg(SIPA_CH0_ADDR, 0x04, 0x00);
	}
	if (sipa_ch1_present) {
		i2c6_write_reg(SIPA_CH1_ADDR, 0x05, 0x00);
	}
	gpio_out(SIPA_CH1_RST_GPIO, false);
	printf("mtk-audio: I2C6 SIPA probe: ch0@0x58=%s(%#02x st=%#x) ch1@0x29=%s(%#02x st=%#x)\n",
	    sipa_ch0_present ? "ok" : "miss", id0, st0, sipa_ch1_present ? "ok" : "miss", id1, st1);

	/* 4. Start AFE DL1 -> ADDA DL DMA */
	afe_dl1_start();

	/* 5. Register sink and launch kernel feeder thread */
	hakios_audio_set_sink("mt6789-audio", mtk_audio_sink);

	thread_t th = THREAD_NULL;
	if (kernel_thread_start(mtk_audio_feeder, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	} else {
		printf("mtk-audio: failed to start feeder thread\n");
	}
}
