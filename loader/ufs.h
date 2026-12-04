/*
 * Read-only bare-metal UFSHCI (JESD223) driver for mtkloader on MediaTek UFS boards (MT6789).
 *
 * Strictly READ-ONLY by construction (NOP OUT + QUERY fDeviceInit + TEST UNIT READY + READ(10)
 * only; zero WRITE commands).
 *
 * Bring-up sequence (matching MediaTek ufs-mediatek.c + hakios-xaga hardware measurements):
 *   1. TFA SiP SMC 0xC2000276: MTCMOS power domain, XOUFS CLK_CG, REFCLK notify + ack.
 *   2. ufs_device_wake(): VA09 rail -> 200us -> device supply -> RST_n low 10us -> high 15ms.
 *   3. Ensure HCE=1, then rebuild UniPro link: DME_RESET -> DME_ENABLE -> DME_LINK_STARTUP.
 *   4. Best-effort HS gear negotiation (FAST mode, Rate A) for multi-hundred-MB/s reads.
 *   5. Inherit LK's live UTRLBA directly (never reprogramming UTRLBA or writing fatal IS bits),
 *      save/restore slot 0 (8 dwords), and only re-enable UTRLRSR if stopped.
 *   6. NOP OUT -> QUERY SET_FLAG/READ_FLAG fDeviceInit -> SCSI TUR / READ(10) on LUN 2.
 */
#ifndef MTK_UFS_H
#define MTK_UFS_H

#include <stdint.h>
#include "mtkdbg.h"

#ifndef UFS_BASE
#define UFS_BASE              0x11270000ULL
#endif
#ifndef UFS_LUN
#define UFS_LUN               2u        /* /dev/block/sdc: GPT + boot_a + userdata + xnusys */
#endif
#ifndef UFS_AREA_PA
#define UFS_AREA_PA           0x52200000ULL  /* free System RAM for UCD + bounce buffer */
#endif

#define UFS_UCD_PA            (UFS_AREA_PA + 0x00000ULL)  /* 128 B aligned: cmd(512)+resp(512)+prdt(1024) */
#define UFS_BOUNCE_PA         (UFS_AREA_PA + 0x10000ULL)  /* 256 KiB bounce buffer */
#define UFS_BOUNCE_SIZE       (256u << 10)

#define UFS_BLOCK             4096u
#define UFS_PRD_MAX           (256u << 10)
#define UFS_MAX_PRDS          32u                         /* 32 * 256 KiB = 8 MiB per READ(10) */
#define UFS_MAX_XFER          (UFS_MAX_PRDS * UFS_PRD_MAX)

/* UFSHCI registers */
#define UFS_CAP               0x00u
#define UFS_VER               0x08u
#define UFS_AHIT              0x18u
#define UFS_IS                0x20u
#define UFS_HCS               0x30u
#define UFS_HCE               0x34u
#define UFS_UIC_ERR_PHY       0x38u
#define UFS_UIC_ERR_DL        0x3cu
#define UFS_UIC_ERR_NET       0x40u
#define UFS_UIC_ERR_TR        0x44u
#define UFS_UIC_ERR_DME       0x48u
#define UFS_UTRLBA            0x50u
#define UFS_UTRLBAU           0x54u
#define UFS_UTRLDBR           0x58u
#define UFS_UTRLRSR           0x60u
#define UFS_UIC_COMMAND       0x90u
#define UFS_UIC_ARG1          0x94u
#define UFS_UIC_ARG2          0x98u
#define UFS_UIC_ARG3          0x9cu

/* MediaTek vendor registers */
#define UFS_MTK_XOUFS_CTRL    0x140u
#define UFS_MTK_XOUFS_CLKCG   (1u << 7)
#define UFS_MTK_REFCLK_CTRL   0x144u
#define UFS_MTK_REFCLK_REQ    (1u << 0)
#define UFS_MTK_REFCLK_ACK    (1u << 1)

/* HCS / IS bits */
#define UFS_HCS_DP            (1u << 0)
#define UFS_HCS_UTRLRDY       (1u << 1)
#define UFS_HCS_UICRDY        (1u << 3)
#define UFS_UPMCRS_SHIFT      8u
#define UFS_UPMCRS_MASK       0x7u
#define UFS_PWR_LOCAL         1u

#define UFS_IS_UIC_POWER_MODE (1u << 4)
#define UFS_IS_UIC_HIBER_EXIT (1u << 5)
#define UFS_IS_UIC_LINK_START (1u << 8)
#define UFS_IS_UIC_CMD_COMPL  (1u << 10)

/* UIC DME commands */
#define UFS_CMD_DME_GET          0x01u
#define UFS_CMD_DME_SET          0x02u
#define UFS_CMD_DME_PEER_GET     0x03u
#define UFS_CMD_DME_ENABLE       0x12u
#define UFS_CMD_DME_RESET        0x14u
#define UFS_CMD_DME_LINK_STARTUP 0x16u

/* UniPro PA / DL attributes for HS gear negotiation */
#define UFS_PA_ACTIVETXDATALANES    0x1560u
#define UFS_PA_CONNECTEDTXDATALANES 0x1561u
#define UFS_PA_TXGEAR               0x1568u
#define UFS_PA_TXTERMINATION        0x1569u
#define UFS_PA_HSSERIES             0x156Au
#define UFS_PA_PWRMODE              0x1571u
#define UFS_PA_ACTIVERXDATALANES    0x1580u
#define UFS_PA_CONNECTEDRXDATALANES 0x1581u
#define UFS_PA_RXGEAR               0x1583u
#define UFS_PA_RXTERMINATION        0x1584u
#define UFS_PA_MAXRXHSGEAR          0x1587u
#define UFS_PA_PWRMODEUSERDATA0     0x15B0u
#define UFS_DL_FC0_TIMEOUT          0xD041u
#define UFS_DL_TC0_TIMEOUT          0xD042u
#define UFS_DL_AFC0_TIMEOUT         0xD043u

#define UFS_FAST_MODE         1u
#define UFS_HS_MODE_A         1u

/* MediaTek TFA SiP SMC for UFS power/clock/reset control */
#define UFS_SIP_FN_ID            0xC2000276ULL
#define UFS_SIP_VA09_PWR_CTRL    (1ULL << 0)
#define UFS_SIP_DEVICE_RESET     (1ULL << 1)
#define UFS_SIP_REF_CLK_NOTIFY   (1ULL << 3)
#define UFS_SIP_DEVICE_PWR_CTRL  (1ULL << 7)
#define UFS_SIP_MTCMOS_CTRL      (1ULL << 9)
#define UFS_SIP_PRE_CHANGE       0ULL
#define UFS_SIP_POST_CHANGE      1ULL

/* UTRD DW0 fields (little-endian JESD223) */
#define UTRD_CT_UFS           (1u << 28)
#define UTRD_DD_NONE          (0u << 25)
#define UTRD_DD_IN            (2u << 25)
#define UTRD_INT              (1u << 24)
#define OCS_SUCCESS           0x0u
#define OCS_INVALID           0xfu

/* UCD layout */
#define UCD_UPIU              0u
#define UCD_RESPONSE          512u
#define UCD_PRDT              1024u

#define UPIU_NOP_OUT          0x00u
#define UPIU_COMMAND          0x01u
#define UPIU_QUERY_REQ        0x16u
#define UPIU_NOP_IN           0x20u
#define UPIU_RESPONSE         0x21u
#define UPIU_QUERY_RESP       0x36u
#define UPIU_FLAG_READ        0x40u

#define UPIU_QUERY_FUNC_READ  0x01u
#define UPIU_QUERY_FUNC_WRITE 0x81u
#define UPIU_QUERY_READ_FLAG  0x05u
#define UPIU_QUERY_SET_FLAG   0x06u
#define QUERY_FLAG_FDEVICEINIT 0x01u

struct ufs_err {
	const char *what;
	uint32_t status;
};

struct ufs_smc_ret {
	uint64_t a0, a1, a2, a3;
};

static struct ufs_err ufs_last;
static int ufs_ready;
static uint64_t ufs_utrl_pa;
static uint32_t ufs_saved_slot0[8];

/* Diagnostics for UFS_TEST reporting */
static uint32_t ufs_saved_utrlba, ufs_saved_ahit;
static uint32_t ufs_diag_mtcmos0, ufs_diag_mtcmos1, ufs_diag_va09, ufs_diag_devpwr;
static uint32_t ufs_diag_rst_lo, ufs_diag_rst_hi, ufs_diag_ref_pre, ufs_diag_ref_post;
static uint32_t ufs_diag_reset_ok, ufs_diag_enable_ok, ufs_diag_link_ok, ufs_diag_link_res;
static uint32_t ufs_diag_link_is, ufs_diag_hcs_post, ufs_diag_rsr_post;
static uint32_t ufs_diag_hs_ok, ufs_diag_hs_rx, ufs_diag_hs_tx, ufs_diag_hs_lrx, ufs_diag_hs_ltx;
static uint32_t ufs_diag_hs_upmcrs, ufs_diag_fdev_tries;
static uint32_t ufs_diag_fdev_before, ufs_diag_fdev_set_r23, ufs_diag_fdev_after;
static uint8_t ufs_diag_last_resp[48];

static inline uint32_t ufs_rd(uint32_t off) { return rd32(UFS_BASE + off); }
static inline void ufs_wr(uint32_t off, uint32_t v) { wr32(UFS_BASE + off, v); }

static int ufs_fail(const char *what, uint32_t st)
{
	ufs_last.what = what;
	ufs_last.status = st;
	return 0;
}

static struct ufs_smc_ret ufs_smc(uint64_t fn, uint64_t a1, uint64_t a2, uint64_t a3)
{
	register uint64_t x0 __asm__("x0") = fn;
	register uint64_t x1 __asm__("x1") = a1;
	register uint64_t x2 __asm__("x2") = a2;
	register uint64_t x3 __asm__("x3") = a3;
	register uint64_t x4 __asm__("x4") = 0;
	register uint64_t x5 __asm__("x5") = 0;
	register uint64_t x6 __asm__("x6") = 0;
	__asm__ volatile("smc #0"
	                 : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
	                 : "r"(x4), "r"(x5), "r"(x6)
	                 : "memory");
	struct ufs_smc_ret r = { x0, x1, x2, x3 };
	return r;
}

static void ufs_zero32(uint64_t pa, uint32_t bytes)
{
	volatile uint32_t *p = (volatile uint32_t *)pa;
	for (uint32_t i = 0; i < bytes / 4u; i++) {
		p[i] = 0;
	}
}

static void ufs_copy_bytes(void *dst, const void *src, uint32_t n)
{
	volatile uint8_t *d = (volatile uint8_t *)dst;
	const volatile uint8_t *s = (const volatile uint8_t *)src;
	for (uint32_t i = 0; i < n; i++) {
		d[i] = s[i];
	}
}

static int ufs_uic_cmd4(uint32_t cmd, uint32_t arg1, uint32_t arg2, uint32_t arg3,
                        uint32_t *out_res, uint32_t *out_is)
{
	uint32_t hcs = ufs_rd(UFS_HCS);
	if ((hcs & UFS_HCS_UICRDY) == 0) {
		if (out_res) *out_res = 0xffu;
		if (out_is) *out_is = 0xffffffffu;
		return 0;
	}

	uint32_t mask = UFS_IS_UIC_CMD_COMPL | UFS_IS_UIC_LINK_START | UFS_IS_UIC_HIBER_EXIT;
	uint32_t stale = ufs_rd(UFS_IS) & mask;
	if (stale) {
		ufs_wr(UFS_IS, stale);
	}
	ufs_wr(UFS_UIC_ARG1, arg1);
	ufs_wr(UFS_UIC_ARG2, arg2);
	ufs_wr(UFS_UIC_ARG3, arg3);
	__asm__ volatile("dsb sy" ::: "memory");
	ufs_wr(UFS_UIC_COMMAND, cmd);
	__asm__ volatile("dsb sy" ::: "memory");

	uint64_t deadline = dbg_ticks() + dbg_freq() / 2u; /* 500 ms */
	uint32_t is = 0;
	while (dbg_ticks() < deadline) {
		is = ufs_rd(UFS_IS);
		if (is & mask) {
			break;
		}
	}
	uint32_t res = ufs_rd(UFS_UIC_ARG2) & 0xffu;
	if (is & mask) {
		ufs_wr(UFS_IS, is & mask);
		__asm__ volatile("dsb sy" ::: "memory");
	}
	if (out_res) *out_res = res;
	if (out_is) *out_is = is;
	return ((is & mask) != 0) && (res == 0);
}

static int ufs_dme_set(uint32_t attr, uint32_t val)
{
	return ufs_uic_cmd4(UFS_CMD_DME_SET, attr << 16, 0, val, 0, 0);
}

static int ufs_dme_get(uint32_t attr, uint32_t *val)
{
	int ok = ufs_uic_cmd4(UFS_CMD_DME_GET, attr << 16, 0, 0, 0, 0);
	if (val) *val = ufs_rd(UFS_UIC_ARG3);
	return ok;
}

static int ufs_dme_peer_get(uint32_t attr, uint32_t *val)
{
	int ok = ufs_uic_cmd4(UFS_CMD_DME_PEER_GET, attr << 16, 0, 0, 0, 0);
	if (val) *val = ufs_rd(UFS_UIC_ARG3);
	return ok;
}

static int ufs_hs_negotiate(void)
{
	uint32_t grx = 0, gtx = 0, lrx = 0, ltx = 0;

	ufs_diag_hs_ok = 0;
	ufs_diag_hs_upmcrs = 0;
	if (!ufs_dme_get(UFS_PA_MAXRXHSGEAR, &grx) || grx == 0) {
		return 0;
	}
	if (!ufs_dme_peer_get(UFS_PA_MAXRXHSGEAR, &gtx) || gtx == 0) {
		return 0;
	}
	ufs_dme_get(UFS_PA_CONNECTEDRXDATALANES, &lrx);
	ufs_dme_get(UFS_PA_CONNECTEDTXDATALANES, &ltx);
	ufs_diag_hs_rx = grx;
	ufs_diag_hs_tx = gtx;
	ufs_diag_hs_lrx = lrx;
	ufs_diag_hs_ltx = ltx;
	if (lrx == 0 || ltx == 0) {
		return 0;
	}

	ufs_dme_set(UFS_PA_RXGEAR, grx);
	ufs_dme_set(UFS_PA_ACTIVERXDATALANES, lrx);
	ufs_dme_set(UFS_PA_RXTERMINATION, 1u);
	ufs_dme_set(UFS_PA_TXGEAR, gtx);
	ufs_dme_set(UFS_PA_ACTIVETXDATALANES, ltx);
	ufs_dme_set(UFS_PA_TXTERMINATION, 1u);
	ufs_dme_set(UFS_PA_HSSERIES, UFS_HS_MODE_A);

	for (uint32_t i = 0; i < 6u; i++) {
		ufs_dme_set(UFS_PA_PWRMODEUSERDATA0 + i, 0u);
	}
	ufs_dme_set(UFS_DL_FC0_TIMEOUT, 8191u);
	ufs_dme_set(UFS_DL_TC0_TIMEOUT, 65535u);
	ufs_dme_set(UFS_DL_AFC0_TIMEOUT, 32767u);

	/* Clear stale power-mode bit if present, then commit PA_PWRMODE = FAST/FAST (0x11) */
	uint32_t stale = ufs_rd(UFS_IS) & (UFS_IS_UIC_CMD_COMPL | UFS_IS_UIC_POWER_MODE);
	if (stale) {
		ufs_wr(UFS_IS, stale);
	}
	ufs_wr(UFS_UIC_ARG1, UFS_PA_PWRMODE << 16);
	ufs_wr(UFS_UIC_ARG2, 0);
	ufs_wr(UFS_UIC_ARG3, (UFS_FAST_MODE << 4) | UFS_FAST_MODE);
	__asm__ volatile("dsb sy" ::: "memory");
	ufs_wr(UFS_UIC_COMMAND, UFS_CMD_DME_SET);
	__asm__ volatile("dsb sy" ::: "memory");

	uint64_t dl = dbg_ticks() + dbg_freq() / 10u; /* 100 ms */
	while (dbg_ticks() < dl) {
		if (ufs_rd(UFS_IS) & UFS_IS_UIC_CMD_COMPL) {
			ufs_wr(UFS_IS, UFS_IS_UIC_CMD_COMPL);
			break;
		}
	}
	dl = dbg_ticks() + dbg_freq() / 10u;
	while (dbg_ticks() < dl) {
		if (ufs_rd(UFS_IS) & UFS_IS_UIC_POWER_MODE) {
			ufs_wr(UFS_IS, UFS_IS_UIC_POWER_MODE);
			break;
		}
	}
	uint32_t upmcrs = (ufs_rd(UFS_HCS) >> UFS_UPMCRS_SHIFT) & UFS_UPMCRS_MASK;
	ufs_diag_hs_upmcrs = upmcrs;
	ufs_diag_hs_ok = (upmcrs == UFS_PWR_LOCAL);
	return (int)ufs_diag_hs_ok;
}

static int ufs_exec_slot0(const uint8_t upiu[32], uint32_t dw0, uint64_t data_pa,
                          uint32_t bytes, uint8_t *scsi_st_out, uint8_t *resp_out)
{
	volatile uint32_t *utrd = (volatile uint32_t *)ufs_utrl_pa;
	uint32_t prds = 0;

	/* Only start UTRLRSR if stopped (never rewrite 1 when already running) */
	if ((ufs_rd(UFS_UTRLRSR) & 1u) == 0) {
		ufs_wr(UFS_UTRLRSR, 1u);
		__asm__ volatile("dsb sy" ::: "memory");
	}

	ufs_copy_bytes((void *)(UFS_UCD_PA + UCD_UPIU), upiu, 32u);
	ufs_zero32(UFS_UCD_PA + UCD_UPIU + 32u, UCD_PRDT - 32u);

	for (uint32_t at = 0; at < bytes; at += UFS_PRD_MAX, prds++) {
		volatile uint32_t *prd = (volatile uint32_t *)(UFS_UCD_PA + UCD_PRDT + 16u * prds);
		uint64_t pa = data_pa + at;
		uint32_t len = (bytes - at < UFS_PRD_MAX) ? (bytes - at) : UFS_PRD_MAX;
		prd[0] = (uint32_t)pa;
		prd[1] = (uint32_t)(pa >> 32);
		prd[2] = 0;
		prd[3] = len - 1u;
	}

	utrd[0] = dw0 | UTRD_INT;
	utrd[1] = 0;
	utrd[2] = OCS_INVALID;
	utrd[3] = 0;
	utrd[4] = (uint32_t)UFS_UCD_PA;
	utrd[5] = (uint32_t)(UFS_UCD_PA >> 32);
	utrd[6] = ((UCD_RESPONSE / 4u) << 16) | (UCD_RESPONSE / 4u);
	utrd[7] = ((UCD_PRDT / 4u) << 16) | prds;
	__asm__ volatile("dsb sy" ::: "memory");

	/* Ring slot 0 doorbell without touching UFS_IS */
	ufs_wr(UFS_UTRLDBR, 1u);
	uint64_t deadline = dbg_ticks() + dbg_freq() * 5u;
	while (ufs_rd(UFS_UTRLDBR) & 1u) {
		if (dbg_ticks() >= deadline) {
			return ufs_fail("UTRLDBR timeout", ufs_rd(UFS_IS));
		}
	}
	__asm__ volatile("dsb sy" ::: "memory");

	uint32_t ocs = utrd[2] & 0xffu;
	if (ocs != OCS_SUCCESS) {
		return ufs_fail("UTRD OCS error", ocs);
	}
	const volatile uint8_t *resp = (const volatile uint8_t *)(UFS_UCD_PA + UCD_RESPONSE);
	ufs_copy_bytes(ufs_diag_last_resp, (const void *)resp, 48u);
	if (resp_out) {
		ufs_copy_bytes(resp_out, (const void *)resp, 32u);
	}
	uint8_t expect = UPIU_RESPONSE;
	if (upiu[0] == UPIU_NOP_OUT) expect = UPIU_NOP_IN;
	else if (upiu[0] == UPIU_QUERY_REQ) expect = UPIU_QUERY_RESP;
	if (resp[0] != expect) {
		return ufs_fail("unexpected response UPIU", resp[0]);
	}
	if (resp[6] != 0) {
		return ufs_fail("UPIU target response error", resp[6]);
	}
	if (scsi_st_out) {
		*scsi_st_out = resp[7];
	}
	return 1;
}

static int ufs_nop_out_raw(void)
{
	uint8_t upiu[32];
	for (int attempt = 0; attempt < 5; attempt++) {
		for (int i = 0; i < 32; i++) upiu[i] = 0;
		upiu[0] = UPIU_NOP_OUT;
		if (ufs_exec_slot0(upiu, UTRD_CT_UFS | UTRD_DD_NONE, 0, 0, 0, 0)) {
			return 1;
		}
		dbg_delay_ms(10);
	}
	return 0;
}

static int ufs_query_flag(uint8_t opcode, uint8_t idn, uint32_t *val)
{
	uint8_t upiu[32], resp[32];
	for (int i = 0; i < 32; i++) upiu[i] = 0;
	upiu[0] = UPIU_QUERY_REQ;
	upiu[5] = (opcode == UPIU_QUERY_READ_FLAG) ? UPIU_QUERY_FUNC_READ : UPIU_QUERY_FUNC_WRITE;
	upiu[12] = opcode;
	upiu[13] = idn;
	if (!ufs_exec_slot0(upiu, UTRD_CT_UFS | UTRD_DD_NONE, 0, 0, 0, resp)) {
		return 0;
	}
	if (val) {
		*val = ((uint32_t)resp[20] << 24) | ((uint32_t)resp[21] << 16) |
		       ((uint32_t)resp[22] << 8) | (uint32_t)resp[23];
	}
	return 1;
}

static int ufs_fdevice_init(void)
{
	uint32_t v = 0xffffffffu;
	if (ufs_query_flag(UPIU_QUERY_READ_FLAG, QUERY_FLAG_FDEVICEINIT, &v)) {
		ufs_diag_fdev_before = v;
	}
	if (!ufs_query_flag(UPIU_QUERY_SET_FLAG, QUERY_FLAG_FDEVICEINIT, &v)) {
		return 0;
	}
	ufs_diag_fdev_set_r23 = v;
	dbg_delay_ms(5);
	for (uint32_t t = 0; t < 200u; t++) {
		uint32_t flag = 1;
		if (!ufs_query_flag(UPIU_QUERY_READ_FLAG, QUERY_FLAG_FDEVICEINIT, &flag)) {
			return 0;
		}
		ufs_diag_fdev_tries = t + 1u;
		ufs_diag_fdev_after = flag;
		if (flag == 0) {
			return 1;
		}
		dbg_delay_ms(5);
	}
	return ufs_fail("fDeviceInit timeout", 1u);
}

static int ufs_tur_raw(uint8_t lun, uint8_t *last_scsi)
{
	uint8_t upiu[32];
	uint8_t st = 0xffu;

	for (int attempt = 0; attempt < 8; attempt++) {
		for (int i = 0; i < 32; i++) upiu[i] = 0;
		upiu[0] = UPIU_COMMAND;
		upiu[2] = lun;
		upiu[16] = 0x00; /* SCSI TEST UNIT READY */
		if (ufs_exec_slot0(upiu, UTRD_CT_UFS | UTRD_DD_NONE, 0, 0, &st, 0)) {
			if (last_scsi) {
				*last_scsi = st;
			}
			if ((st & 0x3fu) == 0) {
				return 1;
			}
		}
		dbg_delay_ms(20);
	}
	return ufs_fail("TUR non-zero SCSI status", st);
}

static int ufs_init(void)
{
	if (ufs_ready) {
		return 1;
	}

	/* 1. Power domain + refclk via MediaTek TFA SiP SMC */
	ufs_diag_mtcmos0 = (uint32_t)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_MTCMOS_CTRL, 0, 0).a0;
	ufs_diag_mtcmos1 = (uint32_t)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_MTCMOS_CTRL, 1, 0).a0;
	__asm__ volatile("dsb sy" ::: "memory");

	ufs_wr(UFS_MTK_XOUFS_CTRL, ufs_rd(UFS_MTK_XOUFS_CTRL) | UFS_MTK_XOUFS_CLKCG);
	__asm__ volatile("dsb sy" ::: "memory");

	ufs_diag_ref_pre = (uint32_t)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_REF_CLK_NOTIFY, 1, UFS_SIP_PRE_CHANGE).a0;
	ufs_wr(UFS_MTK_REFCLK_CTRL, UFS_MTK_REFCLK_REQ);
	for (uint32_t n = 0; n < 20000u; n++) {
		if (ufs_rd(UFS_MTK_REFCLK_CTRL) & UFS_MTK_REFCLK_ACK) {
			break;
		}
	}
	ufs_diag_ref_post = (uint32_t)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_REF_CLK_NOTIFY, 1, UFS_SIP_POST_CHANGE).a0;

	/* 2. Wake peer UFS device: VA09 -> device power -> RST_n pulse */
	ufs_diag_va09 = (uint32_t)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_VA09_PWR_CTRL, 1, 0).a0;
	dbg_delay_us(200);
	ufs_diag_devpwr = (uint32_t)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_DEVICE_PWR_CTRL, 1, 0).a0;
	ufs_diag_rst_lo = (uint32_t)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_DEVICE_RESET, 0, 0).a0;
	dbg_delay_us(10);
	ufs_diag_rst_hi = (uint32_t)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_DEVICE_RESET, 1, 0).a0;
	dbg_delay_ms(15);

	/* 3. Ensure HCE=1 */
	if ((ufs_rd(UFS_HCE) & 1u) == 0) {
		ufs_wr(UFS_HCE, ufs_rd(UFS_HCE) | 1u);
		__asm__ volatile("dsb sy" ::: "memory");
		dbg_delay_ms(1);
		uint64_t dl = dbg_ticks() + dbg_freq();
		while ((ufs_rd(UFS_HCE) & 1u) == 0 && dbg_ticks() < dl) {
		}
	}
	if ((ufs_rd(UFS_HCE) & 1u) == 0) {
		return ufs_fail("HCE did not enable", ufs_rd(UFS_HCE));
	}

	/* 4. Rebuild UniPro link after peer RST_n pulse */
	ufs_diag_reset_ok = (uint32_t)ufs_uic_cmd4(UFS_CMD_DME_RESET, 0, 0, 0, 0, 0);
	ufs_diag_enable_ok = (uint32_t)ufs_uic_cmd4(UFS_CMD_DME_ENABLE, 0, 0, 0, 0, 0);
	ufs_diag_link_ok = (uint32_t)ufs_uic_cmd4(UFS_CMD_DME_LINK_STARTUP, 0, 0, 0,
	                                          &ufs_diag_link_res, &ufs_diag_link_is);
	(void)ufs_rd(UFS_UIC_ERR_PHY); /* retire LINERESET indication */

	ufs_diag_hcs_post = ufs_rd(UFS_HCS);
	ufs_diag_rsr_post = ufs_rd(UFS_UTRLRSR);

	/* 5. Inherit LK's live UTRLBA directly */
	uint32_t lo = ufs_rd(UFS_UTRLBA);
	uint32_t hi = ufs_rd(UFS_UTRLBAU);
	ufs_utrl_pa = ((uint64_t)hi << 32) | lo;
	ufs_saved_utrlba = lo;
	ufs_saved_ahit = ufs_rd(UFS_AHIT);
	if (ufs_utrl_pa < 0x40000000ULL || (ufs_utrl_pa & 0x3ffULL) != 0) {
		return ufs_fail("invalid LK UTRLBA", lo);
	}

	const volatile uint32_t *slot0 = (const volatile uint32_t *)ufs_utrl_pa;
	for (int i = 0; i < 8; i++) {
		ufs_saved_slot0[i] = slot0[i];
	}
	ufs_zero32(UFS_UCD_PA, 2048u);
	__asm__ volatile("dsb sy" ::: "memory");

	ufs_ready = 1;

	/* 6. Linux order: NOP OUT -> fDeviceInit -> HS gear negotiation */
	if (!ufs_nop_out_raw()) {
		ufs_ready = 0;
		return 0;
	}
	if (!ufs_fdevice_init()) {
		ufs_ready = 0;
		return 0;
	}
	(void)ufs_hs_negotiate();
	/* Clear post-reset UNIT ATTENTION on LUN 2 before first READ(10) */
	if (!ufs_tur_raw(UFS_LUN, 0)) {
		ufs_ready = 0;
		return 0;
	}
	return 1;
}

static void ufs_restore(void)
{
	if (ufs_utrl_pa < 0x40000000ULL) {
		return;
	}
	volatile uint32_t *slot0 = (volatile uint32_t *)ufs_utrl_pa;
	for (int i = 0; i < 8; i++) {
		slot0[i] = ufs_saved_slot0[i];
	}
	__asm__ volatile("dsb sy" ::: "memory");
	ufs_ready = 0;
}

static int __attribute__((unused)) ufs_nop_out(void)
{
	if (!ufs_init()) {
		return 0;
	}
	return ufs_nop_out_raw();
}

static int __attribute__((unused)) ufs_tur(uint8_t lun, uint8_t *last_scsi)
{
	if (!ufs_init()) {
		return 0;
	}
	return ufs_tur_raw(lun, last_scsi);
}

/* Read `count` 4096-byte UFS logical blocks from `lun` starting at `lba4k` into `dst`. */
static int ufs_read_blocks(uint8_t lun, uint32_t lba4k, uint32_t count, void *dst)
{
	uint8_t *d = (uint8_t *)dst;

	if (!ufs_init()) {
		return 0;
	}
	while (count > 0) {
		int direct = (((uint64_t)(uintptr_t)d & 63ULL) == 0);
		uint32_t max_blk = direct ? (UFS_MAX_XFER / UFS_BLOCK) : (UFS_BOUNCE_SIZE / UFS_BLOCK);
		uint32_t n = count < max_blk ? count : max_blk;
		uint32_t bytes = n * UFS_BLOCK;
		uint64_t dma_pa = direct ? (uint64_t)(uintptr_t)d : UFS_BOUNCE_PA;
		uint8_t upiu[32];
		uint8_t st = 0;

		for (int i = 0; i < 32; i++) upiu[i] = 0;
		upiu[0] = UPIU_COMMAND;
		upiu[1] = UPIU_FLAG_READ;
		upiu[2] = lun;
		upiu[12] = (uint8_t)(bytes >> 24);
		upiu[13] = (uint8_t)(bytes >> 16);
		upiu[14] = (uint8_t)(bytes >> 8);
		upiu[15] = (uint8_t)bytes;
		upiu[16] = 0x28; /* SCSI READ(10) — strictly read-only */
		upiu[18] = (uint8_t)(lba4k >> 24);
		upiu[19] = (uint8_t)(lba4k >> 16);
		upiu[20] = (uint8_t)(lba4k >> 8);
		upiu[21] = (uint8_t)lba4k;
		upiu[23] = (uint8_t)(n >> 8);
		upiu[24] = (uint8_t)n;

		if (!ufs_exec_slot0(upiu, UTRD_CT_UFS | UTRD_DD_IN, dma_pa, bytes, &st, 0)) {
			return 0;
		}
		if ((st & 0x3fu) != 0) {
			return ufs_fail("READ(10) SCSI status", st);
		}
		if (!direct) {
			ufs_copy_bytes(d, (const void *)UFS_BOUNCE_PA, bytes);
		}
		d += bytes;
		lba4k += n;
		count -= n;
	}
	return 1;
}

#endif /* MTK_UFS_H */
