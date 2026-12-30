/*
 * UFSHCI (JESD223) kernel block driver for MediaTek UFS boards (MT6789 / tanzanite).
 *
 * Mounts the board's [loader] system_partition ("xnusys", holding system.apfs) directly from UFS
 * when boot-arg emmc_root=1 is present on a board listing "ufs-ufshci", instead of copying 2.36 GB
 * into DRAM as md0. Dispatched from mtk_emmc_root() / mtk_emmc_devfs() in bsd/dev/mtk_emmc.c.
 *
 * Partition split & write safety fence:
 *   - Minor 0 (/dev/ufs0, /dev/rufs0, /dev/emmc0): the read-only APFS container image
 *     [ufs_lba4k .. ufs_apfs_end_4k). Permanently read-only (FWRITE/writes refused with EROFS,
 *     DKIOCISWRITABLE reports 0) so system.apfs can never be corrupted.
 *   - Minor 1 (/dev/ufs0s1, /dev/rufs0s1, /dev/rufs_darwin): the unused tail inside
 *     system_partition starting at a 1 MiB safety margin past system.apfs up to GPT last_lba.
 *     Writable ONLY when boot-arg ufs_write=1 is set. ufs_write_4k() enforces LUN 2 and
 *     strict [ufs_data_lba4k .. ufs_part_last_4k] bounds before issuing SCSI WRITE(10).
 *
 * Ported from loader/ufs.h (verified at HS-G3 2-lane / 872 MiB/s on tanzanite) with XNU EL1
 * virtual memory, scatter-gather PRDT over a 256 KiB wired bounce buffer, and explicit ARM64
 * D-cache clean/invalidate (FlushPoC_DcacheRegion) around every DMA transfer.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/buf.h>
#include <sys/conf.h>
#include <sys/disk.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/mtk_emmc.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <vm/vm_kern.h>
#include "hakios_board.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);
extern void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);

#define UFS_PHYS                ((vm_offset_t)hakios_board()->blocks.ufshci)
#define UFS_PART                (hakios_board()->system_partition)
#define UFS_LUN                 2u              /* /dev/block/sdc: GPT + userdata + xnusys */
#define UFS_BLOCK               4096u           /* UFS logical block size */
#define UFS_BOUNCE_SIZE         (256u << 10)    /* 256 KiB DMA bounce buffer (64 x 4 KiB blocks) */
#define UFS_MAX_BLOCKS_512      (UFS_BOUNCE_SIZE / 512u)
#define UFS_MAX_PRDS            64u             /* UCD_PRDT holds 1024 B = 64 x 16 B descriptors */
#define UFS_DATA_MARGIN_4K      256u            /* 1 MiB guard between APFS containers and writable tail */

/* UFSHCI registers (JESD223) */
#define UFS_CAP                 0x00u
#define UFS_VER                 0x08u
#define UFS_IS                  0x20u
#define UFS_HCS                 0x30u
#define UFS_HCE                 0x34u
#define UFS_UIC_ERR_PHY         0x38u
#define UFS_UTRLBA              0x50u
#define UFS_UTRLBAU             0x54u
#define UFS_UTRLDBR             0x58u
#define UFS_UTRLRSR             0x60u
#define UFS_UIC_COMMAND         0x90u
#define UFS_UIC_ARG1            0x94u
#define UFS_UIC_ARG2            0x98u
#define UFS_UIC_ARG3            0x9cu

/* MediaTek vendor registers */
#define UFS_MTK_XOUFS_CTRL      0x140u
#define UFS_MTK_XOUFS_CLKCG     (1u << 7)
#define UFS_MTK_REFCLK_CTRL     0x144u
#define UFS_MTK_REFCLK_REQ      (1u << 0)
#define UFS_MTK_REFCLK_ACK      (1u << 1)

/* HCS / IS bits */
#define UFS_HCS_DP              (1u << 0)
#define UFS_HCS_UTRLRDY         (1u << 1)
#define UFS_HCS_UICRDY          (1u << 3)
#define UFS_UPMCRS_SHIFT        8u
#define UFS_UPMCRS_MASK         0x7u
#define UFS_PWR_LOCAL           1u

#define UFS_IS_UIC_POWER_MODE   (1u << 4)
#define UFS_IS_UIC_HIBER_EXIT   (1u << 5)
#define UFS_IS_UIC_LINK_START   (1u << 8)
#define UFS_IS_UIC_CMD_COMPL    (1u << 10)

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

#define UFS_FAST_MODE           1u
#define UFS_HS_MODE_A           1u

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
#define UTRD_CT_UFS             (1u << 28)
#define UTRD_DD_NONE            (0u << 25)
#define UTRD_DD_OUT             (1u << 25)      /* System memory -> Target (SCSI WRITE) */
#define UTRD_DD_IN              (2u << 25)      /* Target -> System memory (SCSI READ) */
#define UTRD_DD_MASK            (3u << 25)
#define UTRD_INT                (1u << 24)
#define OCS_SUCCESS             0x0u
#define OCS_INVALID             0xfu

/* UCD layout (2048 bytes inside one 16 KiB page) */
#define UCD_UPIU                0u
#define UCD_RESPONSE            512u
#define UCD_PRDT                1024u
#define UCD_SIZE                2048u

#define UPIU_NOP_OUT            0x00u
#define UPIU_COMMAND            0x01u
#define UPIU_QUERY_REQ          0x16u
#define UPIU_NOP_IN             0x20u
#define UPIU_RESPONSE           0x21u
#define UPIU_QUERY_RESP         0x36u
#define UPIU_FLAG_READ          0x40u
#define UPIU_FLAG_WRITE         0x20u

#define UPIU_QUERY_FUNC_READ    0x01u
#define UPIU_QUERY_FUNC_WRITE   0x81u
#define UPIU_QUERY_READ_FLAG    0x05u
#define UPIU_QUERY_SET_FLAG     0x06u
#define QUERY_FLAG_FDEVICEINIT  0x01u

static vm_offset_t ufs_regs;
static volatile uint32_t *ufs_utrd;     /* slot 0 of inherited LK UTRL (mapped uncached IO) */
static vm_offset_t ufs_ucd_va;          /* wired 16 KiB page for UCD */
static uint64_t ufs_ucd_pa;
static vm_offset_t ufs_bounce_va;       /* wired 256 KiB DMA bounce buffer */

static uint64_t ufs_lba4k;              /* first 4 KiB LBA of system_partition on LUN 2 */
static uint64_t ufs_part_last_4k;       /* inclusive last 4 KiB LBA of system_partition on LUN 2 */
static uint64_t ufs_blocks_512;         /* APFS container image length in 512-byte sectors (minor 0, RO) */
static uint64_t ufs_data_lba4k;         /* first 4 KiB LBA of writable tail inside system_partition (minor 1) */
static uint64_t ufs_data_blocks_512;    /* writable tail length in 512-byte sectors (minor 1) */
static int ufs_bmajor = -1, ufs_cmajor = -1;
static uint32_t ufs_hs_rx, ufs_hs_tx, ufs_hs_lrx, ufs_hs_ltx, ufs_hs_ok;

/* boot-arg ufs_write=1: enable SCSI WRITE(10) on the unused tail of system_partition (/dev/ufs0s1, /dev/rufs_darwin) */
static uint32_t ufs_write_enabled;
/* boot-arg ufs_write_test=1: run non-destructive 4 MB write + sync + readback self-test on the tail of system_partition */
static uint32_t ufs_write_test;

static const char *ufs_failed;
static uint32_t ufs_failed_status;
static uint64_t ufs_reads, ufs_read_bytes, ufs_writes, ufs_write_bytes, ufs_syncs, ufs_errors;

#define VAR_SAVE_NONE           0
#define VAR_SAVE_IDLE           1
#define VAR_SAVE_WANTED         2
#define VAR_SAVE_DONE           3
static int ufs_var_busy;
static int ufs_var_save;

static LCK_GRP_DECLARE(ufs_lck_grp, "hakios-ufs");
static LCK_MTX_DECLARE(ufs_lock, &ufs_lck_grp);
static LCK_MTX_DECLARE(ufs_var_lock, &ufs_lck_grp);

static inline uint32_t
ufs_rd(uint32_t reg)
{
	return *(volatile uint32_t *)(ufs_regs + reg);
}

static inline void
ufs_wr(uint32_t reg, uint32_t val)
{
	*(volatile uint32_t *)(ufs_regs + reg) = val;
}

static bool
ufs_fail(const char *what, uint32_t status)
{
	ufs_failed = what;
	ufs_failed_status = status;
	return false;
}

static uint64_t
ufs_deadline_ms(uint64_t ms)
{
	uint64_t ticks;

	nanoseconds_to_absolutetime(ms * NSEC_PER_MSEC, &ticks);
	return mach_absolute_time() + ticks;
}

static uint64_t
ufs_smc(uint64_t fn, uint64_t a1, uint64_t a2, uint64_t a3)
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
	return x0;
}

static bool
ufs_uic_cmd(uint32_t cmd, uint32_t arg1, uint32_t arg2, uint32_t arg3, uint32_t *out_res)
{
	uint32_t mask = UFS_IS_UIC_CMD_COMPL | UFS_IS_UIC_LINK_START | UFS_IS_UIC_HIBER_EXIT;
	uint32_t stale, is = 0, res;
	uint64_t dl;

	if ((ufs_rd(UFS_HCS) & UFS_HCS_UICRDY) == 0) {
		if (out_res) {
			*out_res = 0xffu;
		}
		return false;
	}
	stale = ufs_rd(UFS_IS) & mask;
	if (stale) {
		ufs_wr(UFS_IS, stale);
	}
	ufs_wr(UFS_UIC_ARG1, arg1);
	ufs_wr(UFS_UIC_ARG2, arg2);
	ufs_wr(UFS_UIC_ARG3, arg3);
	__asm__ volatile("dsb sy" ::: "memory");
	ufs_wr(UFS_UIC_COMMAND, cmd);
	__asm__ volatile("dsb sy" ::: "memory");

	dl = ufs_deadline_ms(500);
	while (mach_absolute_time() < dl) {
		is = ufs_rd(UFS_IS);
		if (is & mask) {
			break;
		}
	}
	res = ufs_rd(UFS_UIC_ARG2) & 0xffu;
	if (is & mask) {
		ufs_wr(UFS_IS, is & mask);
		__asm__ volatile("dsb sy" ::: "memory");
	}
	if (out_res) {
		*out_res = res;
	}
	return ((is & mask) != 0) && (res == 0);
}

static bool
ufs_dme_set(uint32_t attr, uint32_t val)
{
	return ufs_uic_cmd(UFS_CMD_DME_SET, attr << 16, 0, val, NULL);
}

static bool
ufs_dme_get(uint32_t attr, uint32_t *val)
{
	bool ok = ufs_uic_cmd(UFS_CMD_DME_GET, attr << 16, 0, 0, NULL);

	if (val) {
		*val = ufs_rd(UFS_UIC_ARG3);
	}
	return ok;
}

static bool
ufs_dme_peer_get(uint32_t attr, uint32_t *val)
{
	bool ok = ufs_uic_cmd(UFS_CMD_DME_PEER_GET, attr << 16, 0, 0, NULL);

	if (val) {
		*val = ufs_rd(UFS_UIC_ARG3);
	}
	return ok;
}

static bool
ufs_hs_negotiate(void)
{
	uint32_t grx = 0, gtx = 0, lrx = 0, ltx = 0, stale, upmcrs;
	uint64_t dl;

	ufs_hs_ok = 0;
	if (!ufs_dme_get(UFS_PA_MAXRXHSGEAR, &grx) || grx == 0) {
		return false;
	}
	if (!ufs_dme_peer_get(UFS_PA_MAXRXHSGEAR, &gtx) || gtx == 0) {
		return false;
	}
	ufs_dme_get(UFS_PA_CONNECTEDRXDATALANES, &lrx);
	ufs_dme_get(UFS_PA_CONNECTEDTXDATALANES, &ltx);
	ufs_hs_rx = grx;
	ufs_hs_tx = gtx;
	ufs_hs_lrx = lrx;
	ufs_hs_ltx = ltx;
	if (lrx == 0 || ltx == 0) {
		return false;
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

	stale = ufs_rd(UFS_IS) & (UFS_IS_UIC_CMD_COMPL | UFS_IS_UIC_POWER_MODE);
	if (stale) {
		ufs_wr(UFS_IS, stale);
	}
	ufs_wr(UFS_UIC_ARG1, UFS_PA_PWRMODE << 16);
	ufs_wr(UFS_UIC_ARG2, 0);
	ufs_wr(UFS_UIC_ARG3, (UFS_FAST_MODE << 4) | UFS_FAST_MODE);
	__asm__ volatile("dsb sy" ::: "memory");
	ufs_wr(UFS_UIC_COMMAND, UFS_CMD_DME_SET);
	__asm__ volatile("dsb sy" ::: "memory");

	dl = ufs_deadline_ms(100);
	while (mach_absolute_time() < dl) {
		if (ufs_rd(UFS_IS) & UFS_IS_UIC_CMD_COMPL) {
			ufs_wr(UFS_IS, UFS_IS_UIC_CMD_COMPL);
			break;
		}
	}
	dl = ufs_deadline_ms(100);
	while (mach_absolute_time() < dl) {
		if (ufs_rd(UFS_IS) & UFS_IS_UIC_POWER_MODE) {
			ufs_wr(UFS_IS, UFS_IS_UIC_POWER_MODE);
			break;
		}
	}
	upmcrs = (ufs_rd(UFS_HCS) >> UFS_UPMCRS_SHIFT) & UFS_UPMCRS_MASK;
	ufs_hs_ok = (upmcrs == UFS_PWR_LOCAL);
	return ufs_hs_ok != 0;
}

/*
 * Execute one UPIU on UTRL slot 0. When bytes > 0, builds a scatter-gather PRDT over
 * ufs_bounce_va (up to UFS_BOUNCE_SIZE bytes, one PRD entry per physical page).
 */
static bool
ufs_exec_slot0(const uint8_t upiu[32], uint32_t dw0, uint32_t bytes, uint8_t *scsi_st_out, uint8_t *resp_out)
{
	uint8_t *ucd = (uint8_t *)ufs_ucd_va;
	uint32_t prds = 0, ocs;
	uint64_t dl;
	uint8_t expect;
	const uint8_t *resp;

	if (bytes > UFS_BOUNCE_SIZE) {
		return ufs_fail("transfer too large", bytes);
	}
	if ((ufs_rd(UFS_UTRLRSR) & 1u) == 0) {
		ufs_wr(UFS_UTRLRSR, 1u);
		__asm__ volatile("dsb sy" ::: "memory");
	}

	memcpy(ucd + UCD_UPIU, upiu, 32u);
	bzero(ucd + UCD_UPIU + 32u, UCD_PRDT - 32u);

	for (uint32_t off = 0; off < bytes; ) {
		uint32_t *prd = (uint32_t *)(void *)(ucd + UCD_PRDT + 16u * prds);
		vm_offset_t va = ufs_bounce_va + off;
		uint32_t seg = (uint32_t)(PAGE_SIZE - (va & PAGE_MASK));
		uint64_t pa = kvtophys(va);

		if (seg > bytes - off) {
			seg = bytes - off;
		}
		if (prds >= UFS_MAX_PRDS || pa == 0) {
			return ufs_fail("PRDT overflow or unmapped page", prds);
		}
		prd[0] = (uint32_t)pa;
		prd[1] = (uint32_t)(pa >> 32);
		prd[2] = 0;
		prd[3] = seg - 1u;
		prds++;
		off += seg;
	}

	/* Push UCD (UPIU + PRDT) to DRAM and clean/invalidate response + bounce buffer before DMA */
	FlushPoC_DcacheRegion(ufs_ucd_va, UCD_SIZE);
	if (bytes > 0) {
		FlushPoC_DcacheRegion(ufs_bounce_va, bytes);
	}

	ufs_utrd[0] = dw0 | UTRD_INT;
	ufs_utrd[1] = 0;
	ufs_utrd[2] = OCS_INVALID;
	ufs_utrd[3] = 0;
	ufs_utrd[4] = (uint32_t)ufs_ucd_pa;
	ufs_utrd[5] = (uint32_t)(ufs_ucd_pa >> 32);
	ufs_utrd[6] = ((UCD_RESPONSE / 4u) << 16) | (UCD_RESPONSE / 4u);
	ufs_utrd[7] = ((UCD_PRDT / 4u) << 16) | prds;
	__asm__ volatile("dsb sy" ::: "memory");

	/* Ring slot 0 doorbell without touching UFS_IS */
	ufs_wr(UFS_UTRLDBR, 1u);
	__asm__ volatile("dsb sy" ::: "memory");

	dl = ufs_deadline_ms(5000);
	while (ufs_rd(UFS_UTRLDBR) & 1u) {
		if (mach_absolute_time() >= dl) {
			return ufs_fail("UTRLDBR timeout", ufs_rd(UFS_IS));
		}
	}
	__asm__ volatile("dsb sy" ::: "memory");

	ocs = ufs_utrd[2] & 0xffu;
	if (ocs != OCS_SUCCESS) {
		return ufs_fail("UTRD OCS error", ocs);
	}

	/* Invalidate response UPIU (and bounce buffer on READ) so CPU sees DMA-written bytes */
	FlushPoC_DcacheRegion(ufs_ucd_va + UCD_RESPONSE, 512u);
	if (bytes > 0 && (dw0 & UTRD_DD_MASK) == UTRD_DD_IN) {
		FlushPoC_DcacheRegion(ufs_bounce_va, bytes);
	}

	resp = ucd + UCD_RESPONSE;
	if (resp_out) {
		memcpy(resp_out, resp, 32u);
	}
	expect = UPIU_RESPONSE;
	if (upiu[0] == UPIU_NOP_OUT) {
		expect = UPIU_NOP_IN;
	} else if (upiu[0] == UPIU_QUERY_REQ) {
		expect = UPIU_QUERY_RESP;
	}
	if (resp[0] != expect) {
		return ufs_fail("unexpected response UPIU", resp[0]);
	}
	if (resp[6] != 0) {
		return ufs_fail("UPIU target response error", resp[6]);
	}
	if (expect == UPIU_RESPONSE && (resp[7] & 0x3fu) != 0) {
		uint16_t dseg = ((uint16_t)resp[10] << 8) | resp[11];

		if (dseg >= 18u) {
			/* JESD220 Response UPIU data segment: 2-byte sense length + fixed-format SCSI sense */
			printf("ufs: cmd %#x SCSI status %#x sense key=%#x asc=%#x ascq=%#x\n",
			    upiu[16], resp[7], resp[36] & 0x0fu, resp[46], resp[47]);
		}
	}
	if (scsi_st_out) {
		*scsi_st_out = resp[7];
	}
	return true;
}

static bool
ufs_nop_out(void)
{
	uint8_t upiu[32];

	for (int attempt = 0; attempt < 5; attempt++) {
		bzero(upiu, sizeof(upiu));
		upiu[0] = UPIU_NOP_OUT;
		if (ufs_exec_slot0(upiu, UTRD_CT_UFS | UTRD_DD_NONE, 0, NULL, NULL)) {
			return true;
		}
		delay(10 * 1000);
	}
	return false;
}

static bool
ufs_query_flag(uint8_t opcode, uint8_t idn, uint32_t *val)
{
	uint8_t upiu[32], resp[32];

	bzero(upiu, sizeof(upiu));
	upiu[0] = UPIU_QUERY_REQ;
	upiu[5] = (opcode == UPIU_QUERY_READ_FLAG) ? UPIU_QUERY_FUNC_READ : UPIU_QUERY_FUNC_WRITE;
	upiu[12] = opcode;
	upiu[13] = idn;
	if (!ufs_exec_slot0(upiu, UTRD_CT_UFS | UTRD_DD_NONE, 0, NULL, resp)) {
		return false;
	}
	if (val) {
		*val = ((uint32_t)resp[20] << 24) | ((uint32_t)resp[21] << 16) |
		       ((uint32_t)resp[22] << 8) | (uint32_t)resp[23];
	}
	return true;
}

static bool
ufs_fdevice_init(void)
{
	uint32_t v = 0;

	(void)ufs_query_flag(UPIU_QUERY_READ_FLAG, QUERY_FLAG_FDEVICEINIT, &v);
	if (!ufs_query_flag(UPIU_QUERY_SET_FLAG, QUERY_FLAG_FDEVICEINIT, &v)) {
		return false;
	}
	delay(5 * 1000);
	for (uint32_t t = 0; t < 200u; t++) {
		uint32_t flag = 1;

		if (!ufs_query_flag(UPIU_QUERY_READ_FLAG, QUERY_FLAG_FDEVICEINIT, &flag)) {
			return false;
		}
		if (flag == 0) {
			return true;
		}
		delay(5 * 1000);
	}
	return ufs_fail("fDeviceInit timeout", 1u);
}

static bool
ufs_tur(uint8_t lun)
{
	uint8_t upiu[32], st = 0xffu;

	for (int attempt = 0; attempt < 8; attempt++) {
		bzero(upiu, sizeof(upiu));
		upiu[0] = UPIU_COMMAND;
		upiu[2] = lun;
		upiu[16] = 0x00;        /* SCSI TEST UNIT READY */
		if (ufs_exec_slot0(upiu, UTRD_CT_UFS | UTRD_DD_NONE, 0, &st, NULL)) {
			if ((st & 0x3fu) == 0) {
				return true;
			}
		}
		delay(20 * 1000);
	}
	return ufs_fail("TUR non-zero SCSI status", st);
}

/* Read `count` 4096-byte UFS blocks starting at `lba4k` into ufs_bounce_va. */
static bool
ufs_read_4k(uint32_t lba4k, uint32_t count)
{
	uint8_t upiu[32], st = 0;
	uint32_t bytes = count * UFS_BLOCK;

	if (count == 0 || bytes > UFS_BOUNCE_SIZE) {
		return ufs_fail("invalid 4K read count", count);
	}
	bzero(upiu, sizeof(upiu));
	upiu[0] = UPIU_COMMAND;
	upiu[1] = UPIU_FLAG_READ;
	upiu[2] = UFS_LUN;
	upiu[12] = (uint8_t)(bytes >> 24);
	upiu[13] = (uint8_t)(bytes >> 16);
	upiu[14] = (uint8_t)(bytes >> 8);
	upiu[15] = (uint8_t)bytes;
	upiu[16] = 0x28;                /* SCSI READ(10) */
	upiu[18] = (uint8_t)(lba4k >> 24);
	upiu[19] = (uint8_t)(lba4k >> 16);
	upiu[20] = (uint8_t)(lba4k >> 8);
	upiu[21] = (uint8_t)lba4k;
	upiu[23] = (uint8_t)(count >> 8);
	upiu[24] = (uint8_t)count;

	if (!ufs_exec_slot0(upiu, UTRD_CT_UFS | UTRD_DD_IN, bytes, &st, NULL)) {
		return false;
	}
	if ((st & 0x3fu) != 0) {
		return ufs_fail("READ(10) SCSI status", st);
	}
	return true;
}

static bool
ufs_read_4k_retrying(uint32_t lba4k, uint32_t count)
{
	if (ufs_read_4k(lba4k, count)) {
		return true;
	}
	ufs_errors++;
	printf("ufs: reading %u 4K blocks at %u: %s (%#x); trying again\n",
	    count, lba4k, ufs_failed ? ufs_failed : "?", ufs_failed_status);
	(void)ufs_tur(UFS_LUN);
	return ufs_read_4k(lba4k, count);
}

/*
 * Write `count` 4096-byte UFS blocks starting at `lba4k` from ufs_bounce_va.
 * Strictly fenced to LUN 2 and the unused tail of system_partition ([ufs_data_lba4k .. ufs_part_last_4k]);
 * never touches system.apfs, GPT headers, or any other partition.
 */
static bool
ufs_write_4k(uint32_t lba4k, uint32_t count)
{
	uint8_t upiu[32], st = 0;
	uint32_t bytes = count * UFS_BLOCK;

	if (!ufs_write_enabled || ufs_data_lba4k == 0 || ufs_part_last_4k < ufs_data_lba4k) {
		return ufs_fail("writes disabled", 0);
	}
	if (count == 0 || bytes > UFS_BOUNCE_SIZE) {
		return ufs_fail("invalid 4K write count", count);
	}
	if ((uint64_t)lba4k < ufs_data_lba4k ||
	    (uint64_t)lba4k + (uint64_t)count > ufs_part_last_4k + 1ULL) {
		return ufs_fail("write outside system_partition data tail", lba4k);
	}

	bzero(upiu, sizeof(upiu));
	upiu[0] = UPIU_COMMAND;
	upiu[1] = UPIU_FLAG_WRITE;
	upiu[2] = UFS_LUN;
	upiu[12] = (uint8_t)(bytes >> 24);
	upiu[13] = (uint8_t)(bytes >> 16);
	upiu[14] = (uint8_t)(bytes >> 8);
	upiu[15] = (uint8_t)bytes;
	upiu[16] = 0x2a;                /* SCSI WRITE(10) */
	upiu[18] = (uint8_t)(lba4k >> 24);
	upiu[19] = (uint8_t)(lba4k >> 16);
	upiu[20] = (uint8_t)(lba4k >> 8);
	upiu[21] = (uint8_t)lba4k;
	upiu[23] = (uint8_t)(count >> 8);
	upiu[24] = (uint8_t)count;

	if (!ufs_exec_slot0(upiu, UTRD_CT_UFS | UTRD_DD_OUT, bytes, &st, NULL)) {
		return false;
	}
	if ((st & 0x3fu) != 0) {
		return ufs_fail("WRITE(10) SCSI status", st);
	}
	return true;
}

static bool
ufs_write_4k_retrying(uint32_t lba4k, uint32_t count)
{
	if (ufs_write_4k(lba4k, count)) {
		return true;
	}
	ufs_errors++;
	printf("ufs: writing %u 4K blocks at %u: %s (%#x); trying again\n",
	    count, lba4k, ufs_failed ? ufs_failed : "?", ufs_failed_status);
	(void)ufs_tur(UFS_LUN);
	return ufs_write_4k(lba4k, count);
}

/* Flush UFS device write cache on LUN 2 via SCSI SYNCHRONIZE CACHE(10). */
static bool
ufs_sync_cache(void)
{
	uint8_t upiu[32], st = 0;

	if (!ufs_write_enabled) {
		return true;
	}
	for (int attempt = 0; attempt < 2; attempt++) {
		bzero(upiu, sizeof(upiu));
		upiu[0] = UPIU_COMMAND;
		upiu[2] = UFS_LUN;
		upiu[16] = 0x35;        /* SCSI SYNCHRONIZE CACHE(10) */
		if (ufs_exec_slot0(upiu, UTRD_CT_UFS | UTRD_DD_NONE, 0, &st, NULL) &&
		    (st & 0x3fu) == 0) {
			ufs_syncs++;
			return true;
		}
		ufs_errors++;
		(void)ufs_tur(UFS_LUN);
	}
	return ufs_fail("SYNCHRONIZE CACHE(10) failed", st);
}

static bool
ufs_hw_init(void)
{
	uint32_t lo, hi, link_res = 0;
	uint64_t utrl_pa, dl;
	vm_offset_t utrl_page;

	/* 1. Power domain + refclk via MediaTek TFA SiP SMC */
	(void)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_MTCMOS_CTRL, 0, 0);
	(void)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_MTCMOS_CTRL, 1, 0);
	__asm__ volatile("dsb sy" ::: "memory");

	ufs_wr(UFS_MTK_XOUFS_CTRL, ufs_rd(UFS_MTK_XOUFS_CTRL) | UFS_MTK_XOUFS_CLKCG);
	__asm__ volatile("dsb sy" ::: "memory");

	(void)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_REF_CLK_NOTIFY, 1, UFS_SIP_PRE_CHANGE);
	ufs_wr(UFS_MTK_REFCLK_CTRL, UFS_MTK_REFCLK_REQ);
	for (uint32_t n = 0; n < 20000u; n++) {
		if (ufs_rd(UFS_MTK_REFCLK_CTRL) & UFS_MTK_REFCLK_ACK) {
			break;
		}
	}
	(void)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_REF_CLK_NOTIFY, 1, UFS_SIP_POST_CHANGE);

	/* 2. Wake peer UFS device: VA09 -> device supply -> RST_n pulse */
	(void)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_VA09_PWR_CTRL, 1, 0);
	delay(200);
	(void)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_DEVICE_PWR_CTRL, 1, 0);
	(void)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_DEVICE_RESET, 0, 0);
	delay(10);
	(void)ufs_smc(UFS_SIP_FN_ID, UFS_SIP_DEVICE_RESET, 1, 0);
	delay(15 * 1000);

	/* 3. Ensure HCE=1 */
	if ((ufs_rd(UFS_HCE) & 1u) == 0) {
		ufs_wr(UFS_HCE, ufs_rd(UFS_HCE) | 1u);
		__asm__ volatile("dsb sy" ::: "memory");
		delay(1000);
		dl = ufs_deadline_ms(1000);
		while ((ufs_rd(UFS_HCE) & 1u) == 0 && mach_absolute_time() < dl) {
		}
	}
	if ((ufs_rd(UFS_HCE) & 1u) == 0) {
		return ufs_fail("HCE did not enable", ufs_rd(UFS_HCE));
	}

	/* 4. Rebuild UniPro link after peer RST_n pulse */
	(void)ufs_uic_cmd(UFS_CMD_DME_RESET, 0, 0, 0, NULL);
	(void)ufs_uic_cmd(UFS_CMD_DME_ENABLE, 0, 0, 0, NULL);
	if (!ufs_uic_cmd(UFS_CMD_DME_LINK_STARTUP, 0, 0, 0, &link_res)) {
		return ufs_fail("DME_LINK_STARTUP failed", link_res);
	}
	(void)ufs_rd(UFS_UIC_ERR_PHY);  /* retire LINERESET indication */

	/* 5. Allocate wired UCD + 256 KiB bounce buffer */
	if (kmem_alloc(kernel_map, &ufs_ucd_va, PAGE_SIZE,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS ||
	    kmem_alloc(kernel_map, &ufs_bounce_va, UFS_BOUNCE_SIZE,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return ufs_fail("kmem_alloc failed", 0);
	}
	ufs_ucd_pa = kvtophys(ufs_ucd_va);

	/* 6. Inherit LK's live UTRLBA mapped as uncached IO (slot 0 never crosses 1024 B) */
	lo = ufs_rd(UFS_UTRLBA);
	hi = ufs_rd(UFS_UTRLBAU);
	utrl_pa = ((uint64_t)hi << 32) | lo;
	if (utrl_pa < 0x40000000ULL || (utrl_pa & 0x3ffULL) != 0) {
		return ufs_fail("invalid LK UTRLBA", lo);
	}
	utrl_page = ml_io_map((vm_offset_t)(utrl_pa & ~(uint64_t)PAGE_MASK), PAGE_SIZE);
	if (utrl_page == 0) {
		return ufs_fail("ml_io_map UTRLBA failed", lo);
	}
	ufs_utrd = (volatile uint32_t *)(utrl_page + (utrl_pa & PAGE_MASK));

	/* 7. NOP OUT -> fDeviceInit -> HS gear negotiation -> TUR on LUN 2 */
	if (!ufs_nop_out()) {
		return false;
	}
	if (!ufs_fdevice_init()) {
		return false;
	}
	(void)ufs_hs_negotiate();
	if (!ufs_tur(UFS_LUN)) {
		return false;
	}
	printf("ufs: cap %#x ver %#x, UTRLBA %#llx, HS-G%u/%u %ux%u (%s)\n",
	    ufs_rd(UFS_CAP), ufs_rd(UFS_VER), utrl_pa,
	    ufs_hs_rx, ufs_hs_tx, ufs_hs_lrx, ufs_hs_ltx,
	    ufs_hs_ok ? "FAST" : "PWM");
	return true;
}

/* ---- GPT & APFS container discovery ---- */

static bool
ufs_find_partition(void)
{
	const uint8_t *blk = (const uint8_t *)ufs_bounce_va;
	uint64_t entries_lba, part_blocks = 0, part_bytes, at;
	uint32_t count, size, entry_blocks;

	if (!ufs_read_4k_retrying(1u, 1u) || memcmp(blk, "EFI PART", 8) != 0) {
		printf("ufs: no GPT on LUN %u (%s)\n", UFS_LUN, ufs_failed ? ufs_failed : "no signature");
		return false;
	}
	memcpy(&entries_lba, blk + 72, 8);
	memcpy(&count, blk + 80, 4);
	memcpy(&size, blk + 84, 4);
	if (count == 0 || count > 512u || size != 128u) {
		printf("ufs: unexpected GPT entries: %u x %u bytes\n", count, size);
		return false;
	}
	entry_blocks = (count * size + UFS_BLOCK - 1u) / UFS_BLOCK;
	if (entry_blocks * UFS_BLOCK > UFS_BOUNCE_SIZE ||
	    !ufs_read_4k_retrying((uint32_t)entries_lba, entry_blocks)) {
		printf("ufs: failed to read %u GPT blocks at %llu\n", entry_blocks, entries_lba);
		return false;
	}
	for (uint32_t i = 0; i < count; i++) {
		const uint8_t *e = blk + i * size;
		size_t k;
		uint64_t first, last;

		for (k = 0; UFS_PART[k] && e[56 + 2 * k] == (uint8_t)UFS_PART[k] && e[57 + 2 * k] == 0; k++) {
		}
		if (UFS_PART[k] != 0 || e[56 + 2 * k] != 0 || e[57 + 2 * k] != 0) {
			continue;
		}
		memcpy(&first, e + 32, 8);
		memcpy(&last, e + 40, 8);
		if (first == 0 || last < first) {
			return false;
		}
		ufs_lba4k = first;
		ufs_part_last_4k = last;
		part_blocks = last - first + 1;
		break;
	}
	if (ufs_lba4k == 0) {
		printf("ufs: no %s partition on LUN %u\n", UFS_PART, UFS_LUN);
		return false;
	}

	/* Measure consecutive back-to-back APFS containers ("NXSB") inside the partition */
	part_bytes = part_blocks * UFS_BLOCK;
	for (at = 0; at < part_bytes; ) {
		uint32_t magic, bs;
		uint64_t n;

		if (!ufs_read_4k_retrying((uint32_t)(ufs_lba4k + at / UFS_BLOCK), 1u)) {
			break;
		}
		memcpy(&magic, blk + 32, 4);
		if (magic != 0x4253584eu) {     /* "NXSB" */
			break;
		}
		memcpy(&bs, blk + 36, 4);
		memcpy(&n, blk + 40, 8);
		if (bs < 512 || bs > 65536 || n == 0 || n * (uint64_t)bs > part_bytes - at) {
			break;
		}
		at += n * (uint64_t)bs;
	}
	if (at == 0) {
		printf("ufs: no APFS container in %s\n", UFS_PART);
		return false;
	}
	ufs_blocks_512 = at / 512u;

	/*
	 * Unused tail inside system_partition for writable storage (minor 1):
	 *   - On >= 8 GiB partitions (e.g. 16 GiB xnusys), pin minor 1 at an exact 4.0 GiB offset
	 *     past ufs_lba4k so system.apfs can grow/shrink freely without shifting or clobbering
	 *     the ext2 filesystem on /dev/ufs0s1 (12.0 GiB permanent writable volume).
	 *   - On smaller (< 8 GiB) partitions, start 1 MiB past system.apfs as before.
	 */
	{
		uint64_t apfs_end_4k = ufs_lba4k + ((at + UFS_BLOCK - 1u) / UFS_BLOCK);
		uint64_t min_start = (apfs_end_4k + UFS_DATA_MARGIN_4K + 255ULL) & ~255ULL;
		uint64_t data_start = min_start;

		if (part_blocks >= (8ULL << 30) / UFS_BLOCK) {
			uint64_t pinned = ufs_lba4k + ((4ULL << 30) / UFS_BLOCK);
			if (pinned >= min_start) {
				data_start = pinned;
			}
		}
		if (data_start <= ufs_part_last_4k) {
			ufs_data_lba4k = data_start;
			ufs_data_blocks_512 = (ufs_part_last_4k - ufs_data_lba4k + 1ULL) * 8ULL;
		}
	}
	printf("ufs: %s at 4K block %llu, %llu MB APFS (ro), %llu MB data tail at 4K block %llu (%s)\n",
	    UFS_PART, ufs_lba4k, at >> 20, (ufs_data_blocks_512 * 512ULL) >> 20,
	    ufs_data_lba4k, (ufs_write_enabled && ufs_data_blocks_512) ? "rw" : "ro");
	return true;
}

/* ---- BSD block/char device interface (minor 0 = RO APFS, minor 1 = RW data tail) ---- */

static bool
ufs_minor_bounds(dev_t dev, uint64_t *base_4k, uint64_t *nblocks_512, bool *writable)
{
	int unit = minor(dev);

	if (unit == 0) {
		*base_4k = ufs_lba4k;
		*nblocks_512 = ufs_blocks_512;
		*writable = false;
		return ufs_blocks_512 != 0;
	}
	if (unit == 1) {
		*base_4k = ufs_data_lba4k;
		*nblocks_512 = ufs_data_blocks_512;
		*writable = (ufs_write_enabled != 0 && ufs_data_blocks_512 != 0);
		return ufs_data_blocks_512 != 0;
	}
	return false;
}

static int
ufs_open(dev_t dev, int flags, __unused int devtype, __unused proc_t p)
{
	uint64_t base_4k, nblocks;
	bool writable;

	if (!ufs_minor_bounds(dev, &base_4k, &nblocks, &writable)) {
		return ENXIO;
	}
	return ((flags & FWRITE) && !writable) ? EROFS : 0;
}

static int
ufs_close(dev_t dev, int flags, __unused int devtype, __unused proc_t p)
{
	if (minor(dev) == 1 && (flags & FWRITE) && ufs_write_enabled) {
		lck_mtx_lock(&ufs_lock);
		(void)ufs_sync_cache();
		lck_mtx_unlock(&ufs_lock);
	}
	return 0;
}

static void
ufs_strategy(buf_t bp)
{
	uint64_t block = (uint64_t)buf_blkno(bp);
	uint32_t count = buf_count(bp), done = 0;
	caddr_t mapped = NULL;
	uint8_t *data;
	uint64_t base_4k, nblocks, byte_off;
	bool writable, is_read = (buf_flags(bp) & B_READ) != 0, did_map = false;
	int error = 0;

	if (!ufs_minor_bounds(buf_device(bp), &base_4k, &nblocks, &writable)) {
		error = ENXIO;
		goto out;
	}
	if (!is_read && !writable) {
		error = EROFS;
		goto out;
	}
	if (block >= nblocks) {
		buf_setresid(bp, count);
		error = (block == nblocks) ? 0 : EINVAL;
		goto out;
	}
	if (count > (nblocks - block) * 512ULL) {
		count = (uint32_t)((nblocks - block) * 512ULL);
	}
	if (buf_map(bp, &mapped) != 0 || mapped == NULL) {
		error = EIO;
		goto out;
	}
	did_map = true;
	data = (uint8_t *)mapped;
	byte_off = block * 512ULL;

	lck_mtx_lock(&ufs_lock);
	if (is_read) {
		while (done < count && error == 0) {
			uint64_t cur = byte_off + done;
			uint64_t lba4k = base_4k + (cur / UFS_BLOCK);
			uint32_t intra = (uint32_t)(cur % UFS_BLOCK);
			uint32_t rem = count - done;
			uint32_t max_take = UFS_BOUNCE_SIZE - intra;
			uint32_t take = rem < max_take ? rem : max_take;
			uint32_t nblk4k = (intra + take + UFS_BLOCK - 1u) / UFS_BLOCK;

			if (!ufs_read_4k_retrying((uint32_t)lba4k, nblk4k)) {
				error = EIO;
				break;
			}
			memcpy(data + done, (const uint8_t *)ufs_bounce_va + intra, take);
			ufs_reads++;
			ufs_read_bytes += take;
			done += take;
		}
	} else {
		while (done < count && error == 0) {
			uint64_t cur = byte_off + done;
			uint64_t lba4k = base_4k + (cur / UFS_BLOCK);
			uint32_t intra = (uint32_t)(cur % UFS_BLOCK);
			uint32_t rem = count - done;

			if (intra != 0 || rem < UFS_BLOCK) {
				/* Sub-4 KiB head/tail: atomic 4 KiB read-modify-write */
				uint32_t take = rem < (UFS_BLOCK - intra) ? rem : (UFS_BLOCK - intra);

				if (!ufs_read_4k_retrying((uint32_t)lba4k, 1u)) {
					error = EIO;
					break;
				}
				memcpy((uint8_t *)ufs_bounce_va + intra, data + done, take);
				if (!ufs_write_4k_retrying((uint32_t)lba4k, 1u)) {
					error = EIO;
					break;
				}
				ufs_writes++;
				ufs_write_bytes += take;
				done += take;
			} else {
				/* Aligned multi-block write up to 256 KiB per WRITE(10) */
				uint32_t nblk4k = rem / UFS_BLOCK;
				uint32_t max_blk4k = UFS_BOUNCE_SIZE / UFS_BLOCK;
				uint32_t take;

				if (nblk4k > max_blk4k) {
					nblk4k = max_blk4k;
				}
				take = nblk4k * UFS_BLOCK;
				memcpy((uint8_t *)ufs_bounce_va, data + done, take);
				if (!ufs_write_4k_retrying((uint32_t)lba4k, nblk4k)) {
					error = EIO;
					break;
				}
				ufs_writes++;
				ufs_write_bytes += take;
				done += take;
			}
		}
	}
	lck_mtx_unlock(&ufs_lock);

	buf_setresid(bp, buf_count(bp) - done);
	if (error) {
		printf("ufs: %s minor %d block %llu, %u bytes: %s (%#x)\n",
		    is_read ? "read" : "write", minor(buf_device(bp)),
		    block, count, ufs_failed ? ufs_failed : "?", ufs_failed_status);
	}
out:
	if (did_map) {
		buf_unmap(bp);
	}
	if (error) {
		buf_seterror(bp, error);
	}
	buf_biodone(bp);
}

static int
ufs_ioctl(dev_t dev, u_long cmd, caddr_t data, __unused int fflag, __unused proc_t p)
{
	uint64_t base_4k, nblocks;
	bool writable;

	if (!ufs_minor_bounds(dev, &base_4k, &nblocks, &writable)) {
		return ENXIO;
	}
	switch (cmd) {
	case DKIOCGETBLOCKSIZE:
		*(uint32_t *)data = 512;
		return 0;
	case DKIOCSETBLOCKSIZE:
		return *(uint32_t *)data == 512 ? 0 : EINVAL;
	case DKIOCGETBLOCKCOUNT:
		*(uint64_t *)data = nblocks;
		return 0;
	case DKIOCISWRITABLE:
		*(uint32_t *)data = writable ? 1u : 0u;
		return 0;
	case DKIOCGETMAXBLOCKCOUNTREAD:
		*(uint64_t *)data = UFS_MAX_BLOCKS_512;
		return 0;
	case DKIOCGETMAXBLOCKCOUNTWRITE:
		*(uint64_t *)data = UFS_MAX_BLOCKS_512;
		return 0;
	case DKIOCSYNCHRONIZECACHE:
	case DKIOCSYNCHRONIZE:
		if (!writable) {
			return EROFS;
		}
		lck_mtx_lock(&ufs_lock);
		bool ok = ufs_sync_cache();
		lck_mtx_unlock(&ufs_lock);
		return ok ? 0 : EIO;
	default:
		return ENOTTY;
	}
}

static int
ufs_size(__unused dev_t dev)
{
	return 512;
}

/*
 * Character-device read/write using uiomove() through a kernel staging buffer outside ufs_lock.
 * Avoids physio() B_PHYS user-VA dereferences under ARM64 PAN and prevents lock inversion if
 * uiomove() page-faults a user page backed by /dev/ufs0.
 */
static int
ufs_uio_rw(dev_t dev, struct uio *uio, bool is_read)
{
	uint64_t base_4k, nblocks, dev_bytes;
	bool writable;
	uint8_t *stage;
	size_t stage_sz;
	int error = 0;

	if (!ufs_minor_bounds(dev, &base_4k, &nblocks, &writable)) {
		return ENXIO;
	}
	if (!is_read && !writable) {
		return EROFS;
	}
	if (uio_offset(uio) < 0) {
		return EINVAL;
	}
	dev_bytes = nblocks * 512ULL;
	if ((uint64_t)uio_offset(uio) >= dev_bytes) {
		return is_read ? 0 : ENOSPC;
	}
	if (uio_resid(uio) <= 0) {
		return 0;
	}

	stage_sz = (uint64_t)uio_resid(uio) < UFS_BOUNCE_SIZE ? (size_t)uio_resid(uio) : UFS_BOUNCE_SIZE;
	if (stage_sz < UFS_BLOCK) {
		stage_sz = UFS_BLOCK;
	}
	stage = kalloc_data(stage_sz, Z_WAITOK);
	if (stage == NULL) {
		return ENOMEM;
	}

	while (uio_resid(uio) > 0 && error == 0) {
		uint64_t cur = (uint64_t)uio_offset(uio);
		uint64_t avail, rem;
		uint64_t lba4k;
		uint32_t intra, take;

		if (cur >= dev_bytes) {
			break;
		}
		avail = dev_bytes - cur;
		rem = (uint64_t)uio_resid(uio);
		if (rem > avail) {
			rem = avail;
		}
		lba4k = base_4k + (cur / UFS_BLOCK);
		intra = (uint32_t)(cur % UFS_BLOCK);

		if (is_read) {
			uint32_t max_take = UFS_BOUNCE_SIZE - intra;
			uint32_t nblk4k;

			if (max_take > stage_sz) {
				max_take = (uint32_t)stage_sz;
			}
			take = rem < max_take ? (uint32_t)rem : max_take;
			nblk4k = (intra + take + UFS_BLOCK - 1u) / UFS_BLOCK;

			lck_mtx_lock(&ufs_lock);
			if (!ufs_read_4k_retrying((uint32_t)lba4k, nblk4k)) {
				error = EIO;
			} else {
				memcpy(stage, (const uint8_t *)ufs_bounce_va + intra, take);
				ufs_reads++;
				ufs_read_bytes += take;
			}
			lck_mtx_unlock(&ufs_lock);

			if (error == 0) {
				error = uiomove((const char *)stage, (int)take, uio);
			}
		} else if (intra != 0 || rem < UFS_BLOCK) {
			take = rem < (UFS_BLOCK - intra) ? (uint32_t)rem : (UFS_BLOCK - intra);
			error = uiomove((const char *)stage, (int)take, uio);
			if (error == 0) {
				lck_mtx_lock(&ufs_lock);
				if (!ufs_read_4k_retrying((uint32_t)lba4k, 1u)) {
					error = EIO;
				} else {
					memcpy((uint8_t *)ufs_bounce_va + intra, stage, take);
					if (!ufs_write_4k_retrying((uint32_t)lba4k, 1u)) {
						error = EIO;
					} else {
						ufs_writes++;
						ufs_write_bytes += take;
					}
				}
				lck_mtx_unlock(&ufs_lock);
			}
		} else {
			uint32_t max_blk4k = (uint32_t)(stage_sz / UFS_BLOCK);
			uint32_t nblk4k = (uint32_t)(rem / UFS_BLOCK);

			if (nblk4k > max_blk4k) {
				nblk4k = max_blk4k;
			}
			take = nblk4k * UFS_BLOCK;
			error = uiomove((const char *)stage, (int)take, uio);
			if (error == 0) {
				lck_mtx_lock(&ufs_lock);
				memcpy((uint8_t *)ufs_bounce_va, stage, take);
				if (!ufs_write_4k_retrying((uint32_t)lba4k, nblk4k)) {
					error = EIO;
				} else {
					ufs_writes++;
					ufs_write_bytes += take;
				}
				lck_mtx_unlock(&ufs_lock);
			}
		}
	}

	kfree_data(stage, stage_sz);
	return error;
}

static int
ufs_read(dev_t dev, struct uio *uio, __unused int ioflag)
{
	return ufs_uio_rw(dev, uio, true);
}

static int
ufs_write(dev_t dev, struct uio *uio, __unused int ioflag)
{
	return ufs_uio_rw(dev, uio, false);
}

static const struct bdevsw ufs_bdevsw = {
	.d_open     = ufs_open,
	.d_close    = ufs_close,
	.d_strategy = ufs_strategy,
	.d_ioctl    = ufs_ioctl,
	.d_dump     = eno_dump,
	.d_psize    = ufs_size,
	.d_type     = D_DISK,
};

static const struct cdevsw ufs_cdevsw = {
	.d_open       = ufs_open,
	.d_close      = ufs_close,
	.d_read       = ufs_read,
	.d_write      = ufs_write,
	.d_ioctl      = ufs_ioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = D_DISK,
};

/*
 * Non-destructive boot self-test (ufs_write=1 ufs_write_test=1): saves the last 256 KiB of
 * system_partition, writes 4 MiB (16 x 256 KiB), flushes cache via SYNCHRONIZE CACHE(10),
 * reads back and verifies all 256 KiB bit-for-bit, then restores original contents and verifies.
 */
static void
ufs_run_write_test(void)
{
	const uint32_t blks = UFS_BOUNCE_SIZE / UFS_BLOCK;
	uint64_t test_lba4k, t0, ns;
	uint8_t *saved = NULL, *pattern = NULL;
	bool ok = false;

	if (!ufs_write_enabled || !ufs_write_test || ufs_data_lba4k == 0 ||
	    ufs_part_last_4k + 1ULL < ufs_data_lba4k + blks) {
		return;
	}
	test_lba4k = ufs_part_last_4k + 1ULL - blks;
	saved = kalloc_data(UFS_BOUNCE_SIZE, Z_WAITOK);
	pattern = kalloc_data(UFS_BOUNCE_SIZE, Z_WAITOK);
	if (saved == NULL || pattern == NULL) {
		printf("ufs: write test skipped (no memory)\n");
		goto out;
	}
	for (uint32_t i = 0; i < UFS_BOUNCE_SIZE / 4u; i++) {
		((uint32_t *)(void *)pattern)[i] = (i * 0x9e3779b1u) ^ 0x5a5a5a5au;
	}

	lck_mtx_lock(&ufs_lock);
	if (!ufs_read_4k_retrying((uint32_t)test_lba4k, blks)) {
		printf("ufs: write test failed saving original blocks: %s (%#x)\n",
		    ufs_failed ? ufs_failed : "?", ufs_failed_status);
		goto unlock;
	}
	memcpy(saved, (const void *)ufs_bounce_va, UFS_BOUNCE_SIZE);

	t0 = mach_absolute_time();
	for (uint32_t round = 0; round < 16u; round++) {
		memcpy((void *)ufs_bounce_va, pattern, UFS_BOUNCE_SIZE);
		if (!ufs_write_4k_retrying((uint32_t)test_lba4k, blks)) {
			printf("ufs: write test WRITE(10) failed at round %u: %s (%#x)\n",
			    round, ufs_failed ? ufs_failed : "?", ufs_failed_status);
			goto restore;
		}
	}
	if (!ufs_sync_cache()) {
		printf("ufs: write test SYNCHRONIZE CACHE(10) failed: %s (%#x)\n",
		    ufs_failed ? ufs_failed : "?", ufs_failed_status);
		goto restore;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);

	bzero((void *)ufs_bounce_va, UFS_BOUNCE_SIZE);
	if (!ufs_read_4k_retrying((uint32_t)test_lba4k, blks)) {
		printf("ufs: write test readback failed: %s (%#x)\n",
		    ufs_failed ? ufs_failed : "?", ufs_failed_status);
		goto restore;
	}
	if (memcmp((const void *)ufs_bounce_va, pattern, UFS_BOUNCE_SIZE) != 0) {
		printf("ufs: write test MISMATCH on readback at LBA %llu!\n", test_lba4k);
		goto restore;
	}
	ok = true;

restore:
	memcpy((void *)ufs_bounce_va, saved, UFS_BOUNCE_SIZE);
	if (!ufs_write_4k_retrying((uint32_t)test_lba4k, blks) || !ufs_sync_cache()) {
		printf("ufs: write test restore failed: %s (%#x)\n",
		    ufs_failed ? ufs_failed : "?", ufs_failed_status);
		ok = false;
	} else if (ok) {
		bzero((void *)ufs_bounce_va, UFS_BOUNCE_SIZE);
		if (!ufs_read_4k_retrying((uint32_t)test_lba4k, blks) ||
		    memcmp((const void *)ufs_bounce_va, saved, UFS_BOUNCE_SIZE) != 0) {
			printf("ufs: write test restore verify mismatch!\n");
			ok = false;
		}
	}
unlock:
	lck_mtx_unlock(&ufs_lock);
	if (ok) {
		printf("ufs: write test OK: 4 MB in %llu ms (%llu MB/s), 256 KB sync+readback+restore bit-exact\n",
		    ns / 1000000ULL, ns > 0 ? (4ULL * 1000000000ULL) / ns : 0ULL);
	}
out:
	if (pattern) {
		kfree_data(pattern, UFS_BOUNCE_SIZE);
	}
	if (saved) {
		kfree_data(saved, UFS_BOUNCE_SIZE);
	}
}

int
mtk_ufs_root(dev_t *root)
{
	uint64_t t0, ns;
	uint32_t chunk_4k = UFS_BOUNCE_SIZE / UFS_BLOCK;

	if (ufs_bmajor >= 0) {
		*root = makedev(ufs_bmajor, 0);
		return 0;
	}
	if (!hakios_board_wants(HAKIOS_HAS_UFS_UFSHCI, "emmc_root=1")) {
		return ENXIO;
	}
	PE_parse_boot_argn("ufs_write", &ufs_write_enabled, sizeof(ufs_write_enabled));
	PE_parse_boot_argn("ufs_write_test", &ufs_write_test, sizeof(ufs_write_test));
	ufs_regs = ml_io_map(UFS_PHYS, 0x1000);
	if (ufs_regs == 0) {
		printf("ufs: ml_io_map(%#llx) failed\n", (uint64_t)UFS_PHYS);
		return ENXIO;
	}
	if (!ufs_hw_init()) {
		printf("ufs: init failed: %s (%#x)\n", ufs_failed ? ufs_failed : "?", ufs_failed_status);
		return ENXIO;
	}
	if (!ufs_find_partition()) {
		return ENXIO;
	}

	/* Quick 4 MB read benchmark */
	t0 = mach_absolute_time();
	for (uint32_t done_4k = 0;
	    done_4k < (4u << 20) / UFS_BLOCK && (uint64_t)(done_4k + chunk_4k) * 8ULL <= ufs_blocks_512;
	    done_4k += chunk_4k) {
		if (!ufs_read_4k_retrying((uint32_t)(ufs_lba4k + done_4k), chunk_4k)) {
			break;
		}
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	printf("ufs: 4 MB in %llu ms (%llu MB/s)\n",
	    ns / 1000000ULL, ns > 0 ? (4ULL * 1000000000ULL) / ns : 0ULL);

	ufs_run_write_test();

	ufs_bmajor = bdevsw_add(-1, &ufs_bdevsw);
	if (ufs_bmajor < 0 || (ufs_cmajor = cdevsw_add_with_bdev(-1, &ufs_cdevsw, ufs_bmajor)) < 0) {
		printf("ufs: no room among the devices (%d, %d)\n", ufs_bmajor, ufs_cmajor);
		return ENXIO;
	}
	*root = makedev(ufs_bmajor, 0);
	return 0;
}

void
mtk_ufs_devfs(void)
{
	if (ufs_bmajor < 0 || ufs_cmajor < 0) {
		return;
	}
	if (devfs_make_node(makedev(ufs_bmajor, 0), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "ufs0") == NULL ||
	    devfs_make_node(makedev(ufs_cmajor, 0), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rufs0") == NULL ||
	    devfs_make_node(makedev(ufs_bmajor, 0), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "emmc0") == NULL) {
		printf("ufs: no /dev nodes\n");
	}
	if (ufs_data_blocks_512 != 0) {
		if (devfs_make_node(makedev(ufs_bmajor, 1), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "ufs0s1") == NULL ||
		    devfs_make_node(makedev(ufs_cmajor, 1), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rufs0s1") == NULL ||
		    devfs_make_node(makedev(ufs_cmajor, 1), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rufs_darwin") == NULL) {
			printf("ufs: no writable /dev nodes\n");
		}
	}
}

void
mtk_ufs_shutdown_sync(void)
{
	if (ufs_bmajor < 0 || !ufs_write_enabled) {
		return;
	}
	if (lck_mtx_try_lock(&ufs_lock)) {
		(void)ufs_sync_cache();
		lck_mtx_unlock(&ufs_lock);
	}
}

extern void ext2_sync_all(void) __attribute__((weak));

/*
 * Orderly return hook: flush any mounted ext2 volumes first (while CPUs and threads are still
 * alive), and if var_store watch registered (kern.hakios.var_save == VAR_SAVE_IDLE), ask it to
 * flush /private/var into /dev/rufs_darwin and wait up to 25 s before halting CPUs.
 */
void
hakios_var_save_on_return(void)
{
	uint64_t deadline;

	if (ufs_bmajor < 0 || !ufs_write_enabled) {
		return;
	}
	if (ext2_sync_all != NULL) {
		ext2_sync_all();
	}
	lck_mtx_lock(&ufs_var_lock);
	if (ufs_var_save != VAR_SAVE_IDLE) {
		lck_mtx_unlock(&ufs_var_lock);
		mtk_ufs_shutdown_sync();
		return;
	}
	ufs_var_save = VAR_SAVE_WANTED;
	lck_mtx_unlock(&ufs_var_lock);

	printf("var_store: the run is ending; waiting for /private/var save\n");
	deadline = ufs_deadline_ms(25000);
	while (mach_absolute_time() < deadline) {
		int state;

		lck_mtx_lock(&ufs_var_lock);
		state = ufs_var_save;
		lck_mtx_unlock(&ufs_var_lock);
		if (state == VAR_SAVE_DONE) {
			break;
		}
		delay_for_interval(50, NSEC_PER_MSEC);
	}
	mtk_ufs_shutdown_sync();
}

static int
ufs_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char line[200];

	snprintf(line, sizeof(line),
	    "ufs: %llu reads (%llu MB), %llu writes (%llu MB), %llu syncs, %llu errors, tail %llu MB (%s)%s%s",
	    ufs_reads, ufs_read_bytes >> 20, ufs_writes, ufs_write_bytes >> 20, ufs_syncs, ufs_errors,
	    (ufs_data_blocks_512 * 512ULL) >> 20, ufs_write_enabled ? "rw" : "ro",
	    ufs_failed ? "; last: " : "", ufs_failed ? ufs_failed : "");
	return SYSCTL_OUT(req, line, strlen(line) + 1);
}

static int
ufs_store_bytes_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	uint64_t val = ufs_data_blocks_512 * 512ULL;

	return SYSCTL_OUT(req, &val, sizeof(val));
}

static int
ufs_var_busy_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int val, error;

	lck_mtx_lock(&ufs_var_lock);
	val = ufs_var_busy;
	lck_mtx_unlock(&ufs_var_lock);

	error = sysctl_handle_int(oidp, &val, 0, req);
	if (error != 0 || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	lck_mtx_lock(&ufs_var_lock);
	if (val != 0) {
		if (ufs_var_busy) {
			lck_mtx_unlock(&ufs_var_lock);
			return EBUSY;
		}
		ufs_var_busy = 1;
	} else {
		ufs_var_busy = 0;
	}
	lck_mtx_unlock(&ufs_var_lock);
	return 0;
}

static int
ufs_var_save_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int val, error;

	lck_mtx_lock(&ufs_var_lock);
	val = ufs_var_save;
	lck_mtx_unlock(&ufs_var_lock);

	error = sysctl_handle_int(oidp, &val, 0, req);
	if (error != 0 || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	if (val < VAR_SAVE_NONE || val > VAR_SAVE_DONE) {
		return EINVAL;
	}
	lck_mtx_lock(&ufs_var_lock);
	ufs_var_save = val;
	lck_mtx_unlock(&ufs_var_lock);
	return 0;
}

SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, ufs, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, ufs_sysctl, "A",
    "the UFS block device's reads, writes, and syncs so far");
SYSCTL_PROC(_kern_hakios, OID_AUTO, ufs_store_bytes, CTLTYPE_QUAD | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    ufs_store_bytes_sysctl, "Q", "size in bytes of the writable UFS data tail (/dev/rufs_darwin)");
SYSCTL_PROC(_kern_hakios, OID_AUTO, var_busy, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED, NULL, 0,
    ufs_var_busy_sysctl, "I", "exclusive claim on the /private/var UFS store");
SYSCTL_PROC(_kern_hakios, OID_AUTO, var_save, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED, NULL, 0,
    ufs_var_save_sysctl, "I", "var_store watch handshake state");
