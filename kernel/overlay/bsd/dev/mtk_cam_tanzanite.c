/*
 * MediaTek MT6789 (tanzanite / Redmi Note 14 4G) multi-sensor camera driver:
 *   - M1 (mtk_cam>=1): refcounted GPIO power sequencing, 24 MHz TOPCKGEN CAMTG MCLK generation,
 *     IMP_IIC_WRAP_EN camera I2C (i2c2/i2c4/i2c8) controller setup, and read-only sensor + EEPROM
 *     chip_id probe (-> kern.hakios.cam_probe, kern.hakios.cam_mask).
 *   - M2-A (mtk_cam==2): SPM MT6789_POWER_DOMAIN_CAM bring-up, TOPCKGEN/CAMSYS_MAIN clocks,
 *     SMI_LARB13 physical DMA bypass + CAM_SMI_4X1_SUB_COMM0 setup, SENINF hardware test-model
 *     (640x480 RAW10 color bars) -> CAM_MUX -> CAMSV2 (0x1a092000) IMGO DMA into 32-bit
 *     physically contiguous DRAM, clean power-down, telemetry on kern.hakios.cam_m2, and
 *     read-only frame export on /dev/mtkcam0 (struct hakios_camera_frame + RAW10 payload).
 *   - M2-B (mtk_cam>=3): live MIPI CSI-2 capture from cam3 (SC202V 2MP Macro, 1600x1200 RAW10,
 *     1-lane D-PHY on CSI_PORT_2B -> SENINF_6 -> MUX1 -> CAM_MUX -> CAMSV2 -> 32-bit DRAM),
 *     clean sensor + PHY + ISP power-down, telemetry on kern.hakios.cam_m2, and live RAW10
 *     frame export on /dev/mtkcam0.
 *
 * Hardware (verified from tanzanite live /sys/firmware/fdt, kernel-volla-mt6789, and stock
 * MT6789 ISP6s libimageio_plat_drv.so / libcam.halsensor.so / libcameracustom.so):
 *   - cam0 (Rear Main 108MP, S5KHM6):  i2c2 @ 0x11eb0000, CSI_PORT_1  (SENINF_3, 4-lane D-PHY)
 *       VCAMIO=GPIO159 (shared), VCAMA=GPIO151, VCAMD=GPIO15, RST=GPIO20, MCLK=GPIO128 (CMMCLK2/CAMTG3)
 *       Sensor 7-bit 0x10 (8-bit 0x20), reg16 0x0000 -> 0x1ad6; EEPROM 0x50
 *   - cam1 (Front 20MP, OV20B40):      i2c4 @ 0x11eb1000, CSI_PORT_0  (SENINF_1, 4-lane D-PHY)
 *       VCAMIO=GPIO159 (shared), VCAMA=GPIO19 (shared), VCAMD=GPIO153, RST=GPIO16, MCLK=GPIO126 (CMMCLK0/CAMTG)
 *       Sensor 7-bit 0x10/0x36, reg16 0x300a -> 0x5620; EEPROM 0x51
 *   - cam2 (Rear Depth 2MP, OV02F1B):  i2c4 @ 0x11eb1000, CSI_PORT_2A (SENINF_5, 1-lane D-PHY)
 *       VCAMIO=GPIO159 (shared), VCAMA=GPIO19 (shared), RST=GPIO22, MCLK=GPIO129 (CMMCLK3/CAMTG4)
 *       Sensor 7-bit 0x3c/0x3d (8-bit 0x78/0x7a), reg8 0x02/0x03 or reg16 0x300a; EEPROM 0x52
 *   - cam3 (Rear Macro 2MP, SC202V):   i2c8 @ 0x11eb2000, CSI_PORT_2B (SENINF_6, 1-lane D-PHY)
 *       VCAMIO=GPIO159 (shared), VCAMA=GPIO19 (shared), RST=GPIO18, MCLK=GPIO127 (CMMCLK1/CAMTG2)
 *       Sensor 7-bit 0x36 (8-bit 0x6c), reg16 0x3107 -> 0xeb52..0xeb54; EEPROM 0x53
 *   - ISP6s / CAMSV2 / MIPI_RX pipeline:
 *       SPM @ 0x10006000 (CAM PD bit 23, ctl 0x35c), INFRACFG_AO @ 0x10001000 (MM_CAM prot 0x2d4/0x2d8/0x2ec),
 *       CAMSYS_MAIN @ 0x1a000000, SMI_LARB13 @ 0x1a001000, CAM_SMI_SUB0 @ 0x1a00d000,
 *       MIPI_RX_ANA @ 0x11c80000 (size 0x10000), SENINF @ 0x1a004000 (size 0xa000),
 *       CAMSV2 @ 0x1a092000 (size 0x1000).
 *
 * Thermal & power safety:
 *   - Completely inert unless boot-arg mtk_cam>=1 is passed (default 0).
 *   - M1 powers ONE slot at a time, probes chip_id + EEPROM, then drops RST, MCLK, and every rail.
 *   - M2-A/M2-B run in a kernel thread, log before each stage, capture frames, and ALWAYS stream off
 *     sensors, power down MIPI PHY, stop CAMSV2/SENINF, power off CAM SPM PD, and restore clocks.
 *
 * Boot-args:
 *   - mtk_cam=1      run MT6789 camera M1 power/MCLK/I2C sensor probe on boot, then power all rails off
 *   - mtk_cam=2      run M1 probe + M2-A SENINF test-model -> CAMSV2 DMA capture -> /dev/mtkcam0
 *   - mtk_cam=3      run M1 probe + M2-B SC202V live MIPI CSI-2 1600x1200 RAW10 -> /dev/mtkcam0
 *   - mtk_cam_scan=1 additionally scan 7-bit I2C addresses 0x08..0x77 on each slot's bus during probe
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/hakios_camera.h>
#include <sys/hakios_input.h>
#include <sys/proc.h>
#ifndef FAKEKERNEL_H
#include <sys/sysctl.h>
#endif
#include <sys/systm.h>
#include <sys/uio.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>
#include "hakios_board.h"
#include "mtk_cam_tanzanite_tables.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);
extern kern_return_t thread_terminate(thread_t thread);
extern void hakios_host_keep_add(const char *format, ...) __printflike(1, 2);
extern void delay(int usec);

#define cam_say(...) hakios_host_keep_add("mtk-cam: " __VA_ARGS__)

/* ---- MT6789 TOPCKGEN (0x10000000), INFRACFG_AO (0x10001000), SPM (0x10006000), IMP_IIC_WRAP_EN (0x11eb4000) ---- */
#define TOP_CLK_CFG_UPDATE      0x0004u /* CAM(10), CAMTG(19), CAMTG2(20), CAMTG3(21), CAMTG4(22) */
#define TOP_CLK_CFG_UPDATE1     0x0008u /* I2C(10), SENINF(11), SENINF1(12), SENINF2(13), SENINF3(14), CAMTM(27) */
#define TOP_CLK_CFG_2           0x0030u /* CAM_SEL [19:16], pdn bit 23 */
#define TOP_CLK_CFG_2_SET       0x0034u
#define TOP_CLK_CFG_2_CLR       0x0038u
#define TOP_CLK_CFG_4_SET       0x0054u /* CAMTG  [26:24], pdn bit 31 */
#define TOP_CLK_CFG_4_CLR       0x0058u
#define TOP_CLK_CFG_5_SET       0x0064u /* CAMTG2 [2:0]/7, CAMTG3 [10:8]/15, CAMTG4 [18:16]/23 */
#define TOP_CLK_CFG_5_CLR       0x0068u
#define TOP_CLK_CFG_10          0x00b0u /* i2c_sel(15), SENINF_SEL [18:16]/23, SENINF1_SEL [26:24]/31 */
#define TOP_CLK_CFG_10_SET      0x00b4u
#define TOP_CLK_CFG_10_CLR      0x00b8u
#define TOP_CLK_CFG_11          0x00c0u /* SENINF2_SEL [2:0]/7, SENINF3_SEL [10:8]/15 */
#define TOP_CLK_CFG_11_SET      0x00c4u
#define TOP_CLK_CFG_11_CLR      0x00c8u
#define TOP_CLK_CFG_14          0x00f0u /* CAMTM_SEL [17:16], pdn bit 23 */
#define TOP_CLK_CFG_14_SET      0x00f4u
#define TOP_CLK_CFG_14_CLR      0x00f8u
#define TOP_CAMTG_MUX_24M       1u      /* univpll_192m_d8 = 24 MHz */
#define TOP_CAM_MUX_312M        7u      /* univpll_d4_d2 = 312 MHz */
#define TOP_CAM_MUX_416M        5u      /* univpll_d6 = 416 MHz */
#define TOP_SENINF_MUX_312M     3u      /* univpll_d4_d2 = 312 MHz */
#define TOP_CAMTM_MUX_208M      1u      /* univpll_d7 / camtm */

#define INFRA_CG_CLR_I2C        0x0084u /* ifrao_i2c_pseudo bit 11 */
#define INFRA_MM_CAM_PROT_EN    0x02d0u
#define INFRA_MM_CAM_PROT_SET   0x02d4u
#define INFRA_MM_CAM_PROT_CLR   0x02d8u
#define INFRA_MM_CAM_PROT_RDY   0x02ecu
#define INFRA_MM_CAM_PROT_1ST   ((1u << 0) | (1u << 2)) /* MT6789_TOP_AXI_PROT_EN_MM_CAM */
#define INFRA_MM_CAM_PROT_2ND   ((1u << 1) | (1u << 3)) /* MT6789_TOP_AXI_PROT_EN_MM_CAM_2ND */

#define SPM_PWR_STATUS          0x016cu
#define SPM_PWR_STATUS_2ND      0x0170u
#define SPM_CAM_PWR_CON         0x035cu
#define SPM_CAM_STA_BIT         (1u << 23)
#define SPM_PWR_RST_B           (1u << 0)
#define SPM_PWR_ISO             (1u << 1)
#define SPM_PWR_ON              (1u << 2)
#define SPM_PWR_ON_2ND          (1u << 3)
#define SPM_PWR_CLK_DIS         (1u << 4)
#define SPM_SRAM_PDN            (1u << 8)
#define SPM_SRAM_PDN_ACK        (1u << 12)

#define IMPEN_CG_CLR            0x0e04u /* i2c2 bit 0, i2c4 bit 1, i2c8 bit 2 */

/* ---- CAMSYS_MAIN (0x1a000000), SMI_LARB13 (0x1a001000), CAM_SMI_4X1_SUB_COMM0 (0x1a00d000) ---- */
#define CAMSYS_CG_CON           0x0000u
#define CAMSYS_CG_SET           0x0004u
#define CAMSYS_CG_CLR           0x0008u
#define CAMSYS_M2_GATES         ((1u << 0) | (1u << 2) | (1u << 6) | (1u << 7) | (1u << 8) | \
                                 (1u << 10) | (1u << 11) | (1u << 12) | (1u << 19))

#define SMI_SUB_L1LEN           0x0100u
#define SMI_SUB_PREULTRA_MASK1  0x0244u
#define SMI_SUB_DCM             0x0300u
#define SMI_SUB_CLAMP_EN_CLR    0x03c8u
#define SMI_SUB_DUMMY           0x0444u

#define SMI_LARB_SLP_CON        0x000cu
#define SMI_LARB_CMD_THRT_CON   0x0024u
#define SMI_LARB_SW_FLAG        0x0040u
#define SMI_LARB_OSTDL_PORT(p)  (0x0200u + ((p) * 4u))
#define SMI_LARB_NONSEC_CON(p)  (0x0380u + ((p) * 4u))
#define SMI_LARB13_PORT_COUNT   12u

static const uint8_t smi_larb13_bwl[SMI_LARB13_PORT_COUNT] = {
	0x02u, 0x0cu, 0x0cu, 0x01u, 0x01u, 0x01u,
	0x06u, 0x06u, 0x06u, 0x12u, 0x06u, 0x01u,
};

/* ---- MT6789 MIPI_RX_ANA (0x11c80000, size 0x10000) ---- */
#define MIPIRX_CSI0_ANA0_OFF    0x0000u /* CSI_PORT_0 analog A (cam1 OV20B40) */
#define MIPIRX_CSI0_ANA1_OFF    0x1000u /* CSI_PORT_0 analog B (cam1 OV20B40) */
#define MIPIRX_CSI0_DPHY_OFF    0x2000u /* CSI_PORT_0 D-PHY digital top */
#define MIPIRX_CSI1_ANA0_OFF    0x4000u /* CSI_PORT_1 analog A (cam0 S5KHM6) */
#define MIPIRX_CSI1_ANA1_OFF    0x5000u /* CSI_PORT_1 analog B (cam0 S5KHM6) */
#define MIPIRX_CSI1_CPHY_OFF    0x7000u /* CSI_PORT_1 C-PHY digital top */
#define MIPIRX_CSI2B_ANA_OFF    0x9000u /* CSI_PORT_2B analog block (cam3 SC202V) */
#define MIPIRX_CSI2_DPHY_OFF    0xa000u /* CSI_PORT_2 D-PHY digital top */

#define CPHY_RX_CTRL            0x0000u /* bit0..3: TRIO0..3 enable */
#define CPHY_RX_DETECT_CTRL     0x0018u /* bit 4: settle/sync enable (hal_csirx_cphy_init) */

#define CDPHY_RX_ANA_0          0x0000u
#define CDPHY_RX_ANA_1          0x0004u
#define CDPHY_RX_ANA_2          0x0008u
#define CDPHY_RX_ANA_3          0x000cu
#define CDPHY_RX_ANA_4          0x0010u
#define CDPHY_RX_ANA_5          0x0014u
#define CDPHY_RX_ANA_6          0x0018u
#define CDPHY_RX_ANA_7          0x001cu
#define CDPHY_RX_ANA_8          0x0020u
#define CDPHY_RX_ANA_9          0x0024u
#define CDPHY_RX_ANA_SETTING_0  0x00f0u

#define DPHY_RX_LANE_EN         0x0000u
#define DPHY_RX_LANE_SELECT     0x0004u
#define DPHY_RX_CLK_LANE0_HS    0x0010u
#define DPHY_RX_CLK_LANE1_HS    0x0014u
#define DPHY_RX_DATA_LANE_HS(l) (0x0020u + ((l) * 4u))

/* ---- MT6789 ISP6s SENINF (0x1a004000, size 0xa000) ---- */
#define SENINF_TOP_MUX_CTRL_0   0x0010u
#define SENINF_TOP_MUX_CTRL_1   0x0014u
#define SENINF_TOP_PHY_CSI0     0x0060u
#define SENINF_TOP_PHY_CSI1     0x0064u
#define SENINF_TOP_PHY_CSI2     0x0068u /* DPHY_EN(0), CPHY_EN(1), CPHY_MODE[9:8] */

#define SENINF_CTRL_OFF(idx)    (0x0200u + ((idx) * 0x1000u))
#define SENINF_CSI2_CTRL_OFF(i) (0x0210u + ((i) * 0x1000u))
#define SENINF_TM_CTRL_OFF(i)   (0x0220u + ((i) * 0x1000u))
#define SENINF_CSI2_BASE(idx)   (0x0a00u + ((idx) * 0x1000u))

#define CSI2_EN                 0x0000u
#define CSI2_OPT                0x0004u
#define CSI2_HDR_MODE_0         0x0008u
#define CSI2_RESYNC_MERGE_CTRL  0x0010u
#define CSI2_S0_DI_CTRL         0x0020u
#define CSI2_CH0_CTRL           0x0060u
#define CSI2_IRQ_STATUS         0x00c8u
#define CSI2_LINE_FRAME_NUM     0x00d0u
#define CSI2_PACKET_CNT_STATUS  0x00dcu
#define CSI2_DBG_CTRL           0x00e0u

#define SENINF_CAM_MUX_CTRL_0   0x0400u /* CAM_MUX 0..3 */
#define SENINF_CAM_MUX_CTRL_1   0x0404u /* CAM_MUX 4..7 */
#define SENINF_CAM_MUX_CTRL_2   0x0408u /* CAM_MUX 8..11 */
#define SENINF_CAM_MUX_CTRL_3   0x040cu /* CAM_MUX 12 */
#define SENINF_CAM_MUX_EN       0x0410u /* bits 0..12 */
#define SENINF_CAM_MUX_CHK_EN   0x0418u /* bits 0..12 */
#define SENINF_CAM_MUX_OPT(n)   (0x0420u + ((n) * 4u))
#define SENINF_CAM_MUX_CHK0(n)  (0x0500u + ((n) * 0x10u))
#define SENINF_CAM_MUX_CHK_RES(n) (0x0508u + ((n) * 0x10u))
#define SENINF_CAM_MUX_COUNT    13u
#define SENINF1_TM_CTL          0x0608u /* bit 0: TM_EN, [8:4]: TM_PAT (0xC = color bars) */
#define SENINF1_TM_SIZE         0x060cu /* [31:16]: LINE, [15:0]: PXL */
#define SENINF1_TM_CLK          0x0610u /* [7:0]: TM_CLK_CNT */
#define SENINF1_TM_DUM          0x0618u /* [31:16]: VSYNC, [15:0]: DUMMYPXL */
#define SENINF_MUX1_CTRL_0      0x0d00u /* bit 0: MUX_EN, bits [2:1]: SW_RST */
#define SENINF_MUX1_CTRL_1      0x0d04u /* [3:0]: SRC_SEL (1=TM, 8=MIPI), [9:8]: PIX_MODE, [21:16]: FIFO_PUSH */
#define SENINF_MUX1_OPT         0x0d08u /* bit 16: HSYNC_POL, bit 17: VSYNC_POL */
#define SENINF_MUX1_SIZE        0x0d30u /* [31:16]: RCV_VSIZE, [15:0]: RCV_HSIZE */

#define SENINF_SRC_TEST_MODEL   1u
#define SENINF_SRC_MIPI_SENSOR  8u
#define SENINF_IDX_1            0u      /* CSI_PORT_0  -> SENINF_1 (cam1 OV20B40 / TM) */
#define SENINF_IDX_3            2u      /* CSI_PORT_1  -> SENINF_3 (cam0 S5KHM6) */
#define SENINF_IDX_6            5u      /* CSI_PORT_2B -> SENINF_6 (cam3 SC202V) */

/* ---- MT6789 ISP6s CAMSV2 (0x1a092000, size 0x1000) ---- */
#define CAMSV_MODULE_EN         0x0010u /* TG_EN(0), PAK_EN(2), PAK_SEL(3), IMGO_EN(4), DB_EN(30) */
#define CAMSV_FMT_SEL           0x0014u /* TG1_FMT [2:0]: 0=RAW8, 1=RAW10 */
#define CAMSV_INT_EN            0x0018u
#define CAMSV_INT_STATUS        0x001cu
#define CAMSV_SW_CTL            0x0020u /* bit 0: IMGO_RST_TRIG, bit 1: RST_ST, bit 2: SW_RST */
#define CAMSV_FBC_CNT_SET       0x002cu /* bit 0: RCNT_INC1 */
#define CAMSV_CLK_EN            0x0030u /* TG_DP(0), PAK_DP(2), IMGO_DP(15) */
#define CAMSV_PAK               0x004cu /* PAK_MODE [4:0]: 0x08=RAW8, 0x09=RAW10, 0x0a=RAW12 */
#define CAMSV_DCIF_SET          0x0058u /* bit 7: MASK_DB_LOAD */
#define CAMSV_SUB_CTRL          0x005cu /* bit 0: CENTRAL_SUB_EN */
#define CAMSV_TG_SEN_MODE       0x0130u /* bit 0: CMOS_EN, bit 16: TIME_STP_EN */
#define CAMSV_TG_VF_CON         0x0134u /* bit 0: VFDATA_EN, bit 1: SINGLE_MODE */
#define CAMSV_TG_SEN_GRAB_PXL   0x0138u
#define CAMSV_TG_SEN_GRAB_LIN   0x013cu
#define CAMSV_TG_INTER_ST       0x016cu
#define CAMSV_TG_TIME_STAMP     0x01a0u
#define CAMSV_TG_SUB_PERIOD     0x01a4u
#define CAMSV_PAK_CON           0x02d0u /* [20:16]: PAK_IN_BIT = 14 (0x000e0000) */
#define CAMSV_DMA_SOFT_RSTSTAT  0x0400u
#define CAMSV_DMA_SPECIAL_EN    0x0418u /* |= 0x61000000 */
#define CAMSV_IMGO_BASE_ADDR    0x0420u
#define CAMSV_IMGO_OFST_ADDR    0x0428u
#define CAMSV_IMGO_XSIZE        0x0430u /* bytes - 1 */
#define CAMSV_IMGO_YSIZE        0x0434u /* lines - 1 */
#define CAMSV_IMGO_STRIDE       0x0438u /* stride | 0x08010000 (1-pix RAW BusSizeCal=1) */
#define CAMSV_IMGO_CON          0x043cu /* 0x80000080 */
#define CAMSV_IMGO_CON2         0x0440u /* 0x00400030 */
#define CAMSV_IMGO_CON3         0x0444u /* 0x00200010 */
#define CAMSV_IMGO_CROP         0x0448u
#define CAMSV_DMA_RSV1          0x07b0u /* &= 0x7fffffff */
#define CAMSV_DMA_RSV6          0x07c4u /* = 0xffffffff */
#define CAMSV_IMGO_FH_EN        0x0800u /* bit 0: FH_EN */
#define CAMSV_IMGO_FH_BASE_ADDR 0x0804u
#define CAMSV_FBC_IMGO_CTL1     0x0a00u /* FBC_EN(15) | FBC_MODE(11) | LOCK/DB(10) = 0x8c00 */
#define CAMSV_FBC_IMGO_CTL2     0x0a04u /* RCNT[7:0], WCNT[15:8], FBC_CNT[24:16] */

#define CAMSV_INT_VS1           (1u << 0)
#define CAMSV_INT_SOF           (1u << 6)
#define CAMSV_INT_PASS1_DON     (1u << 11)
#define CAMSV_INT_SW_PASS1_DON  (1u << 12)
#define CAMSV_INT_ENABLE_VAL    0x00031871u

/* ---- M2/M3 capture modes & RAW10 DMA geometries ---- */
enum cam_m3_mode {
	CAM_MODE_OFF            = 0,
	CAM_MODE_OV20B40_720P   = 1, /* cam1 front 1280x720  RAW10 (4-lane D-PHY, CSI_PORT_0) */
	CAM_MODE_TEST_MODEL     = 2, /* SENINF1 TM  640x480  RAW10 */
	CAM_MODE_SC202V_MACRO   = 3, /* cam3 macro 1600x1200 RAW10 (1-lane D-PHY, CSI_PORT_2B) */
	CAM_MODE_S5KHM6_1080P   = 4, /* cam0 main  1920x1080 RAW10 (3-trio C-PHY, CSI_PORT_1) */
	CAM_MODE_OV20B40_5MP    = 5, /* cam1 front 2592x1944 RAW10 (4-lane D-PHY, CSI_PORT_0) */
	CAM_MODE_S5KHM6_12MP    = 6, /* cam0 main  4000x3000 RAW10 (3-trio C-PHY, CSI_PORT_1) */
};

#define CAM_M2A_WIDTH           640u
#define CAM_M2A_HEIGHT          480u
#define CAM_M2A_STRIDE          800u    /* 640 * 10 / 8 */
#define CAM_M2B_WIDTH           1600u
#define CAM_M2B_HEIGHT          1200u
#define CAM_M2B_STRIDE          2000u   /* 1600 * 10 / 8 */
#define CAM_M3_DMA_PREF_BYTES   0x01000000u /* 16 MiB: 3x 1080p ring or 1x 12MP still */
#define CAM_M3_DMA_MIN_BYTES    0x00800000u /*  8 MiB fallback: 3x 1080p ring */
#define CAM_M2_POISON           0x5au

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

#define CAM_I2C_CTL_WR          ((1u << 3) | (1u << 5))
#define CAM_I2C_CTL_WRRD        ((1u << 1) | (1u << 3) | (1u << 4) | (1u << 5))
#define CAM_I2C_STAT_COMP       (1u << 0)
#define CAM_I2C_STAT_ERR_MASK   0x000eu
#define CAM_I2C_TIMING_SAFE     0x0528u /* ~52 kHz robust open-drain */
#define CAM_I2C_TIMING_FAST     0x0114u /* ~312 kHz Fast-Mode for large sensor init tables */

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

/* SC202V / SC202CS 1600x1200 RAW10 1-lane MIPI init table (sc202csmacromipi_Sensor.c, 4x analog gain) */
static const struct cam_reg_u8 sc202v_init_1600x1200[] = {
	{ 0x0100u, 0x00u }, { 0x36e9u, 0x80u }, { 0x36e9u, 0x24u }, { 0x301fu, 0x01u },
	{ 0x3301u, 0xffu }, { 0x3304u, 0x68u }, { 0x3306u, 0x40u }, { 0x3308u, 0x08u },
	{ 0x3309u, 0xa8u }, { 0x330bu, 0xb0u }, { 0x330cu, 0x18u }, { 0x330du, 0xffu },
	{ 0x330eu, 0x20u }, { 0x331eu, 0x59u }, { 0x331fu, 0x99u }, { 0x3333u, 0x10u },
	{ 0x335eu, 0x06u }, { 0x335fu, 0x08u }, { 0x3364u, 0x1fu }, { 0x337cu, 0x02u },
	{ 0x337du, 0x0au }, { 0x338fu, 0xa0u }, { 0x3390u, 0x01u }, { 0x3391u, 0x03u },
	{ 0x3392u, 0x1fu }, { 0x3393u, 0xffu }, { 0x3394u, 0xffu }, { 0x3395u, 0xffu },
	{ 0x33a2u, 0x04u }, { 0x33adu, 0x0cu }, { 0x33b1u, 0x20u }, { 0x33b3u, 0x38u },
	{ 0x33f9u, 0x40u }, { 0x33fbu, 0x48u }, { 0x33fcu, 0x0fu }, { 0x33fdu, 0x1fu },
	{ 0x349fu, 0x03u }, { 0x34a6u, 0x03u }, { 0x34a7u, 0x1fu }, { 0x34a8u, 0x38u },
	{ 0x34a9u, 0x30u }, { 0x34abu, 0xb0u }, { 0x34adu, 0xb0u }, { 0x34f8u, 0x1fu },
	{ 0x34f9u, 0x20u }, { 0x3630u, 0xa0u }, { 0x3631u, 0x92u }, { 0x3632u, 0x64u },
	{ 0x3633u, 0x43u }, { 0x3637u, 0x49u }, { 0x363au, 0x85u }, { 0x363cu, 0x0fu },
	{ 0x3650u, 0x31u }, { 0x3670u, 0x0du }, { 0x3674u, 0xc0u }, { 0x3675u, 0xa0u },
	{ 0x3676u, 0xa0u }, { 0x3677u, 0x92u }, { 0x3678u, 0x96u }, { 0x3679u, 0x9au },
	{ 0x367cu, 0x03u }, { 0x367du, 0x0fu }, { 0x367eu, 0x01u }, { 0x367fu, 0x0fu },
	{ 0x3698u, 0x83u }, { 0x3699u, 0x86u }, { 0x369au, 0x8cu }, { 0x369bu, 0x94u },
	{ 0x36a2u, 0x01u }, { 0x36a3u, 0x03u }, { 0x36a4u, 0x07u }, { 0x36aeu, 0x0fu },
	{ 0x36afu, 0x1fu }, { 0x36bdu, 0x22u }, { 0x36beu, 0x22u }, { 0x36bfu, 0x22u },
	{ 0x36d0u, 0x01u }, { 0x370fu, 0x02u }, { 0x3721u, 0x6cu }, { 0x3722u, 0x8du },
	{ 0x3725u, 0xc5u }, { 0x3727u, 0x14u }, { 0x3728u, 0x04u }, { 0x37b7u, 0x04u },
	{ 0x37b8u, 0x04u }, { 0x37b9u, 0x06u }, { 0x37bdu, 0x07u }, { 0x37beu, 0x0fu },
	{ 0x3901u, 0x02u }, { 0x3903u, 0x40u }, { 0x3905u, 0x8du }, { 0x3907u, 0x00u },
	{ 0x3908u, 0x41u }, { 0x391fu, 0x41u }, { 0x3933u, 0x80u }, { 0x3934u, 0x02u },
	{ 0x3937u, 0x6fu }, { 0x393au, 0x01u }, { 0x393du, 0x01u }, { 0x393eu, 0xc0u },
	{ 0x39ddu, 0x41u }, { 0x3e00u, 0x00u }, { 0x3e01u, 0x4du }, { 0x3e02u, 0xc0u },
	{ 0x3e09u, 0x03u }, { 0x3e07u, 0x80u }, { 0x4509u, 0x28u }, { 0x450du, 0x61u },
	{ 0x3221u, 0x66u },
};

struct cam_probe_result {
	bool found;
	uint8_t addr7;
	uint16_t chip_id;
	bool eeprom_ok;
	uint16_t last_i2c_st;
};

static vm_offset_t c_topckgen, c_infra, c_gpio, c_spm, c_impen, c_pwrap;
static vm_offset_t c_camsys, c_larb13, c_smi_sub0, c_seninf, c_camsv2, c_mipi_rx;
static vm_offset_t c_i2c[CAM_BUS_COUNT];
static struct cam_probe_result cam_results[4];
static uint32_t cam_detected_mask;
static char cam_probe_summary[256] = "disabled";

/* ---- M2-A / M2-B state ---- */
static uint32_t cam_m2_level;
static vm_offset_t cam_m2_dma_va;
static uint64_t cam_m2_dma_pa;
static uint32_t cam_m2_dma_bytes;
static uint32_t cam_m2_slot_stride;
static uint32_t cam_m2_width;
static uint32_t cam_m2_height;
static uint32_t cam_m2_stride;
static uint32_t cam_m2_frame_bytes;
static uint32_t cam_m2_bayer;
static uint32_t cam_m2_best_slot;
static bool cam_m2_ready;
static bool cam_m2_dev_made;
static uint32_t cam_m2_busy;
static uint32_t cam_m2_seq;
static uint32_t cam_m2_gain = 0x04u;       /* coarse gain 0..15 (0=1x,1=2x,3=4x,7=8x,15=16x) */
static uint32_t cam_m2_exposure = 2600u;   /* exposure lines/half-lines (16..6200) */
static uint32_t cam_m3_focus = 380u;       /* S5KHM6 VCM DAC position (0..1023, GT9764/PD9302 @ i2c2 0x0c) */
static uint8_t  cam_m3_vcm_addr7 = 0x0cu;
static uint32_t cam_m3_ae_dirty;
static uint32_t cam_m3_af_dirty;
static uint32_t cam_m3_vcm_ok;
static uint32_t cam_m3_read_slot = 0xffffffffu; /* pinned slot during /dev/mtkcam0 uiomove (zero tearing) */
static uint32_t cam_m3_stream_target;      /* requested continuous mode (0=stop, 1..5=run) */
static uint32_t cam_m3_stream_active;      /* currently active streaming mode (0=idle) */
#ifndef HAKIOS_MMIO_TEST
static uint32_t cam_m3_stream_thread_up;
#endif
static uint64_t cam_m3_last_read_ns;       /* idle watchdog timestamp */
static uint64_t cam_m2_capture_time;
static char cam_m2_summary[384] = "disabled";

/* ---- MMIO & cache primitives (redirected to model hooks under HAKIOS_MMIO_TEST) ---- */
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
static inline void cam_cache_flush_inval(vm_offset_t va, size_t len) { (void)va; (void)len; }
#else
static inline uint32_t cam_rd32(vm_offset_t b, uint32_t o) { return *(volatile uint32_t *)(b + o); }
static inline void cam_wr32(vm_offset_t b, uint32_t o, uint32_t v) { *(volatile uint32_t *)(b + o) = v; }
static inline uint16_t cam_rd16(vm_offset_t b, uint32_t o) { return *(volatile uint16_t *)(b + o); }
static inline void cam_wr16(vm_offset_t b, uint32_t o, uint16_t v) { *(volatile uint16_t *)(b + o) = v; }
static inline uint8_t cam_rd8(vm_offset_t b, uint32_t o) { return *(volatile uint8_t *)(b + o); }
static inline void cam_wr8(vm_offset_t b, uint32_t o, uint8_t v) { *(volatile uint8_t *)(b + o) = v; }
static inline void cam_dsb(void) { __asm__ volatile ("dsb sy" ::: "memory"); }
static inline void
cam_cache_flush_inval(vm_offset_t va, size_t len)
{
	uintptr_t p = (uintptr_t)va & ~(uintptr_t)63u;
	uintptr_t end = (uintptr_t)va + len;

	for (; p < end; p += 64u) {
		__asm__ volatile ("dc civac, %0" : : "r" (p) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}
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
		cam_wr32(c_topckgen, m->clr_off, (0x7u << m->mux_shift) | (1u << m->pdn_bit));
		cam_wr32(c_topckgen, m->set_off, TOP_CAMTG_MUX_24M << m->mux_shift);
		cam_wr32(c_topckgen, TOP_CLK_CFG_UPDATE, 1u << m->upd_bit);
		cam_dsb();
		delay(50);
		cam_gpio_mode(m->gpio_pin, 1u);
	} else {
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

	cam_wr32(c_topckgen, TOP_CLK_CFG_10_CLR, 1u << 15);
	cam_wr32(c_topckgen, TOP_CLK_CFG_UPDATE1, 1u << 10);
	cam_wr32(c_infra, INFRA_CG_CLR_I2C, 1u << 11);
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

static bool
cam_i2c_write8(enum cam_bus_id bus, uint8_t addr7, uint16_t reg, uint8_t val)
{
	if (bus >= CAM_BUS_COUNT) {
		return false;
	}
	vm_offset_t base = c_i2c[bus];

	cam_wr16(base, CAM_I2C_INTR_STAT, 0x03ffu);
	cam_wr16(base, CAM_I2C_FIFO_ADDR_CLR, 1u);
	cam_wr16(base, CAM_I2C_INTR_MASK, 0u);
	cam_wr16(base, CAM_I2C_CONTROL, CAM_I2C_CTL_WR);
	cam_wr16(base, CAM_I2C_SLAVE_ADDR1, (uint16_t)(addr7 << 1));
	cam_wr16(base, CAM_I2C_TRANSFER_LEN, 3u);
	cam_wr16(base, CAM_I2C_TRANSFER_AUX, 0u);
	cam_wr16(base, CAM_I2C_TRANSAC_LEN, 1u);
	cam_wr16(base, CAM_I2C_DELAY_LEN, 2u);

	cam_wr8(base, CAM_I2C_DATA_PORT, (uint8_t)(reg >> 8));
	cam_wr8(base, CAM_I2C_DATA_PORT, (uint8_t)(reg & 0xffu));
	cam_wr8(base, CAM_I2C_DATA_PORT, val);
	cam_dsb();
	cam_wr16(base, CAM_I2C_START, 1u);

	for (uint32_t spin = 0; spin < 50000u; spin++) {
		uint16_t st = cam_rd16(base, CAM_I2C_INTR_STAT);
		if (st & (CAM_I2C_STAT_COMP | CAM_I2C_STAT_ERR_MASK)) {
			bool ok = (st & CAM_I2C_STAT_ERR_MASK) == 0u;
			cam_wr16(base, CAM_I2C_INTR_STAT, 0x03ffu);
			if (!ok) {
				cam_i2c_reset_bus(base);
			}
			return ok;
		}
		delay(1);
	}

	cam_i2c_reset_bus(base);
	return false;
}

static void
cam_i2c_set_fast(enum cam_bus_id bus, bool fast)
{
	if (bus >= CAM_BUS_COUNT) {
		return;
	}
	uint16_t t = fast ? CAM_I2C_TIMING_FAST : CAM_I2C_TIMING_SAFE;
	cam_wr16(c_i2c[bus], CAM_I2C_TIMING, t);
	cam_wr16(c_i2c[bus], CAM_I2C_LTIMING, t);
	cam_dsb();
}

static bool
cam_i2c_write_bytes(enum cam_bus_id bus, uint8_t addr7, const uint8_t *buf, uint16_t len)
{
	if (bus >= CAM_BUS_COUNT || len == 0u || len > 16u) {
		return false;
	}
	vm_offset_t base = c_i2c[bus];

	cam_wr16(base, CAM_I2C_INTR_STAT, 0x03ffu);
	cam_wr16(base, CAM_I2C_FIFO_ADDR_CLR, 1u);
	cam_wr16(base, CAM_I2C_INTR_MASK, 0u);
	cam_wr16(base, CAM_I2C_CONTROL, CAM_I2C_CTL_WR);
	cam_wr16(base, CAM_I2C_SLAVE_ADDR1, (uint16_t)(addr7 << 1));
	cam_wr16(base, CAM_I2C_TRANSFER_LEN, len);
	cam_wr16(base, CAM_I2C_TRANSFER_AUX, 0u);
	cam_wr16(base, CAM_I2C_TRANSAC_LEN, 1u);
	cam_wr16(base, CAM_I2C_DELAY_LEN, 2u);

	for (uint16_t i = 0; i < len; i++) {
		cam_wr8(base, CAM_I2C_DATA_PORT, buf[i]);
	}
	cam_dsb();
	cam_wr16(base, CAM_I2C_START, 1u);

	for (uint32_t spin = 0; spin < 50000u; spin++) {
		uint16_t st = cam_rd16(base, CAM_I2C_INTR_STAT);
		if (st & (CAM_I2C_STAT_COMP | CAM_I2C_STAT_ERR_MASK)) {
			bool ok = (st & CAM_I2C_STAT_ERR_MASK) == 0u;
			cam_wr16(base, CAM_I2C_INTR_STAT, 0x03ffu);
			if (!ok) {
				cam_i2c_reset_bus(base);
			}
			return ok;
		}
		delay(1);
	}

	cam_i2c_reset_bus(base);
	return false;
}

static bool
cam_i2c_write16(enum cam_bus_id bus, uint8_t addr7, uint16_t reg, uint16_t val)
{
	uint8_t b[4] = {
		(uint8_t)(reg >> 8), (uint8_t)(reg & 0xffu),
		(uint8_t)(val >> 8), (uint8_t)(val & 0xffu),
	};
	return cam_i2c_write_bytes(bus, addr7, b, 4u);
}

static void
cam_i2c_write8_table(enum cam_bus_id bus, uint8_t addr7,
    const struct cam_reg_u8 *tbl, size_t count, uint32_t *ok_cnt, uint32_t *fail_cnt)
{
	for (size_t i = 0; i < count; i++) {
		if (cam_i2c_write8(bus, addr7, tbl[i].reg, tbl[i].val)) {
			(*ok_cnt)++;
		} else {
			(*fail_cnt)++;
		}
	}
}

static bool
cam_s5k_special_reg(uint16_t r)
{
	return r == 0xfcfcu || r == 0x6028u || r == 0x602au || r == 0x6f12u ||
	    r == 0x0100u || r == 0x0103u || r == 0x6010u;
}

static void
cam_i2c_write16_table(enum cam_bus_id bus, uint8_t addr7,
    const struct cam_reg_u16 *tbl, size_t count, uint32_t *ok_cnt, uint32_t *fail_cnt)
{
	size_t i = 0;
	while (i < count) {
		size_t run = 1;
		if (!cam_s5k_special_reg(tbl[i].reg)) {
			while (run < 6u && (i + run) < count &&
			    !cam_s5k_special_reg(tbl[i + run].reg) &&
			    tbl[i + run].reg == (uint16_t)(tbl[i + run - 1u].reg + 2u)) {
				run++;
			}
		}
		if (run > 1u) {
			uint8_t buf[14];
			buf[0] = (uint8_t)(tbl[i].reg >> 8);
			buf[1] = (uint8_t)(tbl[i].reg & 0xffu);
			for (size_t k = 0; k < run; k++) {
				buf[2u + k * 2u] = (uint8_t)(tbl[i + k].val >> 8);
				buf[3u + k * 2u] = (uint8_t)(tbl[i + k].val & 0xffu);
			}
			if (cam_i2c_write_bytes(bus, addr7, buf, (uint16_t)(2u + run * 2u))) {
				*ok_cnt += (uint32_t)run;
				i += run;
				continue;
			}
		}
		if (cam_i2c_write16(bus, addr7, tbl[i].reg, tbl[i].val)) {
			(*ok_cnt)++;
		} else {
			(*fail_cnt)++;
		}
		i++;
	}
}

/* ---- Slot power sequencing & chip_id probe (M1) ---- */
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

/* ==============================================================================================
 * Milestone M2-A & M2-B: MT6789 CAM PD + Clocks + SMI_LARB13 + MIPI_RX + SENINF + CAMSV2 DMA
 * ============================================================================================== */

static bool
cam_poll32(vm_offset_t base, uint32_t off, uint32_t mask, uint32_t expect, uint32_t timeout_us)
{
	for (uint32_t elapsed = 0; elapsed <= timeout_us; elapsed += 10u) {
		if ((cam_rd32(base, off) & mask) == expect) {
			return true;
		}
		delay(10);
	}
	return (cam_rd32(base, off) & mask) == expect;
}

struct cam_m2_clk_save {
	uint32_t cfg2;
	uint32_t cfg10;
	uint32_t cfg11;
	uint32_t cfg14;
};

static void
cam_m2_topclks_on(struct cam_m2_clk_save *sv)
{
	sv->cfg2  = cam_rd32(c_topckgen, TOP_CLK_CFG_2);
	sv->cfg10 = cam_rd32(c_topckgen, TOP_CLK_CFG_10);
	sv->cfg11 = cam_rd32(c_topckgen, TOP_CLK_CFG_11);
	sv->cfg14 = cam_rd32(c_topckgen, TOP_CLK_CFG_14);

	cam_wr32(c_topckgen, TOP_CLK_CFG_2_CLR, (0xfu << 16) | (1u << 23));
	cam_wr32(c_topckgen, TOP_CLK_CFG_2_SET, TOP_CAM_MUX_416M << 16);
	cam_wr32(c_topckgen, TOP_CLK_CFG_UPDATE, 1u << 10);

	cam_wr32(c_topckgen, TOP_CLK_CFG_10_CLR, (0x7u << 16) | (1u << 23) | (0x7u << 24) | (1u << 31));
	cam_wr32(c_topckgen, TOP_CLK_CFG_10_SET, (TOP_SENINF_MUX_312M << 16) | (TOP_SENINF_MUX_312M << 24));

	cam_wr32(c_topckgen, TOP_CLK_CFG_11_CLR, (0x7u << 0) | (1u << 7) | (0x7u << 8) | (1u << 15));
	cam_wr32(c_topckgen, TOP_CLK_CFG_11_SET, (TOP_SENINF_MUX_312M << 0) | (TOP_SENINF_MUX_312M << 8));

	cam_wr32(c_topckgen, TOP_CLK_CFG_14_CLR, (0x3u << 16) | (1u << 23));
	cam_wr32(c_topckgen, TOP_CLK_CFG_14_SET, TOP_CAMTM_MUX_208M << 16);

	cam_wr32(c_topckgen, TOP_CLK_CFG_UPDATE1,
	    (1u << 11) | (1u << 12) | (1u << 13) | (1u << 14) | (1u << 27));
	cam_dsb();
	delay(100);
}

static void
cam_m2_topclks_restore(const struct cam_m2_clk_save *sv)
{
	if (sv->cfg2 & (1u << 23)) {
		cam_wr32(c_topckgen, TOP_CLK_CFG_2_SET, 1u << 23);
		cam_wr32(c_topckgen, TOP_CLK_CFG_UPDATE, 1u << 10);
	}
	uint32_t upd1 = 0u;
	if (sv->cfg10 & (1u << 23)) {
		cam_wr32(c_topckgen, TOP_CLK_CFG_10_SET, 1u << 23);
		upd1 |= (1u << 11);
	}
	if (sv->cfg10 & (1u << 31)) {
		cam_wr32(c_topckgen, TOP_CLK_CFG_10_SET, 1u << 31);
		upd1 |= (1u << 12);
	}
	if (sv->cfg11 & (1u << 7)) {
		cam_wr32(c_topckgen, TOP_CLK_CFG_11_SET, 1u << 7);
		upd1 |= (1u << 13);
	}
	if (sv->cfg11 & (1u << 15)) {
		cam_wr32(c_topckgen, TOP_CLK_CFG_11_SET, 1u << 15);
		upd1 |= (1u << 14);
	}
	if (sv->cfg14 & (1u << 23)) {
		cam_wr32(c_topckgen, TOP_CLK_CFG_14_SET, 1u << 23);
		upd1 |= (1u << 27);
	}
	if (upd1 != 0u) {
		cam_wr32(c_topckgen, TOP_CLK_CFG_UPDATE1, upd1);
	}
	cam_dsb();
}

static int
cam_m2_spm_on(void)
{
	uint32_t sta1 = cam_rd32(c_spm, SPM_PWR_STATUS);
	uint32_t sta2 = cam_rd32(c_spm, SPM_PWR_STATUS_2ND);

	if ((sta1 & SPM_CAM_STA_BIT) && (sta2 & SPM_CAM_STA_BIT)) {
		cam_say("M2: CAM PD already ON (sta=%#x/%#x)", sta1, sta2);
		return -1;
	}

	cam_say("M2: powering on SPM CAM PD (con=%#x)", cam_rd32(c_spm, SPM_CAM_PWR_CON));
	uint32_t con = cam_rd32(c_spm, SPM_CAM_PWR_CON);
	con |= SPM_PWR_ON;
	cam_wr32(c_spm, SPM_CAM_PWR_CON, con);
	cam_dsb();
	if (!cam_poll32(c_spm, SPM_PWR_STATUS, SPM_CAM_STA_BIT, SPM_CAM_STA_BIT, 20000u)) {
		cam_say("M2: SPM CAM PWR_ON timeout (sta=%#x)", cam_rd32(c_spm, SPM_PWR_STATUS));
		return 0;
	}

	con |= SPM_PWR_ON_2ND;
	cam_wr32(c_spm, SPM_CAM_PWR_CON, con);
	cam_dsb();
	if (!cam_poll32(c_spm, SPM_PWR_STATUS_2ND, SPM_CAM_STA_BIT, SPM_CAM_STA_BIT, 20000u)) {
		cam_say("M2: SPM CAM PWR_ON_2ND timeout (sta2=%#x)", cam_rd32(c_spm, SPM_PWR_STATUS_2ND));
		return 0;
	}

	con &= ~SPM_PWR_CLK_DIS;
	cam_wr32(c_spm, SPM_CAM_PWR_CON, con);
	cam_dsb();

	con &= ~SPM_PWR_ISO;
	cam_wr32(c_spm, SPM_CAM_PWR_CON, con);
	cam_dsb();

	con |= SPM_PWR_RST_B;
	cam_wr32(c_spm, SPM_CAM_PWR_CON, con);
	cam_dsb();

	con &= ~SPM_SRAM_PDN;
	cam_wr32(c_spm, SPM_CAM_PWR_CON, con);
	cam_dsb();
	if (!cam_poll32(c_spm, SPM_CAM_PWR_CON, SPM_SRAM_PDN_ACK, 0u, 20000u)) {
		cam_say("M2: SPM CAM SRAM awake timeout (con=%#x)", cam_rd32(c_spm, SPM_CAM_PWR_CON));
		return 0;
	}

	cam_wr32(c_infra, INFRA_MM_CAM_PROT_CLR, INFRA_MM_CAM_PROT_2ND);
	cam_dsb();
	cam_wr32(c_infra, INFRA_MM_CAM_PROT_CLR, INFRA_MM_CAM_PROT_1ST);
	cam_dsb();
	delay(50);
	return 1;
}

static bool
cam_m2_spm_off(void)
{
	cam_say("M2: powering off SPM CAM PD");

	cam_wr32(c_infra, INFRA_MM_CAM_PROT_SET, INFRA_MM_CAM_PROT_1ST);
	cam_dsb();
	bool ok1 = cam_poll32(c_infra, INFRA_MM_CAM_PROT_RDY, INFRA_MM_CAM_PROT_1ST, INFRA_MM_CAM_PROT_1ST, 20000u);
	cam_wr32(c_infra, INFRA_MM_CAM_PROT_SET, INFRA_MM_CAM_PROT_2ND);
	cam_dsb();
	bool ok2 = cam_poll32(c_infra, INFRA_MM_CAM_PROT_RDY, INFRA_MM_CAM_PROT_2ND, INFRA_MM_CAM_PROT_2ND, 20000u);
	if (!ok1 || !ok2) {
		cam_say("M2: MM_CAM bus prot ack timeout (ok=%u/%u rdy=%#x); keeping PD on",
		    ok1 ? 1u : 0u, ok2 ? 1u : 0u, cam_rd32(c_infra, INFRA_MM_CAM_PROT_RDY));
		return false;
	}

	uint32_t con = cam_rd32(c_spm, SPM_CAM_PWR_CON);
	con |= SPM_SRAM_PDN;
	cam_wr32(c_spm, SPM_CAM_PWR_CON, con);
	cam_dsb();
	(void)cam_poll32(c_spm, SPM_CAM_PWR_CON, SPM_SRAM_PDN_ACK, SPM_SRAM_PDN_ACK, 20000u);

	con |= SPM_PWR_ISO;
	cam_wr32(c_spm, SPM_CAM_PWR_CON, con);
	cam_dsb();

	con |= SPM_PWR_CLK_DIS;
	cam_wr32(c_spm, SPM_CAM_PWR_CON, con);
	cam_dsb();

	con &= ~SPM_PWR_RST_B;
	cam_wr32(c_spm, SPM_CAM_PWR_CON, con);
	cam_dsb();

	con &= ~(SPM_PWR_ON | SPM_PWR_ON_2ND);
	cam_wr32(c_spm, SPM_CAM_PWR_CON, con);
	cam_dsb();

	bool down = cam_poll32(c_spm, SPM_PWR_STATUS, SPM_CAM_STA_BIT, 0u, 20000u) &&
	    cam_poll32(c_spm, SPM_PWR_STATUS_2ND, SPM_CAM_STA_BIT, 0u, 20000u);
	cam_say("M2: SPM CAM PD off=%u (sta=%#x)", down ? 1u : 0u, cam_rd32(c_spm, SPM_PWR_STATUS));
	return down;
}

static void
cam_m2_smi_init(void)
{
	cam_wr32(c_smi_sub0, SMI_SUB_CLAMP_EN_CLR, 0xffu);
	cam_wr32(c_smi_sub0, SMI_SUB_L1LEN, 0xau);
	cam_wr32(c_smi_sub0, SMI_SUB_PREULTRA_MASK1, 0x2105u);
	cam_wr32(c_smi_sub0, SMI_SUB_DCM, 0x4f1u);
	cam_wr32(c_smi_sub0, SMI_SUB_DUMMY, 0x1u);
	cam_dsb();

	cam_wr32(c_larb13, SMI_LARB_SLP_CON, 0u);
	for (uint32_t p = 0; p < SMI_LARB13_PORT_COUNT; p++) {
		cam_wr32(c_larb13, SMI_LARB_NONSEC_CON(p), 0u);
		cam_wr32(c_larb13, SMI_LARB_OSTDL_PORT(p), smi_larb13_bwl[p]);
	}
	cam_wr32(c_larb13, SMI_LARB_CMD_THRT_CON, 0x370256u);
	cam_wr32(c_larb13, SMI_LARB_SW_FLAG, 0x1u);
	cam_dsb();
}

static uint32_t
cam_m2_seninf_mux_route(uint32_t seninf_idx, uint32_t src_sel, uint32_t pix_mode)
{
	/* Route seninf_idx -> SENINF_MUX1 (bits [3:0]) */
	cam_wr32(c_seninf, SENINF_TOP_MUX_CTRL_0, seninf_idx & 0xfu);
	cam_wr32(c_seninf, SENINF_TOP_MUX_CTRL_1, 0u);

	/* Preserve RG_SENINF_MUX_FIFO_PUSH_EN [21:16] (hardware default 0x1f/0x3f) */
	uint32_t m1_ctl1 = cam_rd32(c_seninf, SENINF_MUX1_CTRL_1);
	uint32_t m1_ctl1_rst = m1_ctl1;
	m1_ctl1 = (m1_ctl1 & ~0x0000030fu) | ((pix_mode & 0x3u) << 8) | (src_sel & 0xfu);
	if ((m1_ctl1 & (0x3fu << 16)) == 0u) {
		m1_ctl1 |= (0x3fu << 16);
	}
	cam_wr32(c_seninf, SENINF_MUX1_CTRL_1, m1_ctl1);

	uint32_t m1_opt = cam_rd32(c_seninf, SENINF_MUX1_OPT);
	cam_wr32(c_seninf, SENINF_MUX1_OPT, m1_opt & ~((1u << 16) | (1u << 17)));

	uint32_t m1_ctl0 = cam_rd32(c_seninf, SENINF_MUX1_CTRL_0) | 0x1u;
	cam_wr32(c_seninf, SENINF_MUX1_CTRL_0, m1_ctl0 | 0x6u);
	cam_dsb();
	delay(5);
	cam_wr32(c_seninf, SENINF_MUX1_CTRL_0, m1_ctl0 & ~0x6u);

	/* Route SENINF_MUX1 (0) -> all 13 CAM_MUX outputs */
	cam_wr32(c_seninf, SENINF_CAM_MUX_CTRL_0, 0u);
	cam_wr32(c_seninf, SENINF_CAM_MUX_CTRL_1, 0u);
	cam_wr32(c_seninf, SENINF_CAM_MUX_CTRL_2, 0u);
	cam_wr32(c_seninf, SENINF_CAM_MUX_CTRL_3, 0u);
	for (uint32_t n = 0; n < SENINF_CAM_MUX_COUNT; n++) {
		cam_wr32(c_seninf, SENINF_CAM_MUX_OPT(n), 0u);
		cam_wr32(c_seninf, SENINF_CAM_MUX_CHK0(n), 0u);
	}
	uint32_t all_cmux = (1u << SENINF_CAM_MUX_COUNT) - 1u;
	cam_wr32(c_seninf, SENINF_CAM_MUX_CHK_EN, all_cmux);
	cam_wr32(c_seninf, SENINF_CAM_MUX_EN, all_cmux);
	cam_dsb();
	return m1_ctl1_rst;
}

static uint32_t
cam_m2_seninf_tm_start(uint32_t width, uint32_t height)
{
	uint32_t m1_rst = cam_m2_seninf_mux_route(SENINF_IDX_1, SENINF_SRC_TEST_MODEL, 0u);

	cam_wr32(c_seninf, SENINF_TM_CTRL_OFF(SENINF_IDX_1),
	    cam_rd32(c_seninf, SENINF_TM_CTRL_OFF(SENINF_IDX_1)) | 0x1u);
	cam_wr32(c_seninf, SENINF_CTRL_OFF(SENINF_IDX_1),
	    cam_rd32(c_seninf, SENINF_CTRL_OFF(SENINF_IDX_1)) | 0x1u);
	cam_wr32(c_seninf, SENINF1_TM_SIZE, (height << 16) | width);
	cam_wr32(c_seninf, SENINF1_TM_CLK, (cam_rd32(c_seninf, SENINF1_TM_CLK) & ~0xffu) | 7u);
	cam_wr32(c_seninf, SENINF1_TM_DUM, (100u << 16) | 100u);
	uint32_t tm = (cam_rd32(c_seninf, SENINF1_TM_CTL) & ~0x1f0u) | (0x0cu << 4);
	cam_wr32(c_seninf, SENINF1_TM_CTL, tm);
	cam_wr32(c_seninf, SENINF1_TM_CTL, tm | 0x1u);
	cam_dsb();
	return m1_rst;
}

static void
cam_m2_seninf_tm_stop(void)
{
	cam_wr32(c_seninf, SENINF1_TM_CTL, 0u);
	cam_wr32(c_seninf, SENINF_TM_CTRL_OFF(SENINF_IDX_1), 0u);
	cam_wr32(c_seninf, SENINF_CTRL_OFF(SENINF_IDX_1), 0u);
	cam_wr32(c_seninf, SENINF_CAM_MUX_EN, 0u);
	cam_wr32(c_seninf, SENINF_MUX1_CTRL_0, 0u);
	cam_dsb();
}

/* ---- MT6789 MIPI CSI-2 D-PHY & C-PHY RX helpers (CSI_PORT_0, CSI_PORT_1, CSI_PORT_2B) ---- */
static void
cam_m2_phya_power(uint32_t ana_off, bool on)
{
	uint32_t a8 = cam_rd32(c_mipi_rx, ana_off + CDPHY_RX_ANA_8) & ~0x003f0000u;
	cam_wr32(c_mipi_rx, ana_off + CDPHY_RX_ANA_8, a8);
	uint32_t a0 = cam_rd32(c_mipi_rx, ana_off + CDPHY_RX_ANA_0) & ~0x3u;
	cam_wr32(c_mipi_rx, ana_off + CDPHY_RX_ANA_0, a0);
	cam_dsb();
	delay(200);

	if (on) {
		a0 |= 0x1u; /* RG_CSI0_BG_CORE_EN */
		cam_wr32(c_mipi_rx, ana_off + CDPHY_RX_ANA_0, a0);
		cam_dsb();
		delay(30);
		a0 |= 0x2u; /* RG_CSI0_BG_LPF_EN */
		cam_wr32(c_mipi_rx, ana_off + CDPHY_RX_ANA_0, a0);
		cam_dsb();
		delay(5);
		cam_wr32(c_mipi_rx, ana_off + CDPHY_RX_ANA_8, a8 | 0x003f0000u);
		cam_dsb();
		delay(5);
	}
}

static void
cam_m2_phya_init(uint32_t ana)
{
	uint32_t v;
	v = cam_rd32(c_mipi_rx, ana + CDPHY_RX_ANA_1);
	cam_wr32(c_mipi_rx, ana + CDPHY_RX_ANA_1, (v & ~0x00070f77u) | 0x00020844u);
	v = cam_rd32(c_mipi_rx, ana + CDPHY_RX_ANA_2);
	cam_wr32(c_mipi_rx, ana + CDPHY_RX_ANA_2, (v & ~0x77031f1fu) | 0x44001010u);
	v = cam_rd32(c_mipi_rx, ana + CDPHY_RX_ANA_3);
	cam_wr32(c_mipi_rx, ana + CDPHY_RX_ANA_3, (v & ~0x00001f1fu) | 0x00001010u);
	v = cam_rd32(c_mipi_rx, ana + CDPHY_RX_ANA_4);
	cam_wr32(c_mipi_rx, ana + CDPHY_RX_ANA_4, (v & ~0x00001f1fu) | 0x00001010u);
	v = cam_rd32(c_mipi_rx, ana + CDPHY_RX_ANA_5);
	cam_wr32(c_mipi_rx, ana + CDPHY_RX_ANA_5, (v & ~0x0000ff7fu) | 0x00000077u);
	v = cam_rd32(c_mipi_rx, ana + CDPHY_RX_ANA_9);
	cam_wr32(c_mipi_rx, ana + CDPHY_RX_ANA_9, (v & ~0xffff0000u) | 0x30030000u);
	v = cam_rd32(c_mipi_rx, ana + CDPHY_RX_ANA_SETTING_0);
	cam_wr32(c_mipi_rx, ana + CDPHY_RX_ANA_SETTING_0, (v & ~(0x3u << 16)) | (0x2u << 16));
}

static void
cam_m2_dphy_init(uint32_t dphy)
{
	cam_wr32(c_mipi_rx, dphy + DPHY_RX_CLK_LANE0_HS,
	    cam_rd32(c_mipi_rx, dphy + DPHY_RX_CLK_LANE0_HS) & ~0x00ff0000u);
	cam_wr32(c_mipi_rx, dphy + DPHY_RX_CLK_LANE1_HS,
	    cam_rd32(c_mipi_rx, dphy + DPHY_RX_CLK_LANE1_HS) & ~0x00ff0000u);
	for (uint32_t l = 0; l < 4u; l++) {
		uint32_t v = cam_rd32(c_mipi_rx, dphy + DPHY_RX_DATA_LANE_HS(l));
		cam_wr32(c_mipi_rx, dphy + DPHY_RX_DATA_LANE_HS(l), (v & ~0x20ffffffu) | 0x20271702u);
	}
}

static uint32_t
cam_m2_csi2b_start(void)
{
	const uint32_t ana = MIPIRX_CSI2B_ANA_OFF;
	const uint32_t dphy = MIPIRX_CSI2_DPHY_OFF;
	const uint32_t csi2 = SENINF_CSI2_BASE(SENINF_IDX_6);

	cam_m2_phya_init(ana);
	cam_m2_dphy_init(dphy);

	/* SENINF_6 CSI2 setting (1-lane D-PHY, VC0 DT=0x2b RAW10 -> CH0) */
	cam_wr32(c_seninf, csi2 + CSI2_DBG_CTRL,
	    cam_rd32(c_seninf, csi2 + CSI2_DBG_CTRL) | (1u << 17));
	cam_wr32(c_seninf, csi2 + CSI2_RESYNC_MERGE_CTRL,
	    cam_rd32(c_seninf, csi2 + CSI2_RESYNC_MERGE_CTRL) | (1u << 8));
	cam_wr32(c_seninf, csi2 + CSI2_OPT, cam_rd32(c_seninf, csi2 + CSI2_OPT) & ~0x1u);
	cam_wr32(c_seninf, csi2 + CSI2_EN, 0x1u); /* 1 data lane */
	cam_wr32(c_seninf, csi2 + CSI2_HDR_MODE_0,
	    cam_rd32(c_seninf, csi2 + CSI2_HDR_MODE_0) & ~0x7ffu);
	cam_wr32(c_seninf, csi2 + CSI2_S0_DI_CTRL, (0x2bu << 16) | (1u << 4) | 1u);
	cam_wr32(c_seninf, csi2 + CSI2_CH0_CTRL, (1u << 8));

	cam_wr32(c_seninf, SENINF_CSI2_CTRL_OFF(SENINF_IDX_6),
	    cam_rd32(c_seninf, SENINF_CSI2_CTRL_OFF(SENINF_IDX_6)) | 0x1u);
	cam_wr32(c_seninf, SENINF_CTRL_OFF(SENINF_IDX_6),
	    cam_rd32(c_seninf, SENINF_CTRL_OFF(SENINF_IDX_6)) | 0x1u);

	uint32_t v = cam_rd32(c_seninf, SENINF_TOP_PHY_CSI2);
	cam_wr32(c_seninf, SENINF_TOP_PHY_CSI2, (v & ~0x00000003u) | 0x00000001u);

	v = cam_rd32(c_mipi_rx, ana + CDPHY_RX_ANA_0);
	cam_wr32(c_mipi_rx, ana + CDPHY_RX_ANA_0, (v & ~0x00107700u) | (1u << 13));
	cam_dsb();
	cam_m2_phya_power(ana, true);

	cam_wr32(c_mipi_rx, dphy + DPHY_RX_LANE_SELECT, 0x80532041u);
	cam_wr32(c_mipi_rx, dphy + DPHY_RX_LANE_EN, 0x00000f03u);
	cam_dsb();

	return cam_m2_seninf_mux_route(SENINF_IDX_6, SENINF_SRC_MIPI_SENSOR, 0u);
}

static void
cam_m2_csi2b_stop(void)
{
	const uint32_t csi2 = SENINF_CSI2_BASE(SENINF_IDX_6);

	cam_wr32(c_seninf, csi2 + CSI2_EN, 0u);
	cam_wr32(c_seninf, SENINF_CSI2_CTRL_OFF(SENINF_IDX_6), 0u);
	cam_wr32(c_seninf, SENINF_CTRL_OFF(SENINF_IDX_6), 0u);
	cam_wr32(c_seninf, SENINF_CAM_MUX_EN, 0u);
	cam_wr32(c_seninf, SENINF_MUX1_CTRL_0, 0u);
	cam_wr32(c_mipi_rx, MIPIRX_CSI2_DPHY_OFF + DPHY_RX_LANE_EN, 0u);
	cam_m2_phya_power(MIPIRX_CSI2B_ANA_OFF, false);
	cam_dsb();
}

/* CSI_PORT_0 (4-lane D-PHY) -> SENINF_1 (cam1 OV20B40) */
static uint32_t
cam_m3_csi0_start(void)
{
	const uint32_t ana0 = MIPIRX_CSI0_ANA0_OFF;
	const uint32_t ana1 = MIPIRX_CSI0_ANA1_OFF;
	const uint32_t dphy = MIPIRX_CSI0_DPHY_OFF;
	const uint32_t csi2 = SENINF_CSI2_BASE(SENINF_IDX_1);

	cam_m2_phya_init(ana0);
	cam_m2_phya_init(ana1);
	cam_m2_dphy_init(dphy);

	cam_wr32(c_seninf, csi2 + CSI2_DBG_CTRL,
	    cam_rd32(c_seninf, csi2 + CSI2_DBG_CTRL) | (1u << 17));
	cam_wr32(c_seninf, csi2 + CSI2_RESYNC_MERGE_CTRL,
	    cam_rd32(c_seninf, csi2 + CSI2_RESYNC_MERGE_CTRL) | (1u << 8));
	cam_wr32(c_seninf, csi2 + CSI2_OPT, cam_rd32(c_seninf, csi2 + CSI2_OPT) & ~0x1u);
	cam_wr32(c_seninf, csi2 + CSI2_EN, 0xfu); /* 4 data lanes */
	cam_wr32(c_seninf, csi2 + CSI2_HDR_MODE_0,
	    cam_rd32(c_seninf, csi2 + CSI2_HDR_MODE_0) & ~0x7ffu);
	cam_wr32(c_seninf, csi2 + CSI2_S0_DI_CTRL, (0x2bu << 16) | (1u << 4) | 1u);
	cam_wr32(c_seninf, csi2 + CSI2_CH0_CTRL, (1u << 8));

	cam_wr32(c_seninf, SENINF_CSI2_CTRL_OFF(SENINF_IDX_1),
	    cam_rd32(c_seninf, SENINF_CSI2_CTRL_OFF(SENINF_IDX_1)) | 0x1u);
	cam_wr32(c_seninf, SENINF_CTRL_OFF(SENINF_IDX_1),
	    cam_rd32(c_seninf, SENINF_CTRL_OFF(SENINF_IDX_1)) | 0x1u);

	uint32_t v = cam_rd32(c_seninf, SENINF_TOP_PHY_CSI0);
	cam_wr32(c_seninf, SENINF_TOP_PHY_CSI0, (v & ~0x00000003u) | 0x00000001u);

	/* 4D1C D-PHY phyA_setting (libcam.halsensor.so 0x5b854..0x5b948) */
	v = cam_rd32(c_mipi_rx, ana0 + CDPHY_RX_ANA_0);
	cam_wr32(c_mipi_rx, ana0 + CDPHY_RX_ANA_0, (v & ~0x00107700u) | 0x00004700u);
	v = cam_rd32(c_mipi_rx, ana1 + CDPHY_RX_ANA_0);
	cam_wr32(c_mipi_rx, ana1 + CDPHY_RX_ANA_0, (v & ~0x00107700u) | 0x00000700u);
	cam_dsb();
	cam_m2_phya_power(ana0, true);
	cam_m2_phya_power(ana1, true);

	/* 4D1C D-PHY lane map (libcam.halsensor.so 0x5bd34..0x5bdb8) */
	cam_wr32(c_mipi_rx, dphy + DPHY_RX_LANE_SELECT, 0x80403102u);
	cam_wr32(c_mipi_rx, dphy + DPHY_RX_LANE_EN, 0x00000f01u);
	cam_dsb();

	return cam_m2_seninf_mux_route(SENINF_IDX_1, SENINF_SRC_MIPI_SENSOR, 0u);
}

static void
cam_m3_csi0_stop(void)
{
	const uint32_t csi2 = SENINF_CSI2_BASE(SENINF_IDX_1);

	cam_wr32(c_seninf, csi2 + CSI2_EN, 0u);
	cam_wr32(c_seninf, SENINF_CSI2_CTRL_OFF(SENINF_IDX_1), 0u);
	cam_wr32(c_seninf, SENINF_CTRL_OFF(SENINF_IDX_1), 0u);
	cam_wr32(c_seninf, SENINF_CAM_MUX_EN, 0u);
	cam_wr32(c_seninf, SENINF_MUX1_CTRL_0, 0u);
	cam_wr32(c_mipi_rx, MIPIRX_CSI0_DPHY_OFF + DPHY_RX_LANE_EN, 0u);
	cam_m2_phya_power(MIPIRX_CSI0_ANA0_OFF, false);
	cam_m2_phya_power(MIPIRX_CSI0_ANA1_OFF, false);
	cam_dsb();
}

/* CSI_PORT_1 (3-trio C-PHY) -> SENINF_3 (cam0 S5KHM6) */
static uint32_t
cam_m3_csi1_cphy_start(uint32_t pix_mode)
{
	const uint32_t ana0 = MIPIRX_CSI1_ANA0_OFF;
	const uint32_t ana1 = MIPIRX_CSI1_ANA1_OFF;
	const uint32_t cphy = MIPIRX_CSI1_CPHY_OFF;
	const uint32_t csi2 = SENINF_CSI2_BASE(SENINF_IDX_3);

	/* 1. hal_csirx_cphy_init + phyA_init */
	cam_wr32(c_mipi_rx, cphy + CPHY_RX_DETECT_CTRL,
	    cam_rd32(c_mipi_rx, cphy + CPHY_RX_DETECT_CTRL) | 0x10u);
	cam_m2_phya_init(ana0);
	cam_m2_phya_init(ana1);

	/* 2. hal_csirx_seninf_csi2_setting (C-PHY 3-trio: EN=7, OPT|=1, HDR_MODE_0=0x402) */
	cam_wr32(c_seninf, csi2 + CSI2_DBG_CTRL,
	    cam_rd32(c_seninf, csi2 + CSI2_DBG_CTRL) | (1u << 17));
	cam_wr32(c_seninf, csi2 + CSI2_RESYNC_MERGE_CTRL,
	    cam_rd32(c_seninf, csi2 + CSI2_RESYNC_MERGE_CTRL) | (1u << 8));
	cam_wr32(c_seninf, csi2 + CSI2_EN, 0x7u); /* 3 C-PHY trios */
	cam_wr32(c_seninf, csi2 + CSI2_OPT, cam_rd32(c_seninf, csi2 + CSI2_OPT) | 0x1u); /* CPHY_SEL=1 */
	uint32_t hdr = cam_rd32(c_seninf, csi2 + CSI2_HDR_MODE_0);
	cam_wr32(c_seninf, csi2 + CSI2_HDR_MODE_0, (hdr & ~0x7ffu) | 0x402u);
	cam_wr32(c_seninf, csi2 + CSI2_S0_DI_CTRL, (0x2bu << 16) | (1u << 4) | 1u);
	cam_wr32(c_seninf, csi2 + CSI2_CH0_CTRL, (1u << 8));

	/* 3. SENINF_3 ctrl + SENINF_TOP_PHY_CSI1 (CPHY_MODE=2, CPHY_EN=1, DPHY_EN=0) */
	cam_wr32(c_seninf, SENINF_CSI2_CTRL_OFF(SENINF_IDX_3),
	    cam_rd32(c_seninf, SENINF_CSI2_CTRL_OFF(SENINF_IDX_3)) | 0x1u);
	cam_wr32(c_seninf, SENINF_CTRL_OFF(SENINF_IDX_3),
	    cam_rd32(c_seninf, SENINF_CTRL_OFF(SENINF_IDX_3)) | 0x1u);

	uint32_t v = cam_rd32(c_seninf, SENINF_TOP_PHY_CSI1);
	cam_wr32(c_seninf, SENINF_TOP_PHY_CSI1, (v & ~0x00000303u) | 0x00000202u);

	/* 4. hal_csirx_phyA_setting C-PHY branch (0x5b770..0x5b844) + power on */
	const uint32_t anas[2] = { ana0, ana1 };
	for (unsigned k = 0; k < 2u; k++) {
		uint32_t a = anas[k];
		v = cam_rd32(c_mipi_rx, a + CDPHY_RX_ANA_0);
		cam_wr32(c_mipi_rx, a + CDPHY_RX_ANA_0, v | 0x00100000u); /* CPHY_EN=1 */
		v = cam_rd32(c_mipi_rx, a + CDPHY_RX_ANA_5);
		cam_wr32(c_mipi_rx, a + CDPHY_RX_ANA_5, (v & ~0x0000ff7fu) | 0x00000357u);
	}
	cam_dsb();
	cam_m2_phya_power(ana0, true);
	cam_m2_phya_power(ana1, true);

	/* 5. hal_csirx_cphy_setting (0x5bf94..0x5bfc0: enable TRIO0..2, disable TRIO3) */
	v = cam_rd32(c_mipi_rx, cphy + CPHY_RX_CTRL);
	cam_wr32(c_mipi_rx, cphy + CPHY_RX_CTRL, (v & ~0x8u) | 0x7u);
	cam_dsb();

	return cam_m2_seninf_mux_route(SENINF_IDX_3, SENINF_SRC_MIPI_SENSOR, pix_mode);
}

static void
cam_m3_csi1_cphy_stop(void)
{
	const uint32_t csi2 = SENINF_CSI2_BASE(SENINF_IDX_3);

	cam_wr32(c_seninf, csi2 + CSI2_EN, 0u);
	cam_wr32(c_seninf, SENINF_CSI2_CTRL_OFF(SENINF_IDX_3), 0u);
	cam_wr32(c_seninf, SENINF_CTRL_OFF(SENINF_IDX_3), 0u);
	cam_wr32(c_seninf, SENINF_CAM_MUX_EN, 0u);
	cam_wr32(c_seninf, SENINF_MUX1_CTRL_0, 0u);
	cam_wr32(c_mipi_rx, MIPIRX_CSI1_CPHY_OFF + CPHY_RX_CTRL, 0u);
	cam_m2_phya_power(MIPIRX_CSI1_ANA0_OFF, false);
	cam_m2_phya_power(MIPIRX_CSI1_ANA1_OFF, false);
	cam_dsb();
}

static void
cam_m2_camsv2_reset(void)
{
	cam_wr32(c_camsv2, CAMSV_SW_CTL, 0u);
	cam_wr32(c_camsv2, CAMSV_SW_CTL, 1u);
	cam_dsb();
	(void)cam_poll32(c_camsv2, CAMSV_SW_CTL, 0x3u, 0x3u, 10000u);
	cam_wr32(c_camsv2, CAMSV_SW_CTL, 4u);
	cam_dsb();
	delay(10);
	cam_wr32(c_camsv2, CAMSV_SW_CTL, 0u);
	cam_dsb();
}

static void
cam_m2_camsv2_start(uint32_t width, uint32_t height, uint32_t stride,
    uint32_t pa_base, uint32_t hdr_off0, uint32_t pix_mode, bool start_vf)
{
	cam_m2_camsv2_reset();

	cam_wr32(c_camsv2, CAMSV_MODULE_EN, (1u << 0) | (1u << 2) | (1u << 30)); /* TG_EN | PAK_EN | DB_EN */
	cam_wr32(c_camsv2, CAMSV_SUB_CTRL, cam_rd32(c_camsv2, CAMSV_SUB_CTRL) & ~1u);
	cam_wr32(c_camsv2, CAMSV_DCIF_SET, cam_rd32(c_camsv2, CAMSV_DCIF_SET) & ~0x80u);
	cam_wr32(c_camsv2, CAMSV_FMT_SEL, 1u); /* SV_TG_FMT_RAW10 */
	cam_wr32(c_camsv2, CAMSV_INT_EN, CAMSV_INT_ENABLE_VAL);
	cam_wr32(c_camsv2, CAMSV_PAK, (pix_mode == 1u) ? 0x29u : 0x09u); /* RAW10 packed: 0x09=1-pix, 0x29=2-pix (PAK_DBL_MODE) */
	cam_wr32(c_camsv2, CAMSV_PAK_CON, 0x000e0000u);
	cam_wr32(c_camsv2, CAMSV_DMA_RSV1, cam_rd32(c_camsv2, CAMSV_DMA_RSV1) & 0x7fffffffu);
	cam_wr32(c_camsv2, CAMSV_DMA_RSV6, 0xffffffffu);
	cam_wr32(c_camsv2, CAMSV_DMA_SPECIAL_EN, cam_rd32(c_camsv2, CAMSV_DMA_SPECIAL_EN) | 0x61000000u);

	uint32_t tg_mode_base = (pix_mode == 1u) ? 0x00010002u : 0x00010000u; /* bit1 = 2-pix DBL_DATA_BUS */
	uint32_t bus_sz_bits  = (pix_mode == 1u) ? 0x08030000u : 0x08010000u; /* BusSizeCal: 1-pix=1, 2-pix=3 */

	cam_wr32(c_camsv2, CAMSV_TG_SEN_MODE, tg_mode_base);
	cam_wr32(c_camsv2, CAMSV_TG_SUB_PERIOD, 0u);
	cam_wr32(c_camsv2, CAMSV_TG_VF_CON, 0u);
	cam_wr32(c_camsv2, CAMSV_TG_SEN_GRAB_PXL, width << 16);
	cam_wr32(c_camsv2, CAMSV_TG_SEN_GRAB_LIN, height << 16);

	cam_wr32(c_camsv2, CAMSV_IMGO_OFST_ADDR, 0u);
	cam_wr32(c_camsv2, CAMSV_IMGO_XSIZE, stride - 1u);
	cam_wr32(c_camsv2, CAMSV_IMGO_YSIZE, height - 1u);
	cam_wr32(c_camsv2, CAMSV_IMGO_STRIDE, stride | bus_sz_bits);
	cam_wr32(c_camsv2, CAMSV_IMGO_CON, 0x80000080u);
	cam_wr32(c_camsv2, CAMSV_IMGO_CON2, 0x00400030u);
	cam_wr32(c_camsv2, CAMSV_IMGO_CON3, 0x00200010u);
	cam_wr32(c_camsv2, CAMSV_IMGO_CROP, 0u);
	cam_wr32(c_camsv2, CAMSV_IMGO_FH_EN, 1u);

	cam_wr32(c_camsv2, CAMSV_FBC_IMGO_CTL1, 0x00008c00u);
	cam_dsb();

	/* Enqueue initial slot 0 before VF start */
	cam_wr32(c_camsv2, CAMSV_IMGO_BASE_ADDR, pa_base);
	cam_wr32(c_camsv2, CAMSV_IMGO_FH_BASE_ADDR, pa_base + hdr_off0);
	cam_dsb();
	cam_wr32(c_camsv2, CAMSV_FBC_CNT_SET, cam_rd32(c_camsv2, CAMSV_FBC_CNT_SET) | 1u);
	cam_dsb();
	delay(50);

	cam_wr32(c_camsv2, CAMSV_CLK_EN, 0x00008005u);
	uint32_t mod = cam_rd32(c_camsv2, CAMSV_MODULE_EN) | (1u << 4);
	cam_wr32(c_camsv2, CAMSV_MODULE_EN, mod & ~(1u << 30));
	cam_wr32(c_camsv2, CAMSV_MODULE_EN, mod | (1u << 30));
	cam_wr32(c_camsv2, CAMSV_TG_SEN_MODE, tg_mode_base | 1u);
	cam_dsb();
	if (start_vf) {
		cam_wr32(c_camsv2, CAMSV_TG_VF_CON, 1u);
		cam_dsb();
	}
}

static void
cam_m2_camsv2_enqueue(uint32_t pa_base, uint32_t slot, uint32_t slot_stride, uint32_t hdr_base)
{
	uint32_t mod = cam_rd32(c_camsv2, CAMSV_MODULE_EN);
	/*
	 * MT6789 CAMSV2 double-buffers IMGO_BASE_ADDR when DB_EN (bit 30) is 1,
	 * latching shadow -> active at PASS1_DON. Because we enqueue after
	 * PASS1_DON while FBC_CNT == 0 (DMA idle), briefly clearing DB_EN forces
	 * the new slot address directly into the active DMA register before
	 * re-arming DB_EN and triggering FBC_CNT_SET, eliminating 1-frame-late
	 * overwrites of cam_m2_best_slot (vertical DMA tearing).
	 */
	cam_wr32(c_camsv2, CAMSV_MODULE_EN, mod & ~(1u << 30));
	cam_dsb();
	cam_wr32(c_camsv2, CAMSV_IMGO_BASE_ADDR, pa_base + slot * slot_stride);
	cam_wr32(c_camsv2, CAMSV_IMGO_FH_BASE_ADDR, pa_base + hdr_base + slot * 0x1000u);
	cam_dsb();
	cam_wr32(c_camsv2, CAMSV_MODULE_EN, mod | (1u << 30));
	cam_dsb();
	cam_wr32(c_camsv2, CAMSV_FBC_CNT_SET, 1u);
	cam_dsb();
}

static void
cam_m2_camsv2_stop(void)
{
	cam_wr32(c_camsv2, CAMSV_TG_VF_CON, 0u);
	cam_wr32(c_camsv2, CAMSV_TG_SEN_MODE, 0u);
	cam_dsb();
	delay(500);
	cam_m2_camsv2_reset();
	cam_wr32(c_camsv2, CAMSV_MODULE_EN, 0u);
	cam_wr32(c_camsv2, CAMSV_CLK_EN, 0u);
	cam_dsb();
}

/* ---- M3 multi-sensor geometry, AE/AG, and unified HW session bring-up/teardown ---- */
struct cam_m3_spec {
	const char *label;
	uint32_t width;
	uint32_t height;
	uint32_t stride;
	uint32_t bayer;     /* 0=RGGB, 1=GRBG, 2=GBRG, 3=BGGR */
	uint32_t pix_mode;  /* 0=1-pix, 1=2-pix */
	uint32_t seninf_idx;
	int slot_idx;       /* -1=TM, 0=S5KHM6, 1=OV20B40, 3=SC202V */
	uint32_t vts_max;
};

static bool
cam_m3_get_spec(uint32_t mode, struct cam_m3_spec *out)
{
	switch (mode) {
	case CAM_MODE_OV20B40_720P:
		*out = (struct cam_m3_spec){ "ov20b40-720p", 1280u, 720u, 1600u, 3u, 0u, SENINF_IDX_1, 1, 825u };
		return true;
	case CAM_MODE_TEST_MODEL:
		*out = (struct cam_m3_spec){ "tm", 640u, 480u, 800u, 0u, 0u, SENINF_IDX_1, -1, 0u };
		return true;
	case CAM_MODE_SC202V_MACRO:
		*out = (struct cam_m3_spec){ "sc202v", 1600u, 1200u, 2000u, 3u, 0u, SENINF_IDX_6, 3, 2400u };
		return true;
	case CAM_MODE_S5KHM6_1080P:
		*out = (struct cam_m3_spec){ "s5khm6-1080p", 1920u, 1080u, 2400u, 2u, 1u, SENINF_IDX_3, 0, 6200u };
		return true;
	case CAM_MODE_OV20B40_5MP:
		*out = (struct cam_m3_spec){ "ov20b40-5mp", 2592u, 1944u, 3240u, 3u, 0u, SENINF_IDX_1, 1, 3320u };
		return true;
	case CAM_MODE_S5KHM6_12MP:
		*out = (struct cam_m3_spec){ "s5khm6-12mp", 4000u, 3000u, 5000u, 2u, 1u, SENINF_IDX_3, 0, 3860u };
		return true;
	default:
		return false;
	}
}

static bool
cam_m3_ensure_dma(uint32_t need_bytes)
{
	if (cam_m2_dma_va != 0) {
		return cam_m2_dma_bytes >= need_bytes;
	}
	uint32_t sizes[2] = { CAM_M3_DMA_PREF_BYTES, CAM_M3_DMA_MIN_BYTES };
	for (unsigned i = 0; i < 2u; i++) {
		uint32_t sz = sizes[i];
		if (sz < need_bytes) {
			sz = (uint32_t)round_page(need_bytes);
		}
		vm_offset_t va = 0;
		kern_return_t kr = kmem_alloc_contig(kernel_map, &va, sz, PAGE_MASK,
		    (0xffffffffULL / PAGE_SIZE), 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT);
		if (kr == KERN_SUCCESS && va != 0) {
			uint64_t pa = kvtophys(va);
			if (pa != 0 && pa + sz <= 0x100000000ULL) {
				cam_m2_dma_va = va;
				cam_m2_dma_pa = pa;
				cam_m2_dma_bytes = sz;
				return true;
			}
#ifndef HAKIOS_MMIO_TEST
			kmem_free(kernel_map, va, sz);
#endif
		}
	}
	return false;
}

static uint64_t
cam_now_ns(void)
{
#ifdef HAKIOS_MMIO_TEST
	return 0ULL;
#else
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns;
#endif
}

/* ---- MT6789 PMIC Wrapper (MT6366/MT6358 LDO_VIO28_CON0 @ 0x1ad8) for cam0 VCM AF ---- */
#define CAM_PWRAP89_WACS2_CMD    0x880u
#define CAM_PWRAP89_WACS2_WDATA  0x884u
#define CAM_PWRAP89_WACS2_RDATA  0x894u
#define CAM_PWRAP89_WACS2_VLDCLR 0x8a4u
#define CAM_PWRAP89_WACS2_STATUS 0x8a8u
#define CAM_PWRAP89_FSM(r)       (((r) >> 1) & 7u)
#define CAM_MT6358_LDO_VIO28_CON0 0x1ad8u

#ifdef HAKIOS_MMIO_TEST
static inline void cam_pwrap_lock(void) {}
static inline void cam_pwrap_unlock(void) {}
#else
extern void mtk_pwrap_lock(void);
extern void mtk_pwrap_unlock(void);
static inline void cam_pwrap_lock(void) { mtk_pwrap_lock(); }
static inline void cam_pwrap_unlock(void) { mtk_pwrap_unlock(); }
#endif

static bool
cam_pwrap89_wait(uint32_t state)
{
	if (!c_pwrap) return false;
	for (uint32_t spin = 0; spin < 200000u; spin++) {
		if (CAM_PWRAP89_FSM(cam_rd32(c_pwrap, CAM_PWRAP89_WACS2_STATUS)) == state) {
			return true;
		}
	}
	return false;
}

static bool
cam_pmic_read(uint32_t reg, uint16_t *val)
{
	bool ok = false;
	if (!c_pwrap) return false;
	cam_pwrap_lock();
	if (cam_pwrap89_wait(0u)) {
		cam_wr32(c_pwrap, CAM_PWRAP89_WACS2_CMD, reg);
		if (cam_pwrap89_wait(6u)) {
			*val = (uint16_t)cam_rd32(c_pwrap, CAM_PWRAP89_WACS2_RDATA);
			cam_wr32(c_pwrap, CAM_PWRAP89_WACS2_VLDCLR, 1u);
			ok = true;
		}
	}
	cam_pwrap_unlock();
	return ok;
}

static bool
cam_pmic_write(uint32_t reg, uint16_t val)
{
	bool ok = false;
	if (!c_pwrap) return false;
	cam_pwrap_lock();
	if (cam_pwrap89_wait(0u)) {
		cam_wr32(c_pwrap, CAM_PWRAP89_WACS2_WDATA, val & 0xffffu);
		cam_wr32(c_pwrap, CAM_PWRAP89_WACS2_CMD, (1u << 29) | reg);
		ok = cam_pwrap89_wait(0u);
	}
	cam_pwrap_unlock();
	return ok;
}

static void
cam_vio28_power(bool on, uint16_t *saved_con0, bool *did_enable)
{
	if (!c_pwrap) return;
	if (on) {
		uint16_t cur = 0;
		if (cam_pmic_read(CAM_MT6358_LDO_VIO28_CON0, &cur)) {
			*saved_con0 = cur;
			if ((cur & 1u) == 0u) {
				if (cam_pmic_write(CAM_MT6358_LDO_VIO28_CON0, (uint16_t)(cur | 1u))) {
					*did_enable = true;
					delay(5000);
				}
			}
		}
	} else if (*did_enable) {
		(void)cam_pmic_write(CAM_MT6358_LDO_VIO28_CON0, *saved_con0);
		*did_enable = false;
	}
}

/* ---- S5KHM6 VCM Autofocus Actuator (GT9764AF / GT9764BASAF / PD9302AAF on i2c2 @ 0x0c) ---- */
#define CAM_VCM_I2C_ADDR7       0x0cu

static bool
cam_m3_vcm_move(uint32_t pos)
{
	if (pos > 1023u) pos = 1023u;
	uint8_t cmd[3] = { 0x03u, (uint8_t)((pos >> 8) & 0x03u), (uint8_t)(pos & 0xffu) };
	return cam_i2c_write_bytes(CAM_BUS_I2C2, cam_m3_vcm_addr7, cmd, 3u);
}

static bool
cam_m3_vcm_init(uint32_t init_pos)
{
	/* Stock mainaf.ko GT9764AF init sequence (.rodata+0x7956): 02 01, 02 00, delay, 02 02, 06 40, 07 07 */
	const uint8_t pd[2]   = { 0x02u, 0x01u };
	const uint8_t on[2]   = { 0x02u, 0x00u };
	const uint8_t ring[2] = { 0x02u, 0x02u };
	const uint8_t sac[2]  = { 0x06u, 0x40u };
	const uint8_t freq[2] = { 0x07u, 0x07u };

	cam_m3_vcm_addr7 = CAM_VCM_I2C_ADDR7;
	if (!cam_i2c_write_bytes(CAM_BUS_I2C2, cam_m3_vcm_addr7, pd, 2u)) {
		/* Fallback check on 0x18 in case variant responds there */
		if (cam_i2c_write_bytes(CAM_BUS_I2C2, 0x18u, pd, 2u)) {
			cam_m3_vcm_addr7 = 0x18u;
		} else {
			return false;
		}
	}
	delay(2000);
	(void)cam_i2c_write_bytes(CAM_BUS_I2C2, cam_m3_vcm_addr7, on, 2u);
	delay(2000);
	(void)cam_i2c_write_bytes(CAM_BUS_I2C2, cam_m3_vcm_addr7, ring, 2u);
	(void)cam_i2c_write_bytes(CAM_BUS_I2C2, cam_m3_vcm_addr7, sac, 2u);
	(void)cam_i2c_write_bytes(CAM_BUS_I2C2, cam_m3_vcm_addr7, freq, 2u);
	return cam_m3_vcm_move(init_pos);
}

static void
cam_m3_vcm_off(void)
{
	const uint8_t pd[2] = { 0x02u, 0x01u };
	(void)cam_m3_vcm_move(0u);
	delay(2000);
	(void)cam_i2c_write_bytes(CAM_BUS_I2C2, cam_m3_vcm_addr7, pd, 2u);
}

static void
cam_m3_apply_ae(uint32_t mode, const struct cam_m3_spec *sp, uint8_t addr7)
{
	uint32_t exp = cam_m2_exposure;
	if (exp < 16u) exp = 16u;
	if (sp->vts_max > 0u && exp > sp->vts_max) exp = sp->vts_max;
	uint32_t gain = cam_m2_gain & 0x0fu;

	if (mode == CAM_MODE_SC202V_MACRO) {
		(void)cam_i2c_write8(CAM_BUS_I2C8, addr7, 0x3e00u, (uint8_t)((exp >> 12) & 0x0fu));
		(void)cam_i2c_write8(CAM_BUS_I2C8, addr7, 0x3e01u, (uint8_t)((exp >> 4) & 0xffu));
		(void)cam_i2c_write8(CAM_BUS_I2C8, addr7, 0x3e02u, (uint8_t)((exp << 4) & 0xf0u));
		(void)cam_i2c_write8(CAM_BUS_I2C8, addr7, 0x3e09u, (uint8_t)gain);
	} else if (mode == CAM_MODE_OV20B40_720P || mode == CAM_MODE_OV20B40_5MP) {
		uint32_t ov_gain = (gain + 1u) * 0x100u;
		if (ov_gain > 0x0f80u) ov_gain = 0x0f80u;
		(void)cam_i2c_write8(CAM_BUS_I2C4, addr7, 0x3500u, (uint8_t)((exp >> 16) & 0xffu));
		(void)cam_i2c_write8(CAM_BUS_I2C4, addr7, 0x3501u, (uint8_t)((exp >> 8) & 0xffu));
		(void)cam_i2c_write8(CAM_BUS_I2C4, addr7, 0x3502u, (uint8_t)(exp & 0xffu));
		(void)cam_i2c_write8(CAM_BUS_I2C4, addr7, 0x3508u, (uint8_t)((ov_gain >> 8) & 0x1fu));
		(void)cam_i2c_write8(CAM_BUS_I2C4, addr7, 0x3509u, (uint8_t)(ov_gain & 0xffu));
	} else if (mode == CAM_MODE_S5KHM6_1080P || mode == CAM_MODE_S5KHM6_12MP) {
		/* Dynamic VTS (0x0340) allows up to 33 ms / 30 FPS exposure for bright indoor scenes */
		uint32_t base_vts = (mode == CAM_MODE_S5KHM6_1080P) ? 0x0620u : 0x0f2au;
		uint32_t vts = (exp + 24u > base_vts) ? (exp + 24u) : base_vts;
		uint16_t hm6_gain = (uint16_t)((gain + 1u) * 0x20u);
		if (hm6_gain > 0x0200u) hm6_gain = 0x0200u;
		uint16_t dgain = (gain > 11u) ? (uint16_t)(0x0100u + (gain - 11u) * 0x80u) : 0x0100u;
		(void)cam_i2c_write16(CAM_BUS_I2C2, addr7, 0xfcfcu, 0x4000u);
		(void)cam_i2c_write16(CAM_BUS_I2C2, addr7, 0x0702u, 0x0000u);
		(void)cam_i2c_write16(CAM_BUS_I2C2, addr7, 0x0704u, 0x0000u);
		(void)cam_i2c_write16(CAM_BUS_I2C2, addr7, 0x0340u, (uint16_t)vts);
		(void)cam_i2c_write16(CAM_BUS_I2C2, addr7, 0x0202u, (uint16_t)exp);
		(void)cam_i2c_write16(CAM_BUS_I2C2, addr7, 0x0204u, hm6_gain);
		(void)cam_i2c_write16(CAM_BUS_I2C2, addr7, 0x020eu, dgain);
	}
}

struct cam_m3_session {
	uint32_t mode;
	struct cam_m3_spec sp;
	struct cam_m2_clk_save clk_sv;
	int pd_rc;
	uint8_t sensor_addr;
	uint32_t fbytes;
	uint32_t sstride;
	uint32_t num_slots;
	uint32_t hdr_base;
	uint32_t total_bytes;
	uint32_t m1_ctl1_rst;
	uint32_t i2c_ok;
	uint32_t i2c_fail;
	uint16_t vio28_saved;
	bool vio28_enabled;
};

static bool
cam_m3_session_start(uint32_t mode, struct cam_m3_session *ses)
{
	memset(ses, 0, sizeof(*ses));
	ses->mode = mode;
	if (!cam_m3_get_spec(mode, &ses->sp)) {
		return false;
	}
	if (!c_spm || !c_camsys || !c_larb13 || !c_smi_sub0 || !c_seninf || !c_camsv2 ||
	    (ses->sp.slot_idx >= 0 && !c_mipi_rx)) {
		cam_say("M3: missing MMIO mapping");
		snprintf(cam_m2_summary, sizeof(cam_m2_summary), "map-error");
		return false;
	}

	ses->fbytes = ses->sp.stride * ses->sp.height;
	ses->sstride = (uint32_t)round_page(ses->fbytes);
	if (!cam_m3_ensure_dma(ses->sstride + 0x4000u)) {
		cam_say("M3: DMA alloc failed (need %#x)", ses->sstride + 0x4000u);
		snprintf(cam_m2_summary, sizeof(cam_m2_summary), "alloc-error");
		return false;
	}

	uint32_t avail_slots = (cam_m2_dma_bytes - 0x4000u) / ses->sstride;
	ses->num_slots = (avail_slots >= 4u) ? 4u : (avail_slots >= 3u ? 3u : (avail_slots >= 2u ? 2u : 1u));
	ses->hdr_base = ses->num_slots * ses->sstride;
	ses->total_bytes = ses->hdr_base + 0x4000u;

	cam_m2_width = ses->sp.width;
	cam_m2_height = ses->sp.height;
	cam_m2_stride = ses->sp.stride;
	cam_m2_frame_bytes = ses->fbytes;
	cam_m2_slot_stride = ses->sstride;
	cam_m2_bayer = ses->sp.bayer;

	memset((void *)cam_m2_dma_va, CAM_M2_POISON, ses->hdr_base);
	memset((void *)(cam_m2_dma_va + ses->hdr_base), 0, 0x4000u);
	cam_cache_flush_inval(cam_m2_dma_va, ses->total_bytes);

	cam_say("M3(%s): start %ux%u RAW10 slots=%u pa=%#llx",
	    ses->sp.label, ses->sp.width, ses->sp.height, ses->num_slots, (unsigned long long)cam_m2_dma_pa);

	cam_m2_topclks_on(&ses->clk_sv);
	ses->pd_rc = cam_m2_spm_on();
	if (ses->pd_rc == 0) {
		cam_m2_topclks_restore(&ses->clk_sv);
		snprintf(cam_m2_summary, sizeof(cam_m2_summary), "spm-fail");
		return false;
	}

	cam_wr32(c_camsys, CAMSYS_CG_CLR, CAMSYS_M2_GATES);
	cam_dsb();
	delay(50);
	cam_m2_smi_init();

	if (mode == CAM_MODE_TEST_MODEL) {
		ses->m1_ctl1_rst = cam_m2_seninf_tm_start(ses->sp.width, ses->sp.height);
		cam_m2_camsv2_start(ses->sp.width, ses->sp.height, ses->sp.stride,
		    (uint32_t)cam_m2_dma_pa, ses->hdr_base, 0u, true);
		return true;
	}

	if (mode == CAM_MODE_SC202V_MACRO) {
		ses->sensor_addr = cam_results[3].found ? cam_results[3].addr7 : 0x36u;
		ses->m1_ctl1_rst = cam_m2_csi2b_start();
		cam_m2_camsv2_start(ses->sp.width, ses->sp.height, ses->sp.stride,
		    (uint32_t)cam_m2_dma_pa, ses->hdr_base, 0u, false);

		cam_slot_power_on(&cam_slots[3]);
		if (cam_i2c_write8(CAM_BUS_I2C8, ses->sensor_addr, 0x0103u, 0x01u)) ses->i2c_ok++; else ses->i2c_fail++;
		delay(10000);
		cam_i2c_write8_table(CAM_BUS_I2C8, ses->sensor_addr, sc202v_init_1600x1200,
		    sizeof(sc202v_init_1600x1200) / sizeof(sc202v_init_1600x1200[0]),
		    &ses->i2c_ok, &ses->i2c_fail);
		cam_m3_apply_ae(mode, &ses->sp, ses->sensor_addr);
		if (cam_i2c_write8(CAM_BUS_I2C8, ses->sensor_addr, 0x0100u, 0x01u)) ses->i2c_ok++; else ses->i2c_fail++;
	} else if (mode == CAM_MODE_OV20B40_720P || mode == CAM_MODE_OV20B40_5MP) {
		ses->sensor_addr = cam_results[1].found ? cam_results[1].addr7 : 0x10u;
		ses->m1_ctl1_rst = cam_m3_csi0_start();
		cam_m2_camsv2_start(ses->sp.width, ses->sp.height, ses->sp.stride,
		    (uint32_t)cam_m2_dma_pa, ses->hdr_base, 0u, false);

		cam_slot_power_on(&cam_slots[1]);
		cam_i2c_set_fast(CAM_BUS_I2C4, true);
		cam_i2c_write8_table(CAM_BUS_I2C4, ses->sensor_addr, ov20b40_init_regs,
		    sizeof(ov20b40_init_regs) / sizeof(ov20b40_init_regs[0]),
		    &ses->i2c_ok, &ses->i2c_fail);
		delay(5000);
		if (mode == CAM_MODE_OV20B40_720P) {
			cam_i2c_write8_table(CAM_BUS_I2C4, ses->sensor_addr, ov20b40_1280x720_regs,
			    sizeof(ov20b40_1280x720_regs) / sizeof(ov20b40_1280x720_regs[0]),
			    &ses->i2c_ok, &ses->i2c_fail);
		} else {
			cam_i2c_write8_table(CAM_BUS_I2C4, ses->sensor_addr, ov20b40_2592x1944_regs,
			    sizeof(ov20b40_2592x1944_regs) / sizeof(ov20b40_2592x1944_regs[0]),
			    &ses->i2c_ok, &ses->i2c_fail);
		}
		cam_m3_apply_ae(mode, &ses->sp, ses->sensor_addr);
		if (cam_i2c_write8(CAM_BUS_I2C4, ses->sensor_addr, 0x0100u, 0x01u)) ses->i2c_ok++; else ses->i2c_fail++;
		cam_i2c_set_fast(CAM_BUS_I2C4, false);
	} else if (mode == CAM_MODE_S5KHM6_1080P || mode == CAM_MODE_S5KHM6_12MP) {
		ses->sensor_addr = cam_results[0].found ? cam_results[0].addr7 : 0x10u;
		ses->m1_ctl1_rst = cam_m3_csi1_cphy_start(ses->sp.pix_mode);
		cam_m2_camsv2_start(ses->sp.width, ses->sp.height, ses->sp.stride,
		    (uint32_t)cam_m2_dma_pa, ses->hdr_base, ses->sp.pix_mode, false);

		cam_slot_power_on(&cam_slots[0]);
		cam_i2c_set_fast(CAM_BUS_I2C2, true);
		/* Exact S5KHM6 unlock + soft reset preamble from imgsensor_isp6s.ko open() */
		(void)cam_i2c_write16(CAM_BUS_I2C2, ses->sensor_addr, 0xfcfcu, 0x4000u);
		(void)cam_i2c_write16(CAM_BUS_I2C2, ses->sensor_addr, 0x0000u, 0x01d0u);
		(void)cam_i2c_write16(CAM_BUS_I2C2, ses->sensor_addr, 0x0000u, 0x1ad6u);
		(void)cam_i2c_write16(CAM_BUS_I2C2, ses->sensor_addr, 0xfcfcu, 0x4000u);
		(void)cam_i2c_write16(CAM_BUS_I2C2, ses->sensor_addr, 0x6010u, 0x0001u);
#ifndef HAKIOS_MMIO_TEST
		delay_for_interval(30, NSEC_PER_MSEC);
#endif
		cam_i2c_write16_table(CAM_BUS_I2C2, ses->sensor_addr, s5khm6_init_regs,
		    sizeof(s5khm6_init_regs) / sizeof(s5khm6_init_regs[0]),
		    &ses->i2c_ok, &ses->i2c_fail);
		if (mode == CAM_MODE_S5KHM6_1080P) {
			cam_i2c_write16_table(CAM_BUS_I2C2, ses->sensor_addr, s5khm6_1920x1080_regs,
			    sizeof(s5khm6_1920x1080_regs) / sizeof(s5khm6_1920x1080_regs[0]),
			    &ses->i2c_ok, &ses->i2c_fail);
		} else {
			cam_i2c_write16_table(CAM_BUS_I2C2, ses->sensor_addr, s5khm6_4000x3000_regs,
			    sizeof(s5khm6_4000x3000_regs) / sizeof(s5khm6_4000x3000_regs[0]),
			    &ses->i2c_ok, &ses->i2c_fail);
		}
		cam_m3_apply_ae(mode, &ses->sp, ses->sensor_addr);
		/* Stream ON (0x0103 = stream ON + mirror/flip from imgsensor_isp6s.ko) */
		(void)cam_i2c_write16(CAM_BUS_I2C2, ses->sensor_addr, 0xfcfcu, 0x4000u);
		if (cam_i2c_write16(CAM_BUS_I2C2, ses->sensor_addr, 0x0100u, 0x0103u)) ses->i2c_ok++; else ses->i2c_fail++;
		cam_i2c_set_fast(CAM_BUS_I2C2, false);
		cam_vio28_power(true, &ses->vio28_saved, &ses->vio28_enabled);
		cam_m3_vcm_ok = cam_m3_vcm_init(cam_m3_focus) ? 1u : 0u;
		cam_say("M3(%s): VCM init ok=%u addr=%#x vio28=%u pos=%u",
		    ses->sp.label, cam_m3_vcm_ok, cam_m3_vcm_addr7, ses->vio28_enabled ? 1u : 0u, cam_m3_focus);
	}

	cam_say("M3(%s): stream ON (i2c=%u/%u)", ses->sp.label, ses->i2c_ok, ses->i2c_fail);
#ifndef HAKIOS_MMIO_TEST
	/* Skip warmup frames (~150 ms) so sensor rolling shutter & exposure settle */
	delay_for_interval(150, NSEC_PER_MSEC);
#endif
	(void)cam_rd32(c_camsv2, CAMSV_INT_STATUS);
	cam_wr32(c_camsv2, CAMSV_TG_VF_CON, 1u);
	cam_dsb();
	return true;
}

static void
cam_m3_session_stop(struct cam_m3_session *ses)
{
	if (ses->mode == CAM_MODE_SC202V_MACRO) {
		(void)cam_i2c_write8(CAM_BUS_I2C8, ses->sensor_addr, 0x0100u, 0x00u);
		delay(5000);
		cam_slot_power_off(&cam_slots[3]);
	} else if (ses->mode == CAM_MODE_OV20B40_720P || ses->mode == CAM_MODE_OV20B40_5MP) {
		(void)cam_i2c_write8(CAM_BUS_I2C4, ses->sensor_addr, 0x0100u, 0x00u);
		delay(5000);
		cam_slot_power_off(&cam_slots[1]);
	} else if (ses->mode == CAM_MODE_S5KHM6_1080P || ses->mode == CAM_MODE_S5KHM6_12MP) {
		if (cam_m3_vcm_ok) {
			cam_m3_vcm_off();
		}
		cam_vio28_power(false, &ses->vio28_saved, &ses->vio28_enabled);
		(void)cam_i2c_write16(CAM_BUS_I2C2, ses->sensor_addr, 0xfcfcu, 0x4000u);
		(void)cam_i2c_write16(CAM_BUS_I2C2, ses->sensor_addr, 0x0100u, 0x0000u);
		delay(5000);
		cam_slot_power_off(&cam_slots[0]);
	}

	cam_m2_camsv2_stop();

	if (ses->mode == CAM_MODE_TEST_MODEL) {
		cam_m2_seninf_tm_stop();
	} else if (ses->mode == CAM_MODE_SC202V_MACRO) {
		cam_m2_csi2b_stop();
	} else if (ses->mode == CAM_MODE_OV20B40_720P || ses->mode == CAM_MODE_OV20B40_5MP) {
		cam_m3_csi0_stop();
	} else if (ses->mode == CAM_MODE_S5KHM6_1080P || ses->mode == CAM_MODE_S5KHM6_12MP) {
		cam_m3_csi1_cphy_stop();
	}

	cam_wr32(c_camsys, CAMSYS_CG_SET, CAMSYS_M2_GATES);
	cam_dsb();
	if (ses->pd_rc == 1) {
		(void)cam_m2_spm_off();
	}
	cam_m2_topclks_restore(&ses->clk_sv);
}

static void
cam_m2_run_mode(uint32_t mode)
{
	struct cam_m3_session ses;
	if (!cam_m3_session_start(mode, &ses)) {
		return;
	}

	uint32_t poll_ms = (mode == CAM_MODE_TEST_MODEL) ? 500u : 1000u;
	uint32_t int_acc = 0u, fbc2 = 0u, tg_st = 0u, mux_sz = 0u, done_ms = 0u;
	uint32_t pkt_cnt = 0u, lfn = 0u, csi_irq = 0u;
	uint32_t cur_slot = 0u, prev_wcnt = 0u, got_frames = 0u;
	uint32_t want_frames = (ses.num_slots >= 2u) ? 2u : 1u;
	uint32_t csi2 = SENINF_CSI2_BASE(ses.sp.seninf_idx);

	for (uint32_t ms = 0; ms < poll_ms; ms++) {
		delay(1000);
		uint32_t st = cam_rd32(c_camsv2, CAMSV_INT_STATUS);
		int_acc |= st;
		fbc2 = cam_rd32(c_camsv2, CAMSV_FBC_IMGO_CTL2);
		tg_st = cam_rd32(c_camsv2, CAMSV_TG_INTER_ST);
		mux_sz = cam_rd32(c_seninf, SENINF_MUX1_SIZE);
		if (ses.sp.slot_idx >= 0) {
			pkt_cnt = cam_rd32(c_seninf, csi2 + CSI2_PACKET_CNT_STATUS);
			lfn = cam_rd32(c_seninf, csi2 + CSI2_LINE_FRAME_NUM);
			csi_irq |= cam_rd32(c_seninf, csi2 + CSI2_IRQ_STATUS);
		}
		uint32_t wcnt = (fbc2 >> 8) & 0xffu;
		if ((st & (CAMSV_INT_PASS1_DON | CAMSV_INT_SW_PASS1_DON)) || wcnt != prev_wcnt) {
			prev_wcnt = wcnt;
			done_ms = ms + 1u;
			got_frames++;
			if (got_frames >= want_frames) {
				break;
			}
			cur_slot = (cur_slot + 1u) % ses.num_slots;
			cam_m2_camsv2_enqueue((uint32_t)cam_m2_dma_pa, cur_slot, ses.sstride, ses.hdr_base);
		}
	}

	uint32_t ts = cam_rd32(c_camsv2, CAMSV_TG_TIME_STAMP);
	uint32_t chk_hit = 0u;
	for (uint32_t n = 0; n < SENINF_CAM_MUX_COUNT; n++) {
		if (cam_rd32(c_seninf, SENINF_CAM_MUX_CHK_RES(n)) != 0u) {
			chk_hit |= (1u << n);
		}
	}

	cam_m3_session_stop(&ses);
	cam_cache_flush_inval(cam_m2_dma_va, ses.total_bytes);

	uint32_t chg[4] = { 0u, 0u, 0u, 0u };
	uint32_t nz[4]  = { 0u, 0u, 0u, 0u };
	uint32_t best_slot = 0u;
	for (uint32_t k = 0; k < ses.num_slots && k < 4u; k++) {
		const uint8_t *p = (const uint8_t *)(cam_m2_dma_va + k * ses.sstride);
		for (uint32_t i = 0; i < ses.fbytes; i++) {
			if (p[i] != CAM_M2_POISON) chg[k]++;
			if (p[i] != 0u) nz[k]++;
		}
		if (chg[k] >= chg[best_slot] && chg[k] > 0u) {
			best_slot = k;
		}
	}

	cam_m2_best_slot = best_slot;
	const uint8_t *best = (const uint8_t *)(cam_m2_dma_va + best_slot * ses.sstride);
	cam_m2_ready = (chg[best_slot] > 0u);
	if (cam_m2_ready) {
		cam_m2_seq++;
	}
	cam_m2_capture_time = mach_absolute_time();

	const uint8_t *mid = best + (ses.sp.height / 2u) * ses.sp.stride;
	if (ses.sp.slot_idx >= 0) {
		snprintf(cam_m2_summary, sizeof(cam_m2_summary),
		    "mode=%s ok=%u pa=%#llx ms=%u i2c=%u/%u pkt=%#x lfn=%#x cirq=%#x int=%#x fbc=%#x tg=%#x muxsz=%#x chk=%#x ts=%#x chg0=%u chg1=%u nz=%u s0=%02x%02x%02x%02x mid=%02x%02x%02x%02x",
		    ses.sp.label, cam_m2_ready ? 1u : 0u, (unsigned long long)cam_m2_dma_pa, done_ms,
		    ses.i2c_ok, ses.i2c_fail, pkt_cnt, lfn, csi_irq,
		    int_acc, fbc2, tg_st, mux_sz, chk_hit, ts,
		    chg[0], chg[1], nz[best_slot],
		    best[0], best[1], best[2], best[3],
		    mid[0], mid[1], mid[2], mid[3]);
	} else {
		snprintf(cam_m2_summary, sizeof(cam_m2_summary),
		    "mode=tm ok=%u pa=%#llx ms=%u int=%#x fbc=%#x tg=%#x muxsz=%#x chk=%#x m1=%#x ts=%#x chg0=%u chg1=%u nz=%u s0=%02x%02x%02x%02x mid=%02x%02x%02x%02x",
		    cam_m2_ready ? 1u : 0u, (unsigned long long)cam_m2_dma_pa, done_ms,
		    int_acc, fbc2, tg_st, mux_sz, chk_hit, ses.m1_ctl1_rst, ts,
		    chg[0], chg[1], nz[best_slot],
		    best[0], best[1], best[2], best[3],
		    mid[0], mid[1], mid[2], mid[3]);
	}
	cam_say("M3 done: %s", cam_m2_summary);
}

/* ---- /dev/mtkcam0 character device (struct hakios_camera_frame + MTK-LSB-10 RAW10 bytes) ---- */
static int
cam_m2_dev_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	__atomic_store_n(&cam_m3_last_read_ns, cam_now_ns(), __ATOMIC_RELEASE);
	return 0;
}

static int
cam_m2_dev_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	return 0;
}

static int
cam_m2_dev_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	__atomic_store_n(&cam_m3_last_read_ns, cam_now_ns(), __ATOMIC_RELEASE);

	if (!cam_m2_ready || cam_m2_dma_va == 0 || cam_m2_frame_bytes == 0u) {
		return EIO;
	}

	uint32_t slot;
	do {
		slot = __atomic_load_n(&cam_m2_best_slot, __ATOMIC_SEQ_CST);
		__atomic_store_n(&cam_m3_read_slot, slot, __ATOMIC_SEQ_CST);
	} while (__atomic_load_n(&cam_m2_best_slot, __ATOMIC_SEQ_CST) != slot);

	uint32_t seq    = __atomic_load_n(&cam_m2_seq, __ATOMIC_ACQUIRE);
	uint32_t w      = cam_m2_width;
	uint32_t h      = cam_m2_height;
	uint32_t stride = cam_m2_stride;
	uint32_t fbytes = cam_m2_frame_bytes;
	uint32_t sstride = cam_m2_slot_stride;

	struct hakios_camera_frame hdr;
	memset(&hdr, 0, sizeof(hdr));
	memcpy(hdr.magic, HAKIOS_CAMERA_MAGIC, sizeof(hdr.magic));
	hdr.header_bytes = (uint32_t)sizeof(hdr);
	hdr.width = w;
	hdr.height = h;
	hdr.stride = stride;
	hdr.format = 1u; /* MTK-LSB-10 RAW10 */
	hdr.bayer = cam_m2_bayer;
	hdr.sequence = seq;
	hdr.time = cam_m2_capture_time;

	uint64_t total = (uint64_t)sizeof(hdr) + fbytes;
	int64_t off = uio_offset(uio);
		if (off < 0) {
		__atomic_store_n(&cam_m3_read_slot, 0xffffffffu, __ATOMIC_SEQ_CST);
		return EINVAL;
	}
	if ((uint64_t)off >= total) {
		__atomic_store_n(&cam_m3_read_slot, 0xffffffffu, __ATOMIC_SEQ_CST);
		return 0;
	}

	int err = 0;
	if ((uint64_t)off < sizeof(hdr) && uio_resid(uio) > 0) {
		size_t n = MIN((size_t)(sizeof(hdr) - (size_t)off), (size_t)uio_resid(uio));
		err = uiomove((caddr_t)&hdr + (size_t)off, (int)n, uio);
		if (err != 0) {
			__atomic_store_n(&cam_m3_read_slot, 0xffffffffu, __ATOMIC_SEQ_CST);
			return err;
		}
		off = uio_offset(uio);
	}
	if ((uint64_t)off >= sizeof(hdr) && (uint64_t)off < total && uio_resid(uio) > 0) {
		size_t boff = (size_t)((uint64_t)off - sizeof(hdr));
		size_t n = MIN((size_t)(fbytes - boff), (size_t)uio_resid(uio));
		const char *base = (const char *)(cam_m2_dma_va + slot * sstride);
		err = uiomove(__DECONST(caddr_t, base + boff), (int)n, uio);
	}
	__atomic_store_n(&cam_m3_read_slot, 0xffffffffu, __ATOMIC_SEQ_CST);
	return err;
}

static const struct cdevsw cam_m2_cdevsw = {
	.d_open     = cam_m2_dev_open,
	.d_close    = cam_m2_dev_close,
	.d_read     = cam_m2_dev_read,
	.d_write    = eno_rdwrt,
	.d_ioctl    = eno_ioctl,
	.d_stop     = eno_stop,
	.d_reset    = eno_reset,
	.d_select   = eno_select,
	.d_mmap     = eno_mmap,
	.d_strategy = eno_strat,
	.d_type     = 0,
};

static void
cam_m2_register_dev(void)
{
	if (cam_m2_dev_made) {
		return;
	}
	int major = cdevsw_add(-1, &cam_m2_cdevsw);
	if (major >= 0 &&
	    devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "mtkcam0") != NULL) {
		cam_m2_dev_made = true;
		cam_say("M3: /dev/mtkcam0 registered (major=%d, mode=0666)", major);
	} else {
		cam_say("M3: /dev/mtkcam0 registration failed (major=%d)", major);
	}
}

#ifndef HAKIOS_MMIO_TEST
static void
cam_m3_stream_thread(__unused void *param, __unused wait_result_t wr)
{
	for (;;) {
		uint32_t target = __atomic_load_n(&cam_m3_stream_target, __ATOMIC_ACQUIRE);
		if (target == CAM_MODE_OFF) {
			break;
		}
		if (__atomic_exchange_n(&cam_m2_busy, 1u, __ATOMIC_ACQ_REL) != 0u) {
			delay_for_interval(10, NSEC_PER_MSEC);
			continue;
		}

		struct cam_m3_session ses;
		if (!cam_m3_session_start(target, &ses)) {
			__atomic_store_n(&cam_m3_stream_target, CAM_MODE_OFF, __ATOMIC_RELEASE);
			__atomic_store_n(&cam_m2_busy, 0u, __ATOMIC_RELEASE);
			break;
		}

		cam_m2_register_dev();
		__atomic_store_n(&cam_m3_stream_active, target, __ATOMIC_RELEASE);
		__atomic_store_n(&cam_m3_last_read_ns, cam_now_ns(), __ATOMIC_RELEASE);

		uint32_t cur_slot = 0u, prev_done_slot = 0xffffffffu, prev_wcnt = 0u, frames = 0u, pending_p1_done = 0u;
		uint32_t fh_ok = 0u, fh_miss = 0u;
		uint32_t csi2 = SENINF_CSI2_BASE(ses.sp.seninf_idx);
		uint32_t last_muxsz = 0u, last_pkt = 0u;

		/* Poison slot 0 frame header so PASS1_DON verifies exact hardware-written slot */
		*(volatile uint32_t *)(cam_m2_dma_va + ses.hdr_base) = 0x5a5a5a5au;
		cam_cache_flush_inval(cam_m2_dma_va + ses.hdr_base, 64u);

		for (;;) {
			uint32_t want = __atomic_load_n(&cam_m3_stream_target, __ATOMIC_ACQUIRE);
			if (want != target) {
				break;
			}
			uint64_t last_rd = __atomic_load_n(&cam_m3_last_read_ns, __ATOMIC_ACQUIRE);
			uint64_t now_ns = cam_now_ns();
			if (now_ns > last_rd && (now_ns - last_rd) > 4000000000ULL) {
				cam_say("M3(%s): 4s idle watchdog -> powering down (frames=%u)", ses.sp.label, frames);
				__atomic_store_n(&cam_m3_stream_target, CAM_MODE_OFF, __ATOMIC_RELEASE);
				break;
			}

			uint32_t st = cam_rd32(c_camsv2, CAMSV_INT_STATUS);
			pending_p1_done |= (st & CAMSV_INT_PASS1_DON);
			uint32_t fbc2 = cam_rd32(c_camsv2, CAMSV_FBC_IMGO_CTL2);
			uint32_t wcnt = (fbc2 >> 8) & 0xffu;
			uint32_t fbc_cnt = (fbc2 >> 16) & 0xffu;
			/*
			 * Require PASS1_DON + wcnt advance + fbc_cnt == 0 so IMGO DMA is 100%
			 * idle before we invalidate cache, publish done_slot, and toggle DB_EN
			 * for the next slot.
			 */
			bool frame_done = (ses.sp.slot_idx >= 0)
			    ? (pending_p1_done != 0u && wcnt != prev_wcnt && fbc_cnt == 0u)
			    : (wcnt != prev_wcnt && fbc_cnt == 0u);
			if (frame_done) {
				pending_p1_done = 0u;
				prev_wcnt = wcnt;
				uint32_t done_slot = cur_slot;
				vm_offset_t done_fh = cam_m2_dma_va + ses.hdr_base + done_slot * 0x1000u;
				cam_cache_flush_inval(done_fh, 64u);
				if (*(volatile uint32_t *)done_fh != 0x5a5a5a5au) {
					fh_ok++;
				} else {
					fh_miss++;
				}
				cam_cache_flush_inval(cam_m2_dma_va + done_slot * ses.sstride, ses.fbytes);
				cam_m2_capture_time = mach_absolute_time();
				__atomic_store_n(&cam_m2_best_slot, done_slot, __ATOMIC_SEQ_CST);
				cam_m2_ready = true;
				__atomic_add_fetch(&cam_m2_seq, 1u, __ATOMIC_SEQ_CST);
				frames++;
				last_muxsz = cam_rd32(c_seninf, SENINF_MUX1_SIZE);
				if (ses.sp.slot_idx >= 0) {
					last_pkt = cam_rd32(c_seninf, csi2 + CSI2_PACKET_CNT_STATUS);
				}

				if (__atomic_exchange_n(&cam_m3_ae_dirty, 0u, __ATOMIC_ACQ_REL) != 0u &&
				    ses.sp.slot_idx >= 0) {
					cam_m3_apply_ae(target, &ses.sp, ses.sensor_addr);
				}
				if (__atomic_exchange_n(&cam_m3_af_dirty, 0u, __ATOMIC_ACQ_REL) != 0u &&
				    (target == CAM_MODE_S5KHM6_1080P || target == CAM_MODE_S5KHM6_12MP) &&
				    cam_m3_vcm_ok) {
					(void)cam_m3_vcm_move(cam_m3_focus);
				}

				/*
				 * Pick next DMA slot avoiding done_slot (new best_slot),
				 * prev_done_slot (grace period for concurrent readers), and
				 * pinned read_slot -> strictly zero DMA/uiomove overlap.
				 */
				uint32_t pinned = __atomic_load_n(&cam_m3_read_slot, __ATOMIC_SEQ_CST);
				uint32_t next_slot = (cur_slot + 1u) % ses.num_slots;
				if (ses.num_slots >= 4u) {
					for (uint32_t tries = 0; tries < ses.num_slots; tries++) {
						if (next_slot != done_slot && next_slot != prev_done_slot && next_slot != pinned) {
							break;
						}
						next_slot = (next_slot + 1u) % ses.num_slots;
					}
				} else if (ses.num_slots >= 3u) {
					for (uint32_t tries = 0; tries < ses.num_slots; tries++) {
						if (next_slot != done_slot && next_slot != pinned) {
							break;
						}
						next_slot = (next_slot + 1u) % ses.num_slots;
					}
				}
				prev_done_slot = done_slot;
				cur_slot = next_slot;
				vm_offset_t next_fh = cam_m2_dma_va + ses.hdr_base + cur_slot * 0x1000u;
				*(volatile uint32_t *)next_fh = 0x5a5a5a5au;
				cam_cache_flush_inval(next_fh, 64u);
				cam_m2_camsv2_enqueue((uint32_t)cam_m2_dma_pa, cur_slot, ses.sstride, ses.hdr_base);
			}
			delay_for_interval(1, NSEC_PER_MSEC);
		}

		cam_m3_session_stop(&ses);
		snprintf(cam_m2_summary, sizeof(cam_m2_summary),
		    "stream=%s frames=%u seq=%u vcm=%u fh=%u/%u i2c=%u/%u pkt=%#x muxsz=%#x",
		    ses.sp.label, frames, cam_m2_seq, cam_m3_vcm_ok, fh_ok, fh_miss, ses.i2c_ok, ses.i2c_fail, last_pkt, last_muxsz);
		cam_say("M3 stream stopped: %s", cam_m2_summary);
		__atomic_store_n(&cam_m3_stream_active, CAM_MODE_OFF, __ATOMIC_RELEASE);
		__atomic_store_n(&cam_m2_busy, 0u, __ATOMIC_RELEASE);
	}

	__atomic_store_n(&cam_m3_stream_thread_up, 0u, __ATOMIC_RELEASE);
	thread_terminate(current_thread());
}

static void
cam_m2_thread(__unused void *param, __unused wait_result_t wr)
{
	delay_for_interval(2000, NSEC_PER_MSEC);
	uint32_t init_mode = (cam_m2_level >= 3u) ? CAM_MODE_SC202V_MACRO : CAM_MODE_TEST_MODEL;
	if (__atomic_exchange_n(&cam_m2_busy, 1u, __ATOMIC_ACQ_REL) == 0u) {
		cam_m2_run_mode(init_mode);
		if (cam_m2_ready) {
			cam_m2_register_dev();
		}
		__atomic_store_n(&cam_m2_busy, 0u, __ATOMIC_RELEASE);
	}
	thread_terminate(current_thread());
}
#endif

/* ---- Sysctl telemetry & live camera control (kern.hakios.cam_*) ---- */
SYSCTL_DECL(_kern_hakios);

static int
sysctl_hakios_cam_probe SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	return SYSCTL_OUT(req, cam_probe_summary, strlen(cam_probe_summary) + 1u);
}

static int
sysctl_hakios_cam_m2 SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	return SYSCTL_OUT(req, cam_m2_summary, strlen(cam_m2_summary) + 1u);
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, cam_probe,
    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, sysctl_hakios_cam_probe, "A",
    "MT6789 camera M1 power/MCLK/I2C sensor probe summary");

SYSCTL_UINT(_kern_hakios, OID_AUTO, cam_mask,
    CTLFLAG_RD | CTLFLAG_LOCKED,
    &cam_detected_mask, 0,
    "Bitmask of MT6789 camera slots detected at M1 probe (bit0=cam0..bit3=cam3)");

static int
sysctl_hakios_cam_capture SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	int val = (int)cam_m2_seq;
	int changed = 0;
	int err = sysctl_io_number(req, (long long)val, sizeof(val), &val, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (val < 1 || val > 6) {
		return EINVAL;
	}
	if (!c_camsv2 || !c_seninf || !c_spm) {
		return ENXIO;
	}
	/* Stop any running stream before a single-shot capture */
	if (__atomic_load_n(&cam_m3_stream_active, __ATOMIC_ACQUIRE) != CAM_MODE_OFF) {
		__atomic_store_n(&cam_m3_stream_target, CAM_MODE_OFF, __ATOMIC_RELEASE);
		for (unsigned wait = 0; wait < 200u && __atomic_load_n(&cam_m3_stream_active, __ATOMIC_ACQUIRE) != CAM_MODE_OFF; wait++) {
			delay(5000);
		}
	}
	if (__atomic_exchange_n(&cam_m2_busy, 1u, __ATOMIC_ACQ_REL) != 0u) {
		return EBUSY;
	}
	cam_m2_run_mode((uint32_t)val);
	if (cam_m2_ready) {
		cam_m2_register_dev();
	}
	__atomic_store_n(&cam_m2_busy, 0u, __ATOMIC_RELEASE);
	return cam_m2_ready ? 0 : EIO;
}

static int
sysctl_hakios_cam_stream SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	int val = (int)__atomic_load_n(&cam_m3_stream_active, __ATOMIC_ACQUIRE);
	int changed = 0;
	int err = sysctl_io_number(req, (long long)val, sizeof(val), &val, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (val < 0 || val > 5) {
		return EINVAL;
	}
	if (!c_camsv2 || !c_seninf || !c_spm) {
		return ENXIO;
	}
	__atomic_store_n(&cam_m3_last_read_ns, cam_now_ns(), __ATOMIC_RELEASE);
	__atomic_store_n(&cam_m3_stream_target, (uint32_t)val, __ATOMIC_RELEASE);
#ifndef HAKIOS_MMIO_TEST
	if (val != 0 && __atomic_exchange_n(&cam_m3_stream_thread_up, 1u, __ATOMIC_ACQ_REL) == 0u) {
		thread_t th;
		if (kernel_thread_start(cam_m3_stream_thread, NULL, &th) == KERN_SUCCESS) {
			thread_deallocate(th);
		} else {
			__atomic_store_n(&cam_m3_stream_thread_up, 0u, __ATOMIC_RELEASE);
			__atomic_store_n(&cam_m3_stream_target, CAM_MODE_OFF, __ATOMIC_RELEASE);
			return ENOMEM;
		}
	}
#endif
	return 0;
}

static int
sysctl_hakios_cam_gain SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	int val = (int)cam_m2_gain;
	int changed = 0;
	int err = sysctl_io_number(req, (long long)val, sizeof(val), &val, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (val < 0) val = 0;
	if (val > 15) val = 15;
	cam_m2_gain = (uint32_t)val;
	__atomic_store_n(&cam_m3_ae_dirty, 1u, __ATOMIC_RELEASE);
	return 0;
}

static int
sysctl_hakios_cam_exposure SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	int val = (int)cam_m2_exposure;
	int changed = 0;
	int err = sysctl_io_number(req, (long long)val, sizeof(val), &val, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (val < 16) val = 16;
	if (val > 6200) val = 6200;
	cam_m2_exposure = (uint32_t)val;
	__atomic_store_n(&cam_m3_ae_dirty, 1u, __ATOMIC_RELEASE);
	return 0;
}

static int
sysctl_hakios_cam_focus SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	int val = (int)cam_m3_focus;
	int changed = 0;
	int err = sysctl_io_number(req, (long long)val, sizeof(val), &val, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (val < 0) val = 0;
	if (val > 1023) val = 1023;
	cam_m3_focus = (uint32_t)val;
	__atomic_store_n(&cam_m3_af_dirty, 1u, __ATOMIC_RELEASE);
	return 0;
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, cam_m2,
    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, sysctl_hakios_cam_m2, "A",
    "MT6789 camera M2/M3 CAMSV2 DMA capture summary");

SYSCTL_PROC(_kern_hakios, OID_AUTO, cam_capture,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, sysctl_hakios_cam_capture, "I",
    "Single-shot capture (1=OV20B40 720p, 2=TM, 3=SC202V, 4=S5KHM6 1080p, 5=OV20B40 5MP, 6=S5KHM6 12MP)");

SYSCTL_PROC(_kern_hakios, OID_AUTO, cam_stream,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, sysctl_hakios_cam_stream, "I",
    "Continuous live streaming (0=stop, 1=OV20B40 720p, 2=TM, 3=SC202V, 4=S5KHM6 1080p, 5=OV20B40 5MP)");

SYSCTL_PROC(_kern_hakios, OID_AUTO, cam_gain,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, sysctl_hakios_cam_gain, "I",
    "Camera coarse analog gain (0=1x .. 15=16x)");

SYSCTL_PROC(_kern_hakios, OID_AUTO, cam_exposure,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, sysctl_hakios_cam_exposure, "I",
    "Camera exposure in lines/half-lines (16..3800)");

SYSCTL_PROC(_kern_hakios, OID_AUTO, cam_focus,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, sysctl_hakios_cam_focus, "I",
    "S5KHM6 VCM autofocus DAC position (0=infinity .. 1023=macro)");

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
	cam_say("M1 init: ungating i2c2/i2c4/i2c8 (level=%u scan=%u)", level, scan);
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

	if (level >= 2u) {
		cam_m2_level = level;
		c_spm      = ml_io_map((vm_offset_t)b->blocks.spm, 0x1000);
		c_camsys   = ml_io_map((vm_offset_t)b->blocks.camsys, 0x1000);
		c_larb13   = ml_io_map((vm_offset_t)b->blocks.smi_larb13, 0x1000);
		c_smi_sub0 = ml_io_map((vm_offset_t)b->blocks.cam_smi_sub0, 0x1000);
		c_seninf   = ml_io_map((vm_offset_t)b->blocks.seninf, 0xa000);
		c_camsv2   = ml_io_map((vm_offset_t)b->blocks.camsv2, 0x1000);
		c_mipi_rx  = ml_io_map((vm_offset_t)b->blocks.mipi_rx, 0x10000);
		if (b->blocks.pwrap != 0) {
			c_pwrap = ml_io_map((vm_offset_t)b->blocks.pwrap, 0x1000);
		}
		snprintf(cam_m2_summary, sizeof(cam_m2_summary), "pending");
#ifdef HAKIOS_MMIO_TEST
		cam_m2_run_mode(level >= 3u ? CAM_MODE_SC202V_MACRO : CAM_MODE_TEST_MODEL);
		if (cam_m2_ready) {
			cam_m2_register_dev();
		}
#else
		thread_t th;
		if (kernel_thread_start(cam_m2_thread, NULL, &th) == KERN_SUCCESS) {
			thread_deallocate(th);
		} else {
			cam_say("M3: kernel_thread_start failed");
			snprintf(cam_m2_summary, sizeof(cam_m2_summary), "thread-error");
		}
#endif
	}
}
