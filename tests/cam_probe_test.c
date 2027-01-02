/*
 * Host unit tests for kernel/overlay/bsd/dev/mtk_cam_tanzanite.c:
 *   - off_by_default: without mtk_cam>=1, zero MMIO accesses occur.
 *   - wrong_board: board without HAKIOS_HAS_CAMERA_MT6789 refuses safely without MMIO.
 *   - shared_rail_refcount: shared VCAMIO/VCAMA rails stay high across overlapping users and drop on last put.
 *   - probe_all_four_and_power_down: M1 models MT6789 GPIO, TOPCKGEN CAMTG, IMP_IIC_WRAP_EN, and i2c2/4/8.
 *   - m2_test_model_dma_and_power_down: M2-A (mtk_cam=2) SENINF test-model -> CAMSV2 640x480 RAW10 DMA.
 *   - m2b_sc202v_mipi_capture_and_power_down: M2-B (mtk_cam=3) SC202V I2C init + MIPI_RX CSI2B + SENINF_6
 *       -> CAMSV2 1600x1200 RAW10 DMA + /dev/mtkcam0 read + full sensor/PHY/SPM power-down.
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
#define BASE_SPM        0x10006000ULL
#define BASE_MIPI_RX    0x11c80000ULL
#define BASE_I2C2       0x11eb0000ULL
#define BASE_I2C4       0x11eb1000ULL
#define BASE_I2C8       0x11eb2000ULL
#define BASE_IMPEN      0x11eb4000ULL
#define BASE_CAMSYS     0x1a000000ULL
#define BASE_LARB13     0x1a001000ULL
#define BASE_SENINF     0x1a004000ULL
#define BASE_SMI_SUB0   0x1a00d000ULL
#define BASE_CAMSV2     0x1a092000ULL

static vm_offset_t sim_dma_va;
static const uint64_t sim_dma_pa_base = 0x62000000ULL;

uint64_t
kvtophys(vm_offset_t va)
{
	if (sim_dma_va == 0) {
		sim_dma_va = va;
	}
	return sim_dma_pa_base + (uint64_t)(va - sim_dma_va);
}

static void *
pa_to_host(uint32_t pa)
{
	if (sim_dma_va == 0 || pa < sim_dma_pa_base) {
		return NULL;
	}
	return (void *)(sim_dma_va + (vm_offset_t)(pa - sim_dma_pa_base));
}

static unsigned mmio_ops;
static uint32_t gpio_dir[6];
static uint32_t gpio_dout[6];
static uint32_t gpio_mode_reg[24];
static uint32_t top_clk_cfg2  = (1u << 23);
static uint32_t top_clk_cfg4  = (1u << 31);
static uint32_t top_clk_cfg5  = (1u << 7) | (1u << 15) | (1u << 23);
static uint32_t top_clk_cfg10 = (1u << 15) | (1u << 23) | (1u << 31);
static uint32_t top_clk_cfg11 = (1u << 7) | (1u << 15);
static uint32_t top_clk_cfg14 = (1u << 23);
static uint32_t infra_cg = (1u << 11);
static uint32_t infra_mm_cam_prot = 0x0fu;
static uint32_t impen_cg = 0x7u;

static uint32_t spm_cam_con = (1u << 1) | (1u << 4) | (1u << 8) | (1u << 12);
static uint32_t spm_pwr_sta = 0u;
static uint32_t spm_pwr_sta2 = 0u;

static uint32_t camsys_cg = 0xffffffffu;
static uint32_t smi_sub0_l1len, smi_sub0_dummy, smi_sub0_clamp_clr;
static uint32_t larb13_nonsec[12];
static uint32_t larb13_ostdl[12];
static bool larb13_nonsec_init_done;

static uint32_t mipi_ana0, mipi_ana8, mipi_ana9, mipi_setting0;
static uint32_t mipi_dphy_lane_en, mipi_dphy_lane_sel, mipi_dphy_hs0;
static uint32_t mipi_csi0_ana0, mipi_csi0_ana1, mipi_csi0_dphy_en, mipi_csi0_dphy_sel;
static uint32_t mipi_csi1_ana0, mipi_csi1_ana1, mipi_csi1_cphy_ctrl, mipi_csi1_cphy_det;

static uint32_t seninf_top_mux0, seninf_top_phy_csi0, seninf_top_phy_csi1, seninf_top_phy_csi2;
static uint32_t seninf1_ctrl, seninf1_csi2_ctrl, seninf1_csi2_en, seninf1_tm_ctrl, seninf1_tm_ctl, seninf1_tm_size;
static uint32_t seninf3_ctrl, seninf3_csi2_ctrl, seninf3_csi2_en, seninf3_csi2_opt, seninf3_csi2_hdr;
static uint32_t seninf6_ctrl, seninf6_csi2_ctrl, seninf6_csi2_en, seninf6_csi2_s0di, seninf6_csi2_ch0;
static uint32_t seninf_mux1_ctrl0, seninf_mux1_ctrl1 = (0x1fu << 16), seninf_cam_mux_en;

static uint32_t camsv_mod_en, camsv_fmt_sel, camsv_int_en, camsv_int_st, camsv_sw_ctl;
static uint32_t camsv_clk_en, camsv_pak, camsv_tg_mode, camsv_tg_vf, camsv_grab_pxl, camsv_grab_lin;
static uint32_t camsv_xsize, camsv_ysize, camsv_stride, camsv_fbc1, camsv_fbc2;
static uint32_t camsv_cur_base, camsv_enq_pa[8], camsv_enq_cnt;
static bool camsv_dma_fired;

static unsigned sc202v_i2c_writes, ov20b40_i2c_writes, s5khm6_i2c_writes, vcm_i2c_writes;
static bool sc202v_streaming, ov20b40_streaming, s5khm6_streaming, vcm_active;
static uint16_t vcm_pos;

struct i2c_model {
	uint16_t slave_addr;
	uint16_t tx_len;
	uint16_t rx_len;
	uint16_t transac_len;
	uint16_t intr_stat;
	uint8_t tx_buf[16];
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

static void camsv2_try_fire_dma(void);

static void
i2c_execute(int bus, struct i2c_model *m)
{
	uint8_t addr7 = (uint8_t)(m->slave_addr >> 1);
	uint16_t reg = (m->tx_len >= 2u) ? (uint16_t)(((uint16_t)m->tx_buf[0] << 8) | m->tx_buf[1]) : m->tx_buf[0];

	m->rx_pos = 0;

	if ((top_clk_cfg10 & (1u << 15)) || (infra_cg & (1u << 11)) || (impen_cg & (1u << bus))) {
		m->intr_stat = 0x0002u;
		return;
	}

	/* Single-transaction writes for VCM (i2c2 @ 0x0c), SC202V (i2c8), OV20B40 (i2c4), S5KHM6 (i2c2) */
	if (m->transac_len == 1u && m->tx_len >= 2u) {
		if (bus == 0 && addr7 == 0x0cu && (m->tx_len == 2u || m->tx_len == 3u)) {
			vcm_i2c_writes++;
			if (m->tx_len == 2u && m->tx_buf[0] == 0x02u) {
				vcm_active = (m->tx_buf[1] != 0x01u);
			} else if (m->tx_len == 3u && m->tx_buf[0] == 0x03u) {
				vcm_pos = (uint16_t)(((uint16_t)(m->tx_buf[1] & 3u) << 8) | m->tx_buf[2]);
			}
			m->intr_stat = 0x0001u;
			return;
		}
		if (bus == 2 && addr7 == 0x36u && m->tx_len == 3u && gpio_is_high(159u) && gpio_is_high(19u) &&
		    gpio_is_high(18u) && mclk_is_active(3)) {
			uint8_t val = m->tx_buf[2];
			sc202v_i2c_writes++;
			if (reg == 0x0100u) {
				sc202v_streaming = (val == 0x01u);
				if (sc202v_streaming) camsv2_try_fire_dma();
			}
			m->intr_stat = 0x0001u;
			return;
		}
		if (bus == 1 && addr7 == 0x36u && m->tx_len == 3u && gpio_is_high(159u) && gpio_is_high(19u) &&
		    gpio_is_high(153u) && gpio_is_high(16u) && mclk_is_active(1)) {
			uint8_t val = m->tx_buf[2];
			ov20b40_i2c_writes++;
			if (reg == 0x0100u) {
				ov20b40_streaming = (val == 0x01u);
				if (ov20b40_streaming) camsv2_try_fire_dma();
			}
			m->intr_stat = 0x0001u;
			return;
		}
		if (bus == 0 && addr7 == 0x10u && m->tx_len >= 4u && (m->tx_len & 1u) == 0u &&
		    gpio_is_high(159u) && gpio_is_high(151u) && gpio_is_high(15u) &&
		    gpio_is_high(20u) && mclk_is_active(0)) {
			uint16_t words = (uint16_t)((m->tx_len - 2u) / 2u);
			s5khm6_i2c_writes += words;
			if (reg == 0x0100u && words == 1u) {
				uint16_t v16 = (uint16_t)(((uint16_t)m->tx_buf[2] << 8) | m->tx_buf[3]);
				s5khm6_streaming = ((v16 & 0xff00u) == 0x0100u);
				if (s5khm6_streaming) camsv2_try_fire_dma();
			}
			m->intr_stat = 0x0001u;
			return;
		}
		m->intr_stat = 0x0002u;
		return;
	}

	if (bus == 0 && gpio_is_high(159u) && gpio_is_high(151u) && gpio_is_high(15u)) {
		if (addr7 == 0x10u && gpio_is_high(20u) && mclk_is_active(0) && m->tx_len == 2u && reg == 0x0000u) {
			m->rx_buf[0] = 0x1au; m->rx_buf[1] = 0xd6u; m->intr_stat = 0x0001u; return;
		}
		if (addr7 == 0x50u) { m->rx_buf[0] = 0x42u; m->intr_stat = 0x0001u; return; }
	}
	if (bus == 1 && gpio_is_high(159u) && gpio_is_high(19u) && gpio_is_high(153u)) {
		if (addr7 == 0x36u && gpio_is_high(16u) && mclk_is_active(1) && m->tx_len == 2u && reg == 0x300au) {
			m->rx_buf[0] = 0x56u; m->rx_buf[1] = 0x20u; m->intr_stat = 0x0001u; return;
		}
		if (addr7 == 0x51u) { m->rx_buf[0] = 0x11u; m->intr_stat = 0x0001u; return; }
	}
	if (bus == 1 && gpio_is_high(159u) && gpio_is_high(19u)) {
		if (addr7 == 0x3cu && gpio_is_high(22u) && mclk_is_active(2) && m->tx_len == 1u && reg == 0x0002u) {
			m->rx_buf[0] = 0x00u; m->rx_buf[1] = 0x2bu; m->intr_stat = 0x0001u; return;
		}
		if (addr7 == 0x52u) { m->rx_buf[0] = 0x22u; m->intr_stat = 0x0001u; return; }
	}
	if (bus == 2 && gpio_is_high(159u) && gpio_is_high(19u)) {
		if (addr7 == 0x36u && gpio_is_high(18u) && mclk_is_active(3) && m->tx_len == 2u && reg == 0x3107u) {
			m->rx_buf[0] = 0xebu; m->rx_buf[1] = 0x52u; m->intr_stat = 0x0001u; return;
		}
		if (addr7 == 0x53u) { m->rx_buf[0] = 0x33u; m->intr_stat = 0x0001u; return; }
	}
	m->intr_stat = 0x0002u;
}

static void
camsv2_try_fire_dma(void)
{
	if ((spm_pwr_sta & (1u << 23)) == 0u || infra_mm_cam_prot != 0u) return;
	if ((camsys_cg & ((1u << 0) | (1u << 6) | (1u << 8) | (1u << 10) | (1u << 11) | (1u << 19))) != 0u) return;
	for (unsigned p = 0; p < 12u; p++) {
		if ((larb13_nonsec[p] & 1u) != 0u || larb13_ostdl[p] == 0u) return;
	}
	if ((seninf_mux1_ctrl0 & 1u) == 0u || (seninf_mux1_ctrl1 & (0x3fu << 16)) == 0u || seninf_cam_mux_en != 0x1fffu) return;
	if ((camsv_mod_en & 0x15u) != 0x15u || (camsv_clk_en & 0x8005u) != 0x8005u) return;
	if (camsv_fmt_sel != 1u || (camsv_pak != 0x09u && camsv_pak != 0x29u)) return;
	if ((camsv_tg_mode & 1u) == 0u || (camsv_tg_vf & 1u) == 0u) return;
	if (camsv_enq_cnt < 1u || (camsv_fbc1 & 0x8800u) != 0x8800u) return;

	uint32_t src = seninf_mux1_ctrl1 & 0xfu;
	uint32_t sidx = seninf_top_mux0 & 0xfu;
	if (src == 1u) {
		if ((seninf1_ctrl & 1u) == 0u || (seninf1_tm_ctrl & 1u) == 0u || (seninf1_tm_ctl & 1u) == 0u) return;
	} else if (src == 8u && sidx == 5u) {
		/* SC202V CSI_PORT_2B -> SENINF_6 */
		if (!sc202v_streaming) return;
		if ((seninf_top_phy_csi2 & 0x3u) != 0x1u) return;
		if ((seninf6_ctrl & 1u) == 0u || (seninf6_csi2_ctrl & 1u) == 0u || seninf6_csi2_en != 1u) return;
		if ((seninf6_csi2_s0di & 0x003f0011u) != 0x002b0011u || (seninf6_csi2_ch0 & 0x100u) == 0u) return;
		if ((mipi_ana0 & 0x2003u) != 0x2003u || (mipi_ana8 & 0x003f0000u) != 0x003f0000u) return;
		if (mipi_dphy_lane_sel != 0x80532041u || mipi_dphy_lane_en != 0x0f03u) return;
	} else if (src == 8u && sidx == 0u) {
		/* OV20B40 CSI_PORT_0 4-lane D-PHY -> SENINF_1 */
		if (!ov20b40_streaming) return;
		if ((seninf_top_phy_csi0 & 0x3u) != 0x1u) return;
		if ((seninf1_ctrl & 1u) == 0u || (seninf1_csi2_ctrl & 1u) == 0u || seninf1_csi2_en != 0xfu) return;
		if ((mipi_csi0_ana0 & 0x4703u) != 0x4703u || (mipi_csi0_ana1 & 0x0703u) != 0x0703u) return;
		if (mipi_csi0_dphy_sel != 0x80403102u || mipi_csi0_dphy_en != 0x0f01u) return;
	} else if (src == 8u && sidx == 2u) {
		/* S5KHM6 CSI_PORT_1 3-trio C-PHY -> SENINF_3 */
		if (!s5khm6_streaming) return;
		if ((seninf_top_phy_csi1 & 0x303u) != 0x202u) return;
		if ((seninf3_ctrl & 1u) == 0u || (seninf3_csi2_ctrl & 1u) == 0u || seninf3_csi2_en != 0x7u) return;
		if ((seninf3_csi2_opt & 1u) == 0u || (seninf3_csi2_hdr & 0x7ffu) != 0x402u) return;
		if ((mipi_csi1_ana0 & 0x00100003u) != 0x00100003u || (mipi_csi1_ana1 & 0x00100003u) != 0x00100003u) return;
		if ((mipi_csi1_cphy_ctrl & 0xfu) != 0x7u || (mipi_csi1_cphy_det & 0x10u) == 0u) return;
	} else {
		return;
	}

	uint32_t bytes = (camsv_xsize + 1u) * (camsv_ysize + 1u);
	uint32_t idx = camsv_enq_cnt - 1u;
	uint8_t *dst = (uint8_t *)pa_to_host(camsv_enq_pa[idx]);
	if (dst != NULL) {
		for (uint32_t i = 0; i < bytes; i++) {
			dst[i] = (uint8_t)(0xa0u + ((i + idx) & 0x3fu));
		}
	}
	camsv_int_st = (1u << 0) | (1u << 6) | (1u << 11) | (1u << 12);
	uint32_t wcnt = ((camsv_fbc2 >> 8) & 0xffu) + 1u;
	camsv_fbc2 = (wcnt << 8) | wcnt;
	camsv_dma_fired = true;
}

uint32_t
cam_test_rd32(vm_offset_t base, uint32_t off)
{
	mmio_ops++;
	if (base == BASE_GPIO && off >= 0x300u && off < 0x480u) {
		return gpio_mode_reg[(off - 0x300u) / 0x10u];
	}
	if (base == BASE_TOPCKGEN) {
		if (off == 0x0030u) return top_clk_cfg2;
		if (off == 0x00b0u) return top_clk_cfg10;
		if (off == 0x00c0u) return top_clk_cfg11;
		if (off == 0x00f0u) return top_clk_cfg14;
	}
	if (base == BASE_INFRA && off == 0x02ecu) return infra_mm_cam_prot;
	if (base == BASE_SPM) {
		if (off == 0x016cu) return spm_pwr_sta;
		if (off == 0x0170u) return spm_pwr_sta2;
		if (off == 0x035cu) return spm_cam_con;
	}
	if (base == BASE_CAMSYS && off == 0x0000u) return camsys_cg;
	if (base == BASE_MIPI_RX) {
		if (off == 0x0000u) return mipi_csi0_ana0;
		if (off == 0x1000u) return mipi_csi0_ana1;
		if (off == 0x4000u) return mipi_csi1_ana0;
		if (off == 0x5000u) return mipi_csi1_ana1;
		if (off == 0x7000u) return mipi_csi1_cphy_ctrl;
		if (off == 0x7018u) return mipi_csi1_cphy_det;
		if (off == 0x9000u) return mipi_ana0;
		if (off == 0x9020u) return mipi_ana8;
		if (off == 0x9024u) return mipi_ana9;
		if (off == 0x90f0u) return mipi_setting0;
		if (off == 0xa020u) return mipi_dphy_hs0;
	}
	if (base == BASE_SENINF) {
		if (off == 0x0060u) return seninf_top_phy_csi0;
		if (off == 0x0064u) return seninf_top_phy_csi1;
		if (off == 0x0068u) return seninf_top_phy_csi2;
		if (off == 0x0d04u) return seninf_mux1_ctrl1;
		if (off == 0x0d30u) return camsv_dma_fired ? ((camsv_ysize + 1u) << 16 | (camsv_grab_pxl >> 16)) : 0u;
		if (off == 0x0548u && camsv_dma_fired) return 0x04b00640u;
		if (off == 0x2a04u) return seninf3_csi2_opt;
		if (off == 0x2a08u) return seninf3_csi2_hdr;
		if (off == 0x5adcu && camsv_dma_fired) return 0x04b0u;
		if (off == 0x5ad0u && camsv_dma_fired) return 0x000204b0u;
	}
	if (base == BASE_CAMSV2) {
		if (off == 0x0010u) return camsv_mod_en;
		if (off == 0x001cu) return camsv_int_st;
		if (off == 0x0020u) return camsv_sw_ctl;
		if (off == 0x016cu) return camsv_dma_fired ? 0x0101u : 0u;
		if (off == 0x01a0u) return camsv_dma_fired ? 0x12345u : 0u;
		if (off == 0x0a04u) return camsv_fbc2;
	}
	return 0u;
}

void
cam_test_wr32(vm_offset_t base, uint32_t off, uint32_t v)
{
	mmio_ops++;
	if (!larb13_nonsec_init_done) {
		for (unsigned p = 0; p < 12u; p++) larb13_nonsec[p] = 1u;
		larb13_nonsec_init_done = true;
	}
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
		if (off == 0x0034u) top_clk_cfg2 |= v;
		else if (off == 0x0038u) top_clk_cfg2 &= ~v;
		else if (off == 0x0054u) top_clk_cfg4 |= v;
		else if (off == 0x0058u) top_clk_cfg4 &= ~v;
		else if (off == 0x0064u) top_clk_cfg5 |= v;
		else if (off == 0x0068u) top_clk_cfg5 &= ~v;
		else if (off == 0x00b4u) top_clk_cfg10 |= v;
		else if (off == 0x00b8u) top_clk_cfg10 &= ~v;
		else if (off == 0x00c4u) top_clk_cfg11 |= v;
		else if (off == 0x00c8u) top_clk_cfg11 &= ~v;
		else if (off == 0x00f4u) top_clk_cfg14 |= v;
		else if (off == 0x00f8u) top_clk_cfg14 &= ~v;
	} else if (base == BASE_INFRA) {
		if (off == 0x0084u) infra_cg &= ~v;
		else if (off == 0x02d4u) infra_mm_cam_prot |= v;
		else if (off == 0x02d8u) infra_mm_cam_prot &= ~v;
	} else if (base == BASE_SPM) {
		if (off == 0x035cu) {
			spm_cam_con = (v & ~(1u << 12)) | ((v & (1u << 8)) ? (1u << 12) : 0u);
			if (v & (1u << 2)) spm_pwr_sta |= (1u << 23); else spm_pwr_sta &= ~(1u << 23);
			if (v & (1u << 3)) spm_pwr_sta2 |= (1u << 23); else spm_pwr_sta2 &= ~(1u << 23);
		}
	} else if (base == BASE_IMPEN) {
		if (off == 0x0e04u) impen_cg &= ~v;
	} else if (base == BASE_CAMSYS) {
		if (off == 0x0004u) camsys_cg |= v;
		else if (off == 0x0008u) camsys_cg &= ~v;
	} else if (base == BASE_SMI_SUB0) {
		if (off == 0x0100u) smi_sub0_l1len = v;
		else if (off == 0x03c8u) smi_sub0_clamp_clr = v;
		else if (off == 0x0444u) smi_sub0_dummy = v;
	} else if (base == BASE_LARB13) {
		if (off >= 0x0200u && off < 0x0230u) larb13_ostdl[(off - 0x0200u) / 4u] = v;
		else if (off >= 0x0380u && off < 0x03b0u) larb13_nonsec[(off - 0x0380u) / 4u] = v;
	} else if (base == BASE_MIPI_RX) {
		if (off == 0x0000u) mipi_csi0_ana0 = v;
		else if (off == 0x1000u) mipi_csi0_ana1 = v;
		else if (off == 0x2000u) mipi_csi0_dphy_en = v;
		else if (off == 0x2004u) mipi_csi0_dphy_sel = v;
		else if (off == 0x4000u) mipi_csi1_ana0 = v;
		else if (off == 0x5000u) mipi_csi1_ana1 = v;
		else if (off == 0x7000u) mipi_csi1_cphy_ctrl = v;
		else if (off == 0x7018u) mipi_csi1_cphy_det = v;
		else if (off == 0x9000u) mipi_ana0 = v;
		else if (off == 0x9020u) mipi_ana8 = v;
		else if (off == 0x9024u) mipi_ana9 = v;
		else if (off == 0x90f0u) mipi_setting0 = v;
		else if (off == 0xa000u) mipi_dphy_lane_en = v;
		else if (off == 0xa004u) mipi_dphy_lane_sel = v;
		else if (off == 0xa020u) mipi_dphy_hs0 = v;
	} else if (base == BASE_SENINF) {
		if (off == 0x0010u) seninf_top_mux0 = v;
		else if (off == 0x0060u) seninf_top_phy_csi0 = v;
		else if (off == 0x0064u) seninf_top_phy_csi1 = v;
		else if (off == 0x0068u) seninf_top_phy_csi2 = v;
		else if (off == 0x0200u) seninf1_ctrl = v;
		else if (off == 0x0210u) seninf1_csi2_ctrl = v;
		else if (off == 0x0220u) seninf1_tm_ctrl = v;
		else if (off == 0x0410u) seninf_cam_mux_en = v;
		else if (off == 0x0608u) seninf1_tm_ctl = v;
		else if (off == 0x060cu) seninf1_tm_size = v;
		else if (off == 0x0a00u) seninf1_csi2_en = v;
		else if (off == 0x0d00u) seninf_mux1_ctrl0 = v;
		else if (off == 0x0d04u) seninf_mux1_ctrl1 = v;
		else if (off == 0x2200u) seninf3_ctrl = v;
		else if (off == 0x2210u) seninf3_csi2_ctrl = v;
		else if (off == 0x2a00u) seninf3_csi2_en = v;
		else if (off == 0x2a04u) seninf3_csi2_opt = v;
		else if (off == 0x2a08u) seninf3_csi2_hdr = v;
		else if (off == 0x5200u) seninf6_ctrl = v;
		else if (off == 0x5210u) seninf6_csi2_ctrl = v;
		else if (off == 0x5a00u) seninf6_csi2_en = v;
		else if (off == 0x5a20u) seninf6_csi2_s0di = v;
		else if (off == 0x5a60u) seninf6_csi2_ch0 = v;
	} else if (base == BASE_CAMSV2) {
		if (off == 0x0010u) camsv_mod_en = v;
		else if (off == 0x0014u) camsv_fmt_sel = v;
		else if (off == 0x0018u) camsv_int_en = v;
		else if (off == 0x0020u) {
			camsv_sw_ctl = (v == 1u) ? 0x3u : v;
			if (v == 4u) { camsv_enq_cnt = 0u; camsv_fbc2 = 0u; camsv_int_st = 0u; }
		}
		else if (off == 0x002cu && (v & 1u) && camsv_enq_cnt < 8u) {
			camsv_enq_pa[camsv_enq_cnt++] = camsv_cur_base;
			if (camsv_tg_vf & 1u) camsv2_try_fire_dma();
		}
		else if (off == 0x0030u) camsv_clk_en = v;
		else if (off == 0x004cu) camsv_pak = v;
		else if (off == 0x0130u) camsv_tg_mode = v;
		else if (off == 0x0134u) {
			camsv_tg_vf = v;
			if (v & 1u) camsv2_try_fire_dma();
		}
		else if (off == 0x0138u) camsv_grab_pxl = v;
		else if (off == 0x013cu) camsv_grab_lin = v;
		else if (off == 0x0420u) camsv_cur_base = v;
		else if (off == 0x0430u) camsv_xsize = v;
		else if (off == 0x0434u) camsv_ysize = v;
		else if (off == 0x0438u) camsv_stride = v;
		else if (off == 0x0a00u) camsv_fbc1 = v;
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
	else if (off == 0x18u) m->transac_len = v;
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

static struct hakios_board mock_board = {
	.name = "tanzanite-test",
	.description = "Test MT6789 Board",
	.soc = "mt6789",
	.features = HAKIOS_HAS_CAMERA_MT6789,
	.blocks = {
		.topckgen = BASE_TOPCKGEN,
		.infracfg_ao = BASE_INFRA,
		.gpio = BASE_GPIO,
		.spm = BASE_SPM,
		.mipi_rx = BASE_MIPI_RX,
		.i2c2 = BASE_I2C2,
		.i2c4 = BASE_I2C4,
		.i2c8 = BASE_I2C8,
		.imp_iic_wrap_en = BASE_IMPEN,
		.camsys = BASE_CAMSYS,
		.smi_larb13 = BASE_LARB13,
		.cam_smi_sub0 = BASE_SMI_SUB0,
		.seninf = BASE_SENINF,
		.camsv2 = BASE_CAMSV2,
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

	for (unsigned r = 0; r < CAM_RAIL_COUNT; r++) {
		CHECK(cam_rail_refcnt[r] == 0u && !gpio_is_high(cam_rail_gpio[r]), "rail %u still on", r);
	}
	uint32_t rsts[4] = { 20u, 16u, 22u, 18u };
	for (unsigned i = 0; i < 4u; i++) {
		CHECK(!gpio_is_high(rsts[i]) && !mclk_is_active(i), "cam%u RST/MCLK still on", i);
	}
	CHECK(spm_pwr_sta == 0u && !camsv_dma_fired, "M1 must not touch SPM/CAMSV2");
}

static void
check_m2_powered_down(void)
{
	CHECK((spm_pwr_sta & (1u << 23)) == 0u && (spm_pwr_sta2 & (1u << 23)) == 0u, "SPM CAM PD still ON");
	CHECK((infra_mm_cam_prot & 0x0fu) == 0x0fu, "MM_CAM bus prot not restored (%#x)", infra_mm_cam_prot);
	CHECK((top_clk_cfg2 & (1u << 23)) != 0u, "CAM_SEL not restored");
	CHECK((top_clk_cfg10 & ((1u << 23) | (1u << 31))) == ((1u << 23) | (1u << 31)), "SENINF0/1 not restored");
	CHECK((top_clk_cfg11 & ((1u << 7) | (1u << 15))) == ((1u << 7) | (1u << 15)), "SENINF2/3 not restored");
	CHECK((top_clk_cfg14 & (1u << 23)) != 0u, "CAMTM_SEL not restored");
	CHECK(seninf_cam_mux_en == 0u && camsv_tg_vf == 0u && camsv_mod_en == 0u, "SENINF/CAMSV2 still active");
	for (unsigned r = 0; r < CAM_RAIL_COUNT; r++) {
		CHECK(cam_rail_refcnt[r] == 0u && !gpio_is_high(cam_rail_gpio[r]), "rail %u still on", r);
	}
}

static void
m2_test_model_dma_and_power_down(void)
{
	boot_args = "mtk_cam=2";
	mtk_cam_tanzanite_init();

	CHECK(cam_detected_mask == 0xfu, "M1 probe mask=%#x", cam_detected_mask);
	CHECK(camsv_dma_fired && cam_m2_ready, "M2-A DMA failed (%s)", cam_m2_summary);
	CHECK(strstr(cam_m2_summary, "mode=tm ok=1 ") != NULL, "summary=%s", cam_m2_summary);
	CHECK(cam_m2_dev_made, "/dev/mtkcam0 should be registered");
	CHECK(camsv_xsize == 799u && camsv_ysize == 479u && camsv_stride == (800u | 0x08010000u),
	    "CAMSV2 1-pix RAW10 geom stride=%#x", camsv_stride);
	CHECK(seninf1_tm_ctl == 0u, "TM_CTL not cleared");
	check_m2_powered_down();

	size_t total = sizeof(struct hakios_camera_frame) + (800u * 480u);
	uint8_t *out = (uint8_t *)calloc(1, total);
	CHECK(out != NULL, "alloc");
	if (out != NULL) {
		size_t done = 0;
		int err = fake_dev_pread("mtkcam0", out, total, 0, &done);
		CHECK(err == 0 && done == total, "dev_pread err=%d done=%zu/%zu", err, done, total);
		const struct hakios_camera_frame *hdr = (const struct hakios_camera_frame *)out;
		CHECK(memcmp(hdr->magic, HAKIOS_CAMERA_MAGIC, 8) == 0 && hdr->width == 640u && hdr->height == 480u &&
		    hdr->stride == 800u && hdr->format == 1u, "hdr mismatch");
		free(out);
	}
}

static void
m2b_sc202v_mipi_capture_and_power_down(void)
{
	boot_args = "mtk_cam=3";
	mtk_cam_tanzanite_init();

	CHECK(cam_detected_mask == 0xfu, "M1 probe mask=%#x", cam_detected_mask);
	CHECK(sc202v_i2c_writes >= 100u, "expected >=100 SC202V I2C writes, got %u", sc202v_i2c_writes);
	CHECK(camsv_dma_fired && cam_m2_ready, "M2-B SC202V DMA failed (%s)", cam_m2_summary);
	CHECK(strstr(cam_m2_summary, "mode=sc202v ok=1 ") != NULL, "summary=%s", cam_m2_summary);
	CHECK(cam_m2_dev_made, "/dev/mtkcam0 should be registered");
	CHECK(camsv_grab_pxl == (1600u << 16) && camsv_grab_lin == (1200u << 16), "CAMSV2 grab 1600x1200");
	CHECK(camsv_xsize == 1999u && camsv_ysize == 1199u && camsv_stride == (2000u | 0x08010000u),
	    "CAMSV2 1600x1200 RAW10 stride=%#x", camsv_stride);
	CHECK(!sc202v_streaming, "SC202V must be streamed OFF after capture");
	CHECK((mipi_ana0 & 0x3u) == 0u && mipi_dphy_lane_en == 0u && seninf6_csi2_en == 0u,
	    "MIPI PHY / SENINF_6 not powered off");
	check_m2_powered_down();

	size_t total = sizeof(struct hakios_camera_frame) + (2000u * 1200u);
	uint8_t *out = (uint8_t *)calloc(1, total);
	CHECK(out != NULL, "alloc");
	if (out != NULL) {
		size_t done = 0;
		int err = fake_dev_pread("mtkcam0", out, total, 0, &done);
		CHECK(err == 0 && done == total, "dev_pread err=%d done=%zu/%zu", err, done, total);
		const struct hakios_camera_frame *hdr = (const struct hakios_camera_frame *)out;
		CHECK(memcmp(hdr->magic, HAKIOS_CAMERA_MAGIC, 8) == 0 && hdr->width == 1600u && hdr->height == 1200u &&
		    hdr->stride == 2000u && hdr->format == 1u && hdr->bayer == 3u, "hdr mismatch");
		free(out);
	}
}

static void
m3_ov20b40_front_dphy_capture_and_power_down(void)
{
	boot_args = "mtk_cam=2";
	mtk_cam_tanzanite_init();
	camsv_dma_fired = false;

	cam_m2_run_mode(CAM_MODE_OV20B40_720P);
	CHECK(ov20b40_i2c_writes >= 530u, "expected >=530 OV20B40 writes, got %u", ov20b40_i2c_writes);
	CHECK(camsv_dma_fired && cam_m2_ready, "OV20B40 720p DMA failed (%s)", cam_m2_summary);
	CHECK(strstr(cam_m2_summary, "mode=ov20b40-720p ok=1 ") != NULL, "summary=%s", cam_m2_summary);
	CHECK(camsv_grab_pxl == (1280u << 16) && camsv_grab_lin == (720u << 16), "OV20B40 1280x720 grab");
	CHECK(camsv_stride == (1600u | 0x08010000u), "OV20B40 stride=%#x", camsv_stride);
	CHECK(!ov20b40_streaming, "OV20B40 must stream OFF after capture");
	CHECK((mipi_csi0_ana0 & 0x3u) == 0u && (mipi_csi0_ana1 & 0x3u) == 0u && mipi_csi0_dphy_en == 0u,
	    "CSI_PORT_0 D-PHY not powered off");
	check_m2_powered_down();
}

static void
m3_s5khm6_main_cphy_capture_and_power_down(void)
{
	boot_args = "mtk_cam=2";
	mtk_cam_tanzanite_init();
	camsv_dma_fired = false;

	cam_m2_run_mode(CAM_MODE_S5KHM6_1080P);
	CHECK(s5khm6_i2c_writes >= 8900u, "expected >=8900 S5KHM6 16-bit writes, got %u", s5khm6_i2c_writes);
	CHECK(camsv_dma_fired && cam_m2_ready, "S5KHM6 1080p C-PHY DMA failed (%s)", cam_m2_summary);
	CHECK(strstr(cam_m2_summary, "mode=s5khm6-1080p ok=1 ") != NULL, "summary=%s", cam_m2_summary);
	CHECK(camsv_grab_pxl == (1920u << 16) && camsv_grab_lin == (1080u << 16), "S5KHM6 1920x1080 grab");
	CHECK(camsv_pak == 0x29u && camsv_stride == (2400u | 0x08030000u), "S5KHM6 2-pix pak=%#x stride=%#x", camsv_pak, camsv_stride);
	CHECK(!s5khm6_streaming, "S5KHM6 must stream OFF after capture");
	CHECK(vcm_i2c_writes >= 7u && !vcm_active && vcm_pos == 0u,
	    "VCM AF init/move/standby check (writes=%u active=%u pos=%u)", vcm_i2c_writes, vcm_active ? 1u : 0u, vcm_pos);
	CHECK((mipi_csi1_ana0 & 0x3u) == 0u && (mipi_csi1_ana1 & 0x3u) == 0u && mipi_csi1_cphy_ctrl == 0u,
	    "CSI_PORT_1 C-PHY not powered off");
	check_m2_powered_down();
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*fn)(void); } scenarios[] = {
		{ "off_by_default", off_by_default },
		{ "wrong_board", wrong_board },
		{ "shared_rail_refcount", shared_rail_refcount },
		{ "probe_all_four_and_power_down", probe_all_four_and_power_down },
		{ "m2_test_model_dma_and_power_down", m2_test_model_dma_and_power_down },
		{ "m2b_sc202v_mipi_capture_and_power_down", m2b_sc202v_mipi_capture_and_power_down },
		{ "m3_ov20b40_front_dphy_capture_and_power_down", m3_ov20b40_front_dphy_capture_and_power_down },
		{ "m3_s5khm6_main_cphy_capture_and_power_down", m3_s5khm6_main_cphy_capture_and_power_down },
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
				printf("%-38s ok\n", scenarios[i].name);
			}
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "unknown scenario: %s\n", argv[1]);
	return 2;
}
