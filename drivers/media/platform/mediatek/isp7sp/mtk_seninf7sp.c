// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6897 ISP 7sp SENINF and CSI-2 D-PHY v3.0 driver.
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <media/v4l2-common.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>

#include "mtk_isp7sp.h"
#include "mtk_seninf7sp_regs.h"

static inline struct mtk_seninf_port *sd_to_port(struct v4l2_subdev *sd)
{
	return container_of(sd, struct mtk_seninf_port, sd);
}

static inline struct mtk_seninf_port *ctrl_to_port(struct v4l2_ctrl *ctrl)
{
	return container_of(ctrl->handler, struct mtk_seninf_port,
			    ctrl_handler);
}

static inline void seninf_rmw(void __iomem *base, u32 reg, u32 mask, u32 val)
{
	u32 tmp = readl_relaxed(base + reg);

	tmp = (tmp & ~mask) | (val & mask);
	writel_relaxed(tmp, base + reg);
}

u8 mtk_isp7sp_mbus_to_csi_dt(u32 code)
{
	switch (code) {
	case MEDIA_BUS_FMT_SBGGR8_1X8:
	case MEDIA_BUS_FMT_SGBRG8_1X8:
	case MEDIA_BUS_FMT_SGRBG8_1X8:
	case MEDIA_BUS_FMT_SRGGB8_1X8:
		return 0x2a;
	case MEDIA_BUS_FMT_SBGGR10_1X10:
	case MEDIA_BUS_FMT_SGBRG10_1X10:
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	case MEDIA_BUS_FMT_SRGGB10_1X10:
		return 0x2b;
	case MEDIA_BUS_FMT_SBGGR12_1X12:
	case MEDIA_BUS_FMT_SGBRG12_1X12:
	case MEDIA_BUS_FMT_SGRBG12_1X12:
	case MEDIA_BUS_FMT_SRGGB12_1X12:
		return 0x2c;
	case MEDIA_BUS_FMT_SBGGR14_1X14:
	case MEDIA_BUS_FMT_SGBRG14_1X14:
	case MEDIA_BUS_FMT_SGRBG14_1X14:
	case MEDIA_BUS_FMT_SRGGB14_1X14:
		return 0x2d;
	case MEDIA_BUS_FMT_UYVY8_1X16:
	case MEDIA_BUS_FMT_VYUY8_1X16:
	case MEDIA_BUS_FMT_YUYV8_1X16:
	case MEDIA_BUS_FMT_YVYU8_1X16:
		return 0x1e;
	default:
		return 0x2b;
	}
}

u8 mtk_isp7sp_mbus_to_bpp(u32 code)
{
	switch (code) {
	case MEDIA_BUS_FMT_SBGGR8_1X8:
	case MEDIA_BUS_FMT_SGBRG8_1X8:
	case MEDIA_BUS_FMT_SGRBG8_1X8:
	case MEDIA_BUS_FMT_SRGGB8_1X8:
		return 8;
	case MEDIA_BUS_FMT_SBGGR12_1X12:
	case MEDIA_BUS_FMT_SGBRG12_1X12:
	case MEDIA_BUS_FMT_SGRBG12_1X12:
	case MEDIA_BUS_FMT_SRGGB12_1X12:
		return 12;
	case MEDIA_BUS_FMT_SBGGR14_1X14:
	case MEDIA_BUS_FMT_SGBRG14_1X14:
	case MEDIA_BUS_FMT_SGRBG14_1X14:
	case MEDIA_BUS_FMT_SRGGB14_1X14:
		return 14;
	case MEDIA_BUS_FMT_UYVY8_1X16:
	case MEDIA_BUS_FMT_VYUY8_1X16:
	case MEDIA_BUS_FMT_YUYV8_1X16:
	case MEDIA_BUS_FMT_YVYU8_1X16:
		return 16;
	default:
		return 10;
	}
}

struct mtk_seninf_port *mtk_seninf7sp_find_port(struct mtk_seninf_core *core,
						struct device_node *np)
{
	unsigned int i;

	for (i = 0; i < core->num_ports; i++) {
		if (core->ports[i].of_node == np)
			return &core->ports[i];
	}

	return NULL;
}

void mtk_seninf7sp_set_target_cammux(struct v4l2_subdev *sd, u32 cammux_id,
				     u32 pixel_mode)
{
	struct mtk_seninf_port *port = sd_to_port(sd);

	mutex_lock(&port->lock);
	port->cammux_id = cammux_id;
	mutex_unlock(&port->lock);
	dev_dbg(port->core->dev, "port %u routed to cammux %u (pix_mode %u)\n",
		port->port_id, cammux_id, pixel_mode);
}

/* -----------------------------------------------------------------------------
 * Power and Clock Management
 */

static int seninf_core_power_on(struct mtk_seninf_core *core)
{
	int ret, i;

	mutex_lock(&core->lock);
	if (core->power_refcnt > 0) {
		core->power_refcnt++;
		mutex_unlock(&core->lock);
		return 0;
	}

	if (core->vmm_supply) {
		ret = regulator_enable(core->vmm_supply);
		if (ret) {
			dev_err(core->dev, "failed to enable vmm supply: %d\n",
				ret);
			goto err_unlock;
		}
	}

	if (core->num_pds > 1) {
		for (i = 0; i < core->num_pds; i++) {
			ret = pm_runtime_resume_and_get(core->pd_devs[i]);
			if (ret < 0) {
				dev_err(core->dev,
					"failed to resume pd %d: %d\n", i, ret);
				goto err_put_pds;
			}
		}
	} else {
		ret = pm_runtime_resume_and_get(core->dev);
		if (ret < 0) {
			dev_err(core->dev, "failed to resume seninf: %d\n", ret);
			goto err_reg;
		}
	}

	ret = clk_bulk_prepare_enable(core->num_clks, core->clks);
	if (ret) {
		dev_err(core->dev, "failed to enable seninf clocks: %d\n", ret);
		i = core->num_pds;
		goto err_put_all_pds;
	}

	core->power_refcnt = 1;
	mutex_unlock(&core->lock);
	return 0;

err_put_all_pds:
	if (core->num_pds <= 1) {
		pm_runtime_put_sync(core->dev);
		goto err_reg;
	}
err_put_pds:
	while (--i >= 0)
		pm_runtime_put_sync(core->pd_devs[i]);
err_reg:
	if (core->vmm_supply)
		regulator_disable(core->vmm_supply);
err_unlock:
	mutex_unlock(&core->lock);
	return ret;
}

static void seninf_core_power_off(struct mtk_seninf_core *core)
{
	int i;

	mutex_lock(&core->lock);
	if (core->power_refcnt == 0) {
		mutex_unlock(&core->lock);
		return;
	}

	if (--core->power_refcnt > 0) {
		mutex_unlock(&core->lock);
		return;
	}

	clk_bulk_disable_unprepare(core->num_clks, core->clks);

	if (core->num_pds > 1) {
		for (i = core->num_pds - 1; i >= 0; i--)
			pm_runtime_put_sync(core->pd_devs[i]);
	} else {
		pm_runtime_put_sync(core->dev);
	}

	if (core->vmm_supply)
		regulator_disable(core->vmm_supply);

	mutex_unlock(&core->lock);
}

/* -----------------------------------------------------------------------------
 * ISP 7sp PHY v3.0 + SENINF + CAM_MUX Hardware Programming
 */

static u32 seninf_settle_formula(u64 settle_ns, u64 seninf_ck)
{
	u64 val = settle_ns * seninf_ck;
	u64 rem = do_div(val, 1000000000ULL);

	if (rem)
		val++;
	if (val > 6)
		val -= 6;
	else
		val = 1;

	return (u32)min_t(u64, val, 0xff);
}

static void seninf_hw_reset(struct mtk_seninf_port *port)
{
	struct mtk_seninf_core *core = port->core;
	void __iomem *ctrl = core->base + SENINF_CTRL_OFF(port->seninf_idx);
	void __iomem *mac_top = core->ana_rx + CSI_MAC_TOP_OFF(port->port_id);
	void __iomem *mux = core->base + SENINF_MUX_OFF(port->mux_idx);

	seninf_rmw(ctrl, SENINF_CSI2_CTRL, SENINF_CSI2_SW_RST,
		   SENINF_CSI2_SW_RST);
	udelay(1);
	seninf_rmw(ctrl, SENINF_CSI2_CTRL, SENINF_CSI2_SW_RST, 0);

	seninf_rmw(mac_top, CSIRX_MAC_TOP_CTRL, CSIRX_MAC_TOP_SW_RST,
		   CSIRX_MAC_TOP_SW_RST);
	udelay(1);
	seninf_rmw(mac_top, CSIRX_MAC_TOP_CTRL, CSIRX_MAC_TOP_SW_RST, 0);

	seninf_rmw(mux, SENINF_MUX_CTRL_0, SENINF_MUX_SW_RST,
		   SENINF_MUX_SW_RST);
	udelay(1);
	seninf_rmw(mux, SENINF_MUX_CTRL_0, SENINF_MUX_SW_RST, 0);
}

static void seninf_hw_set_vc(struct mtk_seninf_port *port, u8 vc, u8 dt)
{
	void __iomem *csi2 = port->core->base +
			     SENINF_CSI2_OFF(port->seninf_idx);
	unsigned int i;
	u32 val;

	for (i = 0; i < 8; i++)
		writel_relaxed(0, csi2 + SENINF_CSI2_DI_CTRL(i));
	for (i = 0; i < 4; i++)
		writel_relaxed(0, csi2 + SENINF_CSI2_CH_CTRL(i));

	val = RG_CSI2_VC_INTERLEAVE_EN |
	      (1U << RG_CSI2_DT_INTERLEAVE_MODE_SHIFT) |
	      (((u32)vc << RG_CSI2_VC_SEL_SHIFT) & RG_CSI2_VC_SEL_MASK) |
	      (((u32)dt << RG_CSI2_DT_SEL_SHIFT) & RG_CSI2_DT_SEL_MASK);
	writel_relaxed(val, csi2 + SENINF_CSI2_S0_DI_CTRL);
	writel_relaxed(RG_CSI2_CH_S0_GRP_EN, csi2 + SENINF_CSI2_CH0_CTRL);
}

static void seninf_phya_power(void __iomem *base, bool enable)
{
	seninf_rmw(base, CDPHY_RX_ANA_8, RG_CSI0_EQ_OS_CAL_MASK, 0);
	seninf_rmw(base, CDPHY_RX_ANA_0, RG_CSI0_BG_LPF_EN | RG_CSI0_BG_CORE_EN,
		   0);
	udelay(200);

	if (enable) {
		seninf_rmw(base, CDPHY_RX_ANA_0, RG_CSI0_BG_CORE_EN,
			   RG_CSI0_BG_CORE_EN);
		udelay(30);
		seninf_rmw(base, CDPHY_RX_ANA_0, RG_CSI0_BG_LPF_EN,
			   RG_CSI0_BG_LPF_EN);
		udelay(1);
		seninf_rmw(base, CDPHY_RX_ANA_8, RG_CSI0_EQ_OS_CAL_MASK,
			   RG_CSI0_EQ_OS_CAL_MASK);
		udelay(1);
	}
}

static void seninf_phya_init_one(void __iomem *base)
{
	seninf_rmw(base, CDPHY_RX_ANA_1,
		   RG_CSI0_BG_LPRX_VTL_MASK | RG_CSI0_BG_LPRX_VTH_MASK |
		   RG_CSI0_BG_VREF_MASK | RG_CSI0_CDPHY_EQ_DES_VREF_MASK,
		   (0x4U << RG_CSI0_BG_LPRX_VTL_SHIFT) |
		   (0x4U << RG_CSI0_BG_LPRX_VTH_SHIFT) |
		   (0x8U << RG_CSI0_BG_VREF_SHIFT) |
		   (0x2U << RG_CSI0_CDPHY_EQ_DES_VREF_SHIFT));

	seninf_rmw(base, CDPHY_RX_ANA_2,
		   RG_CSI0_BG_ALP_VTL_MASK | RG_CSI0_BG_ALP_VTH_MASK |
		   RG_CSI0_L0P_HSRT_MASK | RG_CSI0_L0N_HSRT_MASK |
		   RG_CSI0_CPHY_T0_CDR_SELF_CAL_EN |
		   RG_CSI0_CPHY_T1_CDR_SELF_CAL_EN,
		   (0x4U << RG_CSI0_BG_ALP_VTL_SHIFT) |
		   (0x4U << RG_CSI0_BG_ALP_VTH_SHIFT) |
		   (0x10U << RG_CSI0_L0P_HSRT_SHIFT) |
		   (0x10U << RG_CSI0_L0N_HSRT_SHIFT));

	seninf_rmw(base, CDPHY_RX_ANA_3,
		   RG_CSI0_L1P_HSRT_MASK | RG_CSI0_L1N_HSRT_MASK,
		   (0x10U << RG_CSI0_L1P_HSRT_SHIFT) |
		   (0x10U << RG_CSI0_L1N_HSRT_SHIFT));

	seninf_rmw(base, CDPHY_RX_ANA_4,
		   RG_CSI0_L2P_HSRT_MASK | RG_CSI0_L2N_HSRT_MASK,
		   (0x10U << RG_CSI0_L2P_HSRT_SHIFT) |
		   (0x10U << RG_CSI0_L2N_HSRT_SHIFT));

	seninf_rmw(base, CDPHY_RX_ANA_5,
		   RG_CSI0_EQ_BW_MASK | RG_CSI0_EQ_IS_MASK |
		   RG_CSI0_EQ_DG0_EN | RG_CSI0_EQ_DG1_EN | RG_CSI0_EQ_LATCH_EN |
		   RG_CSI0_EQ_SR0_MASK | RG_CSI0_EQ_SR1_MASK,
		   (0x1U << RG_CSI0_EQ_BW_SHIFT) |
		   (0x1U << RG_CSI0_EQ_IS_SHIFT) |
		   RG_CSI0_EQ_LATCH_EN);

	seninf_rmw(base, CDPHY_RX_ANA_0,
		   RG_CSI0_CPHY_T0_CDR_FIRST_EDGE_EN |
		   RG_CSI0_CPHY_T1_CDR_FIRST_EDGE_EN, 0);

	writel_relaxed(0x04090909, base + CDPHY_RX_ANA_6);
	writel_relaxed(0x04090909, base + CDPHY_RX_ANA_7);

	/* Disable non-ULPS mode (bit 10) */
	seninf_rmw(base, CDPHY_RX_ANA_8, RG_CSI0_RESERVE_MASK, 0x0400);
}

static void seninf_hw_set_csi_dphy(struct mtk_seninf_port *port, u32 lanes,
				   u64 data_rate)
{
	struct mtk_seninf_core *core = port->core;
	void __iomem *phy_a = core->ana_rx + CSI_PHYA_OFF(port->port_id);
	void __iomem *phy_b = core->ana_rx + CSI_PHYB_OFF(port->port_id);
	void __iomem *dphy = core->ana_rx + CSI_DPHY_OFF(port->port_id);
	void __iomem *mac_top = core->ana_rx + CSI_MAC_TOP_OFF(port->port_id);
	void __iomem *mac_csi = core->ana_rx + CSI_MAC_CSI_OFF(port->port_id);
	void __iomem *ctrl = core->base + SENINF_CTRL_OFF(port->seninf_idx);
	u32 settle_dt, settle_ck, hs_trail, lane_en, lane_sel, val;
	unsigned int i;

	/* 1. Analog PHY init (4D1C uses both phyA and phyB) */
	seninf_phya_init_one(phy_a);
	seninf_phya_init_one(phy_b);

	/* 2. D-PHY timing & deskew defaults */
	settle_dt = port->settle_delay_dt ?
		    port->settle_delay_dt :
		    seninf_settle_formula(MTK_DPHY_SETTLE_DEF_NS,
					  MTK_SENINF_DEFAULT_CK_HZ);
	settle_ck = port->settle_delay_ck;
	hs_trail = port->hs_trail_param;

	for (i = 0; i < 4; i++) {
		val = ((settle_dt << RG_LD_HS_SETTLE_SHIFT) &
		       RG_LD_HS_SETTLE_MASK) |
		      ((hs_trail << RG_LD_HS_TRAIL_SHIFT) &
		       RG_LD_HS_TRAIL_MASK) |
		      RG_LD_HS_PREPARE_EN |
		      (hs_trail ? RG_LD_HS_TRAIL_EN : 0);
		seninf_rmw(dphy, DPHY_RX_DATA_LANE_HS_PARAM(i),
			   RG_LD_HS_PREPARE_MASK | RG_LD_HS_TRAIL_MASK |
			   RG_LD_HS_SETTLE_MASK | RG_LD_HS_PREPARE_EN |
			   RG_LD_HS_TRAIL_EN, val);
	}

	val = ((settle_ck << RG_LC_HS_SETTLE_SHIFT) & RG_LC_HS_SETTLE_MASK) |
	      RG_LC_HS_PREPARE_EN;
	seninf_rmw(dphy, DPHY_RX_CLOCK_LANE0_HS_PARAM,
		   RG_LC_HS_PREPARE_MASK | RG_LC_HS_SETTLE_MASK |
		   RG_LC_HS_PREPARE_EN, val);
	seninf_rmw(dphy, DPHY_RX_CLOCK_LANE1_HS_PARAM,
		   RG_LC_HS_PREPARE_MASK | RG_LC_HS_SETTLE_MASK |
		   RG_LC_HS_PREPARE_EN, val);

	seninf_rmw(dphy, DPHY_RX_DESKEW_CTRL, RG_DPHY_RX_DESKEW_EN,
		   RG_DPHY_RX_DESKEW_EN);
	for (i = 0; i < 4; i++)
		seninf_rmw(dphy, DPHY_RX_DESKEW_LANE_CTRL(i),
			   DPHY_RX_DESKEW_DELAY_EN, 0);

	/* 3. CSIRX MAC TOP (4T D-PHY, non-split) */
	seninf_rmw(mac_top, CSIRX_MAC_TOP_CTRL, RG_8PIX_SHARE_16PIX_DATA, 0);
	seninf_rmw(mac_top, CSIRX_MAC_TOP_PHY_CTRL_CSI0,
		   PHY_SENINF_MUX0_DPHY_EN | PHY_SENINF_MUX0_CPHY_EN |
		   RG_PHY_SENINF_MUX0_CPHY_MODE_MASK,
		   PHY_SENINF_MUX0_DPHY_EN);

	/* 4. CSIRX MAC CSI2 */
	lanes = clamp_t(u32, lanes, 1, 4);
	writel_relaxed(GENMASK(lanes - 1, 0), mac_csi + CSIRX_MAC_CSI2_EN);
	seninf_rmw(mac_csi, CSIRX_MAC_CSI2_OPT,
		   RG_CSI2_CPHY_SEL | RG_CSI2_8_16_PIXEL_SEL |
		   RG_CSI2_ECC_EN | RG_CSI2_B2P_EN | RG_CSI2_IMG_PACKET_EN |
		   RG_CSI2_SPEC_V2P0_SEL | RG_CSI2_MULTI_FRAME_VLD_EN |
		   RG_CSI2_VS_OUTPUT_MODE | RG_CSI2_VS_OUTPUT_LEN_SEL,
		   RG_CSI2_ECC_EN | RG_CSI2_B2P_EN | RG_CSI2_IMG_PACKET_EN |
		   RG_CSI2_SPEC_V2P0_SEL | RG_CSI2_MULTI_FRAME_VLD_EN);

	writel_relaxed(0, mac_csi + CSIRX_MAC_CSI2_HDR_MODE_0);
	seninf_rmw(mac_csi, CSIRX_MAC_CSI2_RESYNC_MERGE_CTRL,
		   RG_CSI2_RESYNC_CYCLE_CNT_MASK |
		   RG_CSI2_RESYNC_CYCLE_CNT_OPT | RG_CSI2_RESYNC_LRTE_EN |
		   RG_CSI2_RESYNC_DMY_EN_MASK | RG_CSI2_RESYNC_DMY_CYCLE_MASK |
		   RG_CSI2_RESYNC_DMY_CNT_MASK,
		   0x1fU | RG_CSI2_RESYNC_CYCLE_CNT_OPT);

	writel_relaxed(0x80000000, mac_csi + CSIRX_MAC_CSI2_IRQ_EN);
	seninf_rmw(mac_csi, CSIRX_MAC_CSI2_DBG_CTRL,
		   RG_CSI2_DBG_PACKET_CNT_EN, RG_CSI2_DBG_PACKET_CNT_EN);

	/* 5. SENINF TOP + SENINF_CTRL */
	seninf_rmw(core->base, SENINF_TOP_CTRL2, BIT(port->port_id),
		   BIT(port->port_id));
	seninf_rmw(ctrl, SENINF_CSI2_CTRL, RG_SENINF_CSI2_EN,
		   RG_SENINF_CSI2_EN);
	seninf_rmw(ctrl, SENINF_CTRL, SENINF_EN, SENINF_EN);

	/* 6. PHY v3.0 analog AFIFO, D-PHY clock/HS mode, rate-tiered EQ */
	seninf_rmw(phy_a, CDPHY_RX_ANA_SETTING_1,
		   RG_AFIFO_DUMMY_VALID_EN | RG_CSI0_ASYNC_OPTION_MASK |
		   RG_AFIFO_DUMMY_VALID_PREPARE_NUM_MASK |
		   RG_AFIFO_DUMMY_VALID_NUM_MASK |
		   AFIFO_DUMMY_VALID_GAP_NUM_MASK,
		   RG_AFIFO_DUMMY_VALID_EN |
		   (((data_rate < 4000000000ULL) ? 0x4U : 0x0U) <<
		    RG_CSI0_ASYNC_OPTION_SHIFT) |
		   (0x4U << RG_AFIFO_DUMMY_VALID_PREPARE_NUM_SHIFT) |
		   (((lanes > 1) ? 0x3U : 0x5U) <<
		    RG_AFIFO_DUMMY_VALID_NUM_SHIFT) |
		   (0x4U << AFIFO_DUMMY_VALID_GAP_NUM_SHIFT));
	seninf_rmw(phy_a, CDPHY_RX_ANA_SETTING_0,
		   CSR_ASYNC_FIFO_GATING_SEL_MASK,
		   0x2U << CSR_ASYNC_FIFO_GATING_SEL_SHIFT);

	seninf_rmw(phy_a, CDPHY_RX_ANA_0,
		   RG_CSI0_CPHY_EN | RG_CSI0_DPHY_L0_CKMODE_EN |
		   RG_CSI0_DPHY_L1_CKMODE_EN | RG_CSI0_DPHY_L2_CKMODE_EN |
		   RG_CSI0_DPHY_L0_CKSEL | RG_CSI0_DPHY_L1_CKSEL |
		   RG_CSI0_DPHY_L2_CKSEL | RG_CSI0_CPHY_T0_HSMODE_EN |
		   RG_CSI0_CPHY_T1_HSMODE_EN,
		   RG_CSI0_DPHY_L0_CKSEL | RG_CSI0_DPHY_L1_CKSEL |
		   RG_CSI0_DPHY_L2_CKSEL | RG_CSI0_DPHY_L2_CKMODE_EN |
		   RG_CSI0_CPHY_T0_HSMODE_EN | RG_CSI0_CPHY_T1_HSMODE_EN);
	seninf_rmw(phy_b, CDPHY_RX_ANA_0,
		   RG_CSI0_CPHY_EN | RG_CSI0_DPHY_L0_CKMODE_EN |
		   RG_CSI0_DPHY_L1_CKMODE_EN | RG_CSI0_DPHY_L2_CKMODE_EN |
		   RG_CSI0_DPHY_L0_CKSEL | RG_CSI0_DPHY_L1_CKSEL |
		   RG_CSI0_DPHY_L2_CKSEL | RG_CSI0_CPHY_T0_HSMODE_EN |
		   RG_CSI0_CPHY_T1_HSMODE_EN,
		   RG_CSI0_DPHY_L0_CKSEL | RG_CSI0_DPHY_L1_CKSEL |
		   RG_CSI0_DPHY_L2_CKSEL |
		   RG_CSI0_CPHY_T0_HSMODE_EN | RG_CSI0_CPHY_T1_HSMODE_EN);

	if (data_rate < 2500000000ULL) {
		val = (0x1U << RG_CSI0_EQ_IS_SHIFT) | RG_CSI0_EQ_LATCH_EN;
	} else if (data_rate < 4500000000ULL) {
		val = (0x1U << RG_CSI0_EQ_BW_SHIFT) |
		      (0x1U << RG_CSI0_EQ_IS_SHIFT) |
		      RG_CSI0_EQ_DG0_EN | RG_CSI0_EQ_LATCH_EN;
	} else {
		val = (0x3U << RG_CSI0_EQ_BW_SHIFT) |
		      (0x1U << RG_CSI0_EQ_IS_SHIFT) |
		      RG_CSI0_EQ_DG0_EN | RG_CSI0_EQ_LATCH_EN |
		      (0x1U << RG_CSI0_EQ_SR0_SHIFT);
	}
	seninf_rmw(phy_a, CDPHY_RX_ANA_5,
		   RG_CSI0_EQ_BW_MASK | RG_CSI0_EQ_IS_MASK |
		   RG_CSI0_EQ_DG0_EN | RG_CSI0_EQ_DG1_EN | RG_CSI0_EQ_LATCH_EN |
		   RG_CSI0_EQ_SR0_MASK | RG_CSI0_EQ_SR1_MASK, val);
	seninf_rmw(phy_b, CDPHY_RX_ANA_5,
		   RG_CSI0_EQ_BW_MASK | RG_CSI0_EQ_IS_MASK |
		   RG_CSI0_EQ_DG0_EN | RG_CSI0_EQ_DG1_EN | RG_CSI0_EQ_LATCH_EN |
		   RG_CSI0_EQ_SR0_MASK | RG_CSI0_EQ_SR1_MASK, val);

	seninf_phya_power(phy_a, true);
	seninf_phya_power(phy_b, true);

	/* 7. D-PHY lane enable & 4D1C lane mux selection */
	switch (lanes) {
	case 1:
		lane_en = DPHY_RX_LC0_EN | DPHY_RX_LD0_EN;
		lane_sel = (2U << RG_DPHY_RX_LC0_SEL_SHIFT) |
			   (1U << RG_DPHY_RX_LD0_SEL_SHIFT);
		seninf_rmw(phy_a, CDPHY_RX_ASYM_AFIFO_CTRL_0,
			   L1_AFIFO_FLUSH_EN, L1_AFIFO_FLUSH_EN);
		break;
	case 2:
		lane_en = DPHY_RX_LC0_EN | DPHY_RX_LD0_EN | DPHY_RX_LD1_EN;
		lane_sel = (2U << RG_DPHY_RX_LC0_SEL_SHIFT) |
			   (1U << RG_DPHY_RX_LD0_SEL_SHIFT) |
			   (3U << RG_DPHY_RX_LD1_SEL_SHIFT);
		seninf_rmw(phy_a, CDPHY_RX_ASYM_AFIFO_CTRL_0,
			   L1_AFIFO_FLUSH_EN, L1_AFIFO_FLUSH_EN);
		seninf_rmw(phy_b, CDPHY_RX_ASYM_AFIFO_CTRL_0,
			   L0_AFIFO_FLUSH_EN, L0_AFIFO_FLUSH_EN);
		break;
	default: /* 4 lanes */
		lane_en = DPHY_RX_LC0_EN | DPHY_RX_LD0_EN | DPHY_RX_LD1_EN |
			  DPHY_RX_LD2_EN | DPHY_RX_LD3_EN;
		lane_sel = (2U << RG_DPHY_RX_LC0_SEL_SHIFT) |
			   (1U << RG_DPHY_RX_LD0_SEL_SHIFT) |
			   (3U << RG_DPHY_RX_LD1_SEL_SHIFT) |
			   (0U << RG_DPHY_RX_LD2_SEL_SHIFT) |
			   (4U << RG_DPHY_RX_LD3_SEL_SHIFT);
		seninf_rmw(phy_a, CDPHY_RX_ASYM_AFIFO_CTRL_0,
			   L0_AFIFO_FLUSH_EN | L1_AFIFO_FLUSH_EN,
			   L0_AFIFO_FLUSH_EN | L1_AFIFO_FLUSH_EN);
		seninf_rmw(phy_b, CDPHY_RX_ASYM_AFIFO_CTRL_0,
			   L0_AFIFO_FLUSH_EN | L1_AFIFO_FLUSH_EN,
			   L0_AFIFO_FLUSH_EN | L1_AFIFO_FLUSH_EN);
		break;
	}

	seninf_rmw(dphy, DPHY_RX_LANE_EN,
		   DPHY_RX_LC0_EN | DPHY_RX_LC1_EN | DPHY_RX_LD0_EN |
		   DPHY_RX_LD1_EN | DPHY_RX_LD2_EN | DPHY_RX_LD3_EN, lane_en);
	writel_relaxed(lane_sel | DPHY_RX_CK_DATA_MUX_EN,
		       dphy + DPHY_RX_LANE_SELECT);
	seninf_rmw(dphy, DPHY_RX_HS_RX_EN_SW, RG_DPHY_PHY_PN_SWAP_MASK, 0);
	seninf_rmw(dphy, DPHY_DPHYV21_CTRL, RG_DPHY_RX_SYNC_METH_SEL,
		   RG_DPHY_RX_SYNC_METH_SEL);
	writel_relaxed(0xf1, dphy + DPHY_RX_SPARE0);
	writel_relaxed(0xf, dphy + DPHY_RX_IRQ_EN);
}

static void seninf_hw_route_mux(struct mtk_seninf_port *port, u32 src_sel,
				u32 pixel_mode, u8 vc, u8 dt)
{
	struct mtk_seninf_core *core = port->core;
	void __iomem *mux = core->base + SENINF_MUX_OFF(port->mux_idx);
	void __iomem *pcsr = core->base +
			     SENINF_CAM_MUX_PCSR_OFF(port->cammux_id);
	u32 mux_vr = port->mux_idx * 8; /* SAT mux factor = 8 on MT6897 */
	u32 top_reg = (port->mux_idx < 4) ? SENINF_TOP_MUX_CTRL_0 :
					    SENINF_TOP_MUX_CTRL_1;
	u32 tmp;

	/* Configure SENINF MUX */
	seninf_rmw(mux, SENINF_MUX_CTRL_1,
		   RG_SENINF_MUX_SRC_SEL_MASK |
		   RG_SENINF_MUX_PIX_MODE_SEL_MASK,
		   (src_sel & RG_SENINF_MUX_SRC_SEL_MASK) |
		   ((pixel_mode << RG_SENINF_MUX_PIX_MODE_SEL_SHIFT) &
		    RG_SENINF_MUX_PIX_MODE_SEL_MASK));
	seninf_rmw(mux, SENINF_MUX_OPT,
		   RG_SENINF_MUX_VS_SPLIT_EN | RG_SENINF_MUX_HSYNC_POL |
		   RG_SENINF_MUX_VSYNC_POL, RG_SENINF_MUX_VS_SPLIT_EN);

	tmp = readl_relaxed(mux + SENINF_MUX_CTRL_0) | SENINF_MUX_EN;
	writel_relaxed(tmp | SENINF_MUX_IRQ_SW_RST | SENINF_MUX_SW_RST,
		       mux + SENINF_MUX_CTRL_0);
	writel_relaxed(tmp & ~(SENINF_MUX_IRQ_SW_RST | SENINF_MUX_SW_RST),
		       mux + SENINF_MUX_CTRL_0);

	/* Route SENINF_x -> SENINF_MUX_m */
	mutex_lock(&core->lock);
	seninf_rmw(core->base, top_reg,
		   SENINF_TOP_MUX_SRC_MASK(port->mux_idx),
		   port->seninf_idx << SENINF_TOP_MUX_SRC_SHIFT(port->mux_idx));
	mutex_unlock(&core->lock);

	/* Configure CAM_MUX PCSR VC/DT filter, tag 0, checker, source & enable */
	writel_relaxed((vc & RG_CAM_MUX_PCSR_VC_SEL_MASK) |
		       RG_CAM_MUX_PCSR_VC_SEL_EN |
		       (((u32)dt << RG_CAM_MUX_PCSR_DT_SEL_SHIFT) &
			RG_CAM_MUX_PCSR_DT_SEL_MASK) |
		       RG_CAM_MUX_PCSR_DT_SEL_EN,
		       pcsr + SENINF_CAM_MUX_PCSR_OPT);
	writel_relaxed((vc & 0x1fU) | BIT(7),
		       pcsr + SENINF_CAM_MUX_PCSR_TAG_VC_SEL);
	writel_relaxed((dt & 0x3fU) | BIT(7),
		       pcsr + SENINF_CAM_MUX_PCSR_TAG_DT_SEL);

	writel_relaxed((port->fmt.width & RG_CAM_MUX_PCSR_EXP_HSIZE_MASK) |
		       ((port->fmt.height << RG_CAM_MUX_PCSR_EXP_VSIZE_SHIFT) &
			RG_CAM_MUX_PCSR_EXP_VSIZE_MASK),
		       pcsr + SENINF_CAM_MUX_PCSR_CHK_CTL);

	writel_relaxed((mux_vr & RG_CAM_MUX_PCSR_SRC_SEL_MASK) |
		       ((pixel_mode << RG_CAM_MUX_PCSR_CHK_PIX_MODE_SHIFT) &
			RG_CAM_MUX_PCSR_CHK_PIX_MODE_MASK) |
		       RG_CAM_MUX_PCSR_EN,
		       pcsr + SENINF_CAM_MUX_PCSR_CTRL);
	writel_relaxed(SENINF_CAM_MUX_PCSR_IRQ_CLR_ALL,
		       pcsr + SENINF_CAM_MUX_PCSR_IRQ_STATUS);
}

static void seninf_hw_start_test_model(struct mtk_seninf_port *port,
				       u32 pixel_mode, u8 dt)
{
	void __iomem *ctrl = port->core->base +
			     SENINF_CTRL_OFF(port->seninf_idx);

	seninf_hw_reset(port);
	seninf_hw_route_mux(port, SENINF_MUX_SRC_TEST_MODEL, pixel_mode, 0, dt);

	seninf_rmw(ctrl, SENINF_TESTMDL_CTRL, RG_SENINF_TESTMDL_EN,
		   RG_SENINF_TESTMDL_EN);
	seninf_rmw(ctrl, SENINF_CTRL, SENINF_EN, SENINF_EN);

	writel_relaxed((port->fmt.width & TM_PXL_MASK) |
		       ((port->fmt.height << TM_LINE_SHIFT) & TM_LINE_MASK),
		       ctrl + TM_SIZE);
	seninf_rmw(ctrl, TM_CLK, TM_CLK_CNT_MASK, 7);
	writel_relaxed(100U | (100U << TM_VSYNC_SHIFT), ctrl + TM_DUM);

	seninf_rmw(ctrl, TM_STAGGER_CTL,
		   TM_STAGGER_MODE_EN | TM_STAGGER_EXP_NUM_MASK |
		   TM_STAGGER_VSYNC_DELAY_MASK,
		   TM_STAGGER_MODE_EN | (0xaU << TM_STAGGER_VSYNC_DELAY_SHIFT));
	writel_relaxed(dt & TM_EXP_DT0_MASK, ctrl + TM_STAGGER_CON0);
	seninf_rmw(ctrl, TM_CTL, TM_PAT_MASK | TM_EN,
		   (0xcU << TM_PAT_SHIFT) | TM_EN);
}

static void seninf_hw_stop(struct mtk_seninf_port *port)
{
	struct mtk_seninf_core *core = port->core;
	void __iomem *ctrl = core->base + SENINF_CTRL_OFF(port->seninf_idx);
	void __iomem *csi2 = core->base + SENINF_CSI2_OFF(port->seninf_idx);
	void __iomem *mux = core->base + SENINF_MUX_OFF(port->mux_idx);
	void __iomem *pcsr = core->base +
			     SENINF_CAM_MUX_PCSR_OFF(port->cammux_id);
	void __iomem *phy_a = core->ana_rx + CSI_PHYA_OFF(port->port_id);
	void __iomem *phy_b = core->ana_rx + CSI_PHYB_OFF(port->port_id);
	unsigned int i;

	seninf_rmw(ctrl, TM_CTL, TM_EN, 0);
	seninf_rmw(ctrl, SENINF_TESTMDL_CTRL, RG_SENINF_TESTMDL_EN, 0);
	seninf_rmw(ctrl, SENINF_CSI2_CTRL, RG_SENINF_CSI2_EN, 0);
	seninf_rmw(ctrl, SENINF_CTRL, SENINF_EN, 0);
	writel_relaxed(0, csi2 + SENINF_CSI2_EN);

	seninf_rmw(mux, SENINF_MUX_CTRL_0, SENINF_MUX_EN, 0);

	writel_relaxed(SENINF_IDLE_SRC_SEL |
		       (SENINF_IDLE_SRC_SEL << CAM_MUX_PCSR_NEXT_SRC_SEL_SHIFT),
		       pcsr + SENINF_CAM_MUX_PCSR_CTRL);
	for (i = 0; i < 4; i++) {
		seninf_rmw(pcsr, SENINF_CAM_MUX_PCSR_OPT,
			   RG_CAM_MUX_PCSR_TAG_PAGE_MASK,
			   i << RG_CAM_MUX_PCSR_TAG_PAGE_SHIFT);
		writel_relaxed(0, pcsr + SENINF_CAM_MUX_PCSR_TAG_VC_SEL);
		writel_relaxed(0, pcsr + SENINF_CAM_MUX_PCSR_TAG_DT_SEL);
	}
	writel_relaxed(SENINF_CAM_MUX_PCSR_IRQ_CLR_ALL,
		       pcsr + SENINF_CAM_MUX_PCSR_IRQ_STATUS);

	seninf_phya_power(phy_a, false);
	seninf_phya_power(phy_b, false);
}

/* -----------------------------------------------------------------------------
 * V4L2 Subdev & Controls
 */

static struct v4l2_subdev *seninf_get_active_sensor(struct mtk_seninf_port *port)
{
	struct media_pad *remote;

	remote = media_pad_remote_pad_first(&port->pads[MTK_SENINF_PAD_SINK]);
	if (!remote || !is_media_entity_v4l2_subdev(remote->entity))
		return NULL;

	return media_entity_to_v4l2_subdev(remote->entity);
}

static u32 seninf_get_lanes(struct mtk_seninf_port *port,
			    struct v4l2_subdev *sensor_sd)
{
	struct v4l2_mbus_config cfg = { };
	int ret;

	ret = v4l2_subdev_call(sensor_sd, pad, get_mbus_config, 0, &cfg);
	if (!ret && cfg.type == V4L2_MBUS_CSI2_DPHY &&
	    cfg.bus.mipi_csi2.num_data_lanes > 0)
		return cfg.bus.mipi_csi2.num_data_lanes;

	return port->num_data_lanes ? port->num_data_lanes : 4;
}

static u64 seninf_get_data_rate(struct mtk_seninf_port *port, u32 lanes)
{
	struct media_pad *remote;
	s64 link_freq;

	remote = media_pad_remote_pad_first(&port->pads[MTK_SENINF_PAD_SINK]);
	if (!remote)
		return 0;

	link_freq = v4l2_get_link_freq(remote,
				       mtk_isp7sp_mbus_to_bpp(port->fmt.code),
				       2 * max_t(u32, lanes, 1));
	if (link_freq <= 0)
		return 0;

	return (u64)link_freq * 2ULL;
}

static int seninf_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct mtk_seninf_port *port = sd_to_port(sd);
	struct v4l2_subdev *sensor_sd = NULL;
	u32 pixel_mode = (port->fmt.width % 8 == 0) ? 3 : 2;
	u8 dt = mtk_isp7sp_mbus_to_csi_dt(port->fmt.code);
	int ret = 0;

	mutex_lock(&port->lock);

	if (enable) {
		if (port->streaming)
			goto out_unlock;

		if (!port->test_pattern) {
			sensor_sd = seninf_get_active_sensor(port);
			if (!sensor_sd) {
				dev_err(port->core->dev,
					"port %u: no active sensor linked\n",
					port->port_id);
				ret = -ENOLINK;
				goto out_unlock;
			}
			port->sensor_sd = sensor_sd;
		}

		ret = seninf_core_power_on(port->core);
		if (ret)
			goto out_unlock;

		if (port->test_pattern) {
			dev_info(port->core->dev,
				 "port %u: starting SENINF test model %ux%u dt=0x%02x -> cammux %u\n",
				 port->port_id, port->fmt.width,
				 port->fmt.height, dt, port->cammux_id);
			seninf_hw_start_test_model(port, pixel_mode, dt);
		} else {
			u32 lanes = seninf_get_lanes(port, sensor_sd);
			u64 data_rate = seninf_get_data_rate(port, lanes);

			dev_info(port->core->dev,
				 "port %u: starting CSI2 %u-lane %ux%u dt=0x%02x rate=%llu bps -> cammux %u (sensor %s)\n",
				 port->port_id, lanes, port->fmt.width,
				 port->fmt.height, dt, data_rate,
				 port->cammux_id, sensor_sd->name);
			seninf_hw_reset(port);
			seninf_hw_set_vc(port, 0, dt);
			seninf_hw_set_csi_dphy(port, lanes, data_rate);
			seninf_hw_route_mux(port, SENINF_MUX_SRC_MIPI_SENSOR,
					    pixel_mode, 0, dt);

			ret = v4l2_subdev_call(sensor_sd, video, s_stream, 1);
			if (ret) {
				dev_err(port->core->dev,
					"port %u: sensor %s stream on failed: %d\n",
					port->port_id, sensor_sd->name, ret);
				seninf_hw_stop(port);
				seninf_core_power_off(port->core);
				goto out_unlock;
			}
		}

		port->streaming = true;
	} else {
		if (!port->streaming)
			goto out_unlock;

		if (!port->test_pattern && port->sensor_sd) {
			ret = v4l2_subdev_call(port->sensor_sd, video,
					       s_stream, 0);
			if (ret)
				dev_warn(port->core->dev,
					 "port %u: sensor stream off error: %d\n",
					 port->port_id, ret);
		}

		seninf_hw_stop(port);
		seninf_core_power_off(port->core);
		port->streaming = false;
	}

out_unlock:
	mutex_unlock(&port->lock);
	return ret;
}

static const u32 seninf_mbus_codes[] = {
	MEDIA_BUS_FMT_SBGGR10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR12_1X12,
	MEDIA_BUS_FMT_SGBRG12_1X12,
	MEDIA_BUS_FMT_SGRBG12_1X12,
	MEDIA_BUS_FMT_SRGGB12_1X12,
	MEDIA_BUS_FMT_SBGGR8_1X8,
	MEDIA_BUS_FMT_SGBRG8_1X8,
	MEDIA_BUS_FMT_SGRBG8_1X8,
	MEDIA_BUS_FMT_SRGGB8_1X8,
};

static int seninf_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index >= ARRAY_SIZE(seninf_mbus_codes))
		return -EINVAL;

	code->code = seninf_mbus_codes[code->index];
	return 0;
}

static int seninf_get_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *sd_state,
			  struct v4l2_subdev_format *fmt)
{
	struct mtk_seninf_port *port = sd_to_port(sd);
	struct v4l2_mbus_framefmt *mf;

	if (fmt->pad >= MTK_SENINF_NUM_PADS)
		return -EINVAL;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		mf = v4l2_subdev_state_get_format(sd_state, fmt->pad);
		if (!mf)
			return -EINVAL;
		fmt->format = *mf;
		return 0;
	}

	mutex_lock(&port->lock);
	fmt->format = port->fmt;
	mutex_unlock(&port->lock);
	return 0;
}

static void seninf_sync_subdev_state(struct v4l2_subdev_state *sd_state,
				     const struct v4l2_mbus_framefmt *fmt)
{
	struct v4l2_mbus_framefmt *mf;

	if (!sd_state)
		return;

	mf = v4l2_subdev_state_get_format(sd_state, MTK_SENINF_PAD_SINK);
	if (mf)
		*mf = *fmt;
	mf = v4l2_subdev_state_get_format(sd_state, MTK_SENINF_PAD_SRC);
	if (mf)
		*mf = *fmt;
}

static int seninf_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *sd_state,
			  struct v4l2_subdev_format *fmt)
{
	struct mtk_seninf_port *port = sd_to_port(sd);
	unsigned int i;
	bool valid = false;

	if (fmt->pad >= MTK_SENINF_NUM_PADS)
		return -EINVAL;

	if (fmt->pad == MTK_SENINF_PAD_SRC)
		return seninf_get_fmt(sd, sd_state, fmt);

	for (i = 0; i < ARRAY_SIZE(seninf_mbus_codes); i++) {
		if (seninf_mbus_codes[i] == fmt->format.code) {
			valid = true;
			break;
		}
	}
	if (!valid)
		fmt->format.code = MEDIA_BUS_FMT_SGRBG10_1X10;

	fmt->format.width = clamp_t(u32, fmt->format.width,
				    MTK_ISP7SP_MIN_WIDTH, MTK_ISP7SP_MAX_WIDTH);
	fmt->format.height = clamp_t(u32, fmt->format.height,
				     MTK_ISP7SP_MIN_HEIGHT,
				     MTK_ISP7SP_MAX_HEIGHT);
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;

	seninf_sync_subdev_state(sd_state, &fmt->format);
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	mutex_lock(&port->lock);
	port->fmt = fmt->format;
	mutex_unlock(&port->lock);
	return 0;
}

static int seninf_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *sd_state)
{
	static const struct v4l2_mbus_framefmt def_fmt = {
		.width = MTK_ISP7SP_DEF_WIDTH,
		.height = MTK_ISP7SP_DEF_HEIGHT,
		.code = MEDIA_BUS_FMT_SGRBG10_1X10,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
	};
	unsigned int i;

	for (i = 0; i < MTK_SENINF_NUM_PADS; i++) {
		struct v4l2_mbus_framefmt *mf =
			v4l2_subdev_state_get_format(sd_state, i);

		if (mf)
			*mf = def_fmt;
	}

	return 0;
}

static int seninf_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mtk_seninf_port *port = ctrl_to_port(ctrl);

	switch (ctrl->id) {
	case V4L2_CID_TEST_PATTERN:
		mutex_lock(&port->lock);
		if (port->streaming) {
			mutex_unlock(&port->lock);
			return -EBUSY;
		}
		port->test_pattern = ctrl->val;
		mutex_unlock(&port->lock);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops seninf_ctrl_ops = {
	.s_ctrl = seninf_s_ctrl,
};

static const char *const seninf_tp_menu[] = {
	"Disabled",
	"Color Bars",
};

static const struct v4l2_subdev_video_ops seninf_video_ops = {
	.s_stream = seninf_s_stream,
};

static const struct v4l2_subdev_pad_ops seninf_pad_ops = {
	.enum_mbus_code = seninf_enum_mbus_code,
	.get_fmt = seninf_get_fmt,
	.set_fmt = seninf_set_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
};

static const struct v4l2_subdev_ops seninf_subdev_ops = {
	.video = &seninf_video_ops,
	.pad = &seninf_pad_ops,
};

static const struct v4l2_subdev_internal_ops seninf_internal_ops = {
	.init_state = seninf_init_state,
};

static const struct media_entity_operations seninf_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

/* -----------------------------------------------------------------------------
 * Per-endpoint Async Notifier (supports dual candidate sensors per bus)
 */

static void seninf_sync_sensor_format(struct mtk_seninf_port *port,
				      struct v4l2_subdev *sensor_sd,
				      int src_pad)
{
	struct v4l2_subdev_format sf = {
		.pad = src_pad,
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
	};
	struct v4l2_subdev_state *sd_state;
	unsigned int i;
	bool valid = false;

	if (v4l2_subdev_call_state_active(sensor_sd, pad, get_fmt, &sf))
		return;

	for (i = 0; i < ARRAY_SIZE(seninf_mbus_codes); i++) {
		if (seninf_mbus_codes[i] == sf.format.code) {
			valid = true;
			break;
		}
	}
	if (!valid)
		sf.format.code = MEDIA_BUS_FMT_SGRBG10_1X10;

	sf.format.width = clamp_t(u32, sf.format.width,
				  MTK_ISP7SP_MIN_WIDTH, MTK_ISP7SP_MAX_WIDTH);
	sf.format.height = clamp_t(u32, sf.format.height,
				   MTK_ISP7SP_MIN_HEIGHT,
				   MTK_ISP7SP_MAX_HEIGHT);
	sf.format.field = V4L2_FIELD_NONE;
	sf.format.colorspace = V4L2_COLORSPACE_RAW;

	mutex_lock(&port->lock);
	port->fmt = sf.format;
	mutex_unlock(&port->lock);

	sd_state = v4l2_subdev_lock_and_get_active_state(&port->sd);
	if (sd_state) {
		seninf_sync_subdev_state(sd_state, &sf.format);
		v4l2_subdev_unlock_state(sd_state);
	}

	mutex_lock(&port->core->sync_lock);
	if (port->camsv)
		mtk_camsv7sp_sync_format(port->camsv, &sf.format);
	mutex_unlock(&port->core->sync_lock);
}

static int seninf_sensor_bound(struct v4l2_async_notifier *nf,
			       struct v4l2_subdev *sd,
			       struct v4l2_async_connection *asc)
{
	struct mtk_seninf_sensor_nf *snf =
		container_of(nf, struct mtk_seninf_sensor_nf, nf);
	struct mtk_seninf_port *port = snf->port;
	u32 link_flags = 0;
	int src_pad, ret;

	src_pad = media_entity_get_fwnode_pad(&sd->entity, sd->fwnode,
					      MEDIA_PAD_FL_SOURCE);
	if (src_pad < 0)
		src_pad = 0;

	mutex_lock(&port->lock);
	if (!port->sensor_sd) {
		port->sensor_sd = sd;
		port->num_data_lanes = snf->num_data_lanes;
		link_flags = MEDIA_LNK_FL_ENABLED;
	}
	mutex_unlock(&port->lock);

	ret = media_create_pad_link(&sd->entity, src_pad,
				    &port->sd.entity, MTK_SENINF_PAD_SINK,
				    link_flags);
	if (ret) {
		dev_err(port->core->dev,
			"port %u: failed to link sensor %s: %d\n",
			port->port_id, sd->name, ret);
		return ret;
	}

	if (link_flags & MEDIA_LNK_FL_ENABLED)
		seninf_sync_sensor_format(port, sd, src_pad);

	ret = v4l2_device_register_subdev_nodes(&port->core->v4l2_dev);
	if (ret)
		dev_warn(port->core->dev,
			 "port %u: register_subdev_nodes failed: %d\n",
			 port->port_id, ret);

	dev_info(port->core->dev, "port %u: bound sensor %s (%u lanes, %ux%u code=0x%04x)\n",
		 port->port_id, sd->name, snf->num_data_lanes,
		 port->fmt.width, port->fmt.height, port->fmt.code);
	return 0;
}

static void seninf_sensor_unbind(struct v4l2_async_notifier *nf,
				 struct v4l2_subdev *sd,
				 struct v4l2_async_connection *asc)
{
	struct mtk_seninf_sensor_nf *snf =
		container_of(nf, struct mtk_seninf_sensor_nf, nf);
	struct mtk_seninf_port *port = snf->port;

	mutex_lock(&port->lock);
	if (port->sensor_sd == sd)
		port->sensor_sd = NULL;
	mutex_unlock(&port->lock);
}

static int seninf_sensor_complete(struct v4l2_async_notifier *nf)
{
	return v4l2_device_register_subdev_nodes(nf->v4l2_dev);
}

static const struct v4l2_async_notifier_operations seninf_sensor_nf_ops = {
	.bound = seninf_sensor_bound,
	.unbind = seninf_sensor_unbind,
	.complete = seninf_sensor_complete,
};

static int seninf_register_port(struct mtk_seninf_core *core,
				struct mtk_seninf_port *port)
{
	struct device *dev = core->dev;
	struct fwnode_handle *ep = NULL;
	struct v4l2_subdev *sd = &port->sd;
	int ret;

	mutex_init(&port->lock);
	port->fmt.width = MTK_ISP7SP_DEF_WIDTH;
	port->fmt.height = MTK_ISP7SP_DEF_HEIGHT;
	port->fmt.code = MEDIA_BUS_FMT_SGRBG10_1X10;
	port->fmt.field = V4L2_FIELD_NONE;
	port->fmt.colorspace = V4L2_COLORSPACE_RAW;
	port->num_data_lanes = 4;

	v4l2_subdev_init(sd, &seninf_subdev_ops);
	sd->owner = THIS_MODULE;
	sd->dev = dev;
	sd->fwnode = of_fwnode_handle(port->of_node);
	sd->flags = V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	sd->entity.ops = &seninf_entity_ops;
	sd->internal_ops = &seninf_internal_ops;
	snprintf(sd->name, sizeof(sd->name), "seninf-csi%u", port->port_id);
	v4l2_set_subdevdata(sd, port);

	port->pads[MTK_SENINF_PAD_SINK].flags = MEDIA_PAD_FL_SINK;
	port->pads[MTK_SENINF_PAD_SRC].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sd->entity, MTK_SENINF_NUM_PADS,
				     port->pads);
	if (ret)
		return ret;

	ret = v4l2_ctrl_handler_init(&port->ctrl_handler, 1);
	if (ret)
		goto err_entity;

	v4l2_ctrl_new_std_menu_items(&port->ctrl_handler, &seninf_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(seninf_tp_menu) - 1, 0, 0,
				     seninf_tp_menu);
	if (port->ctrl_handler.error) {
		ret = port->ctrl_handler.error;
		goto err_ctrl;
	}
	sd->ctrl_handler = &port->ctrl_handler;

	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		goto err_ctrl;

	ret = v4l2_device_register_subdev(&core->v4l2_dev, sd);
	if (ret)
		goto err_sd_cleanup;

	/* Register one async notifier per sink endpoint (port@0) */
	fwnode_graph_for_each_endpoint(of_fwnode_handle(port->of_node), ep) {
		struct fwnode_endpoint fep;
		struct v4l2_fwnode_endpoint vep = {
			.bus_type = V4L2_MBUS_CSI2_DPHY,
		};
		struct mtk_seninf_sensor_nf *snf;
		struct v4l2_async_connection *asc;
		struct fwnode_handle *remote_dev;
		bool avail;

		if (fwnode_graph_parse_endpoint(ep, &fep))
			continue;
		if (fep.port != MTK_SENINF_PAD_SINK)
			continue;
		if (port->num_sensor_nfs >= MTK_SENINF_MAX_SENSORS)
			continue;

		remote_dev = fwnode_graph_get_remote_port_parent(ep);
		if (!remote_dev)
			continue;
		avail = fwnode_device_is_available(remote_dev);
		fwnode_handle_put(remote_dev);
		if (!avail)
			continue;

		snf = &port->sensor_nfs[port->num_sensor_nfs];
		snf->port = port;
		if (!v4l2_fwnode_endpoint_parse(ep, &vep) &&
		    vep.bus.mipi_csi2.num_data_lanes > 0)
			snf->num_data_lanes = vep.bus.mipi_csi2.num_data_lanes;
		else
			snf->num_data_lanes = 4;

		v4l2_async_nf_init(&snf->nf, &core->v4l2_dev);
		snf->nf.ops = &seninf_sensor_nf_ops;
		asc = v4l2_async_nf_add_fwnode_remote(&snf->nf, ep,
						      struct v4l2_async_connection);
		if (IS_ERR(asc)) {
			v4l2_async_nf_cleanup(&snf->nf);
			continue;
		}

		ret = v4l2_async_nf_register(&snf->nf);
		if (ret) {
			dev_warn(dev, "port %u: async nf register failed: %d\n",
				 port->port_id, ret);
			v4l2_async_nf_cleanup(&snf->nf);
			continue;
		}
		port->num_sensor_nfs++;
	}

	return 0;

err_sd_cleanup:
	v4l2_subdev_cleanup(sd);
err_ctrl:
	v4l2_ctrl_handler_free(&port->ctrl_handler);
err_entity:
	media_entity_cleanup(&sd->entity);
	return ret;
}

static void seninf_unregister_port(struct mtk_seninf_port *port)
{
	unsigned int i;

	for (i = 0; i < port->num_sensor_nfs; i++) {
		v4l2_async_nf_unregister(&port->sensor_nfs[i].nf);
		v4l2_async_nf_cleanup(&port->sensor_nfs[i].nf);
	}
	port->num_sensor_nfs = 0;

	v4l2_device_unregister_subdev(&port->sd);
	v4l2_subdev_cleanup(&port->sd);
	v4l2_ctrl_handler_free(&port->ctrl_handler);
	media_entity_cleanup(&port->sd.entity);
}

/* -----------------------------------------------------------------------------
 * Diagnostics Sysfs Attribute
 */

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct mtk_seninf_core *core = dev_get_drvdata(dev);
	unsigned int i;
	int len = 0;

	mutex_lock(&core->lock);
	len += sysfs_emit_at(buf, len, "power_refcnt=%u\n", core->power_refcnt);
	if (core->power_refcnt == 0) {
		for (i = 0; i < core->num_ports; i++) {
			struct mtk_seninf_port *p = &core->ports[i];

			len += sysfs_emit_at(buf, len,
					     "port%u: streaming=0 sensor=%s\n",
					     p->port_id,
					     p->sensor_sd ? p->sensor_sd->name :
							    "none");
		}
		mutex_unlock(&core->lock);
		return len;
	}

	for (i = 0; i < core->num_ports; i++) {
		struct mtk_seninf_port *p = &core->ports[i];
		void __iomem *dphy = core->ana_rx + CSI_DPHY_OFF(p->port_id);
		void __iomem *mac_csi = core->ana_rx +
					CSI_MAC_CSI_OFF(p->port_id);
		void __iomem *pcsr = core->base +
				     SENINF_CAM_MUX_PCSR_OFF(p->cammux_id);
		void __iomem *mux = core->base + SENINF_MUX_OFF(p->mux_idx);

		len += sysfs_emit_at(buf, len,
				     "port%u: stream=%d tp=%u sensor=%s pkt=0x%08x ln_frm=0x%08x csi_irq=0x%08x dphy=0x%04x/0x%08x/0x%04x mux=0x%08x pcsr=0x%08x/0x%08x\n",
				     p->port_id, p->streaming, p->test_pattern,
				     p->sensor_sd ? p->sensor_sd->name : "none",
				     readl_relaxed(mac_csi +
						   CSIRX_MAC_CSI2_PACKET_CNT_STATUS),
				     readl_relaxed(mac_csi +
						   CSIRX_MAC_CSI2_LINE_FRAME_NUM),
				     readl_relaxed(mac_csi +
						   CSIRX_MAC_CSI2_IRQ_STATUS),
				     readl_relaxed(dphy + DPHY_RX_CLOCK_LANE_FSM),
				     readl_relaxed(dphy + DPHY_RX_DATA_LANE_FSM_0),
				     readl_relaxed(dphy + DPHY_RX_DATA_LANE_FSM_1),
				     readl_relaxed(mux + SENINF_MUX_CTRL_0),
				     readl_relaxed(pcsr +
						   SENINF_CAM_MUX_PCSR_CTRL),
				     readl_relaxed(pcsr +
						   SENINF_CAM_MUX_PCSR_IRQ_STATUS));
	}
	mutex_unlock(&core->lock);

	return len;
}
static DEVICE_ATTR_RO(status);

/* -----------------------------------------------------------------------------
 * Component Master (SENINF core + CAMSV sub-components)
 */

static int seninf_master_bind(struct device *dev)
{
	struct mtk_seninf_core *core = dev_get_drvdata(dev);
	struct media_device *mdev = &core->mdev;
	unsigned int i;
	int ret;

	mdev->dev = dev;
	strscpy(mdev->model, MTK_ISP7SP_MEDIA_DRIVER, sizeof(mdev->model));
	strscpy(mdev->driver_name, MTK_ISP7SP_MEDIA_DRIVER,
		sizeof(mdev->driver_name));
	snprintf(mdev->bus_info, sizeof(mdev->bus_info), "platform:%s",
		 dev_name(dev));
	media_device_init(mdev);

	core->v4l2_dev.mdev = mdev;
	ret = v4l2_device_register(dev, &core->v4l2_dev);
	if (ret)
		goto err_mdev_cleanup;

	ret = media_device_register(mdev);
	if (ret)
		goto err_v4l2_unreg;

	for (i = 0; i < core->num_ports; i++) {
		ret = seninf_register_port(core, &core->ports[i]);
		if (ret)
			goto err_unreg_ports;
	}

	ret = component_bind_all(dev, core);
	if (ret)
		goto err_unreg_ports;

	ret = v4l2_device_register_subdev_nodes(&core->v4l2_dev);
	if (ret)
		goto err_unbind_all;

	dev_info(dev, "MT6897 ISP 7sp media graph registered (%u CSI ports)\n",
		 core->num_ports);
	return 0;

err_unbind_all:
	component_unbind_all(dev, core);
err_unreg_ports:
	while (i-- > 0)
		seninf_unregister_port(&core->ports[i]);
	media_device_unregister(mdev);
err_v4l2_unreg:
	v4l2_device_unregister(&core->v4l2_dev);
err_mdev_cleanup:
	media_device_cleanup(mdev);
	return ret;
}

static void seninf_master_unbind(struct device *dev)
{
	struct mtk_seninf_core *core = dev_get_drvdata(dev);
	unsigned int i;

	media_device_unregister(&core->mdev);
	component_unbind_all(dev, core);
	for (i = 0; i < core->num_ports; i++)
		seninf_unregister_port(&core->ports[i]);
	v4l2_device_unregister(&core->v4l2_dev);
	media_device_cleanup(&core->mdev);
}

static const struct component_master_ops seninf_master_ops = {
	.bind = seninf_master_bind,
	.unbind = seninf_master_unbind,
};

static int seninf_attach_pds(struct mtk_seninf_core *core)
{
	int count, i, ret;

	count = of_count_phandle_with_args(core->dev->of_node, "power-domains",
					   "#power-domain-cells");
	core->num_pds = count;
	if (count <= 1) {
		pm_runtime_enable(core->dev);
		return 0;
	}

	core->pd_devs = devm_kcalloc(core->dev, count, sizeof(*core->pd_devs),
				     GFP_KERNEL);
	if (!core->pd_devs)
		return -ENOMEM;

	for (i = 0; i < count; i++) {
		core->pd_devs[i] = dev_pm_domain_attach_by_id(core->dev, i);
		if (IS_ERR(core->pd_devs[i])) {
			ret = PTR_ERR(core->pd_devs[i]);
			while (--i >= 0)
				dev_pm_domain_detach(core->pd_devs[i], true);
			return ret;
		}
	}

	return 0;
}

static void seninf_detach_pds(struct mtk_seninf_core *core)
{
	int i;

	if (core->num_pds <= 1) {
		pm_runtime_disable(core->dev);
		return;
	}

	for (i = 0; i < core->num_pds; i++) {
		if (core->pd_devs[i])
			dev_pm_domain_detach(core->pd_devs[i], true);
	}
}

static int seninf_core_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_seninf_core *core;
	struct component_match *match = NULL;
	struct device_node *child;
	int ret;

	core = devm_kzalloc(dev, sizeof(*core), GFP_KERNEL);
	if (!core)
		return -ENOMEM;

	core->dev = dev;
	mutex_init(&core->lock);
	mutex_init(&core->sync_lock);
	platform_set_drvdata(pdev, core);

	core->base = devm_platform_ioremap_resource_byname(pdev, "base");
	if (IS_ERR(core->base))
		return PTR_ERR(core->base);

	core->ana_rx = devm_platform_ioremap_resource_byname(pdev, "ana-rx");
	if (IS_ERR(core->ana_rx))
		return PTR_ERR(core->ana_rx);

	core->vmm_supply = devm_regulator_get_optional(dev, "vmm");
	if (IS_ERR(core->vmm_supply)) {
		if (PTR_ERR(core->vmm_supply) == -ENODEV)
			core->vmm_supply = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(core->vmm_supply),
					     "failed to get vmm supply\n");
	}

	core->num_clks = devm_clk_bulk_get_all(dev, &core->clks);
	if (core->num_clks < 0)
		return dev_err_probe(dev, core->num_clks,
				     "failed to get seninf clocks\n");

	/* Parse child CSI port nodes and collect remote CAMSV components */
	for_each_available_child_of_node(dev->of_node, child) {
		struct mtk_seninf_port *port;
		struct device_node *ep = NULL;
		u32 port_id;

		if (of_property_read_u32(child, "reg", &port_id))
			continue;
		if (core->num_ports >= MTK_SENINF_MAX_PORTS)
			continue;

		port = &core->ports[core->num_ports];
		port->core = core;
		port->of_node = child;
		port->port_id = port_id;
		/* Port 0 -> SENINF_1 (idx 0), MUX1 (0); Port 1 -> SENINF_3 (idx 2), MUX3 (2) */
		port->seninf_idx = port_id * 2;
		port->mux_idx = port_id * 2;
		port->cammux_id = (port_id == 0) ? 0 : 8;

		of_property_read_u32(child, "mediatek,dphy-settle-delay-dt",
				     &port->settle_delay_dt);
		of_property_read_u32(child, "mediatek,dphy-clk-settle-delay",
				     &port->settle_delay_ck);
		of_property_read_u32(child, "mediatek,hs-trail-parameter",
				     &port->hs_trail_param);

		for_each_endpoint_of_node(child, ep) {
			struct of_endpoint oep;
			struct device_node *remote_dev;

			if (of_graph_parse_endpoint(ep, &oep))
				continue;
			if (oep.port != MTK_SENINF_PAD_SRC)
				continue;

			remote_dev = of_graph_get_remote_port_parent(ep);
			if (!remote_dev)
				continue;
			if (of_device_is_available(remote_dev))
				component_match_add_release(dev, &match,
							    component_release_of,
							    component_compare_of,
							    remote_dev);
			else
				of_node_put(remote_dev);
		}

		core->num_ports++;
	}

	if (!core->num_ports)
		return dev_err_probe(dev, -ENODEV, "no CSI ports defined\n");

	ret = seninf_attach_pds(core);
	if (ret)
		return dev_err_probe(dev, ret, "failed to attach power domains\n");

	ret = device_create_file(dev, &dev_attr_status);
	if (ret)
		dev_warn(dev, "failed to create status sysfs attr: %d\n", ret);

	ret = component_master_add_with_match(dev, &seninf_master_ops, match);
	if (ret) {
		device_remove_file(dev, &dev_attr_status);
		seninf_detach_pds(core);
		return ret;
	}

	return 0;
}

static void seninf_core_remove(struct platform_device *pdev)
{
	struct mtk_seninf_core *core = platform_get_drvdata(pdev);

	component_master_del(&pdev->dev, &seninf_master_ops);
	device_remove_file(&pdev->dev, &dev_attr_status);
	seninf_detach_pds(core);
}

static const struct of_device_id mtk_seninf7sp_of_match[] = {
	{ .compatible = "mediatek,mt6897-seninf-core" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_seninf7sp_of_match);

static struct platform_driver mtk_seninf7sp_driver = {
	.probe = seninf_core_probe,
	.remove = seninf_core_remove,
	.driver = {
		.name = "mtk-seninf7sp",
		.of_match_table = mtk_seninf7sp_of_match,
	},
};

static int __init mtk_isp7sp_init(void)
{
	int ret;

	ret = platform_driver_register(&mtk_camsv7sp_driver);
	if (ret)
		return ret;

	ret = platform_driver_register(&mtk_seninf7sp_driver);
	if (ret) {
		platform_driver_unregister(&mtk_camsv7sp_driver);
		return ret;
	}

	return 0;
}

static void __exit mtk_isp7sp_exit(void)
{
	platform_driver_unregister(&mtk_seninf7sp_driver);
	platform_driver_unregister(&mtk_camsv7sp_driver);
}

module_init(mtk_isp7sp_init);
module_exit(mtk_isp7sp_exit);

MODULE_DESCRIPTION("MediaTek MT6897 ISP 7sp SENINF and CAMSV raw capture driver");
MODULE_LICENSE("GPL");
