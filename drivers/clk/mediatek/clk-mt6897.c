// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6897 (Dimensity 8300) topckgen and pericfg_ao clock drivers.
 *
 * Exposes the clocks actively driven by mainline peripheral and camera
 * drivers, indexed by canonical MT6897 clock IDs. Other topckgen and
 * pericfg_ao registers remain shared via syscon.
 */

#include <linux/clk-provider.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#include <dt-bindings/clock/mediatek,mt6897-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"
#include "clk-mux.h"

struct mt6897_clk_desc {
	unsigned int nr_clks;
	const struct mtk_fixed_clk *fixed_clks;
	unsigned int num_fixed_clks;
	const struct mtk_fixed_factor *factor_clks;
	unsigned int num_factor_clks;
	const struct mtk_mux *mux_clks;
	unsigned int num_mux_clks;
	const struct mtk_gate *gate_clks;
	unsigned int num_gate_clks;
	spinlock_t *clk_lock;
};

static DEFINE_SPINLOCK(mt6897_clk_lock);

/* TOPCKGEN register offsets */
#define CLK_CFG_UPDATE			0x0004
#define CLK_CFG_UPDATE1			0x0008
#define CLK_CFG_UPDATE2			0x000c

#define CLK_CFG_3			0x0040
#define CLK_CFG_3_SET			0x0044
#define CLK_CFG_3_CLR			0x0048
#define CLK_CFG_4			0x0050
#define CLK_CFG_4_SET			0x0054
#define CLK_CFG_4_CLR			0x0058
#define CLK_CFG_6			0x0070
#define CLK_CFG_6_SET			0x0074
#define CLK_CFG_6_CLR			0x0078
#define CLK_CFG_7			0x0080
#define CLK_CFG_7_SET			0x0084
#define CLK_CFG_7_CLR			0x0088
#define CLK_CFG_8			0x0090
#define CLK_CFG_8_SET			0x0094
#define CLK_CFG_8_CLR			0x0098
#define CLK_CFG_9			0x00a0
#define CLK_CFG_9_SET			0x00a4
#define CLK_CFG_9_CLR			0x00a8
#define CLK_CFG_15			0x0100
#define CLK_CFG_15_SET			0x0104
#define CLK_CFG_15_CLR			0x0108
#define CLK_CFG_21			0x0160
#define CLK_CFG_21_SET			0x0164
#define CLK_CFG_21_CLR			0x0168

/* HWV registers for CLK_TOP_CAM_SEL */
#define HW_CCF_CG_26_SET		0x00d0
#define HW_CCF_CG_26_CLR		0x00d4
#define HW_CCF_CG_26_DONE		0x1c68

#define TOP_MUX_CAMTG2_SHIFT		14
#define TOP_MUX_CAMTG4_SHIFT		16
#define TOP_MUX_MSDC30_1_SHIFT		24
#define TOP_MUX_USB_TOP_SHIFT		30
#define TOP_MUX_SSUSB_XHCI_SHIFT	0
#define TOP_MUX_SENINF_SHIFT		2
#define TOP_MUX_SENINF1_SHIFT		3
#define TOP_MUX_SENINF2_SHIFT		4
#define TOP_MUX_SENINF3_SHIFT		5
#define TOP_MUX_SENINF4_SHIFT		6
#define TOP_MUX_SENINF5_SHIFT		7
#define TOP_MUX_CCU_AHB_SHIFT		30
#define TOP_MUX_CAM_SHIFT		22
#define TOP_MUX_CAMTM_SHIFT		23
#define TOP_MUX_DPE_SHIFT		24

/*
 * Bootloader PLL divider rates until an APMIXEDSYS PLL driver exists.
 * Note: "univpll_d6_d2" is already registered in mt6897.dtsi as a fixed-clock.
 */
static const struct mtk_fixed_clk mt6897_top_fixed_clks[] = {
	FIXED_CLK(CLK_TOP_MAINPLL_D4, "mainpll_d4", NULL, 546000000),
	FIXED_CLK(CLK_TOP_MAINPLL_D4_D2, "mainpll_d4_d2", NULL, 273000000),
	FIXED_CLK(CLK_TOP_MAINPLL_D6_D2, "mainpll_d6_d2", NULL, 182000000),
	FIXED_CLK(CLK_TOP_UNIVPLL_D4, "univpll_d4", NULL, 624000000),
	FIXED_CLK(CLK_TOP_UNIVPLL_D4_D2, "univpll_d4_d2", NULL, 312000000),
	FIXED_CLK(CLK_TOP_UNIVPLL_D5, "univpll_d5", NULL, 499200000),
	FIXED_CLK(CLK_TOP_UNIVPLL_D5_D4, "univpll_d5_d4", NULL, 124800000),
	FIXED_CLK(CLK_TOP_UNIVPLL_D6, "univpll_d6", NULL, 416000000),
	FIXED_CLK(CLK_TOP_UNIVPLL_D6_D4, "univpll_d6_d4", NULL, 104000000),
	FIXED_CLK(CLK_TOP_UNIVPLL_D6_D8, "univpll_d6_d8", NULL, 52000000),
	FIXED_CLK(CLK_TOP_UNIVPLL_D6_D16, "univpll_d6_d16", NULL, 26000000),
	FIXED_CLK(CLK_TOP_UNIVPLL_D7, "univpll_d7", NULL, 356571428),
	FIXED_CLK(CLK_TOP_UNIVPLL_192M_D4, "univpll_192m_d4", NULL, 48000000),
	FIXED_CLK(CLK_TOP_UNIVPLL_192M_D8, "univpll_192m_d8", NULL, 24000000),
	FIXED_CLK(CLK_TOP_UNIVPLL_192M_D10, "univpll_192m_d10", NULL, 19200000),
	FIXED_CLK(CLK_TOP_UNIVPLL_192M_D16, "univpll_192m_d16", NULL, 12000000),
	FIXED_CLK(CLK_TOP_UNIVPLL_192M_D32, "univpll_192m_d32", NULL, 6000000),
	FIXED_CLK(CLK_TOP_IMGPLL_D2, "imgpll_d2", NULL, 650000000),
	FIXED_CLK(CLK_TOP_MMPLL_D4, "mmpll_d4", NULL, 687500000),
	FIXED_CLK(CLK_TOP_MMPLL_D5, "mmpll_d5", NULL, 550000000),
	FIXED_CLK(CLK_TOP_MMPLL_D5_D2, "mmpll_d5_d2", NULL, 275000000),
	FIXED_CLK(CLK_TOP_MMPLL_D6, "mmpll_d6", NULL, 458333333),
	FIXED_CLK(CLK_TOP_MMPLL_D7, "mmpll_d7", NULL, 392857142),
	FIXED_CLK(CLK_TOP_TVDPLL, "tvdpll_ck", NULL, 594000000),
	FIXED_CLK(CLK_TOP_TVDPLL_D16, "tvdpll_d16", NULL, 37125000),
	FIXED_CLK(CLK_TOP_OSC_D2, "osc_d2", NULL, 130000000),
	FIXED_CLK(CLK_TOP_OSC_D3, "osc_d3", NULL, 86666667),
	FIXED_CLK(CLK_TOP_OSC_D4, "osc_d4", NULL, 65000000),
	FIXED_CLK(CLK_TOP_OSC_D5, "osc_d5", NULL, 52000000),
	FIXED_CLK(CLK_TOP_OSC_D6, "osc_d6", NULL, 43333333),
	FIXED_CLK(CLK_TOP_OSC_D8, "osc_d8", NULL, 32500000),
	FIXED_CLK(CLK_TOP_OSC_D10, "osc_d10", NULL, 26000000),
	FIXED_CLK(CLK_TOP_OSC_D20, "osc_d20", NULL, 13000000),
	FIXED_CLK(CLK_TOP_OSC_D32, "osc_d32", NULL, 8125000),
	FIXED_CLK(CLK_TOP_OSC_D40, "osc_d40", NULL, 6500000),
};

static const struct mtk_fixed_factor mt6897_top_factors[] = {
	FACTOR_FLAGS(CLK_TOP_TCK_26M_MX9, "tck_26m_mx9_ck", "clk26m", 1, 1, 0),
	FACTOR_FLAGS(CLK_TOP_F26M_CK_D2, "f26m_d2", "clk26m", 1, 2, 0),
};

static const char * const camtg_parents[] = {
	"tck_26m_mx9_ck",
	"f26m_d2",
	"univpll_192m_d32",
	"univpll_192m_d16",
	"univpll_192m_d10",
	"univpll_192m_d8",
	"univpll_d6_d16",
	"univpll_d6_d8",
	"tvdpll_d16",
	"osc_d40",
	"osc_d32",
	"osc_d20",
};

static const char * const msdc30_1_parents[] = {
	"clk26m",
	"univpll_d6_d2",
	"mainpll_d6_d2",
	"univpll_d6_d4",
};

static const char * const usb_parents[] = {
	"tck_26m_mx9_ck",
	"univpll_d5_d4",
	"univpll_d6_d4",
};

static const char * const seninf_parents[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4_d2",
	"univpll_d4_d2",
	"univpll_d7",
	"univpll_d6",
	"univpll_d5",
	"osc_d10",
	"osc_d8",
	"osc_d5",
	"osc_d4",
	"osc_d2",
};

static const char * const ccu_ahb_parents[] = {
	"tck_26m_mx9_ck",
	"osc_d3",
	"tvdpll_ck",
	"mainpll_d4",
	"univpll_d5",
	"univpll_d6",
	"univpll_d4_d2",
	"mmpll_d5_d2",
};

static const char * const cam_parents[] = {
	"tck_26m_mx9_ck",
	"mmpll_d4",
	"univpll_d4",
	"mainpll_d4",
	"univpll_d5",
	"mmpll_d6",
	"univpll_d6",
	"mmpll_d7",
	"univpll_d7",
	"univpll_d4_d2",
	"mmpll_d5_d2",
	"osc_d3",
	"osc_d4",
	"osc_d6",
	"osc_d8",
	"osc_d10",
};

static const char * const camtm_parents[] = {
	"tck_26m_mx9_ck",
	"univpll_d6_d2",
	"univpll_d6_d4",
	"osc_d3",
	"osc_d4",
};

static const char * const dpe_parents[] = {
	"tck_26m_mx9_ck",
	"imgpll_d2",
	"mmpll_d5",
	"univpll_d5",
	"mmpll_d6",
	"univpll_d6",
	"mmpll_d7",
	"univpll_d4_d2",
	"mmpll_d5_d2",
};

#define TOP_MUX_FLAGS	(CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED)

static const struct mtk_mux mt6897_top_muxes[] = {
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_CAMTG2_SEL, "camtg2_sel",
		camtg_parents, CLK_CFG_3, CLK_CFG_3_SET, CLK_CFG_3_CLR,
		16, 4, 23, CLK_CFG_UPDATE, TOP_MUX_CAMTG2_SHIFT, TOP_MUX_FLAGS),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_CAMTG4_SEL, "camtg4_sel",
		camtg_parents, CLK_CFG_4, CLK_CFG_4_SET, CLK_CFG_4_CLR,
		0, 4, 7, CLK_CFG_UPDATE, TOP_MUX_CAMTG4_SHIFT, TOP_MUX_FLAGS),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_MSDC30_1_SEL, "msdc30_1_sel",
		msdc30_1_parents, CLK_CFG_6, CLK_CFG_6_SET, CLK_CFG_6_CLR,
		0, 3, 7, CLK_CFG_UPDATE, TOP_MUX_MSDC30_1_SHIFT),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_USB_TOP_SEL, "usb_sel",
				   usb_parents, CLK_CFG_7, CLK_CFG_7_SET,
				   CLK_CFG_7_CLR, 16, 2, 23, CLK_CFG_UPDATE,
				   TOP_MUX_USB_TOP_SHIFT, TOP_MUX_FLAGS),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_USB_XHCI_SEL, "ssusb_xhci_sel",
				   usb_parents, CLK_CFG_7, CLK_CFG_7_SET,
				   CLK_CFG_7_CLR, 24, 2, 31, CLK_CFG_UPDATE1,
				   TOP_MUX_SSUSB_XHCI_SHIFT, TOP_MUX_FLAGS),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_SENINF_SEL, "seninf_sel",
		seninf_parents, CLK_CFG_8, CLK_CFG_8_SET, CLK_CFG_8_CLR,
		8, 4, 15, CLK_CFG_UPDATE1, TOP_MUX_SENINF_SHIFT, TOP_MUX_FLAGS),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_SENINF1_SEL, "seninf1_sel",
		seninf_parents, CLK_CFG_8, CLK_CFG_8_SET, CLK_CFG_8_CLR,
		16, 4, 23, CLK_CFG_UPDATE1, TOP_MUX_SENINF1_SHIFT, TOP_MUX_FLAGS),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_SENINF2_SEL, "seninf2_sel",
		seninf_parents, CLK_CFG_8, CLK_CFG_8_SET, CLK_CFG_8_CLR,
		24, 4, 31, CLK_CFG_UPDATE1, TOP_MUX_SENINF2_SHIFT, TOP_MUX_FLAGS),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_SENINF3_SEL, "seninf3_sel",
		seninf_parents, CLK_CFG_9, CLK_CFG_9_SET, CLK_CFG_9_CLR,
		0, 4, 7, CLK_CFG_UPDATE1, TOP_MUX_SENINF3_SHIFT, TOP_MUX_FLAGS),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_SENINF4_SEL, "seninf4_sel",
		seninf_parents, CLK_CFG_9, CLK_CFG_9_SET, CLK_CFG_9_CLR,
		8, 4, 15, CLK_CFG_UPDATE1, TOP_MUX_SENINF4_SHIFT, TOP_MUX_FLAGS),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_SENINF5_SEL, "seninf5_sel",
		seninf_parents, CLK_CFG_9, CLK_CFG_9_SET, CLK_CFG_9_CLR,
		16, 4, 23, CLK_CFG_UPDATE1, TOP_MUX_SENINF5_SHIFT, TOP_MUX_FLAGS),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_CCU_AHB_SEL, "ccu_ahb_sel",
		ccu_ahb_parents, CLK_CFG_15, CLK_CFG_15_SET, CLK_CFG_15_CLR,
		8, 3, 15, CLK_CFG_UPDATE2, TOP_MUX_CCU_AHB_SHIFT, TOP_MUX_FLAGS),
	MUX_GATE_HWV_CLR_SET_UPD_FLAGS(CLK_TOP_CAM_SEL, "cam_sel",
		cam_parents, CLK_CFG_21, CLK_CFG_21_SET, CLK_CFG_21_CLR,
		HW_CCF_CG_26_DONE, HW_CCF_CG_26_SET, HW_CCF_CG_26_CLR,
		0, 4, 7, CLK_CFG_UPDATE2, TOP_MUX_CAM_SHIFT, TOP_MUX_FLAGS),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_CAMTM_SEL, "camtm_sel",
		camtm_parents, CLK_CFG_21, CLK_CFG_21_SET, CLK_CFG_21_CLR,
		8, 3, 15, CLK_CFG_UPDATE2, TOP_MUX_CAMTM_SHIFT, TOP_MUX_FLAGS),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_DPE_SEL, "dpe_sel",
		dpe_parents, CLK_CFG_21, CLK_CFG_21_SET, CLK_CFG_21_CLR,
		16, 4, 23, CLK_CFG_UPDATE2, TOP_MUX_DPE_SHIFT, TOP_MUX_FLAGS),
};

static const struct mt6897_clk_desc mt6897_topck_desc = {
	.nr_clks = CLK_TOP_NR_CLK,
	.fixed_clks = mt6897_top_fixed_clks,
	.num_fixed_clks = ARRAY_SIZE(mt6897_top_fixed_clks),
	.factor_clks = mt6897_top_factors,
	.num_factor_clks = ARRAY_SIZE(mt6897_top_factors),
	.mux_clks = mt6897_top_muxes,
	.num_mux_clks = ARRAY_SIZE(mt6897_top_muxes),
	.clk_lock = &mt6897_clk_lock,
};

static const struct mtk_gate_regs mt6897_perao1_cg_regs = {
	.set_ofs = 0x2c,
	.clr_ofs = 0x30,
	.sta_ofs = 0x14,
};

static const struct mtk_gate mt6897_perao_clks[] = {
	GATE_MTK(CLK_PERAOP_SSUSB0_FRMCNT, "peraop_ssusb0_frmcnt",
		 "univpll_192m_d4", &mt6897_perao1_cg_regs, 4,
		 &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_PERAOP_MSDC1, "peraop_msdc1", "msdc30_1_sel",
		 &mt6897_perao1_cg_regs, 10, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_PERAOP_MSDC1_FCLK, "peraop_msdc1_fclk", "peri_faxi_ck",
		 &mt6897_perao1_cg_regs, 11, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_PERAOP_MSDC1_HCLK, "peraop_msdc1_hclk", "peri_faxi_ck",
		 &mt6897_perao1_cg_regs, 12, &mtk_clk_gate_ops_setclr),
};

static const struct mt6897_clk_desc mt6897_perao_desc = {
	.nr_clks = CLK_PERAO_NR_CLK,
	.gate_clks = mt6897_perao_clks,
	.num_gate_clks = ARRAY_SIZE(mt6897_perao_clks),
};

static int clk_mt6897_probe(struct platform_device *pdev)
{
	const struct mt6897_clk_desc *desc;
	struct clk_hw_onecell_data *clk_data;
	struct device_node *node = pdev->dev.of_node;
	int r;

	desc = of_device_get_match_data(&pdev->dev);
	if (!desc)
		return -EINVAL;

	clk_data = mtk_alloc_clk_data(desc->nr_clks);
	if (!clk_data)
		return -ENOMEM;

	if (desc->fixed_clks) {
		r = mtk_clk_register_fixed_clks(desc->fixed_clks,
						desc->num_fixed_clks, clk_data);
		if (r)
			goto free_data;
	}

	if (desc->factor_clks) {
		r = mtk_clk_register_factors(desc->factor_clks,
					     desc->num_factor_clks, clk_data);
		if (r)
			goto unreg_fixed;
	}

	if (desc->mux_clks) {
		r = mtk_clk_register_muxes(&pdev->dev, desc->mux_clks,
					   desc->num_mux_clks, node,
					   desc->clk_lock, clk_data);
		if (r)
			goto unreg_factors;
	}

	if (desc->gate_clks) {
		r = mtk_clk_register_gates(&pdev->dev, node, desc->gate_clks,
					   desc->num_gate_clks, clk_data);
		if (r)
			goto unreg_muxes;
	}

	r = of_clk_add_hw_provider(node, of_clk_hw_onecell_get, clk_data);
	if (r)
		goto unreg_gates;

	platform_set_drvdata(pdev, clk_data);
	return 0;

unreg_gates:
	if (desc->gate_clks)
		mtk_clk_unregister_gates(desc->gate_clks, desc->num_gate_clks,
					 clk_data);
unreg_muxes:
	if (desc->mux_clks)
		mtk_clk_unregister_muxes(desc->mux_clks, desc->num_mux_clks,
					 clk_data);
unreg_factors:
	if (desc->factor_clks)
		mtk_clk_unregister_factors(desc->factor_clks,
					   desc->num_factor_clks, clk_data);
unreg_fixed:
	if (desc->fixed_clks)
		mtk_clk_unregister_fixed_clks(desc->fixed_clks,
					      desc->num_fixed_clks, clk_data);
free_data:
	mtk_free_clk_data(clk_data);
	return r;
}

static void clk_mt6897_remove(struct platform_device *pdev)
{
	const struct mt6897_clk_desc *desc = of_device_get_match_data(&pdev->dev);
	struct clk_hw_onecell_data *clk_data = platform_get_drvdata(pdev);

	of_clk_del_provider(pdev->dev.of_node);
	if (desc->gate_clks)
		mtk_clk_unregister_gates(desc->gate_clks, desc->num_gate_clks,
					 clk_data);
	if (desc->mux_clks)
		mtk_clk_unregister_muxes(desc->mux_clks, desc->num_mux_clks,
					 clk_data);
	if (desc->factor_clks)
		mtk_clk_unregister_factors(desc->factor_clks,
					   desc->num_factor_clks, clk_data);
	if (desc->fixed_clks)
		mtk_clk_unregister_fixed_clks(desc->fixed_clks,
					      desc->num_fixed_clks, clk_data);
	mtk_free_clk_data(clk_data);
}

static const struct of_device_id of_match_clk_mt6897[] = {
	{ .compatible = "mediatek,mt6897-topckgen", .data = &mt6897_topck_desc },
	{ .compatible = "mediatek,mt6897-pericfg-ao", .data = &mt6897_perao_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6897);

static struct platform_driver clk_mt6897_drv = {
	.probe = clk_mt6897_probe,
	.remove = clk_mt6897_remove,
	.driver = {
		.name = "clk-mt6897",
		.of_match_table = of_match_clk_mt6897,
	},
};
module_platform_driver(clk_mt6897_drv);

MODULE_DESCRIPTION("MediaTek MT6897 topckgen and pericfg_ao clock driver");
MODULE_LICENSE("GPL");
