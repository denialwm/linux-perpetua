// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6897 camera, VLP CAMTG, and camera I2C wrapper clock drivers
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#include <dt-bindings/clock/mediatek,mt6897-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"
#include "clk-mux.h"

static DEFINE_SPINLOCK(mt6897_vlp_clk_lock);

/* VLP_CKSYS register offsets */
#define VLP_CLK_CFG_UPDATE		0x0004
#define VLP_CLK_CFG_4			0x0050
#define VLP_CLK_CFG_4_SET		0x0054
#define VLP_CLK_CFG_4_CLR		0x0058
#define VLP_MUX_CAMTG_SHIFT		16

static const char * const vlp_camtg_parents[] = {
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

static const struct mtk_mux vlp_ck_muxes[] = {
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_VLP_CK_CAMTG_SEL, "vlp_camtg_sel",
		vlp_camtg_parents, VLP_CLK_CFG_4, VLP_CLK_CFG_4_SET,
		VLP_CLK_CFG_4_CLR, 0, 4, 7, VLP_CLK_CFG_UPDATE,
		VLP_MUX_CAMTG_SHIFT, CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED),
};

static const struct mtk_gate_regs imp_iic_cg_regs = {
	.set_ofs = 0xe08,
	.clr_ofs = 0xe04,
	.sta_ofs = 0xe00,
};

#define GATE_IMP(_id, _name, _parent, _shift) {		\
		.id = _id,				\
		.name = _name,				\
		.parent_name = _parent,			\
		.regs = &imp_iic_cg_regs,		\
		.shift = _shift,			\
		.ops = &mtk_clk_gate_ops_setclr,	\
		.flags = CLK_IGNORE_UNUSED,		\
	}

static const struct mtk_gate imp_iic_en_clks[] = {
	GATE_IMP(CLK_IMPEN_AP_CLOCK_I2C2, "impen_api2c2", "i2c_ck", 0),
	GATE_IMP(CLK_IMPEN_AP_CLOCK_I2C4, "impen_api2c4", "i2c_ck", 1),
	GATE_IMP(CLK_IMPEN_AP_CLOCK_I2C10, "impen_api2c10", "i2c_ck", 2),
	GATE_IMP(CLK_IMPEN_AP_CLOCK_I2C11, "impen_api2c11", "i2c_ck", 3),
};

static const struct mtk_gate imp_iic_es_clks[] = {
	GATE_IMP(CLK_IMPES_AP_CLOCK_I2C8, "impes_api2c8", "i2c_ck", 0),
	GATE_IMP(CLK_IMPES_AP_CLOCK_I2C9, "impes_api2c9", "i2c_ck", 1),
	GATE_IMP(CLK_IMPES_AP_CLOCK_I2C12, "impes_api2c12", "i2c_ck", 2),
	GATE_IMP(CLK_IMPES_AP_CLOCK_I2C13, "impes_api2c13", "i2c_ck", 3),
};

static const struct mtk_gate_regs cam_m0_cg_regs = {
	.set_ofs = 0x04,
	.clr_ofs = 0x08,
	.sta_ofs = 0x00,
};

static const struct mtk_gate_regs cam_m1_cg_regs = {
	.set_ofs = 0x50,
	.clr_ofs = 0x54,
	.sta_ofs = 0x4c,
};

/*
 * camsys_main and cam_vcore reside inside the CAM_MAIN and CAM_VCORE MTCMOS
 * power domains and supply subsys clocks to scpsys itself, so they cannot
 * attach runtime PM power domains without creating a probe cycle. Omit
 * .is_enabled so clk_summary and CCF queries never read powered-off MMIO.
 */
static int mt6897_cam_gate_enable_setclr(struct clk_hw *hw)
{
	return mtk_clk_gate_ops_setclr.enable(hw);
}

static void mt6897_cam_gate_disable_setclr(struct clk_hw *hw)
{
	mtk_clk_gate_ops_setclr.disable(hw);
}

static const struct clk_ops mt6897_cam_gate_ops_setclr = {
	.enable = mt6897_cam_gate_enable_setclr,
	.disable = mt6897_cam_gate_disable_setclr,
};

static int mt6897_cam_gate_enable_no_setclr_inv(struct clk_hw *hw)
{
	return mtk_clk_gate_ops_no_setclr_inv.enable(hw);
}

static void mt6897_cam_gate_disable_no_setclr_inv(struct clk_hw *hw)
{
	mtk_clk_gate_ops_no_setclr_inv.disable(hw);
}

static const struct clk_ops mt6897_cam_gate_ops_no_setclr_inv = {
	.enable = mt6897_cam_gate_enable_no_setclr_inv,
	.disable = mt6897_cam_gate_disable_no_setclr_inv,
};

#define GATE_CAM_M0(_id, _name, _parent, _shift) {	\
		.id = _id,				\
		.name = _name,				\
		.parent_name = _parent,			\
		.regs = &cam_m0_cg_regs,		\
		.shift = _shift,			\
		.ops = &mt6897_cam_gate_ops_setclr,	\
		.flags = CLK_IGNORE_UNUSED,		\
	}

#define GATE_CAM_M1(_id, _name, _parent, _shift) {	\
		.id = _id,				\
		.name = _name,				\
		.parent_name = _parent,			\
		.regs = &cam_m1_cg_regs,		\
		.shift = _shift,			\
		.ops = &mt6897_cam_gate_ops_setclr,	\
		.flags = CLK_IGNORE_UNUSED,		\
	}

static const struct mtk_gate cam_m_clks[] = {
	/* CAM_M0 */
	GATE_CAM_M0(CLK_CAM_MAIN_LARB13_CON_0, "cam_m_larb13_ck", "cam_sel", 0),
	GATE_CAM_M0(CLK_CAM_MAIN_LARB14_CON_0, "cam_m_larb14_ck", "cam_sel", 1),
	GATE_CAM_M0(CLK_CAM_MAIN_LARB27_CON_0, "cam_m_larb27_ck", "cam_sel", 2),
	GATE_CAM_M0(CLK_CAM_MAIN_LARB29_CON_0, "cam_m_larb29_ck", "cam_sel", 3),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM_CON_0, "cam_m_cam_ck", "cam_sel", 4),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM_SUBA_CON_0, "cam_m_cam_suba_ck", "cam_sel", 5),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM_SUBB_CON_0, "cam_m_cam_subb_ck", "cam_sel", 6),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM_SUBC_CON_0, "cam_m_cam_subc_ck", "cam_sel", 7),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM_MRAW_CON_0, "cam_m_cam_mraw_ck", "cam_sel", 8),
	GATE_CAM_M0(CLK_CAM_MAIN_CAMTG_CON_0, "cam_m_camtg_ck", "camtm_sel", 9),
	GATE_CAM_M0(CLK_CAM_MAIN_SENINF_CON_0, "cam_m_seninf_ck", "cam_sel", 10),
	GATE_CAM_M0(CLK_CAM_MAIN_CAMSV_TOP_CON_0, "cam_m_camsv_ck", "cam_sel", 11),
	GATE_CAM_M0(CLK_CAM_MAIN_ADLRD_CON_0, "cam_m_adlrd_ck", "cam_sel", 12),
	GATE_CAM_M0(CLK_CAM_MAIN_ADLWR_CON_0, "cam_m_adlwr_ck", "cam_sel", 13),
	GATE_CAM_M0(CLK_CAM_MAIN_UISP_CON_0, "cam_m_uisp_ck", "cam_sel", 14),
	GATE_CAM_M0(CLK_CAM_MAIN_FAKE_ENG_CON_0, "cam_m_fake_eng_ck", "cam_sel", 15),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM2MM0_GALS_CON_0, "cam_m_cam2mm0_gcon_0", "cam_sel", 16),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM2MM1_GALS_CON_0, "cam_m_cam2mm1_gcon_0", "cam_sel", 17),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM2SYS_GALS_CON_0, "cam_m_cam2sys_gcon_0", "cam_sel", 18),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM2MM2_GALS_CON_0, "cam_m_cam2mm2_gcon_0", "cam_sel", 19),
	GATE_CAM_M0(CLK_CAM_MAIN_CCUSYS_CON_0, "cam_m_ccusys_ck", "cam_sel", 20),
	GATE_CAM_M0(CLK_CAM_MAIN_IPS_CON_0, "cam_m_ips_ck", "cam_sel", 21),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM_DPE_CON_0, "cam_m_cam_dpe_ck", "cam_sel", 26),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM_ASG_CON_0, "cam_m_cam_asg_ck", "cam_sel", 27),
	/* CAM_M1 */
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_A_CON_1, "cam_m_camsv_a_con_1", "cam_sel", 0),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_B_CON_1, "cam_m_camsv_b_con_1", "cam_sel", 1),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_C_CON_1, "cam_m_camsv_c_con_1", "cam_sel", 2),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_D_CON_1, "cam_m_camsv_d_con_1", "cam_sel", 3),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_E_CON_1, "cam_m_camsv_e_con_1", "cam_sel", 4),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_CON_1, "cam_m_camsv_con_1", "cam_sel", 5),
};

static const struct mtk_gate_regs cam_vcore_cg_regs = {
	.set_ofs = 0x2c,
	.clr_ofs = 0x2c,
	.sta_ofs = 0x2c,
};

static const struct mtk_gate cam_vcore_clks[] = {
	{
		.id = CLK_CAM_VCORE_MM0_SUBCOMMON_DCM_DIS,
		.name = "camv_subc_dis",
		.parent_name = "clk26m",
		.regs = &cam_vcore_cg_regs,
		.shift = 1,
		.ops = &mt6897_cam_gate_ops_no_setclr_inv,
		.flags = CLK_IGNORE_UNUSED,
	},
};

struct mt6897_cam_clk_data {
	const struct mtk_mux *muxes;
	unsigned int num_muxes;
	const struct mtk_gate *gates;
	unsigned int num_gates;
	unsigned int nr_clks;
	spinlock_t *lock;
};

static const struct mt6897_cam_clk_data mt6897_vlp_ck_data = {
	.muxes = vlp_ck_muxes,
	.num_muxes = ARRAY_SIZE(vlp_ck_muxes),
	.nr_clks = CLK_VLP_CK_NR_CLK,
	.lock = &mt6897_vlp_clk_lock,
};

static const struct mt6897_cam_clk_data mt6897_imp_iic_en_data = {
	.gates = imp_iic_en_clks,
	.num_gates = ARRAY_SIZE(imp_iic_en_clks),
	.nr_clks = CLK_IMPEN_NR_CLK,
};

static const struct mt6897_cam_clk_data mt6897_imp_iic_es_data = {
	.gates = imp_iic_es_clks,
	.num_gates = ARRAY_SIZE(imp_iic_es_clks),
	.nr_clks = CLK_IMPES_NR_CLK,
};

static const struct mt6897_cam_clk_data mt6897_camsys_main_data = {
	.gates = cam_m_clks,
	.num_gates = ARRAY_SIZE(cam_m_clks),
	.nr_clks = CLK_CAM_M_NR_CLK,
};

static const struct mt6897_cam_clk_data mt6897_cam_vcore_data = {
	.gates = cam_vcore_clks,
	.num_gates = ARRAY_SIZE(cam_vcore_clks),
	.nr_clks = CLK_CAM_VCORE_NR_CLK,
};

static int clk_mt6897_cam_probe(struct platform_device *pdev)
{
	const struct mt6897_cam_clk_data *data;
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct clk_hw_onecell_data *clk_data;
	int ret;

	data = of_device_get_match_data(dev);
	if (!data)
		return -EINVAL;

	clk_data = mtk_alloc_clk_data(data->nr_clks);
	if (!clk_data)
		return -ENOMEM;

	if (data->muxes) {
		ret = mtk_clk_register_muxes(dev, data->muxes, data->num_muxes,
					     node, data->lock, clk_data);
		if (ret)
			goto err_free;
	}

	if (data->gates) {
		ret = mtk_clk_register_gates(dev, node, data->gates,
					     data->num_gates, clk_data);
		if (ret)
			goto err_unreg_muxes;
	}

	ret = of_clk_add_hw_provider(node, of_clk_hw_onecell_get, clk_data);
	if (ret)
		goto err_unreg_gates;

	platform_set_drvdata(pdev, clk_data);
	return 0;

err_unreg_gates:
	if (data->gates)
		mtk_clk_unregister_gates(data->gates, data->num_gates, clk_data);
err_unreg_muxes:
	if (data->muxes)
		mtk_clk_unregister_muxes(data->muxes, data->num_muxes, clk_data);
err_free:
	mtk_free_clk_data(clk_data);
	return ret;
}

static void clk_mt6897_cam_remove(struct platform_device *pdev)
{
	const struct mt6897_cam_clk_data *data = of_device_get_match_data(&pdev->dev);
	struct clk_hw_onecell_data *clk_data = platform_get_drvdata(pdev);

	of_clk_del_provider(pdev->dev.of_node);
	if (data->gates)
		mtk_clk_unregister_gates(data->gates, data->num_gates, clk_data);
	if (data->muxes)
		mtk_clk_unregister_muxes(data->muxes, data->num_muxes, clk_data);
	mtk_free_clk_data(clk_data);
}

static const struct of_device_id of_match_clk_mt6897_cam[] = {
	{ .compatible = "mediatek,mt6897-vlp_cksys", .data = &mt6897_vlp_ck_data },
	{ .compatible = "mediatek,mt6897-imp_iic_wrap_en", .data = &mt6897_imp_iic_en_data },
	{ .compatible = "mediatek,mt6897-imp_iic_wrap_es", .data = &mt6897_imp_iic_es_data },
	{ .compatible = "mediatek,mt6897-camsys_main", .data = &mt6897_camsys_main_data },
	{ .compatible = "mediatek,mt6897-cam_vcore", .data = &mt6897_cam_vcore_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6897_cam);

static struct platform_driver clk_mt6897_cam_drv = {
	.probe = clk_mt6897_cam_probe,
	.remove = clk_mt6897_cam_remove,
	.driver = {
		.name = "clk-mt6897-cam",
		.of_match_table = of_match_clk_mt6897_cam,
	},
};
module_platform_driver(clk_mt6897_cam_drv);

MODULE_DESCRIPTION("MediaTek MT6897 camera and I2C wrapper clock driver");
MODULE_LICENSE("GPL");
