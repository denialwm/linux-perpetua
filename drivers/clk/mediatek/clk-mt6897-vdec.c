// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2023 MediaTek Inc.
 *
 * MediaTek MT6897 VDEC (vdecsys, vdecsys_soc, HWV vdec_sel) and MMINFRA
 * clock gates.
 */

#include <dt-bindings/clock/mediatek,mt6897-clk.h>

#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "clk-gate.h"
#include "clk-mtk.h"

/* TOPCKGEN (0x10000000) VDEC mux (CLK_CFG_13) */
#define TOP_CLK_CFG_UPDATE1		0x0008
#define  TOP_MUX_VDEC_UPD_BIT		BIT(21)
#define TOP_CLK_CFG_13			0x00e0
#define TOP_CLK_CFG_13_SET		0x00e4
#define TOP_CLK_CFG_13_CLR		0x00e8
#define  TOP_VDEC_SEL_MASK		0xfU
#define  TOP_VDEC_SEL_MAINPLL_D5_D2	4U
#define  TOP_VDEC_SEL_MAINPLL_D4_D2	6U
#define  TOP_VDEC_SEL_MAINPLL_D5	12U
#define  TOP_VDEC_SEL_TVDPLL		13U
#define  TOP_VDEC_SEL_IMGPLL_D2		14U
#define  TOP_VDEC_PDN_BIT		BIT(7)

/* HWV (0x10320000) vdec_sel clock voter, PLL voter, and MTCMOS registers */
#define HWV_CG_23_SET			0x00b8
#define HWV_CG_23_CLR			0x00bc
#define HWV_CG_23_DONE			0x1c5c
#define  HWV_VDEC_SEL_BIT		BIT(7)

#define HWV_PLL_SET			0x0190
#define HWV_PLL_CLR			0x0194
#define HWV_PLL_DONE			0x140c
#define HWV_PLL_SET_STA			0x1464
#define HWV_PLL_CLR_STA			0x1468
#define  HWV_PLL_TVDPLL_BIT		BIT(3)
#define  HWV_PLL_IMGPLL_BIT		BIT(4)

#define HWV_MTCMOS_EN			0x1410
#define HWV_MTCMOS_DONE			0x141c
#define HWV_MTCMOS_CLR_STA		0x1470
#define  HWV_MTCMOS_VDE0_BIT		BIT(1)
#define  HWV_MTCMOS_VDE1_BIT		BIT(2)

#define VDEC_CLK_26M_RATE		26000000UL
#define VDEC_CLK_218M_RATE		218400000UL
#define VDEC_CLK_273M_RATE		273000000UL
#define VDEC_CLK_436M_RATE		436800000UL
#define VDEC_CLK_594M_RATE		594000000UL
#define VDEC_CLK_660M_RATE		660000000UL

enum mt6897_vdec_clk_kind {
	MT6897_CLK_VDECSYS_SOC = 0,
	MT6897_CLK_VDECSYS,
	MT6897_CLK_HWV_VDEC_SEL,
};

struct mt6897_vdec_sel_clk {
	struct clk_hw hw;
	struct device *dev;
	struct regmap *topckgen;
	struct regmap *hwv;
	bool plls_voted;
};

struct mt6897_vdec_gate {
	struct clk_hw hw;
	struct regmap *regmap;
	struct regmap *hwv;
	const struct mtk_gate *gate;
	u32 pd_mask;
};

struct mt6897_vdec_clk_data {
	enum mt6897_vdec_clk_kind kind;
	const struct mtk_clk_desc *mcd;
	u32 pd_mask;
};

static inline struct mt6897_vdec_sel_clk *to_vdec_sel_clk(struct clk_hw *hw)
{
	return container_of(hw, struct mt6897_vdec_sel_clk, hw);
}

static inline struct mt6897_vdec_gate *to_vdec_gate(struct clk_hw *hw)
{
	return container_of(hw, struct mt6897_vdec_gate, hw);
}

static int mt6897_hwv_pll_vote(struct mt6897_vdec_sel_clk *vclk, u32 bit)
{
	u32 val = 0;
	int ret;

	ret = regmap_read_poll_timeout(vclk->hwv, HWV_PLL_DONE, val,
				       val & bit, 10, 30000);
	if (ret) {
		dev_err(vclk->dev, "HWV PLL 0x%x idle timeout (done=0x%x)\n",
			bit, val);
		return ret;
	}

	/* Dummy read to clear HW voter bus idle before voting. */
	regmap_read(vclk->hwv, HWV_PLL_SET, &val);
	regmap_write(vclk->hwv, HWV_PLL_SET, bit);

	ret = regmap_read_poll_timeout(vclk->hwv, HWV_PLL_SET, val,
				       val & bit, 10, 30000);
	if (ret) {
		dev_err(vclk->dev, "HWV PLL 0x%x vote timeout (set=0x%x)\n",
			bit, val);
		return ret;
	}

	ret = regmap_read_poll_timeout(vclk->hwv, HWV_PLL_DONE, val,
				       val & bit, 10, 30000);
	if (!ret)
		ret = regmap_read_poll_timeout(vclk->hwv, HWV_PLL_SET_STA, val,
					       !(val & bit), 10, 30000);
	if (ret)
		dev_err(vclk->dev, "HWV PLL 0x%x enable timeout (sta=0x%x)\n",
			bit, val);
	return ret;
}

static void mt6897_hwv_pll_unvote(struct mt6897_vdec_sel_clk *vclk, u32 bit)
{
	u32 val = 0;
	int ret;

	ret = regmap_read_poll_timeout(vclk->hwv, HWV_PLL_DONE, val,
				       val & bit, 10, 30000);
	if (ret) {
		dev_warn(vclk->dev, "HWV PLL 0x%x unvote idle timeout (done=0x%x)\n",
			 bit, val);
		return;
	}

	regmap_read(vclk->hwv, HWV_PLL_CLR, &val);
	regmap_write(vclk->hwv, HWV_PLL_CLR, bit);

	ret = regmap_read_poll_timeout(vclk->hwv, HWV_PLL_CLR, val,
				       !(val & bit), 10, 30000);
	if (ret) {
		dev_warn(vclk->dev, "HWV PLL 0x%x unvote timeout (clr=0x%x)\n",
			 bit, val);
		return;
	}

	usleep_range(100, 150);
	ret = regmap_read_poll_timeout(vclk->hwv, HWV_PLL_DONE, val,
				       val & bit, 10, 30000);
	if (!ret)
		ret = regmap_read_poll_timeout(vclk->hwv, HWV_PLL_CLR_STA, val,
					       !(val & bit), 10, 30000);
	if (ret)
		dev_warn(vclk->dev, "HWV PLL 0x%x disable timeout (sta=0x%x)\n",
			 bit, val);
}

static void mt6897_vdec_sel_set_mainpll(struct mt6897_vdec_sel_clk *vclk)
{
	regmap_write(vclk->topckgen, TOP_CLK_CFG_13_CLR, TOP_VDEC_SEL_MASK);
	regmap_write(vclk->topckgen, TOP_CLK_CFG_13_SET,
		     TOP_VDEC_SEL_MAINPLL_D5_D2);
	regmap_write(vclk->topckgen, TOP_CLK_CFG_UPDATE1,
		     TOP_MUX_VDEC_UPD_BIT);
	udelay(5);
}

static int mt6897_vdec_sel_prepare(struct clk_hw *hw)
{
	struct mt6897_vdec_sel_clk *vclk = to_vdec_sel_clk(hw);
	u32 val = 0;
	int ret;

	/*
	 * VCP's internal MMDVFS switches vdec_sel onto imgpll_d2 (660 MHz) or
	 * tvdpll_ck (594 MHz) and then drops its temporary mux enable count.
	 * Hold AP HWV votes on both PLLs for the lifetime of vdec_sel so VCP
	 * cannot power off the active parent PLL underneath VDEC registers.
	 */
	ret = mt6897_hwv_pll_vote(vclk, HWV_PLL_IMGPLL_BIT);
	if (ret)
		return ret;

	ret = mt6897_hwv_pll_vote(vclk, HWV_PLL_TVDPLL_BIT);
	if (ret) {
		mt6897_hwv_pll_unvote(vclk, HWV_PLL_IMGPLL_BIT);
		return ret;
	}

	vclk->plls_voted = true;

	regmap_read(vclk->topckgen, TOP_CLK_CFG_13, &val);
	if ((val & TOP_VDEC_SEL_MASK) == 0)
		mt6897_vdec_sel_set_mainpll(vclk);

	return 0;
}

static void mt6897_vdec_sel_unprepare(struct clk_hw *hw)
{
	struct mt6897_vdec_sel_clk *vclk = to_vdec_sel_clk(hw);

	if (!vclk->plls_voted)
		return;

	vclk->plls_voted = false;
	mt6897_hwv_pll_unvote(vclk, HWV_PLL_TVDPLL_BIT);
	mt6897_hwv_pll_unvote(vclk, HWV_PLL_IMGPLL_BIT);
}

static int mt6897_vdec_sel_enable(struct clk_hw *hw)
{
	struct mt6897_vdec_sel_clk *vclk = to_vdec_sel_clk(hw);
	u32 val;
	int ret;

	regmap_write(vclk->hwv, HWV_CG_23_SET, HWV_VDEC_SEL_BIT);
	udelay(1);
	ret = regmap_read_poll_timeout_atomic(vclk->hwv, HWV_CG_23_DONE, val,
					      val & HWV_VDEC_SEL_BIT, 5, 30000);
	if (ret)
		dev_warn(vclk->dev, "HWV vdec_sel enable timeout (done=0x%x)\n",
			 val);
	return ret;
}

static void mt6897_vdec_sel_disable(struct clk_hw *hw)
{
	struct mt6897_vdec_sel_clk *vclk = to_vdec_sel_clk(hw);
	u32 val;
	int ret;

	/*
	 * Return vdec_sel to always-on mainpll_d5_d2 while IMGPLL/TVDPLL and
	 * the mux gate are still enabled so unprepare never leaves vdec_sel
	 * parked on a powered-off PLL.
	 */
	if (vclk->plls_voted)
		mt6897_vdec_sel_set_mainpll(vclk);

	regmap_write(vclk->hwv, HWV_CG_23_CLR, HWV_VDEC_SEL_BIT);
	udelay(1);
	ret = regmap_read_poll_timeout_atomic(vclk->hwv, HWV_CG_23_DONE, val,
					      val & HWV_VDEC_SEL_BIT, 5, 30000);
	if (ret)
		dev_warn(vclk->dev, "HWV vdec_sel disable timeout (done=0x%x)\n",
			 val);
}

static int mt6897_vdec_sel_is_enabled(struct clk_hw *hw)
{
	struct mt6897_vdec_sel_clk *vclk = to_vdec_sel_clk(hw);
	u32 val = 0;

	regmap_read(vclk->topckgen, TOP_CLK_CFG_13, &val);
	return !(val & TOP_VDEC_PDN_BIT);
}

static unsigned long mt6897_vdec_sel_recalc_rate(struct clk_hw *hw,
						 unsigned long parent_rate)
{
	struct mt6897_vdec_sel_clk *vclk = to_vdec_sel_clk(hw);
	u32 val = 0;

	regmap_read(vclk->topckgen, TOP_CLK_CFG_13, &val);
	switch (val & TOP_VDEC_SEL_MASK) {
	case 0:
		return VDEC_CLK_26M_RATE;
	case TOP_VDEC_SEL_MAINPLL_D4_D2:
		return VDEC_CLK_273M_RATE;
	case TOP_VDEC_SEL_MAINPLL_D5:
		return VDEC_CLK_436M_RATE;
	case TOP_VDEC_SEL_TVDPLL:
		return VDEC_CLK_594M_RATE;
	case TOP_VDEC_SEL_IMGPLL_D2:
		return VDEC_CLK_660M_RATE;
	default:
		return VDEC_CLK_218M_RATE;
	}
}

static const struct clk_ops mt6897_vdec_sel_ops = {
	.prepare = mt6897_vdec_sel_prepare,
	.unprepare = mt6897_vdec_sel_unprepare,
	.enable = mt6897_vdec_sel_enable,
	.disable = mt6897_vdec_sel_disable,
	.is_enabled = mt6897_vdec_sel_is_enabled,
	.recalc_rate = mt6897_vdec_sel_recalc_rate,
};

static int mt6897_vdec_gate_enable(struct clk_hw *hw)
{
	struct mt6897_vdec_gate *cg = to_vdec_gate(hw);

	regmap_write(cg->regmap, cg->gate->regs->set_ofs, BIT(cg->gate->shift));
	return 0;
}

static void mt6897_vdec_gate_disable(struct clk_hw *hw)
{
	struct mt6897_vdec_gate *cg = to_vdec_gate(hw);

	regmap_write(cg->regmap, cg->gate->regs->clr_ofs, BIT(cg->gate->shift));
}

static int mt6897_vdec_gate_is_enabled(struct clk_hw *hw)
{
	struct mt6897_vdec_gate *cg = to_vdec_gate(hw);
	u32 en = 0, done = 0, clr_sta = 0, val = 0;

	/*
	 * VDECSYS / VDECSYS_SOC register reads hang the bus when VDE0/VDE1
	 * MTCMOS is off. Check the always-on HWV MTCMOS state before touching
	 * the subsystem clock gate register.
	 */
	if (cg->hwv && cg->pd_mask) {
		regmap_read(cg->hwv, HWV_MTCMOS_EN, &en);
		regmap_read(cg->hwv, HWV_MTCMOS_DONE, &done);
		regmap_read(cg->hwv, HWV_MTCMOS_CLR_STA, &clr_sta);
		if ((en & cg->pd_mask) != cg->pd_mask ||
		    (done & cg->pd_mask) != cg->pd_mask ||
		    (clr_sta & cg->pd_mask))
			return 0;
	}

	regmap_read(cg->regmap, cg->gate->regs->sta_ofs, &val);
	return !!(val & BIT(cg->gate->shift));
}

static const struct clk_ops mt6897_vdec_gate_ops = {
	.enable = mt6897_vdec_gate_enable,
	.disable = mt6897_vdec_gate_disable,
	.is_enabled = mt6897_vdec_gate_is_enabled,
};

static const struct mtk_gate_regs vde0_cg_regs = {
	.set_ofs = 0x0,
	.clr_ofs = 0x4,
	.sta_ofs = 0x0,
};

static const struct mtk_gate_regs vde1_cg_regs = {
	.set_ofs = 0x200,
	.clr_ofs = 0x204,
	.sta_ofs = 0x200,
};

#define GATE_VDE0(_id, _name, _parent, _shift) {	\
		.id = _id,				\
		.name = _name,				\
		.parent_name = _parent,			\
		.regs = &vde0_cg_regs,			\
		.shift = _shift,			\
		.ops = &mt6897_vdec_gate_ops,		\
		.flags = CLK_OPS_PARENT_ENABLE,		\
	}

#define GATE_VDE1(_id, _name, _parent, _shift) {	\
		.id = _id,				\
		.name = _name,				\
		.parent_name = _parent,			\
		.regs = &vde1_cg_regs,			\
		.shift = _shift,			\
		.ops = &mt6897_vdec_gate_ops,		\
		.flags = CLK_OPS_PARENT_ENABLE,		\
	}

static const struct mtk_gate vde2_clks[] = {
	/* VDE20 (core) */
	GATE_VDE0(CLK_VDE2_VDEC_CKEN, "vde2_vdec_cken", "vdec_ck", 0),
	GATE_VDE0(CLK_VDE2_VDEC_ACTIVE, "vde2_vdec_active", "vdec_ck", 4),
	GATE_VDE0(CLK_VDE2_VDEC_CKEN_ENG, "vde2_vdec_cken_eng", "vdec_ck", 8),
	/* VDE21 (lat) */
	GATE_VDE1(CLK_VDE2_LAT_CKEN, "vde2_lat_cken", "vdec_ck", 0),
	GATE_VDE1(CLK_VDE2_LAT_ACTIVE, "vde2_lat_active", "vdec_ck", 4),
	GATE_VDE1(CLK_VDE2_LAT_CKEN_ENG, "vde2_lat_cken_eng", "vdec_ck", 8),
};

static const struct mtk_clk_desc vde2_mcd = {
	.clks = vde2_clks,
	.num_clks = ARRAY_SIZE(vde2_clks),
};

static const struct mtk_gate vde1_clks[] = {
	/* VDE10 (soc core) */
	GATE_VDE0(CLK_VDE1_VDEC_CKEN, "vde1_vdec_cken", "vdec_ck", 0),
	GATE_VDE0(CLK_VDE1_VDEC_ACTIVE, "vde1_vdec_active", "vdec_ck", 4),
	GATE_VDE0(CLK_VDE1_VDEC_CKEN_ENG, "vde1_vdec_cken_eng", "vdec_ck", 8),
	/* VDE11 (soc lat) */
	GATE_VDE1(CLK_VDE1_LAT_CKEN, "vde1_lat_cken", "vdec_ck", 0),
	GATE_VDE1(CLK_VDE1_LAT_ACTIVE, "vde1_lat_active", "vdec_ck", 4),
	GATE_VDE1(CLK_VDE1_LAT_CKEN_ENG, "vde1_lat_cken_eng", "vdec_ck", 8),
};

static const struct mtk_clk_desc vde1_mcd = {
	.clks = vde1_clks,
	.num_clks = ARRAY_SIZE(vde1_clks),
};

static const struct mtk_gate_regs mminfra_cfg0_cg_regs = {
	.set_ofs = 0x104,
	.clr_ofs = 0x108,
	.sta_ofs = 0x100,
};

static const struct mtk_gate_regs mminfra_cfg0_hwv_regs = {
	.set_ofs = 0x0058,
	.clr_ofs = 0x005c,
	.sta_ofs = 0x1c2c,
};

static const struct mtk_gate_regs mminfra_cfg1_cg_regs = {
	.set_ofs = 0x114,
	.clr_ofs = 0x118,
	.sta_ofs = 0x110,
};

static const struct mtk_gate_regs mminfra_cfg1_hwv_regs = {
	.set_ofs = 0x0060,
	.clr_ofs = 0x0064,
	.sta_ofs = 0x1c30,
};

#define GATE_HWV_MMINFRA0(_id, _name, _parent, _shift) {	\
		.id = _id,					\
		.name = _name,					\
		.parent_name = _parent,				\
		.regs = &mminfra_cfg0_cg_regs,			\
		.hwv_regs = &mminfra_cfg0_hwv_regs,		\
		.shift = _shift,				\
		.ops = &mtk_clk_gate_hwv_ops_setclr,		\
		.flags = CLK_IS_CRITICAL,			\
	}

#define GATE_HWV_MMINFRA1(_id, _name, _parent, _shift) {	\
		.id = _id,					\
		.name = _name,					\
		.parent_name = _parent,				\
		.regs = &mminfra_cfg1_cg_regs,			\
		.hwv_regs = &mminfra_cfg1_hwv_regs,		\
		.shift = _shift,				\
		.ops = &mtk_clk_gate_hwv_ops_setclr,		\
		.flags = CLK_IS_CRITICAL,			\
	}

static const struct mtk_gate mminfra_config_clks[] = {
	GATE_HWV_MMINFRA0(CLK_MMINFRA_GCE_D, "mminfra_gce_d", "mminfra_ck", 0),
	GATE_HWV_MMINFRA0(CLK_MMINFRA_GCE_M, "mminfra_gce_m", "mminfra_ck", 1),
	GATE_HWV_MMINFRA0(CLK_MMINFRA_SMI, "mminfra_smi", "mminfra_ck", 2),
	GATE_HWV_MMINFRA1(CLK_MMINFRA_GCE_26M, "mminfra_gce_26m", "mminfra_ck", 17),
};

static const struct mtk_clk_desc mminfra_config_mcd = {
	.clks = mminfra_config_clks,
	.num_clks = ARRAY_SIZE(mminfra_config_clks),
};

static int mt6897_vdec_sel_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6897_vdec_sel_clk *vclk;
	struct clk_init_data init = {};
	int ret;

	if (!dev->parent || !dev->parent->of_node)
		return -ENODEV;

	vclk = devm_kzalloc(dev, sizeof(*vclk), GFP_KERNEL);
	if (!vclk)
		return -ENOMEM;

	vclk->dev = dev;
	vclk->hwv = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(vclk->hwv))
		return dev_err_probe(dev, PTR_ERR(vclk->hwv),
				     "failed to get parent HWV regmap\n");

	vclk->topckgen = syscon_regmap_lookup_by_phandle(dev->of_node,
							 "mediatek,topckgen");
	if (IS_ERR(vclk->topckgen))
		return dev_err_probe(dev, PTR_ERR(vclk->topckgen),
				     "failed to get topckgen regmap\n");

	init.name = "vdec_ck";
	init.ops = &mt6897_vdec_sel_ops;
	vclk->hw.init = &init;

	ret = devm_clk_hw_register(dev, &vclk->hw);
	if (ret)
		return ret;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &vclk->hw);
}

static int mt6897_vdec_subsys_probe(struct platform_device *pdev,
				    const struct mt6897_vdec_clk_data *data)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	const struct mtk_clk_desc *mcd = data->mcd;
	struct clk_hw_onecell_data *clk_data;
	struct regmap *regmap, *hwv;
	int i, ret;

	regmap = syscon_node_to_regmap(node);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap),
				     "failed to get VDEC syscon regmap\n");

	hwv = syscon_regmap_lookup_by_phandle(node, "mediatek,hardware-voter");
	if (IS_ERR(hwv)) {
		if (PTR_ERR(hwv) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		hwv = NULL;
	}

	clk_data = devm_kzalloc(dev, struct_size(clk_data, hws, mcd->num_clks),
				GFP_KERNEL);
	if (!clk_data)
		return -ENOMEM;

	clk_data->num = mcd->num_clks;
	for (i = 0; i < mcd->num_clks; i++)
		clk_data->hws[i] = ERR_PTR(-ENOENT);

	for (i = 0; i < mcd->num_clks; i++) {
		const struct mtk_gate *gate = &mcd->clks[i];
		struct mt6897_vdec_gate *cg;
		struct clk_init_data init = {};

		cg = devm_kzalloc(dev, sizeof(*cg), GFP_KERNEL);
		if (!cg)
			return -ENOMEM;

		init.name = gate->name;
		init.flags = gate->flags | CLK_SET_RATE_PARENT;
		init.parent_names = gate->parent_name ? &gate->parent_name : NULL;
		init.num_parents = gate->parent_name ? 1 : 0;
		init.ops = gate->ops;

		cg->regmap = regmap;
		cg->hwv = hwv;
		cg->gate = gate;
		cg->pd_mask = data->pd_mask;
		cg->hw.init = &init;

		ret = devm_clk_hw_register(dev, &cg->hw);
		if (ret)
			return ret;

		clk_data->hws[gate->id] = &cg->hw;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, clk_data);
}

static int clk_mt6897_vdec_probe(struct platform_device *pdev)
{
	const struct mt6897_vdec_clk_data *data;

	if (of_device_is_compatible(pdev->dev.of_node,
				    "mediatek,mt6897-mminfra-config"))
		return mtk_clk_simple_probe(pdev);

	data = device_get_match_data(&pdev->dev);
	if (!data)
		return -EINVAL;

	switch (data->kind) {
	case MT6897_CLK_VDECSYS_SOC:
	case MT6897_CLK_VDECSYS:
		return mt6897_vdec_subsys_probe(pdev, data);
	case MT6897_CLK_HWV_VDEC_SEL:
		return mt6897_vdec_sel_probe(pdev);
	default:
		return -EINVAL;
	}
}

static void clk_mt6897_vdec_remove(struct platform_device *pdev)
{
	if (of_device_is_compatible(pdev->dev.of_node,
				    "mediatek,mt6897-mminfra-config"))
		mtk_clk_simple_remove(pdev);
}

static const struct mt6897_vdec_clk_data vde2_data = {
	.kind = MT6897_CLK_VDECSYS,
	.mcd = &vde2_mcd,
	.pd_mask = HWV_MTCMOS_VDE0_BIT | HWV_MTCMOS_VDE1_BIT,
};

static const struct mt6897_vdec_clk_data vde1_data = {
	.kind = MT6897_CLK_VDECSYS_SOC,
	.mcd = &vde1_mcd,
	.pd_mask = HWV_MTCMOS_VDE0_BIT,
};

static const struct mt6897_vdec_clk_data vdec_sel_data = {
	.kind = MT6897_CLK_HWV_VDEC_SEL,
};

static const struct of_device_id of_match_clk_mt6897_vdec[] = {
	{ .compatible = "mediatek,mt6897-vdecsys", .data = &vde2_data },
	{ .compatible = "mediatek,mt6897-vdecsys-soc", .data = &vde1_data },
	{ .compatible = "mediatek,mt6897-hwv-vdec-clk", .data = &vdec_sel_data },
	{ .compatible = "mediatek,mt6897-mminfra-config", .data = &mminfra_config_mcd },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6897_vdec);

static struct platform_driver clk_mt6897_vdec_drv = {
	.probe = clk_mt6897_vdec_probe,
	.remove = clk_mt6897_vdec_remove,
	.driver = {
		.name = "clk-mt6897-vdec",
		.of_match_table = of_match_clk_mt6897_vdec,
	},
};
module_platform_driver(clk_mt6897_vdec_drv);

MODULE_DESCRIPTION("MediaTek MT6897 VDEC and MMINFRA clocks driver");
MODULE_LICENSE("GPL");
