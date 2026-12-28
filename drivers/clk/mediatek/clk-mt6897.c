// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6897 (Dimensity 8300) topckgen and pericfg_ao clock drivers.
 *
 * Exposes only the clocks actively driven by mainline peripheral drivers,
 * indexed by canonical MT6897 clock IDs. Other topckgen and pericfg_ao
 * registers remain shared via syscon.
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

/* MAINPLL runs at 2184 MHz (kept enabled by the bootloader); /12 = 182 MHz. */
static const struct mtk_fixed_clk mt6897_top_fixed_clks[] = {
	FIXED_CLK(CLK_TOP_MAINPLL_D6_D2, "mainpll_d6_d2", NULL, 182000000),
};

static const struct mtk_fixed_factor mt6897_top_divs[] = {
	FACTOR(CLK_TOP_UNIVPLL_D6_D4, "univpll_d6_d4", "univpll_d6_d2", 1, 2),
};

static const char * const msdc30_1_parents[] = {
	"clk26m",
	"univpll_d6_d2",
	"mainpll_d6_d2",
	"univpll_d6_d4",
};

static const struct mtk_mux mt6897_top_muxes[] = {
	/* CLK_CFG_6 (0x0070 / 0x0074 / 0x0078), CLK_CFG_UPDATE (0x0004) bit 24 */
	MUX_GATE_CLR_SET_UPD(CLK_TOP_MSDC30_1_SEL, "msdc30_1_sel",
			     msdc30_1_parents, 0x0070, 0x0074, 0x0078,
			     0, 3, 7, 0x0004, 24),
};

static const struct mt6897_clk_desc mt6897_topck_desc = {
	.nr_clks = CLK_TOP_NR_CLK,
	.fixed_clks = mt6897_top_fixed_clks,
	.num_fixed_clks = ARRAY_SIZE(mt6897_top_fixed_clks),
	.factor_clks = mt6897_top_divs,
	.num_factor_clks = ARRAY_SIZE(mt6897_top_divs),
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

static int __init clk_mt6897_init(void)
{
	return platform_driver_register(&clk_mt6897_drv);
}
subsys_initcall(clk_mt6897_init);

static void __exit clk_mt6897_exit(void)
{
	platform_driver_unregister(&clk_mt6897_drv);
}
module_exit(clk_mt6897_exit);

MODULE_DESCRIPTION("MediaTek MT6897 clock drivers");
MODULE_LICENSE("GPL");
