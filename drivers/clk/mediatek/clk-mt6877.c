// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6877 APMIXEDSYS, MCUSYS and GPU PLL clock drivers
 */

#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/units.h>

#include <dt-bindings/clock/mediatek,mt6877-clk.h>

#include "clk-mtk.h"
#include "clk-pll.h"

#define MT6877_PLL_FMAX			(3800UL * MHZ)
#define MT6877_PLL_FMIN			(1500UL * MHZ)
#define MT6877_INTEGER_BITS		8

#define PLL(_id, _name, _reg, _pwr_reg, _en_mask, _flags,		\
	    _rst_bar_mask, _pcwbits, _pd_reg, _pd_shift, _pcw_reg) {	\
		.id = _id,						\
		.name = _name,						\
		.reg = _reg,						\
		.pwr_reg = _pwr_reg,					\
		.en_mask = _en_mask,					\
		.flags = _flags,					\
		.rst_bar_mask = _rst_bar_mask,				\
		.fmax = MT6877_PLL_FMAX,				\
		.fmin = MT6877_PLL_FMIN,				\
		.pcwbits = _pcwbits,					\
		.pcwibits = MT6877_INTEGER_BITS,			\
		.pd_reg = _pd_reg,					\
		.pd_shift = _pd_shift,					\
		.pcw_reg = _pcw_reg,					\
		.pcw_shift = 0,						\
		.pll_en_bit = 0,					\
	}

static const struct mtk_pll_data mt6877_apmixed_plls[] = {
	PLL(CLK_APMIXED_ARMPLL_LL, "armpll_ll", 0x0208, 0x0214, 0,
	    PLL_AO, 0, 22, 0x020c, 24, 0x020c),
	PLL(CLK_APMIXED_ARMPLL_BL, "armpll_bl", 0x0218, 0x0224, 0,
	    PLL_AO, 0, 22, 0x021c, 24, 0x021c),
	PLL(CLK_APMIXED_CCIPLL, "ccipll", 0x0238, 0x0244, 0,
	    PLL_AO, 0, 22, 0x023c, 24, 0x023c),
	PLL(CLK_APMIXED_MAINPLL, "mainpll", 0x0350, 0x035c, 0xff000000,
	    HAVE_RST_BAR | PLL_AO, BIT(23), 22, 0x0354, 24, 0x0354),
	PLL(CLK_APMIXED_UNIVPLL, "univpll", 0x0308, 0x0314, 0xff000000,
	    HAVE_RST_BAR | PLL_AO, BIT(23), 22, 0x030c, 24, 0x030c),
};

static int clk_mt6877_apmixed_probe(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data;
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	int ret;

	clk_data = mtk_alloc_clk_data(CLK_APMIXED_NR_CLK);
	if (!clk_data)
		return -ENOMEM;

	ret = mtk_clk_register_plls(dev, mt6877_apmixed_plls,
				    ARRAY_SIZE(mt6877_apmixed_plls), clk_data);
	if (ret)
		goto err_free;

	ret = of_clk_add_hw_provider(node, of_clk_hw_onecell_get, clk_data);
	if (ret)
		goto err_unregister;

	platform_set_drvdata(pdev, clk_data);
	return 0;

err_unregister:
	mtk_clk_unregister_plls(mt6877_apmixed_plls,
				ARRAY_SIZE(mt6877_apmixed_plls), clk_data);
err_free:
	mtk_free_clk_data(clk_data);
	return ret;
}

static void clk_mt6877_apmixed_remove(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data = platform_get_drvdata(pdev);

	of_clk_del_provider(pdev->dev.of_node);
	mtk_clk_unregister_plls(mt6877_apmixed_plls,
				ARRAY_SIZE(mt6877_apmixed_plls), clk_data);
	mtk_free_clk_data(clk_data);
}

static const char * const mcu_armpll_ll_parents[] = {
	"clk26m",
	"armpll_ll",
	"mainpll",
	"univpll",
};

static const char * const mcu_armpll_bl_parents[] = {
	"clk26m",
	"armpll_bl",
	"mainpll",
	"univpll",
};

static const char * const mcu_armpll_bus_parents[] = {
	"clk26m",
	"ccipll",
	"mainpll",
	"univpll",
};

static const struct mtk_composite mt6877_mcu_muxes[] = {
	MUX(CLK_MCU_ARMPLL_LL_SEL, "mcu_armpll_ll_sel",
	    mcu_armpll_ll_parents, 0x02a0, 9, 2),
	MUX(CLK_MCU_ARMPLL_BL_SEL, "mcu_armpll_bl_sel",
	    mcu_armpll_bl_parents, 0x02a4, 9, 2),
	MUX(CLK_MCU_ARMPLL_BUS_SEL, "mcu_armpll_bus_sel",
	    mcu_armpll_bus_parents, 0x02e0, 9, 2),
};

static const struct mtk_clk_desc mt6877_mcu_desc = {
	.composite_clks = mt6877_mcu_muxes,
	.num_composite_clks = ARRAY_SIZE(mt6877_mcu_muxes),
};

/*
 * MT6877 GPU PLL controller (0x13fa0000): MFGPLL1 drives the Mali-G68 GPU via
 * topckgen CLK_CFG_20. Reprogramming MFGPLL1 parks the mux on MFGPLL4 while
 * MFGPLL1 settles, then switches back to MFGPLL1.
 */
#define MFGPLL1_CON0			0x008
#define MFGPLL1_CON1			0x00c
#define MFGPLL1_CON3			0x014
#define MFGPLL4_CON0			0x038
#define MFGPLL4_CON1			0x03c
#define MFGPLL4_CON3			0x044

#define MFGPLL_CON0_EN			BIT(0)
#define MFGPLL_CON1_PCW_CHG		BIT(31)
#define MFGPLL_CON1_POSDIV_SHIFT	24
#define MFGPLL_CON1_POSDIV_MASK		GENMASK(26, 24)
#define MFGPLL_CON1_PCW_MASK		GENMASK(21, 0)
#define MFGPLL_CON3_PWR_ON		BIT(0)
#define MFGPLL_CON3_ISO_EN		BIT(1)
#define MFGPLL_DDS_SHIFT		14

#define TOPCKGEN_CLK_CFG_20		0x120
#define TOPCKGEN_CLK_CFG_20_SET		0x124
#define TOPCKGEN_CLK_CFG_20_CLR		0x128
#define TOPCKGEN_MFG_INTERNAL2_SEL	BIT(18)
#define TOPCKGEN_MFG_INTERNAL1_SEL	BIT(19)

#define MFGPLL_MIN_RATE			(187500UL * KILO)
#define MFGPLL_MAX_RATE			(1900000UL * KILO)
#define MFGPLL_POSDIV4_MIN		(375000UL * KILO)
#define MFGPLL_POSDIV4_MAX		(950000UL * KILO)

struct mt6877_mfg_clk {
	struct clk_hw pll_hw;
	struct clk_hw hw;
	void __iomem *base;
	struct regmap *topckgen;
	unsigned long ref_rate;
	spinlock_t lock;
};

static inline struct mt6877_mfg_clk *to_mt6877_mfg_clk(struct clk_hw *hw)
{
	return container_of(hw, struct mt6877_mfg_clk, hw);
}

static void mt6877_mfg_calc(unsigned long rate, unsigned long parent_rate,
			    u32 *pcw, u32 *posdiv_pow)
{
	u64 num;

	rate = clamp(rate, MFGPLL_MIN_RATE, MFGPLL_MAX_RATE);
	if (rate > MFGPLL_POSDIV4_MAX)
		*posdiv_pow = 1;
	else if (rate >= MFGPLL_POSDIV4_MIN)
		*posdiv_pow = 2;
	else
		*posdiv_pow = 3;

	/* Floor so determine_rate never exceeds the requested OPP rate. */
	num = ((u64)rate << (*posdiv_pow + MFGPLL_DDS_SHIFT));
	*pcw = div64_u64(num, parent_rate) & MFGPLL_CON1_PCW_MASK;
}

static unsigned long mt6877_mfg_read_rate(struct mt6877_mfg_clk *mfg)
{
	u32 con1 = readl(mfg->base + MFGPLL1_CON1);
	u32 posdiv_pow = (con1 & MFGPLL_CON1_POSDIV_MASK) >>
			 MFGPLL_CON1_POSDIV_SHIFT;
	u32 pcw = con1 & MFGPLL_CON1_PCW_MASK;

	if (posdiv_pow > 4)
		posdiv_pow = 4;

	return div64_u64((u64)mfg->ref_rate * pcw,
			 BIT(posdiv_pow + MFGPLL_DDS_SHIFT));
}

static unsigned long mt6877_mfgpll1_recalc_rate(struct clk_hw *hw,
						unsigned long parent_rate)
{
	struct mt6877_mfg_clk *mfg = container_of(hw, struct mt6877_mfg_clk,
						  pll_hw);

	return mt6877_mfg_read_rate(mfg);
}

static const struct clk_ops mt6877_mfgpll1_clk_ops = {
	.recalc_rate = mt6877_mfgpll1_recalc_rate,
};

static unsigned long mt6877_mfg_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	return mt6877_mfg_read_rate(to_mt6877_mfg_clk(hw));
}

static int mt6877_mfg_determine_rate(struct clk_hw *hw,
				     struct clk_rate_request *req)
{
	struct mt6877_mfg_clk *mfg = to_mt6877_mfg_clk(hw);
	u32 pcw, posdiv_pow;

	mt6877_mfg_calc(req->rate, mfg->ref_rate, &pcw, &posdiv_pow);
	req->rate = div64_u64((u64)mfg->ref_rate * pcw,
			      BIT(posdiv_pow + MFGPLL_DDS_SHIFT));
	return 0;
}

static u8 mt6877_mfg_get_parent(struct clk_hw *hw)
{
	struct mt6877_mfg_clk *mfg = to_mt6877_mfg_clk(hw);
	u32 val = 0;

	regmap_read(mfg->topckgen, TOPCKGEN_CLK_CFG_20, &val);
	return (val & TOPCKGEN_MFG_INTERNAL2_SEL) ? 0 : 1;
}

static int mt6877_mfg_set_parent(struct clk_hw *hw, u8 index)
{
	struct mt6877_mfg_clk *mfg = to_mt6877_mfg_clk(hw);
	unsigned long flags;

	spin_lock_irqsave(&mfg->lock, flags);

	if (index == 0) {
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_SET,
			     TOPCKGEN_MFG_INTERNAL2_SEL);
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_CLR,
			     TOPCKGEN_MFG_INTERNAL1_SEL);
	} else {
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_CLR,
			     TOPCKGEN_MFG_INTERNAL1_SEL);
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_CLR,
			     TOPCKGEN_MFG_INTERNAL2_SEL);
	}

	spin_unlock_irqrestore(&mfg->lock, flags);

	return 0;
}

static int mt6877_mfg_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	struct mt6877_mfg_clk *mfg = to_mt6877_mfg_clk(hw);
	unsigned long flags;
	u32 pcw, posdiv_pow, con0, con3, pll, cfg20 = 0;
	bool on_main;

	mt6877_mfg_calc(rate, mfg->ref_rate, &pcw, &posdiv_pow);
	pll = MFGPLL_CON1_PCW_CHG |
	      (posdiv_pow << MFGPLL_CON1_POSDIV_SHIFT) | pcw;

	spin_lock_irqsave(&mfg->lock, flags);

	regmap_read(mfg->topckgen, TOPCKGEN_CLK_CFG_20, &cfg20);
	on_main = !!(cfg20 & TOPCKGEN_MFG_INTERNAL2_SEL);

	if (on_main) {
		/* Ensure parking PLL (MFGPLL4) is enabled before switching to it. */
		con0 = readl(mfg->base + MFGPLL4_CON0);
		if (!(con0 & MFGPLL_CON0_EN)) {
			con3 = readl(mfg->base + MFGPLL4_CON3);
			writel(con3 | MFGPLL_CON3_PWR_ON, mfg->base + MFGPLL4_CON3);
			udelay(1);
			writel((con3 | MFGPLL_CON3_PWR_ON) & ~MFGPLL_CON3_ISO_EN,
			       mfg->base + MFGPLL4_CON3);
			udelay(1);
			writel(con0 | MFGPLL_CON0_EN, mfg->base + MFGPLL4_CON0);
			udelay(20);
		}

		/* Park GPU clock on MFGPLL4 while updating MFGPLL1. */
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_SET,
			     TOPCKGEN_MFG_INTERNAL1_SEL);
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_CLR,
			     TOPCKGEN_MFG_INTERNAL2_SEL);
	}

	writel(pll, mfg->base + MFGPLL1_CON1);
	udelay(20);

	if (on_main) {
		/* Switch GPU clock back to MFGPLL1. */
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_SET,
			     TOPCKGEN_MFG_INTERNAL2_SEL);
		regmap_write(mfg->topckgen, TOPCKGEN_CLK_CFG_20_CLR,
			     TOPCKGEN_MFG_INTERNAL1_SEL);
	}

	spin_unlock_irqrestore(&mfg->lock, flags);

	return 0;
}

static const struct clk_ops mt6877_mfg_clk_ops = {
	.recalc_rate = mt6877_mfg_recalc_rate,
	.determine_rate = mt6877_mfg_determine_rate,
	.get_parent = mt6877_mfg_get_parent,
	.set_parent = mt6877_mfg_set_parent,
	.set_rate = mt6877_mfg_set_rate,
};

static int clk_mt6877_gpu_pll_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *clk_data;
	struct mt6877_mfg_clk *mfg;
	static const char * const pll_parent_names[] = { "clk26m" };
	static const char * const parent_names[] = { "mfgpll1", "clk26m" };
	struct clk_init_data pll_init = {
		.name = "mfgpll1",
		.ops = &mt6877_mfgpll1_clk_ops,
		.parent_names = pll_parent_names,
		.num_parents = ARRAY_SIZE(pll_parent_names),
		.flags = CLK_IS_CRITICAL,
	};
	struct clk_init_data init = {
		.name = "mfg_ck",
		.ops = &mt6877_mfg_clk_ops,
		.parent_names = parent_names,
		.num_parents = ARRAY_SIZE(parent_names),
		.flags = CLK_IS_CRITICAL,
	};
	int ret;

	mfg = devm_kzalloc(dev, sizeof(*mfg), GFP_KERNEL);
	if (!mfg)
		return -ENOMEM;

	mfg->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mfg->base))
		return PTR_ERR(mfg->base);

	mfg->topckgen = syscon_regmap_lookup_by_phandle(dev->of_node,
							"mediatek,topckgen");
	if (IS_ERR(mfg->topckgen))
		return dev_err_probe(dev, PTR_ERR(mfg->topckgen),
				     "failed to find topckgen syscon\n");

	spin_lock_init(&mfg->lock);
	mfg->ref_rate = 26000000UL;
	mfg->pll_hw.init = &pll_init;

	ret = devm_clk_hw_register(dev, &mfg->pll_hw);
	if (ret)
		return ret;

	mfg->ref_rate = clk_hw_get_rate(clk_hw_get_parent(&mfg->pll_hw)) ?: 26000000UL;
	mfg->hw.init = &init;

	ret = devm_clk_hw_register(dev, &mfg->hw);
	if (ret)
		return ret;

	clk_data = mtk_devm_alloc_clk_data(dev, CLK_GPU_NR_CLK);
	if (!clk_data)
		return -ENOMEM;

	clk_data->hws[CLK_GPU_MFG] = &mfg->hw;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get,
					   clk_data);
}

static const struct of_device_id of_match_clk_mt6877_apmixed[] = {
	{ .compatible = "mediatek,mt6877-apmixedsys" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6877_apmixed);

static struct platform_driver clk_mt6877_apmixed_drv = {
	.probe = clk_mt6877_apmixed_probe,
	.remove = clk_mt6877_apmixed_remove,
	.driver = {
		.name = "clk-mt6877-apmixed",
		.of_match_table = of_match_clk_mt6877_apmixed,
	},
};

static const struct of_device_id of_match_clk_mt6877_mcu[] = {
	{ .compatible = "mediatek,mt6877-mcusys", .data = &mt6877_mcu_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6877_mcu);

static struct platform_driver clk_mt6877_mcu_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6877-mcu",
		.of_match_table = of_match_clk_mt6877_mcu,
	},
};

static const struct of_device_id of_match_clk_mt6877_gpu_pll[] = {
	{ .compatible = "mediatek,mt6877-gpu-pll-ctrl" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6877_gpu_pll);

static struct platform_driver clk_mt6877_gpu_pll_drv = {
	.probe = clk_mt6877_gpu_pll_probe,
	.driver = {
		.name = "clk-mt6877-gpu-pll",
		.of_match_table = of_match_clk_mt6877_gpu_pll,
	},
};

static struct platform_driver * const clk_mt6877_drivers[] = {
	&clk_mt6877_apmixed_drv,
	&clk_mt6877_mcu_drv,
	&clk_mt6877_gpu_pll_drv,
};

static int __init clk_mt6877_init(void)
{
	return platform_register_drivers(clk_mt6877_drivers,
					 ARRAY_SIZE(clk_mt6877_drivers));
}
subsys_initcall(clk_mt6877_init);

static void __exit clk_mt6877_exit(void)
{
	platform_unregister_drivers(clk_mt6877_drivers,
				    ARRAY_SIZE(clk_mt6877_drivers));
}
module_exit(clk_mt6877_exit);

MODULE_DESCRIPTION("MediaTek MT6877 clock drivers");
MODULE_LICENSE("GPL");
