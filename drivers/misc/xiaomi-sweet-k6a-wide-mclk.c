// SPDX-License-Identifier: GPL-2.0-only
#include <linux/clk.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

static int sweet_wide_mclk_probe(struct platform_device *pdev)
{
	struct clk *clk;
	int ret;

	ret = devm_regulator_get_enable(&pdev->dev, "vdig");
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "vdig\n");

	clk = devm_clk_get_enabled(&pdev->dev, "mclk");
	if (IS_ERR(clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(clk), "mclk\n");
	return 0;
}

static const struct of_device_id sweet_wide_mclk_of_match[] = {
	{ .compatible = "xiaomi,sweet-k6a-wide-mclk" },
	{ }
};
MODULE_DEVICE_TABLE(of, sweet_wide_mclk_of_match);

static struct platform_driver sweet_wide_mclk_driver = {
	.probe = sweet_wide_mclk_probe,
	.driver = {
		.name = "xiaomi-sweet-k6a-wide-mclk",
		.of_match_table = sweet_wide_mclk_of_match,
	},
};
module_platform_driver(sweet_wide_mclk_driver);

MODULE_DESCRIPTION("Xiaomi sweet_k6a wide CAMCC_MCLK2 holder");
MODULE_LICENSE("GPL");