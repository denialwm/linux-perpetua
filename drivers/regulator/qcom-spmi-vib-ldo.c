// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PMI632/PM6150 vibrator LDO as a regulator.
 *
 * The HAP peripheral at 0x5300 is an LDO (VSET 0x40, EN 0x46), used on some
 * boards as camera VAF rather than the FF rumble path in pm8xxx-vibrator.
 *
 * Register map from qpnp-vibrator-ldo.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define VIB_LDO_STATUS1		0x08
#define VIB_LDO_VREG_READY	BIT(7)
#define VIB_LDO_VSET_LB		0x40
#define VIB_LDO_EN_CTL		0x46
#define VIB_LDO_EN		BIT(7)

#define VIB_LDO_VMIN_UV		1504000
#define VIB_LDO_VMAX_UV		3544000
#define VIB_LDO_STEP_UV		8000

struct qcom_spmi_vib_ldo {
	struct regmap *regmap;
	u16 base;
	struct regulator_desc desc;
};

static int vib_ldo_write_mv(struct qcom_spmi_vib_ldo *ldo, u32 uv)
{
	u32 mv;
	u8 reg[2];

	uv = clamp_t(u32, uv, VIB_LDO_VMIN_UV, VIB_LDO_VMAX_UV);
	uv = roundup(uv, VIB_LDO_STEP_UV);
	mv = uv / 1000;
	reg[0] = mv & 0xff;
	reg[1] = (mv >> 8) & 0xff;
	return regmap_bulk_write(ldo->regmap, ldo->base + VIB_LDO_VSET_LB, reg, 2);
}

static int vib_ldo_poll_ready(struct qcom_spmi_vib_ldo *ldo)
{
	unsigned int val;

	return regmap_read_poll_timeout(ldo->regmap, ldo->base + VIB_LDO_STATUS1,
					val, val & VIB_LDO_VREG_READY, 100, 1000);
}

static int vib_ldo_enable(struct regulator_dev *rdev)
{
	struct qcom_spmi_vib_ldo *ldo = rdev_get_drvdata(rdev);
	int ret;

	ret = regulator_enable_regmap(rdev);
	if (ret)
		return ret;
	ret = vib_ldo_poll_ready(ldo);
	if (ret) {
		dev_err(rdev_get_dev(rdev), "VREG_READY timeout\n");
		regulator_disable_regmap(rdev);
	}
	return ret;
}

static int vib_ldo_set_voltage_sel(struct regulator_dev *rdev, unsigned int sel)
{
	struct qcom_spmi_vib_ldo *ldo = rdev_get_drvdata(rdev);

	return vib_ldo_write_mv(ldo, VIB_LDO_VMIN_UV + sel * VIB_LDO_STEP_UV);
}

static int vib_ldo_get_voltage_sel(struct regulator_dev *rdev)
{
	struct qcom_spmi_vib_ldo *ldo = rdev_get_drvdata(rdev);
	u8 reg[2];
	u32 mv, uv;
	int ret;

	ret = regmap_bulk_read(ldo->regmap, ldo->base + VIB_LDO_VSET_LB, reg, 2);
	if (ret)
		return ret;
	mv = reg[0] | (reg[1] << 8);
	uv = mv * 1000;
	if (uv < VIB_LDO_VMIN_UV)
		return 0;
	return DIV_ROUND_CLOSEST(uv - VIB_LDO_VMIN_UV, VIB_LDO_STEP_UV);
}

static const struct regulator_ops vib_ldo_ops = {
	.enable = vib_ldo_enable,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_linear,
	.set_voltage_sel = vib_ldo_set_voltage_sel,
	.get_voltage_sel = vib_ldo_get_voltage_sel,
};

static int qcom_spmi_vib_ldo_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qcom_spmi_vib_ldo *ldo;
	struct regulator_config config = { };
	struct regulator_init_data *init_data;
	struct regulator_dev *rdev;
	u32 base;
	int ret;

	ret = of_property_read_u32(dev->of_node, "reg", &base);
	if (ret)
		return dev_err_probe(dev, ret, "missing reg\n");

	ldo = devm_kzalloc(dev, sizeof(*ldo), GFP_KERNEL);
	if (!ldo)
		return -ENOMEM;

	ldo->regmap = dev_get_regmap(dev->parent, NULL);
	if (!ldo->regmap)
		return dev_err_probe(dev, -ENODEV, "parent regmap\n");
	ldo->base = base;

	ldo->desc.name = "qcom-spmi-vib-ldo";
	of_property_read_string(dev->of_node, "regulator-name", &ldo->desc.name);
	ldo->desc.ops = &vib_ldo_ops;
	ldo->desc.owner = THIS_MODULE;
	ldo->desc.type = REGULATOR_VOLTAGE;
	ldo->desc.n_voltages = ((VIB_LDO_VMAX_UV - VIB_LDO_VMIN_UV) / VIB_LDO_STEP_UV) + 1;
	ldo->desc.min_uV = VIB_LDO_VMIN_UV;
	ldo->desc.uV_step = VIB_LDO_STEP_UV;
	ldo->desc.enable_reg = base + VIB_LDO_EN_CTL;
	ldo->desc.enable_mask = VIB_LDO_EN;
	ldo->desc.enable_val = VIB_LDO_EN;

	init_data = of_get_regulator_init_data(dev, dev->of_node, &ldo->desc);
	if (!init_data)
		return -ENOMEM;

	config.dev = dev;
	config.init_data = init_data;
	config.of_node = dev->of_node;
	config.regmap = ldo->regmap;
	config.driver_data = ldo;

	rdev = devm_regulator_register(dev, &ldo->desc, &config);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev), "register\n");

	dev_info(dev, "HAP LDO at 0x%04x registered as %s\n", base, ldo->desc.name);
	return 0;
}

static const struct of_device_id qcom_spmi_vib_ldo_match[] = {
	{ .compatible = "qcom,pmi632-vib-ldo" },
	{ .compatible = "qcom,pm6150-vib" },
	{ .compatible = "qcom,pmi632-vib" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_spmi_vib_ldo_match);

static struct platform_driver qcom_spmi_vib_ldo_driver = {
	.probe = qcom_spmi_vib_ldo_probe,
	.driver = {
		.name = "qcom-spmi-vib-ldo",
		.of_match_table = qcom_spmi_vib_ldo_match,
	},
};
module_platform_driver(qcom_spmi_vib_ldo_driver);

MODULE_DESCRIPTION("Qualcomm PMI632/PM6150 vibrator LDO regulator (camera VAF)");
MODULE_LICENSE("GPL");
