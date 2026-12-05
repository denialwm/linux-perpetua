// SPDX-License-Identifier: GPL-2.0+
/*
 * ON Semiconductor FAN53870: seven I2C programmable LDOs for camera modules.
 * LDO1 and LDO2 cover 0.800 V to 1.320 V in 8 mV steps (sel 0x63..0xa4);
 * LDO3 through LDO7 cover 1.500 V to 3.412 V in 8 mV steps (sel 0x10..0xff).
 */

#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>

#define FAN53870_PRODUCT_ID		0x00
#define FAN53870_LDO_ENABLE		0x03
#define FAN53870_LDO1_VOUT		0x04
#define FAN53870_LDO12_SEQ		0x0b
#define FAN53870_LDO34_SEQ		0x0c
#define FAN53870_LDO56_SEQ		0x0d
#define FAN53870_LDO7_SEQ		0x0e

static const struct regulator_ops fan53870_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

#define FAN53870_LDO(_num, _min, _step, _min_sel, _n_volt)		\
	{								\
		.name = "ldo" #_num,					\
		.of_match = "ldo" #_num,				\
		.regulators_node = "regulators",			\
		.id = (_num) - 1,					\
		.type = REGULATOR_VOLTAGE,				\
		.owner = THIS_MODULE,					\
		.ops = &fan53870_ops,					\
		.n_voltages = (_n_volt),				\
		.linear_min_sel = (_min_sel),				\
		.min_uV = (_min),					\
		.uV_step = (_step),					\
		.vsel_reg = FAN53870_LDO1_VOUT + (_num) - 1,		\
		.vsel_mask = 0xff,					\
		.enable_reg = FAN53870_LDO_ENABLE,			\
		.enable_mask = BIT((_num) - 1),				\
	}

static const struct regulator_desc fan53870_regulators[] = {
	FAN53870_LDO(1,  800000, 8000, 0x63, 0xa5),
	FAN53870_LDO(2,  800000, 8000, 0x63, 0xa5),
	FAN53870_LDO(3, 1500000, 8000, 0x10, 0x100),
	FAN53870_LDO(4, 1500000, 8000, 0x10, 0x100),
	FAN53870_LDO(5, 1500000, 8000, 0x10, 0x100),
	FAN53870_LDO(6, 1500000, 8000, 0x10, 0x100),
	FAN53870_LDO(7, 1500000, 8000, 0x10, 0x100),
};

static const struct regmap_config fan53870_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = FAN53870_LDO7_SEQ,
};

static int fan53870_probe(struct i2c_client *i2c)
{
	struct regulator_config config = { .dev = &i2c->dev };
	struct regulator_dev *rdev;
	unsigned int prod_id;
	int i, ret;

	config.regmap = devm_regmap_init_i2c(i2c, &fan53870_regmap);
	if (IS_ERR(config.regmap))
		return dev_err_probe(&i2c->dev, PTR_ERR(config.regmap),
				     "failed to initialize regmap\n");

	ret = regmap_read(config.regmap, FAN53870_PRODUCT_ID, &prod_id);
	if (ret)
		return dev_err_probe(&i2c->dev, ret, "failed to read product id\n");

	/* Put all seven LDOs under software I2C enable control */
	for (i = FAN53870_LDO12_SEQ; i <= FAN53870_LDO7_SEQ; i++)
		regmap_write(config.regmap, i, 0x00);

	dev_info(&i2c->dev, "FAN53870 camera PMIC (id %#x)\n", prod_id);

	for (i = 0; i < ARRAY_SIZE(fan53870_regulators); i++) {
		rdev = devm_regulator_register(&i2c->dev,
					       &fan53870_regulators[i],
					       &config);
		if (IS_ERR(rdev))
			return dev_err_probe(&i2c->dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     fan53870_regulators[i].name);
	}

	return 0;
}

static const struct of_device_id fan53870_of_match[] = {
	{ .compatible = "onnn,fan53870" },
	{ }
};
MODULE_DEVICE_TABLE(of, fan53870_of_match);

static struct i2c_driver fan53870_driver = {
	.driver = {
		.name = "fan53870-regulator",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table = fan53870_of_match,
	},
	.probe = fan53870_probe,
};
module_i2c_driver(fan53870_driver);

MODULE_DESCRIPTION("ON Semiconductor FAN53870 camera LDO regulator driver");
MODULE_LICENSE("GPL");
