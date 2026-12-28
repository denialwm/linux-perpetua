// SPDX-License-Identifier: GPL-2.0+
/*
 * Will Semiconductor WL2866D, WL2864C and WL2868C: I2C programmable LDOs for
 * camera modules.
 *
 * WL2866D: four LDOs. LDO1 and LDO2 run from VIN1, 0.6 V in 6 mV steps;
 * LDO3 and LDO4 from VIN2, 1.2 V in 12.5 mV steps. Register map as in
 * Motorola's driver.
 *
 * WL2864C: seven LDOs with the same register map. LDO1 and LDO2 run from
 * VIN1, 0.6 V in 12.5 mV steps; LDO3 to LDO7 from VIN2, 1.2 V in 12.5 mV
 * steps. It has an enable pin, and Motorola's driver programs the current
 * limit, the discharge and the sequencer at probe.
 *
 * WL2868C: seven LDOs with the same register map and an enable pin. LDO1 and
 * LDO2 run from VIN1, 0.496 V in 8 mV steps; LDO3 to LDO7 from VIN2, 1.504 V
 * in 8 mV steps. Boards may carry one of two other chips in its place, at
 * another address and with another register map: onsemi's FAN53870 or Etek's
 * ET5907. Motorola's driver tells them apart by register 1, the WL2868C's
 * current limit, and so does this one.
 */
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>

#define WL2866D_CHIP_REV		0x00
#define WL2864C_CURRENT_LIMITSEL	0x01
#define WL2866D_DISCHARGE		0x02
#define WL2866D_LDO1_VOUT		0x03
#define WL2864C_LDO1_LDO2_SEQ		0x0a
#define WL2864C_LDO3_LDO4_SEQ		0x0b
#define WL2864C_LDO5_LDO6_SEQ		0x0c
#define WL2864C_LDO7_SEQ		0x0d
#define WL2866D_LDO_EN			0x0e
#define WL2866D_SEQ_STATUS		0x0f

/* What register 1 holds after a reset in each of the three chips */
#define WL2868C_ID_REG			0x01
#define WL2868C_ID			0x33
/* Set with every output off; Motorola's driver never clears it */
#define WL2868C_LDO_EN_CHIP		BIT(7)

/* The chips a board may have in the WL2868C's place */
#define WL2868C_ALT_ADDR		0x35
#define FAN53870_ID			0x01
#define ET5907_ID			0x00
#define FAN53870_LDO_EN			0x03
#define FAN53870_LDO1_VOUT		0x04

struct wl2866d_variant {
	const struct regulator_desc *regulators;
	unsigned int num_regulators;
	const struct reg_sequence *init;
	unsigned int num_init;
	unsigned int enable_reg;
	bool off_at_shutdown;
	bool has_alternatives;
};

struct wl2866d {
	struct regmap *regmap;
	const struct wl2866d_variant *variant;
};

static const struct regulator_ops wl2866d_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.set_active_discharge = regulator_set_active_discharge_regmap,
};

#define WL2866D_LDO(_num, _supply, _min, _step)				\
	{								\
		.name = "ldo" #_num,					\
		.of_match = "ldo" #_num,				\
		.regulators_node = "regulators",			\
		.supply_name = _supply,					\
		.id = _num - 1,						\
		.type = REGULATOR_VOLTAGE,				\
		.owner = THIS_MODULE,					\
		.ops = &wl2866d_ops,					\
		.n_voltages = 256,					\
		.min_uV = _min,						\
		.uV_step = _step,					\
		.vsel_reg = WL2866D_LDO1_VOUT + _num - 1,		\
		.vsel_mask = 0xff,					\
		.enable_reg = WL2866D_LDO_EN,				\
		.enable_mask = BIT(_num - 1),				\
		.active_discharge_reg = WL2866D_DISCHARGE,		\
		.active_discharge_mask = BIT(_num - 1),			\
		.active_discharge_on = BIT(_num - 1),			\
	}

#define FAN53870_LDO(_num, _supply, _min, _step)			\
	{								\
		.name = "ldo" #_num,					\
		.of_match = "ldo" #_num,				\
		.regulators_node = "regulators",			\
		.supply_name = _supply,					\
		.id = _num - 1,						\
		.type = REGULATOR_VOLTAGE,				\
		.owner = THIS_MODULE,					\
		.ops = &fan53870_ops,					\
		.n_voltages = 256,					\
		.min_uV = _min,						\
		.uV_step = _step,					\
		.vsel_reg = FAN53870_LDO1_VOUT + _num - 1,		\
		.vsel_mask = 0xff,					\
		.enable_reg = FAN53870_LDO_EN,				\
		.enable_mask = BIT(_num - 1),				\
	}

static const struct regulator_ops fan53870_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

static const struct regulator_desc wl2866d_regulators[] = {
	WL2866D_LDO(1, "vin1", 600000, 6000),
	WL2866D_LDO(2, "vin1", 600000, 6000),
	WL2866D_LDO(3, "vin2", 1200000, 12500),
	WL2866D_LDO(4, "vin2", 1200000, 12500),
};

static const struct regulator_desc wl2864c_regulators[] = {
	WL2866D_LDO(1, "vin1", 600000, 12500),
	WL2866D_LDO(2, "vin1", 600000, 12500),
	WL2866D_LDO(3, "vin2", 1200000, 12500),
	WL2866D_LDO(4, "vin2", 1200000, 12500),
	WL2866D_LDO(5, "vin2", 1200000, 12500),
	WL2866D_LDO(6, "vin2", 1200000, 12500),
	WL2866D_LDO(7, "vin2", 1200000, 12500),
};

static const struct regulator_desc wl2868c_regulators[] = {
	WL2866D_LDO(1, "vin1", 496000, 8000),
	WL2866D_LDO(2, "vin1", 496000, 8000),
	WL2866D_LDO(3, "vin2", 1504000, 8000),
	WL2866D_LDO(4, "vin2", 1504000, 8000),
	WL2866D_LDO(5, "vin2", 1504000, 8000),
	WL2866D_LDO(6, "vin2", 1504000, 8000),
	WL2866D_LDO(7, "vin2", 1504000, 8000),
};

static const struct regulator_desc fan53870_regulators[] = {
	FAN53870_LDO(1, "vin1", 8000, 8000),
	FAN53870_LDO(2, "vin1", 8000, 8000),
	FAN53870_LDO(3, "vin2", 1372000, 8000),
	FAN53870_LDO(4, "vin2", 1372000, 8000),
	FAN53870_LDO(5, "vin2", 1372000, 8000),
	FAN53870_LDO(6, "vin2", 1372000, 8000),
	FAN53870_LDO(7, "vin2", 1372000, 8000),
};

static const struct regulator_desc et5907_regulators[] = {
	FAN53870_LDO(1, "vin1", 600000, 6000),
	FAN53870_LDO(2, "vin1", 600000, 6000),
	FAN53870_LDO(3, "vin2", 1200000, 10000),
	FAN53870_LDO(4, "vin2", 1200000, 10000),
	FAN53870_LDO(5, "vin2", 1200000, 10000),
	FAN53870_LDO(6, "vin2", 1200000, 10000),
	FAN53870_LDO(7, "vin2", 1200000, 10000),
};

/* Every output off, as Motorola's driver starts all three */
static const struct reg_sequence wl2868c_init[] = {
	{ WL2866D_LDO_EN, WL2868C_LDO_EN_CHIP },
};

static const struct reg_sequence fan53870_init[] = {
	{ FAN53870_LDO_EN, 0x00 },
};

/*
 * Motorola's probe values: the current limit, no discharge, no power-up
 * sequencing, every output off.
 */
static const struct reg_sequence wl2864c_init[] = {
	{ WL2864C_CURRENT_LIMITSEL, 0x40 },
	{ WL2866D_DISCHARGE, 0x00 },
	{ WL2864C_LDO1_LDO2_SEQ, 0x00 },
	{ WL2864C_LDO3_LDO4_SEQ, 0x00 },
	{ WL2864C_LDO5_LDO6_SEQ, 0x00 },
	{ WL2864C_LDO7_SEQ, 0x00 },
	{ WL2866D_SEQ_STATUS, 0x00 },
	{ WL2866D_LDO_EN, 0x00 },
};

static const struct wl2866d_variant wl2866d_variant = {
	.regulators = wl2866d_regulators,
	.num_regulators = ARRAY_SIZE(wl2866d_regulators),
};

static const struct wl2866d_variant wl2864c_variant = {
	.regulators = wl2864c_regulators,
	.num_regulators = ARRAY_SIZE(wl2864c_regulators),
	.init = wl2864c_init,
	.num_init = ARRAY_SIZE(wl2864c_init),
	.enable_reg = WL2866D_LDO_EN,
	.off_at_shutdown = true,
};

static const struct wl2866d_variant wl2868c_variant = {
	.regulators = wl2868c_regulators,
	.num_regulators = ARRAY_SIZE(wl2868c_regulators),
	.init = wl2868c_init,
	.num_init = ARRAY_SIZE(wl2868c_init),
	.enable_reg = WL2866D_LDO_EN,
	.off_at_shutdown = true,
	.has_alternatives = true,
};

static const struct wl2866d_variant fan53870_variant = {
	.regulators = fan53870_regulators,
	.num_regulators = ARRAY_SIZE(fan53870_regulators),
	.init = fan53870_init,
	.num_init = ARRAY_SIZE(fan53870_init),
	.enable_reg = FAN53870_LDO_EN,
	.off_at_shutdown = true,
};

static const struct wl2866d_variant et5907_variant = {
	.regulators = et5907_regulators,
	.num_regulators = ARRAY_SIZE(et5907_regulators),
	.init = fan53870_init,
	.num_init = ARRAY_SIZE(fan53870_init),
	.enable_reg = FAN53870_LDO_EN,
	.off_at_shutdown = true,
};

static const struct regmap_config wl2866d_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = WL2866D_SEQ_STATUS,
};

static int wl2868c_read_id(struct wl2866d *chip, struct i2c_client *i2c,
			   unsigned int *id)
{
	int ret;

	chip->regmap = devm_regmap_init_i2c(i2c, &wl2866d_regmap);
	if (IS_ERR(chip->regmap))
		return PTR_ERR(chip->regmap);
	ret = regmap_read(chip->regmap, WL2868C_ID_REG, id);
	if (ret)
		return ret;

	switch (*id) {
	case WL2868C_ID:
		return 0;
	case FAN53870_ID:
		chip->variant = &fan53870_variant;
		return 0;
	case ET5907_ID:
		chip->variant = &et5907_variant;
		return 0;
	default:
		dev_warn(&i2c->dev, "unknown chip %#x at %#x\n", *id, i2c->addr);
		return -ENODEV;
	}
}

/* Finds which of the chips the board has where the WL2868C may be */
static int wl2868c_identify(struct i2c_client *i2c, struct wl2866d *chip,
			    unsigned int *id)
{
	struct i2c_client *alt;
	int ret;

	ret = wl2868c_read_id(chip, i2c, id);
	if (!ret)
		return 0;

	alt = devm_i2c_new_dummy_device(&i2c->dev, i2c->adapter,
					WL2868C_ALT_ADDR);
	if (IS_ERR(alt))
		return ret;

	return wl2868c_read_id(chip, alt, id);
}

static int wl2866d_probe(struct i2c_client *i2c)
{
	struct regulator_config config = { .dev = &i2c->dev };
	const struct wl2866d_variant *variant;
	struct regulator_dev *rdev;
	struct gpio_desc *enable;
	struct wl2866d *chip;
	unsigned int rev;
	int i, ret;

	chip = devm_kzalloc(&i2c->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->variant = device_get_match_data(&i2c->dev);
	if (!chip->variant)
		return -ENODEV;

	enable = devm_gpiod_get_optional(&i2c->dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(enable))
		return dev_err_probe(&i2c->dev, PTR_ERR(enable),
				     "failed to get the enable GPIO\n");
	if (enable)
		fsleep(10000);

	if (chip->variant->has_alternatives) {
		ret = wl2868c_identify(i2c, chip, &rev);
	} else {
		chip->regmap = devm_regmap_init_i2c(i2c, &wl2866d_regmap);
		if (IS_ERR(chip->regmap))
			return dev_err_probe(&i2c->dev, PTR_ERR(chip->regmap),
					     "failed to set up the register map\n");
		ret = regmap_read(chip->regmap, WL2866D_CHIP_REV, &rev);
	}
	if (ret)
		return dev_err_probe(&i2c->dev, ret, "no answer\n");
	dev_info(&i2c->dev, "revision %#x\n", rev);

	variant = chip->variant;
	config.regmap = chip->regmap;
	i2c_set_clientdata(i2c, chip);

	ret = regmap_multi_reg_write(chip->regmap, variant->init,
				     variant->num_init);
	if (ret)
		return dev_err_probe(&i2c->dev, ret, "failed to initialize\n");

	for (i = 0; i < variant->num_regulators; i++) {
		rdev = devm_regulator_register(&i2c->dev,
					       &variant->regulators[i], &config);
		if (IS_ERR(rdev))
			return dev_err_probe(&i2c->dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     variant->regulators[i].name);
	}

	return 0;
}

static void wl2866d_shutdown(struct i2c_client *i2c)
{
	struct wl2866d *chip = i2c_get_clientdata(i2c);

	/* As Motorola's driver: no output stays on across a reboot. */
	if (chip && chip->variant->off_at_shutdown)
		regmap_write(chip->regmap, chip->variant->enable_reg, 0);
}

static const struct of_device_id wl2866d_of_match[] = {
	{ .compatible = "willsemi,wl2864c", .data = &wl2864c_variant },
	{ .compatible = "willsemi,wl2866d", .data = &wl2866d_variant },
	{ .compatible = "willsemi,wl2868c", .data = &wl2868c_variant },
	{ }
};
MODULE_DEVICE_TABLE(of, wl2866d_of_match);

static struct i2c_driver wl2866d_driver = {
	.driver = {
		.name = "wl2866d",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table = wl2866d_of_match,
	},
	.probe = wl2866d_probe,
	.shutdown = wl2866d_shutdown,
};
module_i2c_driver(wl2866d_driver);

MODULE_DESCRIPTION("Will Semiconductor WL2866D, WL2864C and WL2868C camera LDO regulator driver");
MODULE_LICENSE("GPL");
