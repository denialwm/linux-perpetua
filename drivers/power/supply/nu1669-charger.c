// SPDX-License-Identifier: GPL-2.0-only
/*
 * Nuvolta NU1669 wireless power receiver.
 *
 * The NU1669 runs its own firmware: once a transmitter powers it, it
 * negotiates with the pad (BPP or EPP) and feeds its output to the PMIC
 * charger, which takes it as an input. The host owns the two control lines,
 * keeps the receiver enabled and reports the input as a wireless power
 * supply: present while the power-good line is high, with the output voltage
 * and current the firmware measures.
 *
 * The firmware mirrors its state in an SRAM window at 0x2100; the host reads
 * it directly. Writes go through a command mailbox and are not used here.
 * The register layout follows the OnePlus driver.
 */

#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>

#define NU1669_CHIP_ID			0x1669

/* SRAM window, 16-bit addresses, little-endian fields */
#define NU1669_REG_CHIP_ID		0x2100
#define NU1669_REG_FW_VER		0x2104
#define NU1669_REG_RPP_TYPE		0x2111
#define NU1669_REG_TX_POWER_CAP		0x2112
#define NU1669_REG_VOUT			0x2134
#define NU1669_REG_IOUT			0x2136
#define NU1669_REG_LAST			0x21cf

#define NU1669_RPP_BPP			0x04
#define NU1669_RPP_EPP			0x31

struct nu1669 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *pg_gpio;
	struct gpio_desc *enable_gpio;
	struct gpio_desc *force_pd_gpio;
	struct power_supply *psy;
};

static const struct regmap_range nu1669_rd_ranges[] = {
	regmap_reg_range(NU1669_REG_CHIP_ID, NU1669_REG_LAST),
};

static const struct regmap_access_table nu1669_rd_table = {
	.yes_ranges = nu1669_rd_ranges,
	.n_yes_ranges = ARRAY_SIZE(nu1669_rd_ranges),
};

/* No write ranges: the driver never writes to the chip. */
static const struct regmap_access_table nu1669_wr_table = {};

static const struct regmap_config nu1669_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = NU1669_REG_LAST,
	.rd_table = &nu1669_rd_table,
	.wr_table = &nu1669_wr_table,
};

static bool nu1669_online(struct nu1669 *nu)
{
	return gpiod_get_value_cansleep(nu->pg_gpio) > 0;
}

static int nu1669_read_u16(struct nu1669 *nu, unsigned int reg, u16 *val)
{
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(nu->regmap, reg, buf, sizeof(buf));
	if (ret)
		return ret;

	*val = get_unaligned_le16(buf);

	return 0;
}

static int nu1669_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct nu1669 *nu = power_supply_get_drvdata(psy);
	bool online = nu1669_online(nu);
	u16 raw;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = online;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		/* The chip is powered by the pad only. */
		if (!online) {
			val->intval = 0;
			return 0;
		}
		ret = nu1669_read_u16(nu, psp == POWER_SUPPLY_PROP_VOLTAGE_NOW ?
				      NU1669_REG_VOUT : NU1669_REG_IOUT, &raw);
		if (ret)
			return ret;
		/* mV and mA */
		val->intval = raw * 1000;
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property nu1669_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
};

static const struct power_supply_desc nu1669_psy_desc = {
	.name = "nu1669-wireless",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = nu1669_props,
	.num_properties = ARRAY_SIZE(nu1669_props),
	.get_property = nu1669_get_property,
};

static void nu1669_log_link(struct nu1669 *nu)
{
	u16 chip_id;
	unsigned int fw, rpp, cap;
	const char *mode;

	if (nu1669_read_u16(nu, NU1669_REG_CHIP_ID, &chip_id) ||
	    regmap_read(nu->regmap, NU1669_REG_FW_VER, &fw) ||
	    regmap_read(nu->regmap, NU1669_REG_RPP_TYPE, &rpp) ||
	    regmap_read(nu->regmap, NU1669_REG_TX_POWER_CAP, &cap))
		return;

	if (chip_id != NU1669_CHIP_ID) {
		dev_warn(nu->dev, "unexpected chip id %#06x\n", chip_id);
		return;
	}

	mode = rpp == NU1669_RPP_EPP ? "EPP" :
	       rpp == NU1669_RPP_BPP ? "BPP" : "unknown";

	/* In half watts; a pad that does not state its power leaves 0. */
	if (cap)
		dev_info(nu->dev, "on a %s pad, %u.%u W, firmware %#04x\n",
			 mode, cap / 2, cap % 2 ? 5 : 0, fw);
	else
		dev_info(nu->dev, "on a %s pad, firmware %#04x\n", mode, fw);
}

static irqreturn_t nu1669_pg_irq(int irq, void *data)
{
	struct nu1669 *nu = data;

	if (nu1669_online(nu))
		nu1669_log_link(nu);

	power_supply_changed(nu->psy);

	return IRQ_HANDLED;
}

static int nu1669_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = {};
	struct nu1669 *nu;
	int irq, ret;

	nu = devm_kzalloc(dev, sizeof(*nu), GFP_KERNEL);
	if (!nu)
		return -ENOMEM;

	nu->dev = dev;

	nu->regmap = devm_regmap_init_i2c(client, &nu1669_regmap_config);
	if (IS_ERR(nu->regmap))
		return dev_err_probe(dev, PTR_ERR(nu->regmap),
				     "failed to init regmap\n");

	nu->pg_gpio = devm_gpiod_get(dev, "pg", GPIOD_IN);
	if (IS_ERR(nu->pg_gpio))
		return dev_err_probe(dev, PTR_ERR(nu->pg_gpio),
				     "failed to get the power-good GPIO\n");

	/* Receive: the receiver enabled, the input not forced off. */
	nu->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(nu->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(nu->enable_gpio),
				     "failed to get the enable GPIO\n");

	nu->force_pd_gpio = devm_gpiod_get_optional(dev, "force-pd",
						    GPIOD_OUT_LOW);
	if (IS_ERR(nu->force_pd_gpio))
		return dev_err_probe(dev, PTR_ERR(nu->force_pd_gpio),
				     "failed to get the force power-down GPIO\n");

	psy_cfg.drv_data = nu;
	psy_cfg.fwnode = dev_fwnode(dev);
	nu->psy = devm_power_supply_register(dev, &nu1669_psy_desc, &psy_cfg);
	if (IS_ERR(nu->psy))
		return dev_err_probe(dev, PTR_ERR(nu->psy),
				     "failed to register the power supply\n");

	irq = gpiod_to_irq(nu->pg_gpio);
	if (irq < 0)
		return dev_err_probe(dev, irq, "no interrupt for power-good\n");

	ret = devm_request_threaded_irq(dev, irq, NULL, nu1669_pg_irq,
					IRQF_TRIGGER_RISING |
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"nu1669-pg", nu);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to request the power-good interrupt\n");

	if (nu1669_online(nu))
		nu1669_log_link(nu);

	return 0;
}

static const struct of_device_id nu1669_of_match[] = {
	{ .compatible = "nuvolta,nu1669" },
	{ }
};
MODULE_DEVICE_TABLE(of, nu1669_of_match);

static struct i2c_driver nu1669_driver = {
	.driver = {
		.name = "nu1669-charger",
		.of_match_table = nu1669_of_match,
	},
	.probe = nu1669_probe,
};
module_i2c_driver(nu1669_driver);

MODULE_DESCRIPTION("Nuvolta NU1669 wireless power receiver");
MODULE_LICENSE("GPL");
