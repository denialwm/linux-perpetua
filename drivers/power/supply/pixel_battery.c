// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Pixel 5 (redfin) battery gauge.
 *
 * Reads the PM7250B VADC vbat_sns channel and reports a voltage-derived
 * state of charge. This is not a coulomb-counting gauge: the mainline tree
 * has no Qualcomm QG driver, so the capacity follows a linear OCV window.
 * Status is inherited from the PM7250B charger when it is present.
 *
 * With google,qgauge, battery current is read from the QG burst-average
 * registers.
 */

#include <linux/bitops.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/spmi.h>

/* QG RRADC registers, offsets from the QG peripheral base (DT "reg"). */
#define QG_PERPH_SUBTYPE_REG		0x05
#define QG_ADC_IBAT_5A			0x3
#define QG_DATA_CTL2_REG		0x42
#define QG_BURST_AVG_HOLD_FOR_READ_BIT	BIT(0)
#define QG_LAST_BURST_AVG_I_DATA0_REG	0xc6

struct pixel_battery {
	struct iio_channel *vbat;
	struct regmap *regmap;
	u32 qg_base;
	u32 qg_na_per_lsb;
	u32 min_uv;
	u32 max_uv;
};

static int pixel_battery_voltage(struct pixel_battery *b, int *uv)
{
	return iio_read_channel_processed(b->vbat, uv);
}

static int pixel_battery_current(struct pixel_battery *b, int *ua)
{
	__le16 raw;
	int ret, ret2;

	ret = regmap_set_bits(b->regmap, b->qg_base + QG_DATA_CTL2_REG,
			      QG_BURST_AVG_HOLD_FOR_READ_BIT);
	if (ret)
		return ret;
	ret = regmap_bulk_read(b->regmap,
			       b->qg_base + QG_LAST_BURST_AVG_I_DATA0_REG,
			       &raw, sizeof(raw));
	ret2 = regmap_clear_bits(b->regmap, b->qg_base + QG_DATA_CTL2_REG,
				 QG_BURST_AVG_HOLD_FOR_READ_BIT);
	if (ret)
		return ret;
	if (ret2)
		return ret2;

	/* The QGauge counts discharge as positive; power supply is the opposite. */
	*ua = -div_s64((s64)(s16)le16_to_cpu(raw) * b->qg_na_per_lsb, 1000);
	return 0;
}

static int pixel_battery_get_property(struct power_supply *psy,
				      enum power_supply_property psp,
				      union power_supply_propval *val)
{
	struct pixel_battery *b = power_supply_get_drvdata(psy);
	struct power_supply *chg;
	int uv, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = pixel_battery_voltage(b, &uv);
		if (ret)
			return ret;
		val->intval = uv;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!b->regmap)
			return -ENODATA;
		return pixel_battery_current(b, &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = pixel_battery_voltage(b, &uv);
		if (ret)
			return ret;
		if (uv <= (int)b->min_uv)
			val->intval = 0;
		else if (uv >= (int)b->max_uv)
			val->intval = 100;
		else
			val->intval = (uv - b->min_uv) * 100 /
				      (b->max_uv - b->min_uv);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		chg = power_supply_get_by_name("pm7250b-usb");
		if (!chg) {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			return 0;
		}
		ret = power_supply_get_property(chg, POWER_SUPPLY_PROP_STATUS, val);
		power_supply_put(chg);
		return ret;
	default:
		return -EINVAL;
	}
}

static enum power_supply_property pixel_battery_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
};

static enum power_supply_property pixel_battery_props_current[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
};

static const struct power_supply_desc pixel_battery_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = pixel_battery_props,
	.num_properties = ARRAY_SIZE(pixel_battery_props),
	.get_property = pixel_battery_get_property,
};

static const struct power_supply_desc pixel_battery_desc_current = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = pixel_battery_props_current,
	.num_properties = ARRAY_SIZE(pixel_battery_props_current),
	.get_property = pixel_battery_get_property,
};

static int pixel_battery_get_qgauge(struct device *dev, struct pixel_battery *b)
{
	struct of_phandle_args args;
	struct spmi_device *sdev;
	unsigned int subtype;
	int ret;

	ret = of_parse_phandle_with_fixed_args(dev->of_node, "google,qgauge",
					       1, 0, &args);
	if (ret)
		return ret == -ENOENT ? 0 : ret;

	sdev = spmi_find_device_by_of_node(args.np);
	of_node_put(args.np);
	if (!sdev)
		return -EPROBE_DEFER;
	b->regmap = dev_get_regmap(&sdev->dev, NULL);
	put_device(&sdev->dev);
	if (!b->regmap)
		return -EPROBE_DEFER;
	b->qg_base = args.args[0];

	ret = regmap_read(b->regmap, b->qg_base + QG_PERPH_SUBTYPE_REG,
			  &subtype);
	if (ret)
		return ret;
	/* The 5 A ADC has twice the 10 A one's resolution. */
	b->qg_na_per_lsb = subtype == QG_ADC_IBAT_5A ? 152588 : 305176;
	return 0;
}

static int pixel_battery_probe(struct platform_device *pdev)
{
	const struct power_supply_desc *desc = &pixel_battery_desc;
	struct power_supply_config cfg = {};
	struct pixel_battery *b;
	struct power_supply *psy;
	int ret;

	b = devm_kzalloc(&pdev->dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;

	b->vbat = devm_iio_channel_get(&pdev->dev, NULL);
	if (IS_ERR(b->vbat))
		return dev_err_probe(&pdev->dev, PTR_ERR(b->vbat),
				     "cannot get vbat_sns channel\n");

	ret = pixel_battery_get_qgauge(&pdev->dev, b);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "cannot reach the QGauge\n");
	if (b->regmap)
		desc = &pixel_battery_desc_current;

	if (device_property_read_u32(&pdev->dev, "voltage-min-microvolt",
				     &b->min_uv))
		b->min_uv = 3200000;
	if (device_property_read_u32(&pdev->dev, "voltage-max-microvolt",
				     &b->max_uv))
		b->max_uv = 4350000;

	cfg.drv_data = b;
	cfg.fwnode = dev_fwnode(&pdev->dev);

	psy = devm_power_supply_register(&pdev->dev, desc, &cfg);
	if (IS_ERR(psy))
		return dev_err_probe(&pdev->dev, PTR_ERR(psy),
				     "cannot register battery supply\n");

	return 0;
}

static const struct of_device_id pixel_battery_of_match[] = {
	{ .compatible = "google,redfin-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, pixel_battery_of_match);

static struct platform_driver pixel_battery_driver = {
	.probe = pixel_battery_probe,
	.driver = {
		.name = "pixel-battery",
		.of_match_table = pixel_battery_of_match,
	},
};
module_platform_driver(pixel_battery_driver);

MODULE_DESCRIPTION("Google Pixel PM7250B battery gauge");
MODULE_LICENSE("GPL");
