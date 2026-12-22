// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Pixel 5 (redfin) battery gauge.
 *
 * Reads the PM7250B VADC vbat_sns and bat_therm channels. When the node
 * names a simple-battery profile with monitored-battery, the capacity
 * comes from the profile's temperature dependent OCV tables; otherwise
 * it follows a linear OCV window between the two voltage properties.
 * Status is inherited from the PM7250B charger when it is present.
 *
 * With google,qgauge, battery current is read from the QG burst-average
 * registers. The QG current sign is inverted to the power supply class
 * convention: positive while charging, negative while discharging.
 */

#include <linux/bitops.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/minmax.h>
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

#define PIXEL_BATTERY_MAX_PROPS		12

struct pixel_battery {
	struct iio_channel *vbat;
	struct iio_channel *temp;
	struct regmap *regmap;
	struct power_supply_battery_info *batinfo;
	struct power_supply_desc desc;
	enum power_supply_property props[PIXEL_BATTERY_MAX_PROPS];
	int nprops;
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

static int pixel_battery_temp(struct pixel_battery *b, int *temp_mc)
{
	return iio_read_channel_processed(b->temp, temp_mc);
}

static int pixel_battery_capacity(struct pixel_battery *b, int *percent)
{
	int uv, temp_mc, temp_c = 25, cap, ret;

	ret = pixel_battery_voltage(b, &uv);
	if (ret)
		return ret;

	if (b->batinfo && b->batinfo->ocv_table[0]) {
		if (b->temp) {
			ret = pixel_battery_temp(b, &temp_mc);
			if (!ret)
				temp_c = temp_mc / 1000;
		}

		cap = power_supply_batinfo_ocv2cap(b->batinfo, uv, temp_c);
		if (cap >= 0) {
			*percent = clamp(cap, 0, 100);
			return 0;
		}
	}

	if (uv <= (int)b->min_uv)
		*percent = 0;
	else if (uv >= (int)b->max_uv)
		*percent = 100;
	else
		*percent = (uv - b->min_uv) * 100 /
			   (b->max_uv - b->min_uv);
	return 0;
}

static int pixel_battery_get_property(struct power_supply *psy,
				      enum power_supply_property psp,
				      union power_supply_propval *val)
{
	struct pixel_battery *b = power_supply_get_drvdata(psy);
	struct power_supply *chg;
	int temp_mc, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		if (b->batinfo &&
		    b->batinfo->technology != POWER_SUPPLY_TECHNOLOGY_UNKNOWN)
			val->intval = b->batinfo->technology;
		else
			val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = pixel_battery_voltage(b, &val->intval);
		return ret;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!b->regmap)
			return -ENODATA;
		return pixel_battery_current(b, &val->intval);
	case POWER_SUPPLY_PROP_TEMP:
		if (!b->temp)
			return -ENODATA;
		ret = pixel_battery_temp(b, &temp_mc);
		if (ret)
			return ret;
		/* power supply class reports temperature in tenths of C */
		val->intval = temp_mc / 100;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		return pixel_battery_capacity(b, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (!b->batinfo || b->batinfo->charge_full_design_uah < 0)
			return -ENODATA;
		val->intval = b->batinfo->charge_full_design_uah;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		if (!b->batinfo || b->batinfo->voltage_max_design_uv < 0)
			return -ENODATA;
		val->intval = b->batinfo->voltage_max_design_uv;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		if (!b->batinfo || b->batinfo->voltage_min_design_uv < 0)
			return -ENODATA;
		val->intval = b->batinfo->voltage_min_design_uv;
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
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	struct pixel_battery *b;
	struct power_supply *psy;
	int ret;

	b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;

	if (device_property_present(dev, "io-channel-names"))
		b->vbat = devm_iio_channel_get(dev, "vbat");
	else
		b->vbat = devm_iio_channel_get(dev, NULL);
	if (IS_ERR(b->vbat))
		return dev_err_probe(dev, PTR_ERR(b->vbat),
				     "cannot get vbat_sns channel\n");

	if (device_property_match_string(dev, "io-channel-names",
					 "batt-therm") >= 0) {
		b->temp = devm_iio_channel_get(dev, "batt-therm");
		if (IS_ERR(b->temp))
			return dev_err_probe(dev, PTR_ERR(b->temp),
					     "cannot get batt-therm channel\n");
	}

	ret = pixel_battery_get_qgauge(dev, b);
	if (ret)
		return dev_err_probe(dev, ret, "cannot reach the QGauge\n");

	if (device_property_read_u32(dev, "voltage-min-microvolt", &b->min_uv))
		b->min_uv = 3200000;
	if (device_property_read_u32(dev, "voltage-max-microvolt", &b->max_uv))
		b->max_uv = 4350000;

	b->props[b->nprops++] = POWER_SUPPLY_PROP_PRESENT;
	b->props[b->nprops++] = POWER_SUPPLY_PROP_TECHNOLOGY;
	b->props[b->nprops++] = POWER_SUPPLY_PROP_STATUS;
	b->props[b->nprops++] = POWER_SUPPLY_PROP_VOLTAGE_NOW;
	if (b->regmap)
		b->props[b->nprops++] = POWER_SUPPLY_PROP_CURRENT_NOW;
	if (b->temp)
		b->props[b->nprops++] = POWER_SUPPLY_PROP_TEMP;
	b->props[b->nprops++] = POWER_SUPPLY_PROP_CAPACITY;
	if (device_property_present(dev, "monitored-battery")) {
		b->props[b->nprops++] = POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN;
	}

	b->desc.name = "battery";
	b->desc.type = POWER_SUPPLY_TYPE_BATTERY;
	b->desc.properties = b->props;
	b->desc.num_properties = b->nprops;
	b->desc.get_property = pixel_battery_get_property;
	b->desc.external_power_changed = power_supply_changed;

	cfg.drv_data = b;
	cfg.fwnode = dev_fwnode(dev);

	psy = devm_power_supply_register(dev, &b->desc, &cfg);
	if (IS_ERR(psy))
		return dev_err_probe(dev, PTR_ERR(psy),
				     "cannot register battery supply\n");

	b->batinfo = psy->battery_info;
	if (device_property_present(dev, "monitored-battery") && !b->batinfo)
		return dev_err_probe(dev, -EINVAL, "cannot read battery data\n");
	if (b->batinfo) {
		int i, tables = 0;

		for (i = 0; i < POWER_SUPPLY_OCV_TEMP_MAX; i++)
			if (b->batinfo->ocv_table[i])
				tables++;
		dev_info(dev,
			 "battery profile: %d OCV tables, %d uAh design, %d-%d uV\n",
			 tables, b->batinfo->charge_full_design_uah,
			 b->batinfo->voltage_min_design_uv,
			 b->batinfo->voltage_max_design_uv);
	}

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
