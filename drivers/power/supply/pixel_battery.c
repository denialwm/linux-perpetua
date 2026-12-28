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
 *
 * When the pack EEPROM cells are present, the driver reads the battery Google
 * part number and cell type to select the R3 LSN or COS OCV profile, and
 * reports the pack model name, serial number, EEPROM cycle count and health.
 */

#include <linux/bitops.h>
#include <linux/iio/consumer.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/spmi.h>
#include <linux/string.h>

/* QG RRADC registers, offsets from the QG peripheral base (DT "reg"). */
#define QG_PERPH_SUBTYPE_REG		0x05
#define QG_ADC_IBAT_5A			0x3
#define QG_DATA_CTL2_REG		0x42
#define QG_BURST_AVG_HOLD_FOR_READ_BIT	BIT(0)
#define QG_LAST_BURST_AVG_I_DATA0_REG	0xc6

/* PM7250B QG SDAM: learned full capacity, 2-byte mAh at offset 0x68. */
#define QG_SDAM_BASE			0xb100
#define QG_SDAM_LEARNED_CAPACITY_OFFSET	0x68

#define PIXEL_BATTERY_MAX_PROPS		26
#define PIXEL_BATTERY_GPN_LEN		10
#define PIXEL_BATTERY_MINF_LEN		32
#define PIXEL_BATTERY_CNTB_BINS		8
#define PIXEL_BATTERY_CELL_COS		2
/*
 * An OCV lookup follows the terminal voltage, so load and charging steps on an
 * aged pack make it jump several points. Move the reported capacity by at most
 * one point per ten seconds, and at most three points after a long gap.
 */
#define PIXEL_BATTERY_CAP_STEP_MS	10000
#define PIXEL_BATTERY_CAP_MAX_STEPS	3

struct pixel_battery {
	struct iio_channel *vbat;
	struct iio_channel *temp;
	struct regmap *regmap;
	struct power_supply_battery_info *batinfo;
	struct power_supply_battery_info sel_info;
	struct power_supply_battery_info *info;
	struct power_supply_desc desc;
	enum power_supply_property props[PIXEL_BATTERY_MAX_PROPS];
	int nprops;
	u32 qg_base;
	u32 qg_na_per_lsb;
	int learned_capacity_uah;
	int charge_full_uah;
	u32 min_uv;
	u32 max_uv;
	bool have_eeprom;
	u8 gpn[PIXEL_BATTERY_GPN_LEN + 1];
	u8 cell_type;
	char model_name[PIXEL_BATTERY_GPN_LEN + 2];
	char serial[PIXEL_BATTERY_MINF_LEN + 1];
	int cycle_count;
	struct mutex cap_lock;
	int reported_cap;
	ktime_t cap_time;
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

static int pixel_battery_raw_capacity(struct pixel_battery *b, int *percent)
{
	struct power_supply_battery_info *info = b->info;
	int uv, temp_mc, temp_c = 25, cap, ret;

	ret = pixel_battery_voltage(b, &uv);
	if (ret)
		return ret;

	/*
	 * The OCV table is open-circuit voltage, while vbat_sns is the
	 * terminal voltage. Subtract the drop across the cell's internal
	 * resistance: current is negative while discharging, so this raises
	 * the voltage, and positive while charging, so it lowers it.
	 */
	if (info && info->factory_internal_resistance_uohm > 0 && b->regmap) {
		int current_ua;

		if (!pixel_battery_current(b, &current_ua))
			uv -= div_s64((s64)current_ua *
				      info->factory_internal_resistance_uohm,
				      1000000);
	}

	if (info && info->ocv_table[0]) {
		if (b->temp) {
			ret = pixel_battery_temp(b, &temp_mc);
			if (!ret)
				temp_c = temp_mc / 1000;
		}

		cap = power_supply_batinfo_ocv2cap(info, uv, temp_c);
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

static int pixel_battery_capacity(struct pixel_battery *b, int *percent)
{
	ktime_t now;
	int raw, ret, delta, cap;

	ret = pixel_battery_raw_capacity(b, &raw);
	if (ret)
		return ret;

	now = ktime_get();
	mutex_lock(&b->cap_lock);
	if (b->reported_cap < 0) {
		b->reported_cap = raw;
		b->cap_time = now;
	} else {
		s64 elapsed = ktime_ms_delta(now, b->cap_time);

		delta = raw - b->reported_cap;
		if (elapsed > 0 && delta) {
			s64 max_step = elapsed / PIXEL_BATTERY_CAP_STEP_MS;

			max_step = min_t(s64, max_step,
					 PIXEL_BATTERY_CAP_MAX_STEPS);
			if (max_step > 0) {
				int step = clamp_t(int, delta,
						   -(int)max_step,
						   (int)max_step);

				b->reported_cap += step;
				b->cap_time = now;
			}
		}
	}
	cap = b->reported_cap;
	mutex_unlock(&b->cap_lock);
	*percent = cap;
	return 0;
}

static int pixel_battery_status(int *status)
{
	struct power_supply *chg;
	union power_supply_propval val;
	int ret;

	chg = power_supply_get_by_name("pm7250b-usb");
	if (!chg) {
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}
	ret = power_supply_get_property(chg, POWER_SUPPLY_PROP_STATUS, &val);
	power_supply_put(chg);
	if (!ret)
		*status = val.intval;
	return ret;
}

static void pixel_battery_read_learned_capacity(struct pixel_battery *b)
{
	u8 data[2];
	s16 cc_mah;
	int ret;

	if (!b->regmap)
		return;

	ret = regmap_bulk_read(b->regmap,
			       QG_SDAM_BASE + QG_SDAM_LEARNED_CAPACITY_OFFSET,
			       data, sizeof(data));
	if (ret)
		return;

	cc_mah = (s16)((u16)data[0] | ((u16)data[1] << 8));
	if (cc_mah > 0 && cc_mah <= S16_MAX)
		b->learned_capacity_uah = cc_mah * 1000;
}

static int pixel_battery_charge_full(struct pixel_battery *b, int *uah)
{
	int full = b->charge_full_uah;

	if (full <= 0 && b->info)
		full = b->info->charge_full_design_uah;
	if (full <= 0)
		return -ENODATA;

	*uah = full;
	return 0;
}

static int pixel_battery_charge_now(struct pixel_battery *b, int *uah)
{
	int cap, full, ret;

	ret = pixel_battery_charge_full(b, &full);
	if (ret)
		return ret;
	ret = pixel_battery_capacity(b, &cap);
	if (ret)
		return ret;

	*uah = div_u64((u64)full * cap, 100);
	return 0;
}

static int pixel_battery_energy_full(struct pixel_battery *b, int *uwh)
{
	int full, ret;

	ret = pixel_battery_charge_full(b, &full);
	if (ret)
		return ret;
	if (!b->info || b->info->voltage_max_design_uv <= 0)
		return -ENODATA;

	*uwh = div_u64((u64)full * b->info->voltage_max_design_uv,
		       1000000);
	return 0;
}

static int pixel_battery_energy_full_design(struct pixel_battery *b,
					    int *uwh)
{
	if (!b->info || b->info->charge_full_design_uah <= 0 ||
	    b->info->voltage_max_design_uv <= 0)
		return -ENODATA;

	*uwh = div_u64((u64)b->info->charge_full_design_uah *
		       b->info->voltage_max_design_uv, 1000000);
	return 0;
}

static int pixel_battery_energy_now(struct pixel_battery *b, int *uwh)
{
	int now, uv, ret;

	ret = pixel_battery_charge_now(b, &now);
	if (ret)
		return ret;
	ret = pixel_battery_voltage(b, &uv);
	if (ret)
		return ret;
	if (uv < 0)
		uv = 0;

	*uwh = div_u64((u64)now * uv, 1000000);
	return 0;
}

static int pixel_battery_state_of_health(struct pixel_battery *b, int *percent)
{
	int design, full;

	if (!b->batinfo || b->batinfo->charge_full_design_uah <= 0)
		return -ENODATA;

	design = b->batinfo->charge_full_design_uah;
	full = b->charge_full_uah > 0 ? b->charge_full_uah : design;
	*percent = clamp_t(int, DIV_ROUND_CLOSEST(full * 100, design), 0, 100);
	return 0;
}

static int pixel_battery_capacity_level(struct pixel_battery *b, int *level)
{
	int cap, ret;

	ret = pixel_battery_capacity(b, &cap);
	if (ret)
		return ret;

	if (cap >= 95)
		*level = POWER_SUPPLY_CAPACITY_LEVEL_FULL;
	else if (cap >= 70)
		*level = POWER_SUPPLY_CAPACITY_LEVEL_HIGH;
	else if (cap >= 30)
		*level = POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
	else if (cap >= 10)
		*level = POWER_SUPPLY_CAPACITY_LEVEL_LOW;
	else
		*level = POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
	return 0;
}

static int pixel_battery_power_now(struct pixel_battery *b, int *uw)
{
	int current_ua, uv, ret;

	if (!b->regmap)
		return -ENODATA;
	ret = pixel_battery_current(b, &current_ua);
	if (ret)
		return ret;
	ret = pixel_battery_voltage(b, &uv);
	if (ret)
		return ret;

	*uw = (int)div_s64((s64)current_ua * uv, 1000000);
	return 0;
}

static int pixel_battery_time_to_full(struct pixel_battery *b, int *seconds)
{
	int status, cap, full, current_ua, ret;
	u64 remaining, value;

	*seconds = 0;
	if (!b->regmap)
		return -ENODATA;
	ret = pixel_battery_status(&status);
	if (ret)
		return ret;
	if (status != POWER_SUPPLY_STATUS_CHARGING)
		return 0;
	ret = pixel_battery_current(b, &current_ua);
	if (ret)
		return ret;
	if (current_ua <= 0)
		return 0;
	ret = pixel_battery_charge_full(b, &full);
	if (ret)
		return ret;
	ret = pixel_battery_capacity(b, &cap);
	if (ret)
		return ret;
	if (cap >= 100)
		return 0;

	remaining = full - div_u64((u64)full * cap, 100);
	value = div_u64(remaining * 3600, current_ua);
	*seconds = min_t(u64, value, INT_MAX);
	return 0;
}

static int pixel_battery_time_to_empty(struct pixel_battery *b, int *seconds)
{
	int status, now, current_ua, ret;
	u64 value;

	*seconds = 0;
	if (!b->regmap)
		return -ENODATA;
	ret = pixel_battery_status(&status);
	if (ret)
		return ret;
	if (status != POWER_SUPPLY_STATUS_DISCHARGING)
		return 0;
	ret = pixel_battery_current(b, &current_ua);
	if (ret)
		return ret;
	if (current_ua >= 0)
		return 0;
	ret = pixel_battery_charge_now(b, &now);
	if (ret)
		return ret;

	value = div_u64((u64)now * 3600, -current_ua);
	*seconds = min_t(u64, value, INT_MAX);
	return 0;
}

static int pixel_battery_get_property(struct power_supply *psy,
				      enum power_supply_property psp,
				      union power_supply_propval *val)
{
	struct pixel_battery *b = power_supply_get_drvdata(psy);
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
	case POWER_SUPPLY_PROP_HEALTH:
		if (!b->temp) {
			val->intval = POWER_SUPPLY_HEALTH_UNKNOWN;
			return 0;
		}
		ret = pixel_battery_temp(b, &temp_mc);
		if (ret)
			return ret;
		if (temp_mc < 0)
			val->intval = POWER_SUPPLY_HEALTH_COLD;
		else if (temp_mc < 10000)
			val->intval = POWER_SUPPLY_HEALTH_COOL;
		else if (temp_mc <= 45000)
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		else if (temp_mc <= 55000)
			val->intval = POWER_SUPPLY_HEALTH_WARM;
		else
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		return pixel_battery_capacity(b, &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		return pixel_battery_capacity_level(b, &val->intval);
	case POWER_SUPPLY_PROP_STATE_OF_HEALTH:
		return pixel_battery_state_of_health(b, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		return pixel_battery_charge_full(b, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		return pixel_battery_charge_now(b, &val->intval);
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		return pixel_battery_energy_full(b, &val->intval);
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		return pixel_battery_energy_full_design(b, &val->intval);
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		return pixel_battery_energy_now(b, &val->intval);
	case POWER_SUPPLY_PROP_POWER_NOW:
		return pixel_battery_power_now(b, &val->intval);
	case POWER_SUPPLY_PROP_TIME_TO_FULL_NOW:
		return pixel_battery_time_to_full(b, &val->intval);
	case POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW:
		return pixel_battery_time_to_empty(b, &val->intval);
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		if (!b->have_eeprom)
			return -ENODATA;
		val->intval = b->cycle_count;
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		if (!b->have_eeprom)
			return -ENODATA;
		val->strval = b->model_name;
		return 0;
	case POWER_SUPPLY_PROP_SERIAL_NUMBER:
		if (!b->have_eeprom)
			return -ENODATA;
		val->strval = b->serial;
		return 0;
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
		return pixel_battery_status(&val->intval);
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

static int pixel_battery_read_eeprom(struct device *dev, struct pixel_battery *b)
{
	struct nvmem_cell *cell;
	void *data;
	size_t len;
	u64 cycles = 0;
	int i, ret;
	u8 cell_type;

	cell = devm_nvmem_cell_get(dev, "gpn");
	if (IS_ERR(cell)) {
		if (PTR_ERR(cell) != -ENOENT && PTR_ERR(cell) != -ENODEV)
			dev_dbg(dev, "cannot get GPN cell: %ld\n", PTR_ERR(cell));
		return 0;
	}

	data = nvmem_cell_read(cell, &len);
	if (IS_ERR(data))
		return 0;
	if (len != PIXEL_BATTERY_GPN_LEN) {
		kfree(data);
		dev_warn(dev, "unexpected GPN length %zu\n", len);
		return 0;
	}
	memcpy(b->gpn, data, PIXEL_BATTERY_GPN_LEN);
	b->gpn[PIXEL_BATTERY_GPN_LEN] = '\0';
	kfree(data);

	ret = nvmem_cell_read_u8(dev, "cell", &cell_type);
	if (ret) {
		dev_warn(dev, "cannot read battery cell type: %d\n", ret);
		return 0;
	}
	b->cell_type = cell_type;

	cell = devm_nvmem_cell_get(dev, "minf");
	if (!IS_ERR(cell)) {
		data = nvmem_cell_read(cell, &len);
		if (!IS_ERR(data)) {
			size_t n = min_t(size_t, len, PIXEL_BATTERY_MINF_LEN);
			size_t j;

			for (j = 0; j < n; j++) {
				u8 c = ((u8 *)data)[j];

				if (c < 0x20 || c > 0x7e)
					break;
			}
			memcpy(b->serial, data, j);
			b->serial[j] = '\0';
			kfree(data);
		}
	}

	cell = devm_nvmem_cell_get(dev, "cntb");
	if (!IS_ERR(cell)) {
		data = nvmem_cell_read(cell, &len);
		if (!IS_ERR(data)) {
			u8 *cntb = data;

			for (i = 0; i < PIXEL_BATTERY_CNTB_BINS &&
				    2 * i + 1 < len; i++)
				cycles += cntb[2 * i] |
					  ((u16)cntb[2 * i + 1] << 8);
			b->cycle_count = div_u64(cycles, 100);
			kfree(data);
		}
	}

	for (i = 0; i < PIXEL_BATTERY_GPN_LEN; i++)
		if (b->gpn[i] < 0x20 || b->gpn[i] > 0x7e)
			b->gpn[i] = '?';
	memcpy(b->model_name, b->gpn, PIXEL_BATTERY_GPN_LEN);
	b->model_name[PIXEL_BATTERY_GPN_LEN] = '0' + b->cell_type % 10;
	b->model_name[PIXEL_BATTERY_GPN_LEN + 1] = '\0';

	b->have_eeprom = true;
	dev_info(dev, "battery pack: GPN %s cell %u serial %s cycle count %d\n",
		 b->gpn, b->cell_type, b->serial, b->cycle_count);
	return 0;
}

static int pixel_battery_parse_ocv(struct device *dev, struct device_node *np,
				   struct power_supply_battery_info *info)
{
	u32 temps[POWER_SUPPLY_OCV_TEMP_MAX];
	int n, i, j, ret, proplen;

	n = of_property_count_u32_elems(np, "ocv-capacity-celsius");
	if (n <= 0 || n > POWER_SUPPLY_OCV_TEMP_MAX)
		return -EINVAL;
	ret = of_property_read_u32_array(np, "ocv-capacity-celsius", temps, n);
	if (ret)
		return ret;

	for (i = 0; i < POWER_SUPPLY_OCV_TEMP_MAX; i++) {
		info->ocv_table[i] = NULL;
		info->ocv_table_size[i] = -EINVAL;
		info->ocv_temp[i] = 0;
	}
	for (i = 0; i < n; i++)
		info->ocv_temp[i] = temps[i];

	for (i = 0; i < n; i++) {
		struct power_supply_battery_ocv_table *table;
		u32 *propdata;
		char propname[32];

		snprintf(propname, sizeof(propname), "ocv-capacity-table-%d", i);
		proplen = of_property_count_u32_elems(np, propname);
		if (proplen <= 0 || proplen % 2)
			return -EINVAL;
		propdata = devm_kcalloc(dev, proplen, sizeof(*propdata),
					GFP_KERNEL);
		if (!propdata)
			return -ENOMEM;
		ret = of_property_read_u32_array(np, propname, propdata, proplen);
		if (ret)
			return ret;

		table = devm_kcalloc(dev, proplen / 2, sizeof(*table),
				     GFP_KERNEL);
		if (!table)
			return -ENOMEM;
		for (j = 0; j < proplen / 2; j++) {
			table[j].ocv = propdata[2 * j];
			table[j].capacity = propdata[2 * j + 1];
		}
		info->ocv_table[i] = table;
		info->ocv_table_size[i] = proplen / 2;
	}

	return 0;
}

static int pixel_battery_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	struct pixel_battery *b;
	struct power_supply *psy;
	struct device_node *cos_np;
	int i, ret, tables = 0;

	b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	mutex_init(&b->cap_lock);
	b->reported_cap = -1;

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

	pixel_battery_read_eeprom(dev, b);
	pixel_battery_read_learned_capacity(b);

	b->props[b->nprops++] = POWER_SUPPLY_PROP_PRESENT;
	b->props[b->nprops++] = POWER_SUPPLY_PROP_TECHNOLOGY;
	b->props[b->nprops++] = POWER_SUPPLY_PROP_STATUS;
	b->props[b->nprops++] = POWER_SUPPLY_PROP_VOLTAGE_NOW;
	if (b->regmap) {
		b->props[b->nprops++] = POWER_SUPPLY_PROP_CURRENT_NOW;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_POWER_NOW;
	}
	if (b->temp)
		b->props[b->nprops++] = POWER_SUPPLY_PROP_TEMP;
	b->props[b->nprops++] = POWER_SUPPLY_PROP_HEALTH;
	b->props[b->nprops++] = POWER_SUPPLY_PROP_CAPACITY;
	if (b->have_eeprom) {
		b->props[b->nprops++] = POWER_SUPPLY_PROP_CYCLE_COUNT;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_MODEL_NAME;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_SERIAL_NUMBER;
	}
	if (device_property_present(dev, "monitored-battery")) {
		b->props[b->nprops++] = POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_CHARGE_FULL;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_CHARGE_NOW;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_ENERGY_FULL;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_ENERGY_NOW;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_CAPACITY_LEVEL;
		b->props[b->nprops++] = POWER_SUPPLY_PROP_STATE_OF_HEALTH;
		if (b->regmap) {
			b->props[b->nprops++] = POWER_SUPPLY_PROP_TIME_TO_FULL_NOW;
			b->props[b->nprops++] = POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW;
		}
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
	b->info = b->batinfo;

	if (b->batinfo && b->have_eeprom &&
	    b->cell_type == PIXEL_BATTERY_CELL_COS) {
		cos_np = of_parse_phandle(dev->of_node, "qcom,cos-battery", 0);
		if (cos_np) {
			b->sel_info = *b->batinfo;
			ret = pixel_battery_parse_ocv(dev, cos_np, &b->sel_info);
			of_node_put(cos_np);
			if (!ret)
				b->info = &b->sel_info;
			else
				dev_warn(dev,
					 "cannot read COS profile: %d, keeping default\n",
					 ret);
		} else {
			dev_warn(dev, "COS pack without qcom,cos-battery profile\n");
		}
	}

	if (b->info) {
		tables = 0;
		for (i = 0; i < POWER_SUPPLY_OCV_TEMP_MAX; i++)
			if (b->info->ocv_table[i])
				tables++;
		b->charge_full_uah = b->info->charge_full_design_uah;
		if (b->learned_capacity_uah > 0 &&
		    b->learned_capacity_uah <= b->info->charge_full_design_uah)
			b->charge_full_uah = b->learned_capacity_uah;
		dev_info(dev,
			 "battery profile: %s %d OCV tables, %d uAh design, %d-%d uV, learned %d uAh, full %d uAh\n",
			 b->info == &b->sel_info ? "COS" : "LSN",
			 tables, b->info->charge_full_design_uah,
			 b->info->voltage_min_design_uv,
			 b->info->voltage_max_design_uv,
			 b->learned_capacity_uah, b->charge_full_uah);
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
