// SPDX-License-Identifier: GPL-2.0-only
/*
 * Southchip SC7601 current-limiting battery load switch driver.
 *
 * The chip powers up with IBAT_LIMIT (0x01) at 0x00 (50 mA), which starves
 * the secondary battery cell during charging. Probe logs the power-on
 * registers (0x00..0x08), applies the initialisation sequence and configured
 * charge current limit, and verifies the readback. Remove and shutdown relax
 * IBAT_LIMIT to a moderate 1500 mA (0x1d).
 */
#include <linux/i2c.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/types.h>

#define SC7601_DUMP_REG_COUNT		9

#define SC7601_REG_IBAT_LIMIT		0x01
#define SC7601_REG_CONFIG_02		0x02
#define SC7601_REG_CONFIG_03		0x03
#define SC7601_REG_CTRL_04		0x04
#define SC7601_REG_PRECHG_VFC_06	0x06
#define SC7601_REG_BAT_OVP_08		0x08

/*
 * Vendor initialization constants programmed by Xiaomi MIX Flip 2 (bixi) stock
 * sc7601.ko (sc7601_probe) for the SC7601 protection/control registers 0x02
 * and 0x03; no public datasheet bit-field breakdown is published.
 */
#define SC7601_CONFIG_02_VALUE		0x0b
#define SC7601_CONFIG_03_VALUE		0x90

/* Low-power mode enable bit in REG_CTRL_04 (bit 6). */
#define SC7601_LOWPOWER_MODE_MASK	0x40

/* Pre-charge current 100 mA (bits 7:4 = 0x10) and VFC threshold 3000 mV (0x04). */
#define SC7601_PRECHG_100MA_VFC_3000MV	0x14

/* Battery OVP threshold 5500 mV: ((5500 - 4000) / 50) << 2 = 0x78. */
#define SC7601_BAT_OVP_MASK		0x7c
#define SC7601_BAT_OVP_5500MV		0x78

#define SC7601_IBAT_LIMIT_MIN_MA	50U
#define SC7601_IBAT_LIMIT_MAX_MA	3500U
#define SC7601_IBAT_LIMIT_STEP_MA	50U
/*
 * 2950 mA matches the Xiaomi MIX Flip 2 (bixi) stock mca_buckchg_jeita.ko
 * secondary-cell load-switch ceiling (0xb86 mA); stock lowers it dynamically
 * with cell temperature/voltage, which here is enforced on the companion
 * xiaomi_mca_chg and sc8541_charger drivers via dual-cell JEITA.
 */
#define SC7601_IBAT_LIMIT_DEFAULT_MA	2950U
#define SC7601_IBAT_LIMIT_SAFE_EXIT_MA	1500U

struct sc7601_data {
	struct i2c_client *client;
	u32 req_ma;
	u8 limit_val;
};

static u8 sc7601_encode_ibat_limit_ma(u32 limit_ma)
{
	u32 clamped = clamp(limit_ma, SC7601_IBAT_LIMIT_MIN_MA,
			    SC7601_IBAT_LIMIT_MAX_MA);

	return (u8)((clamped - SC7601_IBAT_LIMIT_MIN_MA) /
		    SC7601_IBAT_LIMIT_STEP_MA);
}

static u32 sc7601_decode_ibat_limit_ma(u8 raw)
{
	return (u32)raw * SC7601_IBAT_LIMIT_STEP_MA + SC7601_IBAT_LIMIT_MIN_MA;
}

static int sc7601_update_bits(struct i2c_client *client, u8 reg, u8 mask,
			      u8 val)
{
	int old;
	u8 next;

	old = i2c_smbus_read_byte_data(client, reg);
	if (old < 0)
		return old;

	next = ((u8)old & ~mask) | (val & mask);
	return i2c_smbus_write_byte_data(client, reg, next);
}

/*
 * Verify the documented writable limit/protection registers (0x01/0x04/0x06/0x08).
 * Registers 0x02/0x03 use undocumented vendor init values and may contain
 * read-only or status bits, so they are omitted from bit-exact readback checks
 * and are always reprogrammed alongside the rest in sc7601_program_config().
 */
static int sc7601_verify_config(struct sc7601_data *data, bool *match)
{
	struct i2c_client *client = data->client;
	int r01, r04, r06, r08;

	r01 = i2c_smbus_read_byte_data(client, SC7601_REG_IBAT_LIMIT);
	if (r01 < 0)
		return r01;
	r04 = i2c_smbus_read_byte_data(client, SC7601_REG_CTRL_04);
	if (r04 < 0)
		return r04;
	r06 = i2c_smbus_read_byte_data(client, SC7601_REG_PRECHG_VFC_06);
	if (r06 < 0)
		return r06;
	r08 = i2c_smbus_read_byte_data(client, SC7601_REG_BAT_OVP_08);
	if (r08 < 0)
		return r08;

	*match = ((u8)r01 == data->limit_val) &&
		 ((r04 & SC7601_LOWPOWER_MODE_MASK) ==
		  SC7601_LOWPOWER_MODE_MASK) &&
		 ((u8)r06 == SC7601_PRECHG_100MA_VFC_3000MV) &&
		 ((r08 & SC7601_BAT_OVP_MASK) == SC7601_BAT_OVP_5500MV);

	dev_dbg(&client->dev,
		"SC7601 at 0x%02x: readback ibat_limit=%u mA (0x01=0x%02x, req=%u mA), 0x04=0x%02x, 0x06=0x%02x, 0x08=0x%02x (match=%d)\n",
		client->addr, sc7601_decode_ibat_limit_ma((u8)r01), r01,
		data->req_ma, r04, r06, r08, *match);

	return 0;
}

static int sc7601_program_config(struct sc7601_data *data)
{
	struct i2c_client *client = data->client;
	bool match = false;
	int ret;

	ret = i2c_smbus_write_byte_data(client, SC7601_REG_IBAT_LIMIT,
					data->limit_val);
	if (ret < 0)
		return ret;
	ret = i2c_smbus_write_byte_data(client, SC7601_REG_CONFIG_02,
					SC7601_CONFIG_02_VALUE);
	if (ret < 0)
		return ret;
	ret = i2c_smbus_write_byte_data(client, SC7601_REG_CONFIG_03,
					SC7601_CONFIG_03_VALUE);
	if (ret < 0)
		return ret;
	ret = sc7601_update_bits(client, SC7601_REG_CTRL_04,
				 SC7601_LOWPOWER_MODE_MASK,
				 SC7601_LOWPOWER_MODE_MASK);
	if (ret < 0)
		return ret;
	ret = sc7601_update_bits(client, SC7601_REG_BAT_OVP_08,
				 SC7601_BAT_OVP_MASK, SC7601_BAT_OVP_5500MV);
	if (ret < 0)
		return ret;
	ret = i2c_smbus_write_byte_data(client, SC7601_REG_PRECHG_VFC_06,
					SC7601_PRECHG_100MA_VFC_3000MV);
	if (ret < 0)
		return ret;

	ret = sc7601_verify_config(data, &match);
	if (ret < 0)
		return ret;
	if (!match) {
		dev_err(&client->dev,
			"SC7601 at 0x%02x: protection/limit readback mismatch after programming\n",
			client->addr);
		return -EIO;
	}

	return 0;
}

static void sc7601_restore_safe_limit(struct i2c_client *client,
				      const char *reason)
{
	u8 val = sc7601_encode_ibat_limit_ma(SC7601_IBAT_LIMIT_SAFE_EXIT_MA);
	int ret;

	ret = i2c_smbus_write_byte_data(client, SC7601_REG_IBAT_LIMIT, val);
	if (ret < 0)
		dev_warn(&client->dev,
			 "SC7601 at 0x%02x: %s failed to set IBAT_LIMIT=0x%02x: %d\n",
			 client->addr, reason, val, ret);
	else
		dev_dbg(&client->dev,
			 "SC7601 at 0x%02x: %s set IBAT_LIMIT=0x%02x (%u mA)\n",
			 client->addr, reason, val,
			 sc7601_decode_ibat_limit_ma(val));
}

static int sc7601_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc7601_data *data;
	u8 raw[SC7601_DUMP_REG_COUNT];
	u32 ibat_ua, req_ma = SC7601_IBAT_LIMIT_DEFAULT_MA;
	int i, ret;

	if (!device_property_read_u32(dev, "southchip,ibat-limit-microamp",
				      &ibat_ua)) {
		if (ibat_ua % (SC7601_IBAT_LIMIT_STEP_MA * 1000U) ||
		    ibat_ua / 1000U < SC7601_IBAT_LIMIT_MIN_MA ||
		    ibat_ua / 1000U > SC7601_IBAT_LIMIT_MAX_MA)
			return dev_err_probe(dev, -EINVAL,
					     "invalid southchip,ibat-limit-microamp %u\n",
					     ibat_ua);
		req_ma = ibat_ua / 1000U;
	}

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->client = client;
	data->req_ma = req_ma;
	data->limit_val = sc7601_encode_ibat_limit_ma(req_ma);
	i2c_set_clientdata(client, data);

	for (i = 0; i < SC7601_DUMP_REG_COUNT; i++) {
		ret = i2c_smbus_read_byte_data(client, (u8)i);
		if (ret < 0)
			return ret;
		raw[i] = (u8)ret;
	}

	dev_dbg(dev,
		"SC7601 at 0x%02x: default regs 00..08: %*ph (IBAT_LIMIT=%u mA)\n",
		client->addr, SC7601_DUMP_REG_COUNT, raw,
		sc7601_decode_ibat_limit_ma(raw[1]));

	return sc7601_program_config(data);
}

static void sc7601_remove(struct i2c_client *client)
{
	sc7601_restore_safe_limit(client, "remove");
}

static void sc7601_shutdown(struct i2c_client *client)
{
	sc7601_restore_safe_limit(client, "shutdown");
}

static int sc7601_resume(struct device *dev)
{
	struct sc7601_data *data = dev_get_drvdata(dev);
	bool match = false;
	int ret;

	ret = sc7601_verify_config(data, &match);
	if (ret < 0) {
		dev_warn(dev, "SC7601 resume readback failed (%d); reprogramming\n",
			 ret);
		return sc7601_program_config(data);
	}
	if (!match) {
		dev_warn(dev, "SC7601 register state drifted across suspend; reprogramming\n");
		return sc7601_program_config(data);
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sc7601_pm_ops, NULL, sc7601_resume);

static const struct of_device_id sc7601_of_match[] = {
	{ .compatible = "southchip,sc7601" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc7601_of_match);

static const struct i2c_device_id sc7601_id_table[] = {
	{ "sc7601" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sc7601_id_table);

static struct i2c_driver sc7601_driver = {
	.driver = {
		.name = "sc7601-loadsw",
		.of_match_table = sc7601_of_match,
		.pm = pm_sleep_ptr(&sc7601_pm_ops),
	},
	.probe = sc7601_probe,
	.remove = sc7601_remove,
	.shutdown = sc7601_shutdown,
	.id_table = sc7601_id_table,
};
module_i2c_driver(sc7601_driver);

MODULE_DESCRIPTION("Southchip SC7601 current-limiting battery load switch driver");
MODULE_LICENSE("GPL");
