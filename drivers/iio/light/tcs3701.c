// SPDX-License-Identifier: GPL-2.0-only
/*
 * AMS TCS3701 ambient light and proximity sensor driver
 */

#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define TCS3701_REG_ENABLE		0x80
#define TCS3701_REG_ATIME		0x81
#define TCS3701_REG_PTIME		0x82
#define TCS3701_REG_ID			0x92
#define TCS3701_REG_STATUS		0x93
#define TCS3701_REG_ASTATUS		0x94
#define TCS3701_REG_CDATA_L		0x95
#define TCS3701_REG_CDATA_H		0x96
#define TCS3701_REG_PDATA_L		0xa1
#define TCS3701_REG_PDATA_H		0xa2
#define TCS3701_REG_CFG1		0xaa
#define TCS3701_REG_PCFG2		0xb9
#define TCS3701_REG_PCFG5		0xbc

#define TCS3701_ENABLE_PON		BIT(0)
#define TCS3701_ENABLE_AEN		BIT(1)
#define TCS3701_ENABLE_PEN		BIT(2)

#define TCS3701_CHIP_ID			0x18

/* ATIME=0x3b -> 60 integration steps * 2.78 ms = 166.8 ms */
#define TCS3701_ATIME_VAL		0x3b
#define TCS3701_ATIME_MS		167
#define TCS3701_PTIME_VAL		0x1f
#define TCS3701_PCFG2_VAL		0x30
#define TCS3701_PCFG5_VAL		0xa7

#define TCS3701_AGAIN_MIN		1	/* 1x */
#define TCS3701_AGAIN_DEFAULT		8	/* 128x */
#define TCS3701_AGAIN_MAX		10	/* 512x */

#define TCS3701_DEFAULT_NEAR_LEVEL	200

struct tcs3701_data {
	struct regmap *regmap;
	struct mutex lock;
	u8 again;
	u32 near_level;
};

static const struct regmap_config tcs3701_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

static ssize_t tcs3701_read_near_level(struct iio_dev *indio_dev,
				       uintptr_t priv,
				       const struct iio_chan_spec *chan,
				       char *buf)
{
	struct tcs3701_data *data = iio_priv(indio_dev);

	return sysfs_emit(buf, "%u\n", data->near_level);
}

static const struct iio_chan_spec_ext_info tcs3701_prox_ext_info[] = {
	{
		.name = "nearlevel",
		.shared = IIO_SEPARATE,
		.read = tcs3701_read_near_level,
	},
	{ }
};

static const struct iio_chan_spec tcs3701_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
	},
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.ext_info = tcs3701_prox_ext_info,
	},
};

static int tcs3701_configure(struct tcs3701_data *data)
{
	int ret;

	ret = regmap_write(data->regmap, TCS3701_REG_ENABLE,
			   TCS3701_ENABLE_PON);
	if (ret)
		return ret;
	ret = regmap_write(data->regmap, TCS3701_REG_ATIME, TCS3701_ATIME_VAL);
	if (ret)
		return ret;
	ret = regmap_write(data->regmap, TCS3701_REG_PTIME, TCS3701_PTIME_VAL);
	if (ret)
		return ret;
	ret = regmap_write(data->regmap, TCS3701_REG_CFG1, data->again);
	if (ret)
		return ret;
	ret = regmap_write(data->regmap, TCS3701_REG_PCFG2, TCS3701_PCFG2_VAL);
	if (ret)
		return ret;
	ret = regmap_write(data->regmap, TCS3701_REG_PCFG5, TCS3701_PCFG5_VAL);
	if (ret)
		return ret;

	return regmap_write(data->regmap, TCS3701_REG_ENABLE,
			    TCS3701_ENABLE_PON | TCS3701_ENABLE_AEN |
			    TCS3701_ENABLE_PEN);
}

static int tcs3701_read_light(struct tcs3701_data *data, int *val)
{
	unsigned int astatus;
	__le16 raw;
	u16 clear;
	u8 actual_again, next_gain;
	u32 gain;
	int ret;

	ret = regmap_read(data->regmap, TCS3701_REG_ASTATUS, &astatus);
	if (ret)
		return ret;
	ret = regmap_bulk_read(data->regmap, TCS3701_REG_CDATA_L, &raw,
			       sizeof(raw));
	if (ret)
		return ret;

	clear = le16_to_cpu(raw);
	actual_again = astatus & 0x0f;
	if (actual_again < TCS3701_AGAIN_MIN)
		actual_again = TCS3701_AGAIN_MIN;
	else if (actual_again > TCS3701_AGAIN_MAX)
		actual_again = TCS3701_AGAIN_MAX;
	gain = 1U << (actual_again - 1);

	/* Scaled for behind-OLED attenuation (~2% cover transmittance). */
	*val = DIV_ROUND_CLOSEST_ULL((u64)clear * 40000,
				     (u64)gain * TCS3701_ATIME_MS);

	next_gain = data->again;
	if (clear < 100 && next_gain < TCS3701_AGAIN_MAX)
		next_gain++;
	else if (clear > 24000 && next_gain > TCS3701_AGAIN_MIN)
		next_gain--;

	if (next_gain != data->again) {
		if (!regmap_write(data->regmap, TCS3701_REG_CFG1, next_gain))
			data->again = next_gain;
	}

	return IIO_VAL_INT;
}

static int tcs3701_read_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int *val, int *val2, long mask)
{
	struct tcs3701_data *data = iio_priv(indio_dev);
	__le16 pdata;
	int ret;

	mutex_lock(&data->lock);
	switch (chan->type) {
	case IIO_LIGHT:
		if (mask != IIO_CHAN_INFO_PROCESSED) {
			ret = -EINVAL;
			break;
		}
		ret = tcs3701_read_light(data, val);
		break;
	case IIO_PROXIMITY:
		if (mask != IIO_CHAN_INFO_RAW) {
			ret = -EINVAL;
			break;
		}
		ret = regmap_bulk_read(data->regmap, TCS3701_REG_PDATA_L,
				       &pdata, sizeof(pdata));
		if (!ret) {
			*val = le16_to_cpu(pdata) & 0x3fff;
			ret = IIO_VAL_INT;
		}
		break;
	default:
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&data->lock);

	return ret;
}

static const struct iio_info tcs3701_info = {
	.read_raw = tcs3701_read_raw,
};

static void tcs3701_power_off(void *arg)
{
	struct tcs3701_data *data = arg;

	regmap_write(data->regmap, TCS3701_REG_ENABLE, 0);
}

static int tcs3701_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct tcs3701_data *data;
	unsigned int id;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	mutex_init(&data->lock);
	data->again = TCS3701_AGAIN_DEFAULT;
	data->near_level = TCS3701_DEFAULT_NEAR_LEVEL;
	device_property_read_u32(dev, "proximity-near-level",
				 &data->near_level);

	data->regmap = devm_regmap_init_i2c(client, &tcs3701_regmap_config);
	if (IS_ERR(data->regmap))
		return PTR_ERR(data->regmap);

	ret = regmap_read(data->regmap, TCS3701_REG_ID, &id);
	if (ret)
		return ret;
	if (id != TCS3701_CHIP_ID)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected chip id 0x%02x\n", id);

	ret = tcs3701_configure(data);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, tcs3701_power_off, data);
	if (ret)
		return ret;

	i2c_set_clientdata(client, data);

	indio_dev->name = "tcs3701";
	indio_dev->info = &tcs3701_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = tcs3701_channels;
	indio_dev->num_channels = ARRAY_SIZE(tcs3701_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static int tcs3701_suspend(struct device *dev)
{
	struct tcs3701_data *data = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&data->lock);
	ret = regmap_write(data->regmap, TCS3701_REG_ENABLE, 0);
	mutex_unlock(&data->lock);

	return ret;
}

static int tcs3701_resume(struct device *dev)
{
	struct tcs3701_data *data = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&data->lock);
	ret = tcs3701_configure(data);
	mutex_unlock(&data->lock);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(tcs3701_pm_ops, tcs3701_suspend,
				tcs3701_resume);

static const struct of_device_id tcs3701_of_match[] = {
	{ .compatible = "ams,tcs3701" },
	{ }
};
MODULE_DEVICE_TABLE(of, tcs3701_of_match);

static struct i2c_driver tcs3701_driver = {
	.driver = {
		.name = "tcs3701",
		.of_match_table = tcs3701_of_match,
		.pm = pm_sleep_ptr(&tcs3701_pm_ops),
	},
	.probe = tcs3701_probe,
};
module_i2c_driver(tcs3701_driver);

MODULE_DESCRIPTION("AMS TCS3701 ambient light and proximity sensor driver");
MODULE_LICENSE("GPL");
