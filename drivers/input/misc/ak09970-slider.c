// SPDX-License-Identifier: GPL-2.0-only
/*
 * Asahi Kasei AK09970 3-position alert slider driver
 *
 * A magnet moves past a single AK09970 3-axis Hall-effect sensor. Position is
 * reported via EV_ABS / ABS_SND_PROFILE:
 *   0 (SND_PROFILE_SILENT)  - top / up
 *   1 (SND_PROFILE_VIBRATE) - middle
 *   2 (SND_PROFILE_RING)    - bottom / down
 */

#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/math.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define AK09970_REG_WIA1		0x00
#define AK09970_WIA1_VAL		0x48
#define AK09970_WIA2_VAL		0xc1
#define AK09970_REG_ST1			0x17
#define AK09970_ST1_DRDY		BIT(0)
#define AK09970_REG_CNTL2		0x21
#define AK09970_CNTL2_STANDBY		0x00
#define AK09970_CNTL2_CONT_MODE		0x2a

#define AK09970_CAL_COUNT		9
#define AK09970_CAL_MIN_VAL		(-32768)
#define AK09970_CAL_MAX_VAL		32767
#define AK09970_MIN_CAL_SPAN		2000
#define AK09970_MAX_YZ_DRIFT		7000
/*
 * Poll every 500 ms until AK09970 threshold/interrupt registers (CNTL1/BOP/BRP)
 * are verified for TLMM GPIO 97 IRQ mode.
 */
#define AK09970_POLL_MS			500
#define AK09970_DEBOUNCE_SAMPLES	2
#define AK09970_POS_UNKNOWN		(-1)

struct ak09970_slider {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct delayed_work poll_work;
	s32 cal[AK09970_CAL_COUNT];
	int position;
	int pending_pos;
	unsigned int pending_count;
};

static const struct regmap_config ak09970_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x3f,
	.cache_type = REGCACHE_NONE,
};

static int ak09970_validate_cal(const s32 *cal)
{
	s32 span_up, span_down;
	int i;

	for (i = 0; i < AK09970_CAL_COUNT; i++) {
		if (cal[i] < AK09970_CAL_MIN_VAL || cal[i] > AK09970_CAL_MAX_VAL)
			return -EINVAL;
	}

	span_up = cal[0] - cal[3];
	span_down = cal[3] - cal[6];
	if (abs(span_up) < AK09970_MIN_CAL_SPAN ||
	    abs(span_down) < AK09970_MIN_CAL_SPAN)
		return -EINVAL;

	if ((span_up > 0) != (span_down > 0))
		return -EINVAL;

	return 0;
}

static int ak09970_classify(const s32 *cal, s16 x, s16 y, s16 z)
{
	s32 width_up = abs(cal[0] - cal[3]) * 6 / 10;
	s32 width_down = abs(cal[3] - cal[6]) * 6 / 10;
	s32 sign = cal[0] > cal[6] ? 1 : -1;
	s32 v = (s32)x * sign;
	s32 up = cal[0] * sign;
	s32 mid = cal[3] * sign;
	s32 down = cal[6] * sign;
	int pos;

	if (v > mid + width_up && v < up + width_up)
		pos = SND_PROFILE_SILENT;
	else if (v > down + width_down && v < up - width_up)
		pos = SND_PROFILE_VIBRATE;
	else if (v > down - width_down && v < mid - width_down)
		pos = SND_PROFILE_RING;
	else
		return AK09970_POS_UNKNOWN;

	if (abs((s32)z - cal[pos * 3 + 2]) > AK09970_MAX_YZ_DRIFT ||
	    abs((s32)y - cal[pos * 3 + 1]) > AK09970_MAX_YZ_DRIFT)
		return AK09970_POS_UNKNOWN;

	return pos;
}

static int ak09970_read_sample(struct ak09970_slider *slider,
			       s16 *x, s16 *y, s16 *z)
{
	u8 buf[7];
	int ret;

	ret = regmap_bulk_read(slider->regmap, AK09970_REG_ST1, buf, sizeof(buf));
	if (ret)
		return ret;

	if (!(buf[0] & AK09970_ST1_DRDY))
		return -EAGAIN;

	*z = (s16)get_unaligned_be16(&buf[1]);
	*y = (s16)get_unaligned_be16(&buf[3]);
	*x = (s16)get_unaligned_be16(&buf[5]);

	return 0;
}

static void ak09970_poll_work(struct work_struct *work)
{
	struct ak09970_slider *slider = container_of(to_delayed_work(work),
						     struct ak09970_slider,
						     poll_work);
	s16 x, y, z;
	int pos, ret;

	ret = ak09970_read_sample(slider, &x, &y, &z);
	if (ret == -EAGAIN)
		goto reschedule;
	if (ret) {
		dev_err_ratelimited(slider->dev, "failed to read sample: %d\n", ret);
		goto reschedule;
	}

	pos = ak09970_classify(slider->cal, x, y, z);
	if (pos == AK09970_POS_UNKNOWN) {
		slider->pending_pos = AK09970_POS_UNKNOWN;
		slider->pending_count = 0;
	} else if (pos == slider->pending_pos) {
		slider->pending_count++;
		if (slider->pending_count >= AK09970_DEBOUNCE_SAMPLES &&
		    pos != slider->position) {
			slider->position = pos;
			input_report_abs(slider->input, ABS_SND_PROFILE, pos);
			input_sync(slider->input);
		}
	} else {
		slider->pending_pos = pos;
		slider->pending_count = 1;
	}

reschedule:
	schedule_delayed_work(&slider->poll_work, msecs_to_jiffies(AK09970_POLL_MS));
}

static void ak09970_standby(void *data)
{
	struct ak09970_slider *slider = data;

	cancel_delayed_work_sync(&slider->poll_work);
	regmap_write(slider->regmap, AK09970_REG_CNTL2, AK09970_CNTL2_STANDBY);
}

static int ak09970_suspend(struct device *dev)
{
	struct ak09970_slider *slider = dev_get_drvdata(dev);

	/* Keep vcc-supply enabled to avoid back-powering through I2C pull-ups. */
	cancel_delayed_work_sync(&slider->poll_work);

	return regmap_write(slider->regmap, AK09970_REG_CNTL2,
			    AK09970_CNTL2_STANDBY);
}

static int ak09970_resume(struct device *dev)
{
	struct ak09970_slider *slider = dev_get_drvdata(dev);
	int ret;

	ret = regmap_write(slider->regmap, AK09970_REG_CNTL2,
			   AK09970_CNTL2_CONT_MODE);
	if (ret)
		return ret;

	schedule_delayed_work(&slider->poll_work, msecs_to_jiffies(AK09970_POLL_MS));

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ak09970_pm_ops, ak09970_suspend, ak09970_resume);

static int ak09970_parse_calibration(struct ak09970_slider *slider)
{
	u32 raw[AK09970_CAL_COUNT];
	int i, ret;

	ret = device_property_read_u32_array(slider->dev, "oneplus,calibration",
					     raw, AK09970_CAL_COUNT);
	if (ret)
		return ret;

	for (i = 0; i < AK09970_CAL_COUNT; i++)
		slider->cal[i] = (s32)raw[i];

	return ak09970_validate_cal(slider->cal);
}

static int ak09970_init_chip(struct ak09970_slider *slider)
{
	u8 id[2];
	int ret;

	ret = regmap_bulk_read(slider->regmap, AK09970_REG_WIA1, id, sizeof(id));
	if (ret)
		return ret;

	if (id[0] != AK09970_WIA1_VAL || id[1] != AK09970_WIA2_VAL)
		return dev_err_probe(slider->dev, -ENODEV,
				     "unexpected chip ID: %02x%02x\n",
				     id[0], id[1]);

	return regmap_write(slider->regmap, AK09970_REG_CNTL2,
			    AK09970_CNTL2_CONT_MODE);
}

static int ak09970_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ak09970_slider *slider;
	int ret;

	slider = devm_kzalloc(dev, sizeof(*slider), GFP_KERNEL);
	if (!slider)
		return -ENOMEM;

	slider->dev = dev;
	slider->position = AK09970_POS_UNKNOWN;
	slider->pending_pos = AK09970_POS_UNKNOWN;
	INIT_DELAYED_WORK(&slider->poll_work, ak09970_poll_work);
	i2c_set_clientdata(client, slider);

	ret = ak09970_parse_calibration(slider);
	if (ret)
		return dev_err_probe(dev, ret, "invalid calibration data\n");

	ret = devm_regulator_get_enable(dev, "vcc");
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable vcc supply\n");

	slider->regmap = devm_regmap_init_i2c(client, &ak09970_regmap_config);
	if (IS_ERR(slider->regmap))
		return PTR_ERR(slider->regmap);

	ret = ak09970_init_chip(slider);
	if (ret)
		return ret;

	slider->input = devm_input_allocate_device(dev);
	if (!slider->input)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, ak09970_standby, slider);
	if (ret)
		return ret;

	/* Read the initial position before registering so userspace sees it immediately. */
	{
		s16 x, y, z;
		int pos;

		if (!ak09970_read_sample(slider, &x, &y, &z)) {
			pos = ak09970_classify(slider->cal, x, y, z);
			if (pos != AK09970_POS_UNKNOWN) {
				slider->position = pos;
				slider->pending_pos = pos;
				slider->pending_count = AK09970_DEBOUNCE_SAMPLES;
			}
		}
	}

	slider->input->name = "OnePlus Alert Slider";
	input_set_abs_params(slider->input, ABS_SND_PROFILE,
			     SND_PROFILE_SILENT, SND_PROFILE_RING, 0, 0);
	if (slider->position != AK09970_POS_UNKNOWN)
		input_abs_set_val(slider->input, ABS_SND_PROFILE, slider->position);

	ret = input_register_device(slider->input);
	if (ret)
		return ret;

	schedule_delayed_work(&slider->poll_work, msecs_to_jiffies(AK09970_POLL_MS));

	return 0;
}

static const struct of_device_id ak09970_of_match[] = {
	{ .compatible = "asahi-kasei,ak09970-slider" },
	{ }
};
MODULE_DEVICE_TABLE(of, ak09970_of_match);

static struct i2c_driver ak09970_driver = {
	.driver = {
		.name = "ak09970-slider",
		.of_match_table = ak09970_of_match,
		.pm = pm_sleep_ptr(&ak09970_pm_ops),
	},
	.probe = ak09970_probe,
};
module_i2c_driver(ak09970_driver);

MODULE_DESCRIPTION("Asahi Kasei AK09970 3-position alert slider driver");
MODULE_LICENSE("GPL");
