// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI DRV2624 haptic driver, RTP mode with internal trigger.
 *
 * Minimal driver for the Pixel 5a LRA: reset the device, configure the
 * rated voltage/overdrive clamp from the device tree, then stream an 8-bit
 * signed amplitude into RTP_INPUT and trigger with GO. Only the stock
 * tuning properties are read; no waveform RAM is programmed.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define DRV2624_REG_ID		0x00
#define DRV2624_REG_MODE	0x07
#define DRV2624_REG_CONTROL1	0x08
#define  DRV2624_LRA		BIT(7)
#define  DRV2624_OPEN_LOOP	BIT(6)
#define  DRV2624_AUTOBRK_OK	BIT(4)
#define DRV2624_REG_GO		0x0c
#define DRV2624_REG_RTP_INPUT	0x0e
#define DRV2624_REG_RATED_VOLTAGE	0x1f
#define DRV2624_REG_OD_CLAMP	0x20
#define DRV2624_REG_LOOP_CONTROL	0x23
#define DRV2624_REG_DRIVE_TIME	0x27
#define  DRV2624_DRIVE_TIME	GENMASK(4, 0)
#define  DRV2624_MINFREQ_45HZ	BIT(7)
#define DRV2624_REG_OL_PERIOD_H	0x2e
#define DRV2624_REG_OL_PERIOD_L	0x2f

/* The open-loop period counts in units of 24.615 us */
#define DRV2624_OL_PERIOD_PS	24615000

#define DRV2624_MODE_RTP	0x00

/*
 * The LRA's resonance and drive: the drive time is half the resonant
 * period, in 0.1 ms steps above 0.5 ms; the open-loop period is the drive
 * frequency's. Left at their reset values without the properties.
 */
static void drv2624_setup_lra(struct device *dev, struct regmap *regmap)
{
	u32 freq = 0, ol_freq = 0;
	unsigned int period;
	u8 drive_time;

	device_property_read_u32(dev, "ti,lra-frequency-hz", &freq);
	device_property_read_u32(dev, "ti,ol-lra-frequency-hz", &ol_freq);
	if (freq && (freq < 45 || freq > 300))
		freq = 0;
	if (ol_freq && (ol_freq < 45 || ol_freq > 300))
		ol_freq = 0;

	if (freq) {
		drive_time = 5 * (1000 - freq) / freq;
		if (freq < 125)
			drive_time |= DRV2624_MINFREQ_45HZ;
		regmap_update_bits(regmap, DRV2624_REG_DRIVE_TIME,
				   DRV2624_DRIVE_TIME | DRV2624_MINFREQ_45HZ,
				   drive_time);
	}

	if (!ol_freq)
		ol_freq = freq;
	if (ol_freq) {
		period = DIV_ROUND_CLOSEST_ULL(1000000000000ULL,
					       (u64)DRV2624_OL_PERIOD_PS * ol_freq);
		regmap_write(regmap, DRV2624_REG_OL_PERIOD_H, (period >> 8) & 0x3);
		regmap_write(regmap, DRV2624_REG_OL_PERIOD_L, period & 0xff);
	}

	if (device_property_read_bool(dev, "ti,open-loop"))
		regmap_update_bits(regmap, DRV2624_REG_CONTROL1,
				   DRV2624_LRA | DRV2624_OPEN_LOOP |
				   DRV2624_AUTOBRK_OK,
				   DRV2624_LRA | DRV2624_OPEN_LOOP |
				   DRV2624_AUTOBRK_OK);
}

struct drv2624 {
	struct regmap *regmap;
	struct input_dev *input;
	struct work_struct play_work;
	struct delayed_work stop_work;
	u8 magnitude;
	u32 length_ms;
};

static const struct regmap_config drv2624_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

static void drv2624_stop_work(struct work_struct *work)
{
	struct drv2624 *h = container_of(to_delayed_work(work),
					 struct drv2624, stop_work);

	regmap_write(h->regmap, DRV2624_REG_GO, 0);
}

static void drv2624_play_work(struct work_struct *work)
{
	struct drv2624 *h = container_of(work, struct drv2624, play_work);
	u8 magnitude = h->magnitude;

	cancel_delayed_work_sync(&h->stop_work);

	if (!magnitude) {
		regmap_write(h->regmap, DRV2624_REG_GO, 0);
		return;
	}

	regmap_write(h->regmap, DRV2624_REG_MODE, DRV2624_MODE_RTP);
	regmap_write(h->regmap, DRV2624_REG_RTP_INPUT, magnitude);
	regmap_write(h->regmap, DRV2624_REG_GO, 1);

	if (h->length_ms)
		schedule_delayed_work(&h->stop_work,
				      msecs_to_jiffies(h->length_ms));
}

static int drv2624_play(struct input_dev *dev, void *data,
			struct ff_effect *effect)
{
	struct drv2624 *h = input_get_drvdata(dev);
	u8 strong = effect->u.rumble.strong_magnitude >> 8;
	u8 weak = effect->u.rumble.weak_magnitude >> 8;
	u32 magnitude = max(strong, weak);

	/*
	 * The input core calls this with the device event lock held, so it has
	 * to stay free of I2C traffic. Record the request and let the worker
	 * program the device.
	 *
	 * RTP_INPUT is a signed 8-bit field, 0 to 127; an unscaled u8 puts the
	 * upper half of the rumble range on the negative side, where a full
	 * strength effect turns into almost no output.
	 */
	h->magnitude = DIV_ROUND_UP(magnitude * 0x7f, 0xff);
	h->length_ms = effect->replay.length;
	schedule_work(&h->play_work);

	return 0;
}

static void drv2624_stop(void *data)
{
	struct drv2624 *h = data;

	cancel_work_sync(&h->play_work);
	cancel_delayed_work_sync(&h->stop_work);
	regmap_write(h->regmap, DRV2624_REG_GO, 0);
}

static int drv2624_probe(struct i2c_client *client)
{
	struct drv2624 *h;
	struct gpio_desc *reset;
	unsigned int val;
	u8 rated = 0x6d;
	u8 od_clamp = 0xa1;
	int ret;

	h = devm_kzalloc(&client->dev, sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	i2c_set_clientdata(client, h);

	h->regmap = devm_regmap_init_i2c(client, &drv2624_regmap_config);
	if (IS_ERR(h->regmap))
		return PTR_ERR(h->regmap);

	reset = devm_gpiod_get_optional(&client->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(reset))
		return PTR_ERR(reset);
	if (reset) {
		gpiod_set_value_cansleep(reset, 0);
		msleep(10);
		gpiod_set_value_cansleep(reset, 1);
		msleep(10);
	}

	ret = regmap_read(h->regmap, DRV2624_REG_ID, &val);
	if (ret)
		return ret;
	if ((val & 0xf0) != 0)
		dev_warn(&client->dev, "unexpected device id %#x\n", val);

	device_property_read_u8(&client->dev, "ti,rated-voltage", &rated);
	device_property_read_u8(&client->dev, "ti,odclamp-voltage", &od_clamp);
	regmap_write(h->regmap, DRV2624_REG_RATED_VOLTAGE, rated);
	regmap_write(h->regmap, DRV2624_REG_OD_CLAMP, od_clamp);
	regmap_write(h->regmap, DRV2624_REG_LOOP_CONTROL, 0x00);
	drv2624_setup_lra(&client->dev, h->regmap);
	regmap_write(h->regmap, DRV2624_REG_MODE, DRV2624_MODE_RTP);

	h->input = devm_input_allocate_device(&client->dev);
	if (!h->input)
		return -ENOMEM;
	h->input->name = "drv2624:haptics";
	h->input->id.bustype = BUS_I2C;
	input_set_drvdata(h->input, h);
	input_set_capability(h->input, EV_FF, FF_RUMBLE);

	INIT_DELAYED_WORK(&h->stop_work, drv2624_stop_work);
	INIT_WORK(&h->play_work, drv2624_play_work);
	/*
	 * Registered before the input device, so it runs after the device
	 * is gone and nothing can queue more work.
	 */
	ret = devm_add_action_or_reset(&client->dev, drv2624_stop, h);
	if (ret)
		return ret;

	ret = input_ff_create_memless(h->input, NULL, drv2624_play);
	if (ret)
		return ret;

	return input_register_device(h->input);
}

static const struct of_device_id drv2624_of_match[] = {
	{ .compatible = "ti,drv2624" },
	{ }
};
MODULE_DEVICE_TABLE(of, drv2624_of_match);

static const struct i2c_device_id drv2624_i2c_id[] = {
	{ "drv2624", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, drv2624_i2c_id);

static struct i2c_driver drv2624_driver = {
	.driver = {
		.name = "drv2624",
		.of_match_table = drv2624_of_match,
	},
	.probe = drv2624_probe,
	.id_table = drv2624_i2c_id,
};
module_i2c_driver(drv2624_driver);

MODULE_DESCRIPTION("TI DRV2624 haptic driver");
MODULE_LICENSE("GPL");
