// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus alert slider
 *
 * A magnet moves between two IST8801 hall sensors, so the difference between their
 * readings gives the position. Position is reported as ABS_MISC: 0 top, 1 middle,
 * 2 bottom. Userspace can read it at any time, not only when it changes.
 *
 * Register sequence comes from the OnePlus vendor driver.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/of_irq.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define IST8801_REG_PERSINT		0x00
#define IST8801_PERSINT_COUNT		(2 << 4)
#define IST8801_PERSINT_CLEAR		BIT(0)
#define IST8801_REG_INTSRS		0x01
#define IST8801_INTSRS_INT_ON		BIT(7)
#define IST8801_REG_LTHL		0x02
#define IST8801_REG_HTHL		0x04
#define IST8801_REG_SRST		0x07
#define IST8801_SRST_RESET		BIT(0)
#define IST8801_REG_OPF			0x08
#define IST8801_OPF_STANDBY		0x00
#define IST8801_OPF_10HZ		0x10
#define IST8801_REG_DID			0x09
#define IST8801_DID			0x81
#define IST8801_REG_ST1			0x10
#define IST8801_ST1_DRDY		BIT(0)
#define IST8801_ST1_DORZ		BIT(2)
#define IST8801_REG_IFCNTL		0x40
#define IST8801_IFCNTL_I2C_ONLY		BIT(2)
#define IST8801_REG_OSRCNTL		0x6c
#define IST8801_REG_TSTCNTL		0x76

#define SLIDER_NUM_SENSORS		2
#define SLIDER_START_MS			250
#define SLIDER_SAMPLE_MS		110
#define SLIDER_DEBOUNCE_MS		50
/* The sensor interrupts once a reading leaves this window */
#define SLIDER_THRESH_MARGIN		22
/* The positions read about 100 apart, with about 10 of noise */
#define SLIDER_DIFF_END			60
#define SLIDER_DIFF_MIDDLE		40

enum slider_position {
	SLIDER_TOP,
	SLIDER_MIDDLE,
	SLIDER_BOTTOM,
};

struct slider_sensor {
	struct regmap *regmap;
	int irq;
};

struct alert_slider {
	struct device *dev;
	struct input_dev *input;
	struct slider_sensor sensors[SLIDER_NUM_SENSORS]; /* up, down */
	struct delayed_work work;
	spinlock_t lock;
	bool masked;
	bool restart;
	bool inverted;
	int delay_ms;
	int position;
	int pending;
};

static const struct regmap_config ist8801_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
	.cache_type = REGCACHE_NONE,
};

static int ist8801_read(struct slider_sensor *sensor, s16 *val)
{
	__le16 raw;
	u8 buf[3];
	int ret;

	ret = regmap_bulk_read(sensor->regmap, IST8801_REG_ST1, buf, sizeof(buf));
	if (ret)
		return ret;

	/* A data overrun also leaves a complete, newer conversion. */
	if (!(buf[0] & (IST8801_ST1_DRDY | IST8801_ST1_DORZ)))
		return -ENODATA;

	memcpy(&raw, &buf[1], sizeof(raw));
	*val = le16_to_cpu(raw);

	return 0;
}

static int ist8801_set_window(struct slider_sensor *sensor, s16 val)
{
	u16 low = max_t(int, S16_MIN, val - SLIDER_THRESH_MARGIN);
	u16 high = min_t(int, S16_MAX, val + SLIDER_THRESH_MARGIN);
	const struct reg_sequence seq[] = {
		{ IST8801_REG_LTHL, low & 0xff },
		{ IST8801_REG_LTHL + 1, low >> 8 },
		{ IST8801_REG_HTHL, high & 0xff },
		{ IST8801_REG_HTHL + 1, high >> 8 },
		{ IST8801_REG_PERSINT, IST8801_PERSINT_COUNT | IST8801_PERSINT_CLEAR },
		{ IST8801_REG_PERSINT, IST8801_PERSINT_COUNT },
	};

	return regmap_multi_reg_write(sensor->regmap, seq, ARRAY_SIZE(seq));
}

static int ist8801_init(struct slider_sensor *sensor)
{
	unsigned int id;
	int ret;

	ret = regmap_write(sensor->regmap, IST8801_REG_SRST, IST8801_SRST_RESET);
	if (ret)
		return ret;

	msleep(20);

	ret = regmap_read(sensor->regmap, IST8801_REG_DID, &id);
	if (ret)
		return ret;
	if (id != IST8801_DID)
		return -ENODEV;

	ret = regmap_write(sensor->regmap, IST8801_REG_TSTCNTL, 0x04);
	if (ret)
		return ret;

	ret = regmap_write(sensor->regmap, IST8801_REG_OSRCNTL, 0x05);
	if (ret)
		return ret;

	ret = regmap_write(sensor->regmap, IST8801_REG_PERSINT, IST8801_PERSINT_COUNT);
	if (ret)
		return ret;

	ret = regmap_write(sensor->regmap, IST8801_REG_INTSRS, IST8801_INTSRS_INT_ON);
	if (ret)
		return ret;

	ret = regmap_set_bits(sensor->regmap, IST8801_REG_IFCNTL, IST8801_IFCNTL_I2C_ONLY);
	if (ret)
		return ret;

	return regmap_write(sensor->regmap, IST8801_REG_OPF, IST8801_OPF_10HZ);
}

/* Readings between the bands mean the slider is moving, so keep the old position */
static int slider_classify(int position, int diff)
{
	if (diff > SLIDER_DIFF_END)
		return SLIDER_TOP;
	if (diff < -SLIDER_DIFF_END)
		return SLIDER_BOTTOM;
	if (abs(diff) < SLIDER_DIFF_MIDDLE)
		return SLIDER_MIDDLE;

	return position;
}

static int slider_update(struct alert_slider *slider, bool initial)
{
	s16 val[SLIDER_NUM_SENSORS];
	int diff, next, i, ret;

	/* Do not acknowledge either interrupt until we have a fresh pair. */
	for (i = 0; i < SLIDER_NUM_SENSORS; i++) {
		ret = ist8801_read(&slider->sensors[i], &val[i]);
		if (ret)
			return ret;
	}

	/*
	 * Establish magnet polarity at probe. Keep using the signed difference
	 * so a common external field cancels even if one reading crosses zero.
	 */
	if (initial)
		slider->inverted = val[0] + val[1] < 0;
	diff = val[0] - val[1];
	next = slider_classify(slider->position, slider->inverted ? -diff : diff);
	if (next != slider->pending) {
		slider->pending = next;
		return -EINPROGRESS;
	}

	for (i = 0; i < SLIDER_NUM_SENSORS; i++) {
		ret = ist8801_set_window(&slider->sensors[i], val[i]);
		if (ret)
			return ret;
	}

	slider->position = next;
	return 0;
}

static int slider_set_mode(struct alert_slider *slider, unsigned int mode)
{
	int i, ret;

	for (i = 0; i < SLIDER_NUM_SENSORS; i++) {
		ret = regmap_write(slider->sensors[i].regmap, IST8801_REG_OPF, mode);
		if (ret)
			return ret;
	}

	return 0;
}

static void slider_enable_irqs(struct alert_slider *slider)
{
	int i;

	guard(spinlock_irqsave)(&slider->lock);
	if (!slider->masked)
		return;

	slider->masked = false;
	for (i = 0; i < SLIDER_NUM_SENSORS; i++)
		enable_irq(slider->sensors[i].irq);
}

static void slider_work(struct work_struct *work)
{
	struct alert_slider *slider = container_of(to_delayed_work(work),
						   struct alert_slider, work);
	int ret;

	if (slider->restart) {
		ret = slider_set_mode(slider, IST8801_OPF_10HZ);
		if (!ret) {
			slider->restart = false;
			slider->delay_ms = SLIDER_START_MS;
			goto requeue;
		}
	} else {
		ret = slider_update(slider, false);
		if (!ret) {
			input_report_abs(slider->input, ABS_MISC, slider->position);
			input_sync(slider->input);
			slider_enable_irqs(slider);
			return;
		}
	}

	if (ret == -EINPROGRESS) {
		/* Confirm changes with a separate 10 Hz conversion. */
		slider->delay_ms = SLIDER_SAMPLE_MS;
	} else {
		/* Keep asserted lines masked until both sensors have recovered. */
		slider->pending = slider->position;
		slider->delay_ms = clamp(slider->delay_ms * 2, SLIDER_SAMPLE_MS, 5000);
		if (ret != -ENODATA)
			dev_err_ratelimited(slider->dev, "failed to update sensors: %d\n", ret);
	}
requeue:
	mod_delayed_work(system_percpu_wq, &slider->work, msecs_to_jiffies(slider->delay_ms));
}

/* Either line may stay low until both windows have been updated over I2C. */
static irqreturn_t slider_irq(int irq, void *data)
{
	struct alert_slider *slider = data;
	int i;

	guard(spinlock_irqsave)(&slider->lock);
	if (slider->masked)
		return IRQ_HANDLED;

	slider->masked = true;
	for (i = 0; i < SLIDER_NUM_SENSORS; i++)
		disable_irq_nosync(slider->sensors[i].irq);

	slider->delay_ms = 0;
	mod_delayed_work(system_percpu_wq, &slider->work, msecs_to_jiffies(SLIDER_DEBOUNCE_MS));
	return IRQ_HANDLED;
}

static void slider_stop(struct alert_slider *slider)
{
	int i;

	for (i = 0; i < SLIDER_NUM_SENSORS; i++)
		disable_irq(slider->sensors[i].irq);

	cancel_delayed_work_sync(&slider->work);
	/* Drop the worker's mask, leaving one disable per line. */
	slider_enable_irqs(slider);
}

static int slider_resume(struct device *dev)
{
	struct alert_slider *slider = dev_get_drvdata(dev);

	/* Pass the two masked interrupts to the worker until a fresh sample. */
	slider->masked = true;
	slider->restart = true;
	slider->pending = slider->position;
	slider->delay_ms = 0;
	mod_delayed_work(system_percpu_wq, &slider->work, 0);

	return 0;
}

static int slider_suspend(struct device *dev)
{
	struct alert_slider *slider = dev_get_drvdata(dev);
	int ret;

	slider_stop(slider);
	ret = slider_set_mode(slider, IST8801_OPF_STANDBY);
	if (ret)
		slider_resume(dev);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(slider_pm_ops, slider_suspend, slider_resume);

static void ist8801_standby(void *data)
{
	struct slider_sensor *sensor = data;

	regmap_write(sensor->regmap, IST8801_REG_OPF, IST8801_OPF_STANDBY);
}

static void slider_shutdown(void *data)
{
	slider_stop(data);
}

static int slider_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct i2c_client *clients[SLIDER_NUM_SENSORS];
	struct alert_slider *slider;
	int i, ret;

	slider = devm_kzalloc(dev, sizeof(*slider), GFP_KERNEL);
	if (!slider)
		return -ENOMEM;

	slider->dev = dev;
	slider->position = SLIDER_MIDDLE;
	slider->pending = -1;
	slider->masked = true;
	spin_lock_init(&slider->lock);
	INIT_DELAYED_WORK(&slider->work, slider_work);
	i2c_set_clientdata(client, slider);

	if (device_property_present(dev, "vdd-supply")) {
		ret = devm_regulator_get_enable(dev, "vdd");
		if (ret)
			return dev_err_probe(dev, ret, "failed to enable VDD\n");
	}
	if (device_property_present(dev, "vio-supply")) {
		ret = devm_regulator_get_enable(dev, "vio");
		if (ret)
			return dev_err_probe(dev, ret, "failed to enable VIO\n");
	}

	clients[0] = client;
	clients[1] = devm_i2c_new_dummy_device(dev, client->adapter, client->addr - 1);
	if (IS_ERR(clients[1]))
		return dev_err_probe(dev, PTR_ERR(clients[1]), "failed to add second sensor\n");

	for (i = 0; i < SLIDER_NUM_SENSORS; i++) {
		slider->sensors[i].regmap = devm_regmap_init_i2c(clients[i],
				&ist8801_regmap_config);
		if (IS_ERR(slider->sensors[i].regmap))
			return PTR_ERR(slider->sensors[i].regmap);

		ret = ist8801_init(&slider->sensors[i]);
		if (ret)
			return dev_err_probe(dev, ret, "failed to set up sensor %d\n", i);

		ret = devm_add_action_or_reset(dev, ist8801_standby, &slider->sensors[i]);
		if (ret)
			return ret;
	}

	/* First samples at 10 Hz */
	msleep(SLIDER_START_MS);
	for (i = 0; i < 4; i++) {
		if (i)
			msleep(SLIDER_SAMPLE_MS);
		ret = slider_update(slider, true);
		if (ret == -ENODATA)
			slider->pending = -1;
		else if (ret != -EINPROGRESS)
			break;
	}
	if (ret)
		return dev_err_probe(dev, ret, "failed to read position\n");

	slider->input = devm_input_allocate_device(dev);
	if (!slider->input)
		return -ENOMEM;

	slider->input->name = "OnePlus Alert Slider";
	input_set_abs_params(slider->input, ABS_MISC, SLIDER_TOP, SLIDER_BOTTOM, 0, 0);
	input_abs_set_val(slider->input, ABS_MISC, slider->position);

	ret = input_register_device(slider->input);
	if (ret)
		return ret;

	for (i = 0; i < SLIDER_NUM_SENSORS; i++) {
		int irq = of_irq_get(dev->of_node, i);

		if (irq <= 0)
			return dev_err_probe(dev, irq ?: -EINVAL, "missing IRQ %d\n", i);

		slider->sensors[i].irq = irq;
		ret = devm_request_irq(dev, irq, slider_irq, IRQF_NO_AUTOEN,
				       "alert-slider", slider);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request interrupt %d\n", i);
	}

	ret = devm_add_action_or_reset(dev, slider_shutdown, slider);
	if (ret)
		return ret;

	slider_enable_irqs(slider);
	return 0;
}

static const struct of_device_id slider_of_match[] = {
	{ .compatible = "oneplus,alert-slider" },
	{ }
};
MODULE_DEVICE_TABLE(of, slider_of_match);

static struct i2c_driver slider_driver = {
	.driver = {
		.name = "oneplus-alert-slider",
		.of_match_table = slider_of_match,
		.pm = pm_sleep_ptr(&slider_pm_ops),
	},
	.probe = slider_probe,
};
module_i2c_driver(slider_driver);

MODULE_DESCRIPTION("OnePlus alert slider driver");
MODULE_LICENSE("GPL");
