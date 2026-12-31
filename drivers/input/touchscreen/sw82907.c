// SPDX-License-Identifier: GPL-2.0-only
// Sony Xperia 1 V, LX Semicon SW82907.
#include <linux/module.h>
#include <linux/workqueue.h>
#include <linux/i2c.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/property.h>
#include <linux/interrupt.h>
#include <linux/unaligned.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <drm/drm_panel.h>

#define SLOTS 10
#define REPORT_LEN 12

struct sw {
	struct touchscreen_properties prop;
	struct drm_panel_follower follower;
	struct work_struct resume_work;
	struct i2c_client *client;
	struct input_dev *input;
	unsigned int x, y;
	bool enabled;
	unsigned int faults;
};

static int sw_read(struct sw *ts, u16 reg, void *out, size_t size)
{
	struct i2c_client *cl = ts->client;
	u8 header[] = { (reg >> 8) | (size > 4 ? 0x20 : 0), reg & 255 };
	struct i2c_msg msg[] = {
		{ .addr = cl->addr, .len = sizeof(header), .buf = header },
		{ .addr = cl->addr, .flags = I2C_M_RD, .len = size, .buf = out },
	};
	int ret = i2c_transfer(cl->adapter, msg, ARRAY_SIZE(msg));

	return ret == 2 ? 0 : ret < 0 ? ret : -EIO;
}

static int sw_word(struct sw *ts, u16 reg, u32 *word)
{
	__le32 data;
	int ret = sw_read(ts, reg, &data, sizeof(data));

	if (!ret)
		*word = le32_to_cpu(data);
	return ret;
}

/* Only volatile controller, interrupt and normal finger mode controls. */
static int sw_control(struct sw *ts, u16 reg, u32 value)
{
	u8 data[6] = { 0x40 | (reg >> 8), reg & 255 };
	int ret;

	if (!(((reg == 0xc00 || reg == 0xc01) && value == 1) ||
	      (reg == 0xc03 && (value == 4 || value == 0x301))))
		return -EINVAL;
	put_unaligned_le32(value, data + 2);
	ret = i2c_master_send(ts->client, data, sizeof(data));
	return ret == sizeof(data) ? 0 : ret < 0 ? ret : -EIO;
}

static void sw_sync(struct sw *ts)
{
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

/* Sony uses report type 0, 12 header bytes then 12 per finger. */
static irqreturn_t sw_irq(int irq, void *arg)
{
	struct sw *ts = arg;
	u8 buf[REPORT_LEN * (1 + SLOTS)];
	unsigned int count, i, used = 0;

	if (sw_read(ts, 0x600, buf, 24))
		goto fault;
	if (((get_unaligned_le32(buf + 4) >> 16) & 15) != 5 || buf[8])
		return IRQ_HANDLED;
	count = buf[9] & 31;
	if (count > SLOTS)
		goto fault;
	if (count > 1 && sw_read(ts, 0x606, buf + 24, (count - 1) * REPORT_LEN))
		goto fault;
	for (i = 0; i < count; ++i) {
		const u8 *p = buf + REPORT_LEN * (i + 1);
		u8 event = p[0] >> 4, id = p[1];
		u16 x = get_unaligned_le16(p + 2), y = get_unaligned_le16(p + 4);

		if (id >= SLOTS || (event != 1 && event != 2) || (used & BIT(id)) ||
		    x >= ts->x || y >= ts->y || (get_unaligned_le16(buf + 10) & BIT(id)))
			continue;
		used |= BIT(id);
		input_mt_slot(ts->input, id);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
	}
	ts->faults = 0;
	sw_sync(ts);
	return IRQ_HANDLED;
fault:
	sw_sync(ts);
	if (++ts->faults == 5) {
		disable_irq_nosync(irq);
		dev_err(&ts->client->dev, "paused after failed reports\n");
	}
	return IRQ_HANDLED;
}

static int sw_start(struct drm_panel_follower *f)
{
	struct sw *ts = container_of(f, struct sw, follower);
	struct device *dev = &ts->client->dev;
	u32 id, dims, state;
	int ret;

	if (ts->enabled)
		return 0;
	msleep(40);
	ret = sw_word(ts, 0, &id);
	if (ret)
		return dev_err_probe(dev, ret, "chip read failed\n");
	if (id != 0x37363031)
		return dev_err_probe(dev, -ENODEV, "ID mismatch %#x\n", id);
	ret = sw_word(ts, 0xd00, &dims);
	if (ret)
		return dev_err_probe(dev, ret, "resolution read failed\n");
	dev_dbg(dev, "7601 resolution %u x %u\n", dims & 65535, dims >> 16);
	if (!ts->input) {
		struct input_dev *in;
		u32 x = dims & 0xffff, y = dims >> 16;
		u32 width, height;

		device_property_read_u32(dev, "touchscreen-size-x", &x);
		device_property_read_u32(dev, "touchscreen-size-y", &y);
		if (!x || !y || x > U16_MAX || y > U16_MAX)
			return -ERANGE;

		in = devm_input_allocate_device(dev);
		if (!in)
			return -ENOMEM;
		in->name = "LX Semicon SW82907";
		in->id.bustype = BUS_I2C;
		input_set_abs_params(in, ABS_MT_POSITION_X, 0, x - 1, 0, 0);
		input_set_abs_params(in, ABS_MT_POSITION_Y, 0, y - 1, 0, 0);
		if (!device_property_read_u32(dev, "touchscreen-x-mm", &width) && width)
			input_abs_set_res(in, ABS_MT_POSITION_X, DIV_ROUND_CLOSEST(x, width));
		if (!device_property_read_u32(dev, "touchscreen-y-mm", &height) && height)
			input_abs_set_res(in, ABS_MT_POSITION_Y, DIV_ROUND_CLOSEST(y, height));
		touchscreen_parse_properties(in, true, &ts->prop);
		ret = input_mt_init_slots(in, SLOTS, INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
		if (ret)
			return ret;
		ret = input_register_device(in);
		if (ret)
			return ret;
		ts->input = in;
		ts->x = x;
		ts->y = y;
	}
	ret = sw_control(ts, 0xc00, 1);
	if (!ret)
		ret = sw_control(ts, 0xc01, 1);
	if (!ret)
		ret = sw_control(ts, 0xc03, 4);
	if (!ret) {
		msleep(30);
		ret = sw_control(ts, 0xc03, 0x301);
	}
	if (!ret) {
		msleep(30);
		ret = sw_word(ts, 0x601, &state);
	}
	if (ret)
		return dev_err_probe(dev, ret, "finger mode failed\n");
	dev_dbg(dev, "normal finger mode, status %#x\n", state);
	ts->enabled = true;
	ts->faults = 0;
	enable_irq(ts->client->irq);
	return 0;
}

/* Initial identification and input registration stay synchronous.
 * On wake the existing input device resumes in parallel with DPU scanout.
 */
static void sw_resume_work(struct work_struct *work)
{
	struct sw *ts = container_of(work, struct sw, resume_work);
	int ret = sw_start(&ts->follower);

	if (ret)
		dev_err(&ts->client->dev, "resume failed %d\n", ret);
}

static int sw_enable(struct drm_panel_follower *f)
{
	struct sw *ts = container_of(f, struct sw, follower);

	if (!ts->input)
		return sw_start(f);
	schedule_work(&ts->resume_work);
	return 0;
}

static int sw_stop(struct drm_panel_follower *f)
{
	struct sw *ts = container_of(f, struct sw, follower);

	cancel_work_sync(&ts->resume_work);
	if (ts->enabled) {
		disable_irq(ts->client->irq);
		if (ts->faults >= 5)
			enable_irq(ts->client->irq);
		sw_sync(ts);
		ts->enabled = false;
	}
	return 0;
}

static const struct drm_panel_follower_funcs ops = {
	.panel_enabled = sw_enable,
	.panel_disabling = sw_stop,
};

static int sw_probe(struct i2c_client *cl)
{
	struct sw *ts;
	int ret;

	if (!cl->irq || !i2c_check_functionality(cl->adapter, I2C_FUNC_I2C))
		return -ENODEV;
	ts = devm_kzalloc(&cl->dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	INIT_WORK(&ts->resume_work, sw_resume_work);
	ts->client = cl;
	ts->follower.funcs = &ops;
	ret = devm_request_threaded_irq(&cl->dev, cl->irq, NULL, sw_irq,
				       IRQF_ONESHOT | IRQF_NO_AUTOEN | IRQF_TRIGGER_FALLING,
				       "sw82907", ts);
	if (ret)
		return ret;
	i2c_set_clientdata(cl, ts);
	return drm_panel_add_follower(&cl->dev, &ts->follower);
}

static void sw_remove(struct i2c_client *cl)
{
	struct sw *ts = i2c_get_clientdata(cl);

	drm_panel_remove_follower(&ts->follower);
	sw_stop(&ts->follower);
}

static const struct of_device_id sw_dt[] = {
	{ .compatible = "lxs,sw82907" },
	{ }
};
MODULE_DEVICE_TABLE(of, sw_dt);

static struct i2c_driver sw_driver = {
	.driver = {
		.name = "sw82907",
		.of_match_table = sw_dt,
	},
	.probe = sw_probe,
	.remove = sw_remove,
};
module_i2c_driver(sw_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Xperia 1 V SW82907 panel follower");
