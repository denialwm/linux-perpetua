// SPDX-License-Identifier: GPL-2.0-only
/*
 * onsemi LC898129 autofocus and optical image stabilisation controller
 *
 * The LC898129 is a combined closed-loop autofocus and OIS controller with
 * 16-bit register addresses and 32-bit big-endian register values. It
 * shares the main camera module's power and reset with the sensor, so it
 * only answers while the sensor is powered and streaming.
 * The sensor driver takes the lens-focus device's runtime PM while it
 * streams, which powers the VCM/OIS rail and initialises this controller.
 *
 * Register map used (found by probing the controller and disassembling the
 * vendor camera HAL):
 *   0xf010  AF servo mode (7 once the firmware is running)
 *   0xf01a  AF target, command 0x0002 in the upper half, target in the lower
 *   0x8000  OIS firmware identity
 *   0x8004  OIS calibration id
 *   0xf100  OIS command/handshake register (write 0, wait 100 ms)
 *   0xf013  OIS mode (2 = movie, 3 = still)
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/iopoll.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

#define LC898129_REG_SERVO		CCI_REG32(0xf010)
#define LC898129_REG_FOCUS		CCI_REG32(0xf01a)
#define LC898129_REG_OIS_FW		CCI_REG32(0x8000)
#define LC898129_REG_OIS_CAL		CCI_REG32(0x8004)
#define LC898129_REG_OIS_CMD		CCI_REG32(0xf100)
#define LC898129_REG_OIS_MODE		CCI_REG32(0xf013)

#define LC898129_FOCUS_CMD		0x00020000
#define LC898129_FOCUS_MAX_DEFAULT	1023
#define LC898129_OIS_MODE_STILL		3

#define LC898129_READY_TIMEOUT_US	200000

static const char * const lc898129_supply_names[] = {
	"vaf", "vdd", "vio",
};

#define LC898129_NUM_SUPPLIES	ARRAY_SIZE(lc898129_supply_names)

struct lc898129 {
	struct device *dev;
	struct regmap *regmap;
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
	struct regulator *supplies[LC898129_NUM_SUPPLIES];
	u32 focus_max;
	bool focus_reversed;
	bool active;
};

static inline struct lc898129 *to_lc898129(struct v4l2_subdev *sd)
{
	return container_of(sd, struct lc898129, sd);
}

static int lc898129_move(struct lc898129 *lens, u32 val)
{
	u32 target = lens->focus_reversed ? lens->focus_max - val : val;
	u64 check = 0;
	int ret;

	ret = cci_write(lens->regmap, LC898129_REG_FOCUS,
			LC898129_FOCUS_CMD | target, NULL);
	if (ret)
		return ret;

	cci_read(lens->regmap, LC898129_REG_FOCUS, &check, NULL);
	dev_dbg(lens->dev, "focus %u target %u readback 0x%08llx\n",
		val, target, check);

	return 0;
}

static int lc898129_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct lc898129 *lens = container_of(ctrl->handler, struct lc898129,
					     ctrls);
	int ret;

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	/* Only while powered; runtime resume applies the current value. */
	if (pm_runtime_get_if_in_use(lens->dev) <= 0)
		return 0;

	ret = lc898129_move(lens, ctrl->val);
	pm_runtime_put(lens->dev);

	return ret;
}

static const struct v4l2_ctrl_ops lc898129_ctrl_ops = {
	.s_ctrl = lc898129_set_ctrl,
};

static int lc898129_supplies_on(struct lc898129 *lens)
{
	int i, ret;

	for (i = 0; i < LC898129_NUM_SUPPLIES; i++) {
		if (!lens->supplies[i])
			continue;
		ret = regulator_enable(lens->supplies[i]);
		if (ret)
			goto err;
	}

	return 0;

err:
	while (--i >= 0)
		if (lens->supplies[i])
			regulator_disable(lens->supplies[i]);
	return ret;
}

static void lc898129_supplies_off(struct lc898129 *lens)
{
	int i;

	for (i = LC898129_NUM_SUPPLIES - 1; i >= 0; i--)
		if (lens->supplies[i])
			regulator_disable(lens->supplies[i]);
}

static int lc898129_wait_ready(struct lc898129 *lens)
{
	u64 servo = 0;
	int ret, err;

	ret = read_poll_timeout(cci_read, err, !err, 5000,
				LC898129_READY_TIMEOUT_US, false,
				lens->regmap, LC898129_REG_SERVO, &servo, NULL);
	if (ret) {
		dev_err(lens->dev, "doesn't answer: %d\n", err);
		return err ? err : ret;
	}

	dev_dbg(lens->dev, "servo mode 0x%llx\n", servo);
	return 0;
}

static void lc898129_ois_init(struct lc898129 *lens)
{
	u64 fw = 0, cal = 0, mode = 0;
	int ret;

	ret = cci_read(lens->regmap, LC898129_REG_OIS_FW, &fw, NULL);
	if (ret) {
		dev_warn(lens->dev, "OIS firmware read failed: %d\n", ret);
		return;
	}

	ret = cci_read(lens->regmap, LC898129_REG_OIS_CAL, &cal, NULL);
	if (ret) {
		dev_warn(lens->dev, "OIS calibration read failed: %d\n", ret);
		return;
	}

	ret = cci_write(lens->regmap, LC898129_REG_OIS_CMD, 0, NULL);
	if (ret) {
		dev_warn(lens->dev, "OIS command write failed: %d\n", ret);
		return;
	}
	msleep(100);

	ret = cci_write(lens->regmap, LC898129_REG_OIS_MODE,
			LC898129_OIS_MODE_STILL, NULL);
	if (ret) {
		dev_warn(lens->dev, "OIS mode write failed: %d\n", ret);
		return;
	}

	ret = cci_read(lens->regmap, LC898129_REG_OIS_MODE, &mode, NULL);
	if (ret) {
		dev_warn(lens->dev, "OIS mode read failed: %d\n", ret);
		return;
	}

	dev_info(lens->dev,
		 "OIS fw 0x%08llx cal 0x%08llx mode %llu\n",
		 fw, cal, mode);
}

static int lc898129_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898129 *lens = to_lc898129(sd);
	int ret;

	if (lens->active)
		return 0;

	ret = lc898129_supplies_on(lens);
	if (ret)
		return ret;

	ret = lc898129_wait_ready(lens);
	if (ret)
		goto err_supplies;

	lc898129_ois_init(lens);

	ret = lc898129_move(lens, lens->focus->val);
	if (ret)
		goto err_supplies;

	lens->active = true;
	return 0;

err_supplies:
	lc898129_supplies_off(lens);
	return ret;
}

static int lc898129_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898129 *lens = to_lc898129(sd);

	if (!lens->active)
		return 0;

	lc898129_supplies_off(lens);
	lens->active = false;

	return 0;
}

static const struct v4l2_subdev_ops lc898129_ops = { };

static int lc898129_init_controls(struct lc898129 *lens)
{
	struct v4l2_ctrl_handler *hdl = &lens->ctrls;

	v4l2_ctrl_handler_init(hdl, 1);
	lens->focus = v4l2_ctrl_new_std(hdl, &lc898129_ctrl_ops,
					V4L2_CID_FOCUS_ABSOLUTE, 0,
					lens->focus_max, 1, 0);
	if (hdl->error) {
		int ret = hdl->error;

		v4l2_ctrl_handler_free(hdl);
		return ret;
	}
	lens->sd.ctrl_handler = hdl;

	return 0;
}

static int lc898129_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct lc898129 *lens;
	unsigned int i;
	u32 focus_max = LC898129_FOCUS_MAX_DEFAULT;
	int ret;

	lens = devm_kzalloc(dev, sizeof(*lens), GFP_KERNEL);
	if (!lens)
		return -ENOMEM;

	lens->dev = dev;
	lens->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(lens->regmap))
		return PTR_ERR(lens->regmap);

	device_property_read_u32(dev, "onnn,focus-max", &focus_max);
	if (!focus_max || focus_max > LC898129_FOCUS_MAX_DEFAULT) {
		dev_err(dev, "invalid onnn,focus-max %u\n", focus_max);
		return -EINVAL;
	}
	lens->focus_max = focus_max;
	lens->focus_reversed = device_property_read_bool(dev,
							 "onnn,focus-reversed");

	for (i = 0; i < LC898129_NUM_SUPPLIES; i++) {
		const char *name = lc898129_supply_names[i];

		lens->supplies[i] = devm_regulator_get_optional(dev, name);
		if (IS_ERR(lens->supplies[i])) {
			ret = PTR_ERR(lens->supplies[i]);
			if (ret == -ENODEV) {
				lens->supplies[i] = NULL;
				continue;
			}
			return dev_err_probe(dev, ret, "%s supply\n", name);
		}
	}

	v4l2_i2c_subdev_init(&lens->sd, client, &lc898129_ops);
	lens->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	lens->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = lc898129_init_controls(lens);
	if (ret)
		return ret;

	ret = media_entity_pads_init(&lens->sd.entity, 0, NULL);
	if (ret)
		goto err_ctrls;

	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&lens->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_disable(dev);
	media_entity_cleanup(&lens->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&lens->ctrls);
	return ret;
}

static void lc898129_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lc898129 *lens = to_lc898129(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&lens->ctrls);
	media_entity_cleanup(&sd->entity);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		lc898129_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(lc898129_pm_ops, lc898129_power_off,
				 lc898129_power_on, NULL);

static const struct of_device_id lc898129_of_match[] = {
	{ .compatible = "onnn,lc898129" },
	{ }
};
MODULE_DEVICE_TABLE(of, lc898129_of_match);

static struct i2c_driver lc898129_driver = {
	.probe = lc898129_probe,
	.remove = lc898129_remove,
	.driver = {
		.name = "lc898129",
		.of_match_table = lc898129_of_match,
		.pm = pm_ptr(&lc898129_pm_ops),
	},
};
module_i2c_driver(lc898129_driver);

MODULE_DESCRIPTION("onsemi LC898129 autofocus and OIS driver");
MODULE_LICENSE("GPL");
