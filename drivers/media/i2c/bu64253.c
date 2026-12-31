// SPDX-License-Identifier: GPL-2.0
/*
 * ROHM BU64253GWZ voice-coil motor driver for camera autofocus.
 *
 * Recreated after the original patched source was lost. The hardware
 * interface was recovered by disassembling the deployed bu64253.ko
 * (7.3.3-sm7125):
 *  - V4L2_CID_FOCUS_ABSOLUTE: 0..1023, step 1, default 512
 *  - position transfer: 2-byte i2c payload, no register address:
 *      byte0 = 0xC0 | ((pos >> 8) & 0x3), byte1 = pos & 0xff
 *  - vio + vdd bulk supplies, enabled at runtime resume, position
 *    re-applied ~100us after power-up
 *  - runtime suspend parks the lens: ramp position down in steps of
 *    64 with ~1ms delay, park at 0, then disable supplies
 *
 * The 0xC0 position encoding is also present in Sony's public
 * cam_actuator_core.c; that source does not contain this board-specific
 * supply, settling, or park sequence:
 * https://github.com/sonyxperiadev/kernel-techpack-camera/blob/acad3e1b7ab2a568ee03c2c6163c5c213bec2c71/drivers/cam_sensor_module/cam_actuator/cam_actuator_core.c
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>

struct bu64253 {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct regulator_bulk_data supplies[2];
	bool powered;
	u32 pos;
};

static inline struct bu64253 *sd_to_bu64253(struct v4l2_subdev *sd)
{
	return container_of(sd, struct bu64253, sd);
}

static int bu64253_i2c_write(struct bu64253 *bu, u32 pos)
{
	struct i2c_client *client = v4l2_get_subdevdata(&bu->sd);
	u8 data[2];
	int ret;

	data[0] = 0xC0 | ((pos >> 8) & 0x3);
	data[1] = pos & 0xFF;

	ret = i2c_master_send(client, data, 2);
	if (ret < 0)
		return ret;
	if (ret != 2)
		return -EIO;

	return 0;
}

static int bu64253_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct bu64253 *bu = container_of(ctrl->handler, struct bu64253, ctrls);
	int ret;

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	/*
	 * While the supplies are off only the request can be recorded; it is
	 * programmed by bu64253_runtime_resume() before the lens is used again.
	 */
	if (!bu->powered) {
		bu->pos = ctrl->val;
		return 0;
	}

	/*
	 * Powered: the cached position must describe where the lens actually
	 * is, so it is only updated once the transfer went through. Keeping
	 * the new value after a failed write would make the driver re-program
	 * a position the actuator never reached.
	 */
	ret = bu64253_i2c_write(bu, ctrl->val);
	if (ret)
		return ret;

	bu->pos = ctrl->val;

	return 0;
}

static const struct v4l2_ctrl_ops bu64253_ctrl_ops = {
	.s_ctrl = bu64253_set_ctrl,
};

static int bu64253_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int bu64253_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put_sync(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops bu64253_int_ops = {
	.open = bu64253_open,
	.close = bu64253_close,
};

static const struct v4l2_subdev_ops bu64253_ops = {
};

static int bu64253_runtime_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct bu64253 *bu = sd_to_bu64253(sd);
	int ret;

	ret = regulator_bulk_enable(2, bu->supplies);
	if (ret)
		return ret;

	/* Power-up settling time before the first DAC write. */
	usleep_range(100, 110);

	ret = bu64253_i2c_write(bu, bu->pos);
	if (ret) {
		regulator_bulk_disable(2, bu->supplies);
		return ret;
	}

	bu->powered = true;

	return 0;
}

static int bu64253_runtime_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct bu64253 *bu = sd_to_bu64253(sd);
	u32 pos;
	int ret, ramp_ret = 0;

	if (!bu->powered)
		return 0;

	/*
	 * Ramp the lens down gently to the park position. A failed step only
	 * costs a visible jump, the park write below is what has to work, so
	 * keep the first error and report it once the lens is parked.
	 */
	for (pos = bu->pos & ~0x3Fu; pos > 0; pos -= 0x40) {
		ret = bu64253_i2c_write(bu, pos);
		if (ret && !ramp_ret)
			ramp_ret = ret;
		usleep_range(1000, 1010);
	}

	/*
	 * Park before cutting the supplies: the actuator must not be left
	 * driven. If the transfer fails the lens is in an unknown position,
	 * so keep the device powered and report the error - the next idle
	 * period retries instead of us powering off a moving lens.
	 */
	ret = bu64253_i2c_write(bu, 0);
	if (ret) {
		dev_err(dev, "failed to park the lens: %d\n", ret);
		return ret;
	}

	if (ramp_ret)
		dev_warn(dev, "lens ramp incomplete: %d\n", ramp_ret);

	ret = regulator_bulk_disable(2, bu->supplies);
	if (ret) {
		/*
		 * The supplies may still be on: leave bu->powered set so the
		 * next resume re-enables and re-programs them, and report the
		 * failure instead of pretending the device is off.
		 */
		dev_err(dev, "failed to disable supplies: %d\n", ret);
		return ret;
	}

	bu->powered = false;

	return 0;
}

static const struct dev_pm_ops bu64253_pm_ops = {
	SET_RUNTIME_PM_OPS(bu64253_runtime_suspend,
			   bu64253_runtime_resume, NULL)
};

static int bu64253_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct bu64253 *bu;
	int ret;

	bu = devm_kzalloc(dev, sizeof(*bu), GFP_KERNEL);
	if (!bu)
		return -ENOMEM;

	bu->pos = 512;
	bu->supplies[0].supply = "vio";
	bu->supplies[1].supply = "vdd";
	ret = devm_regulator_bulk_get(dev, 2, bu->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators");

	v4l2_ctrl_handler_init(&bu->ctrls, 1);
	v4l2_ctrl_new_std(&bu->ctrls, &bu64253_ctrl_ops,
			 V4L2_CID_FOCUS_ABSOLUTE, 0, 1023, 1, 512);
	bu->sd.ctrl_handler = &bu->ctrls;
	if (bu->ctrls.error) {
		ret = bu->ctrls.error;
		goto free_ctrls;
	}

	v4l2_i2c_subdev_init(&bu->sd, client, &bu64253_ops);
	bu->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	bu->sd.entity.function = MEDIA_ENT_F_LENS;
	bu->sd.internal_ops = &bu64253_int_ops;

	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&bu->sd);
	if (ret < 0)
		goto disable_pm;

	return 0;

disable_pm:
	pm_runtime_disable(dev);
free_ctrls:
	v4l2_ctrl_handler_free(&bu->ctrls);

	return ret;
}

static void bu64253_remove(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct bu64253 *bu = sd_to_bu64253(sd);
	int ret;

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(dev);

	/*
	 * pm_runtime_disable() leaves a device that was still active powered
	 * (an open subdev node, or a failed suspend), so the regulator and the
	 * parked state are dropped here. The driver is going away: warn instead
	 * of failing, there is no caller left to report to.
	 */
	if (bu->powered) {
		ret = bu64253_i2c_write(bu, 0);
		if (ret)
			dev_warn(dev, "failed to park the lens on removal: %d\n",
				 ret);

		ret = regulator_bulk_disable(2, bu->supplies);
		if (ret)
			dev_warn(dev, "failed to disable supplies on removal: %d\n",
				 ret);

		bu->powered = false;
	}

	v4l2_ctrl_handler_free(&bu->ctrls);
}

static const struct of_device_id bu64253_of_table[] = {
	{ .compatible = "rohm,bu64253gwz" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, bu64253_of_table);

static struct i2c_driver bu64253_i2c_driver = {
	.driver = {
		.name = "bu64253",
		.pm = &bu64253_pm_ops,
		.of_match_table = bu64253_of_table,
	},
	.probe = bu64253_probe,
	.remove = bu64253_remove,
};
module_i2c_driver(bu64253_i2c_driver);

MODULE_AUTHOR("Davide Ariel Rossolato");
MODULE_DESCRIPTION("ROHM BU64253GWZ VCM driver");
MODULE_LICENSE("GPL");
