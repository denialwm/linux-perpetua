// SPDX-License-Identifier: GPL-2.0
/*
 * OnePlus 9 Pro Sunny IMX766 focus assembly.
 *
 * Module identification follows OnePlusOSS cam_sensor_diff_af_support().
 * LC898229 register protocol based on omnipha/linux-qualcomm-sm8350
 * f6725722edd0. The second option is an AK7375C with a 10-bit interface
 * and a different startup sequence from the 12-bit AK7375.
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

#define MODULE_VCM_ID		CCI_REG8(0x000a)
#define MODULE_DRIVER_ID	CCI_REG8(0x000c)

#define LC_CHIP_ID		CCI_REG8(0xf0)
#define LC_MODE			CCI_REG8(0xe0)
#define LC_STATUS		CCI_REG8(0xb3)
#define LC_FOCUS		CCI_REG16(0x84)
#define AK_MODE			CCI_REG8(0x02)
#define AK_FOCUS		CCI_REG16(0x00)
#define AK_STANDBY		0x40

struct uw_vcm {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler controls;
	struct regulator_bulk_data supplies[2];
	struct regmap *module;
	struct regmap *lc;
	struct regmap *ak;
	struct regmap *motor;
	struct regmap *restore;
	u16 position;
	bool active;
};

static inline struct uw_vcm *uw_from_dev(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);

	return container_of(sd, struct uw_vcm, sd);
}

/*
 * Both variants have the same sensor revision on production units.
 * Do not scan the bus, read calibration or try one actuator after the
 * other. A module with unknown IDs must still work as a fixed lens.
 */
static int uw_identify(struct uw_vcm *vcm)
{
	u64 model, driver, id;
	int ret;

	vcm->motor = NULL;
	ret = cci_read(vcm->module, MODULE_VCM_ID, &model, NULL);
	if (ret)
		return ret;
	ret = cci_read(vcm->module, MODULE_DRIVER_ID, &driver, NULL);
	if (ret)
		return ret;

	if (model == 0xe6 && driver == 0x00) {
		ret = cci_read(vcm->lc, LC_CHIP_ID, &id, NULL);
		if (ret)
			return ret;
		if (id != 0xa5)
			return -ENODEV;
		vcm->motor = vcm->lc;
	} else if (model == 0xe9 && driver == 0x01) {
		vcm->motor = vcm->ak;
	} else {
		return -ENODEV;
	}

	return 0;
}

static int uw_standby(struct uw_vcm *vcm)
{
	if (vcm->motor == vcm->lc)
		return cci_write(vcm->lc, LC_MODE, 0, NULL);

	return cci_write(vcm->ak, AK_MODE, AK_STANDBY, NULL);
}

static int uw_start(struct uw_vcm *vcm)
{
	u64 status;
	int err, ret;

	if (vcm->motor == vcm->lc) {
		ret = cci_write(vcm->lc, LC_MODE, 1, NULL);
		if (ret)
			return ret;

		/* The servo loads its own factory calibration. */
		ret = read_poll_timeout(cci_read, err, err || !status,
					2000, 500000, true, vcm->lc,
					LC_STATUS, &status, NULL);
		return ret ?: err;
	}

	/* F.23's AK7375C preloads the two bytes separately before wake. */
	ret = cci_write(vcm->ak, CCI_REG8(0x00), 0xaa, NULL);
	if (ret)
		return ret;
	usleep_range(1000, 1500);
	ret = cci_write(vcm->ak, CCI_REG8(0x01), 0xbb, NULL);
	if (ret)
		return ret;
	usleep_range(1000, 1500);
	ret = cci_write(vcm->ak, AK_MODE, 0, NULL);
	usleep_range(1000, 1500);

	return ret;
}

static int uw_focus(struct uw_vcm *vcm, u16 position)
{
	int ret;

	if (!vcm->motor)
		return -ENODEV;
	if (!vcm->active) {
		ret = uw_start(vcm);
		if (ret)
			goto standby;
	}

	if (vcm->motor == vcm->lc)
		ret = cci_write(vcm->lc, LC_FOCUS, position, NULL);
	else
		ret = cci_write(vcm->ak, AK_FOCUS, position << 6, NULL);
	if (ret)
		goto standby;

	vcm->position = position;
	vcm->active = true;
	return 0;

standby:
	uw_standby(vcm);
	vcm->active = false;
	return ret;
}

static int uw_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct uw_vcm *vcm = container_of(ctrl->handler, struct uw_vcm, controls);
	struct device *dev = vcm->sd.dev;
	int ret;

	ret = pm_runtime_get_if_in_use(dev);
	if (ret <= 0)
		return ret ?: -EAGAIN;

	ret = uw_focus(vcm, ctrl->val);
	pm_runtime_put(dev);

	return ret;
}

static const struct v4l2_ctrl_ops uw_ctrl_ops = {
	.s_ctrl = uw_set_ctrl,
};

static int uw_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int uw_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put_sync(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops uw_internal_ops = {
	.open = uw_open,
	.close = uw_close,
};

static const struct v4l2_subdev_ops uw_ops = { };

static int uw_resume(struct device *dev)
{
	struct uw_vcm *vcm = uw_from_dev(dev);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(vcm->supplies), vcm->supplies);
	if (ret)
		return ret;

	/* A metadata-only open must never move the lens. */
	usleep_range(10000, 11000);
	ret = uw_identify(vcm);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(vcm->supplies), vcm->supplies);
		dev_warn_ratelimited(dev, "focus unavailable (%d)\n", ret);
	}

	return ret;
}

static int uw_suspend(struct device *dev)
{
	struct uw_vcm *vcm = uw_from_dev(dev);
	int ret;

	if (vcm->active) {
		if (uw_standby(vcm))
			dev_warn_ratelimited(dev, "standby failed\n");
		vcm->active = false;
		usleep_range(1000, 1500);
	}
	ret = regulator_bulk_disable(ARRAY_SIZE(vcm->supplies), vcm->supplies);
	if (!ret)
		vcm->motor = NULL;
	return ret;
}

static int uw_sleep(struct device *dev)
{
	struct uw_vcm *vcm = uw_from_dev(dev);

	/* A new open must not replay a previous user's focus setting. */
	vcm->restore = vcm->active ? vcm->motor : NULL;
	return pm_runtime_force_suspend(dev);
}

static int uw_wake(struct device *dev)
{
	struct uw_vcm *vcm = uw_from_dev(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (!ret && vcm->restore && vcm->motor == vcm->restore)
		ret = uw_focus(vcm, vcm->position);
	vcm->restore = NULL;

	return ret;
}

static struct regmap *uw_motor_map(struct i2c_client *client, u16 addr)
{
	struct i2c_client *motor;

	motor = devm_i2c_new_dummy_device(&client->dev, client->adapter, addr);
	if (IS_ERR(motor))
		return ERR_CAST(motor);

	return devm_cci_regmap_init_i2c(motor, 8);
}

static int uw_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_ctrl *focus;
	struct uw_vcm *vcm;
	u32 addr[3];
	int ret;

	ret = device_property_read_u32_array(dev, "reg", addr, ARRAY_SIZE(addr));
	if (ret || addr[0] != 0x51 || addr[1] != 0x72 || addr[2] != 0x74)
		return dev_err_probe(dev, -EINVAL, "invalid module addresses\n");

	vcm = devm_kzalloc(dev, sizeof(*vcm), GFP_KERNEL);
	if (!vcm)
		return -ENOMEM;

	vcm->supplies[0].supply = "vio";
	vcm->supplies[1].supply = "vdd";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(vcm->supplies), vcm->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	vcm->module = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(vcm->module))
		return PTR_ERR(vcm->module);
	vcm->lc = uw_motor_map(client, addr[1]);
	if (IS_ERR(vcm->lc))
		return PTR_ERR(vcm->lc);
	vcm->ak = uw_motor_map(client, addr[2]);
	if (IS_ERR(vcm->ak))
		return PTR_ERR(vcm->ak);

	v4l2_i2c_subdev_init(&vcm->sd, client, &uw_ops);
	vcm->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	vcm->sd.internal_ops = &uw_internal_ops;
	vcm->sd.entity.function = MEDIA_ENT_F_LENS;

	v4l2_ctrl_handler_init(&vcm->controls, 1);
	focus = v4l2_ctrl_new_std(&vcm->controls, &uw_ctrl_ops,
				  V4L2_CID_FOCUS_ABSOLUTE, 0, 1023, 1, 0);
	if (vcm->controls.error) {
		ret = vcm->controls.error;
		goto free_ctrls;
	}
	/* The previous setting is lost when the rails are switched off. */
	focus->flags |= V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	vcm->sd.ctrl_handler = &vcm->controls;

	ret = media_entity_pads_init(&vcm->sd.entity, 0, NULL);
	if (ret)
		goto free_ctrls;

	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);
	ret = v4l2_async_register_subdev(&vcm->sd);
	if (!ret)
		return 0;

	pm_runtime_disable(dev);
	media_entity_cleanup(&vcm->sd.entity);
free_ctrls:
	v4l2_ctrl_handler_free(&vcm->controls);
	return ret;
}

static void uw_remove(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct uw_vcm *vcm = uw_from_dev(dev);

	v4l2_async_unregister_subdev(&vcm->sd);
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		uw_suspend(dev);
	pm_runtime_set_suspended(dev);
	media_entity_cleanup(&vcm->sd.entity);
	v4l2_ctrl_handler_free(&vcm->controls);
}

static const struct dev_pm_ops uw_pm = {
	RUNTIME_PM_OPS(uw_suspend, uw_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(uw_sleep, uw_wake)
};

static const struct of_device_id uw_match[] = {
	{ .compatible = "oneplus,lemonadep-uw-vcm" },
	{ }
};
MODULE_DEVICE_TABLE(of, uw_match);

static struct i2c_driver uw_driver = {
	.driver = {
		.name = "lemonadep-uw-vcm",
		.of_match_table = uw_match,
		.pm = pm_ptr(&uw_pm),
	},
	.probe = uw_probe,
	.remove = uw_remove,
};
module_i2c_driver(uw_driver);

MODULE_DESCRIPTION("OnePlus 9 Pro IMX766 focus assembly");
MODULE_LICENSE("GPL");
