// SPDX-License-Identifier: GPL-2.0-only
/*
 * onsemi LC898129 camera lens controller: the focus voice coil.
 *
 * The LC898129 runs its own program from internal flash and drives a
 * module's focus coil and its stabilisation actuators. This driver only
 * sets the focus: it writes the 10-bit lens target and switches the
 * coils' supply, and never touches the program, the stabilisation or the
 * calibration the module keeps in the chip.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>

/* Program version: module maker in the top half, release in the low byte */
#define LC898129_VERSION	CCI_REG32(0x8000)
/* Focus target, 0 to 1023 */
#define LC898129_AF_TARGET	CCI_REG32(0xf01a)

#define LC898129_MAX_FOCUS_POS	1023
/* Time for the coil supply to come up before the lens can move */
#define LC898129_VAF_DELAY_US	5000

struct lc898129 {
	struct v4l2_subdev sd;
	struct device *dev;
	struct regmap *regmap;
	struct regulator_bulk_data supplies[2];
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
};

static inline struct lc898129 *to_lc898129(struct v4l2_subdev *sd)
{
	return container_of(sd, struct lc898129, sd);
}

static int lc898129_power_off(struct lc898129 *lc)
{
	return regulator_bulk_disable(ARRAY_SIZE(lc->supplies), lc->supplies);
}

static int lc898129_power_on(struct lc898129 *lc)
{
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(lc->supplies), lc->supplies);
	if (ret)
		return ret;

	fsleep(LC898129_VAF_DELAY_US);

	return 0;
}

static int lc898129_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct lc898129 *lc = container_of(ctrl->handler, struct lc898129,
					   ctrls);
	int ret;

	/* The value is applied when the lens next powers up */
	if (!pm_runtime_get_if_active(lc->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_FOCUS_ABSOLUTE:
		ret = cci_write(lc->regmap, LC898129_AF_TARGET, ctrl->val,
				NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put_autosuspend(lc->dev);

	return ret;
}

static const struct v4l2_ctrl_ops lc898129_ctrl_ops = {
	.s_ctrl = lc898129_set_ctrl,
};

static int lc898129_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);

	return lc898129_power_off(to_lc898129(sd));
}

static int lc898129_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898129 *lc = to_lc898129(sd);
	int ret;

	ret = lc898129_power_on(lc);
	if (ret)
		return ret;

	ret = cci_write(lc->regmap, LC898129_AF_TARGET, lc->focus->val, NULL);
	if (ret) {
		lc898129_power_off(lc);
		return ret;
	}

	return 0;
}

static int lc898129_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int lc898129_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put_autosuspend(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops lc898129_internal_ops = {
	.open = lc898129_open,
	.close = lc898129_close,
};

static const struct v4l2_subdev_ops lc898129_ops = { };

static int lc898129_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct lc898129 *lc;
	u64 version, pos;
	int ret;

	lc = devm_kzalloc(dev, sizeof(*lc), GFP_KERNEL);
	if (!lc)
		return -ENOMEM;

	lc->dev = dev;
	lc->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(lc->regmap))
		return PTR_ERR(lc->regmap);

	/* A board that does not switch the logic supply gets a dummy one */
	lc->supplies[0].supply = "vdd";
	lc->supplies[1].supply = "vaf";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(lc->supplies),
				      lc->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get the supplies\n");

	ret = lc898129_power_on(lc);
	if (ret)
		return dev_err_probe(dev, ret, "cannot power up\n");

	ret = cci_read(lc->regmap, LC898129_VERSION, &version, NULL);
	if (!ret)
		ret = cci_read(lc->regmap, LC898129_AF_TARGET, &pos, NULL);
	if (ret) {
		dev_err_probe(dev, ret, "no answer\n");
		goto err_power_off;
	}
	dev_info(dev, "program %08llx, lens at %llu\n", version,
		 pos & LC898129_MAX_FOCUS_POS);

	v4l2_i2c_subdev_init(&lc->sd, client, &lc898129_ops);
	lc->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	lc->sd.internal_ops = &lc898129_internal_ops;

	v4l2_ctrl_handler_init(&lc->ctrls, 1);
	lc->focus = v4l2_ctrl_new_std(&lc->ctrls, &lc898129_ctrl_ops,
				      V4L2_CID_FOCUS_ABSOLUTE, 0,
				      LC898129_MAX_FOCUS_POS, 1,
				      pos & LC898129_MAX_FOCUS_POS);
	if (lc->ctrls.error) {
		ret = lc->ctrls.error;
		goto err_free_ctrls;
	}
	lc->sd.ctrl_handler = &lc->ctrls;

	ret = media_entity_pads_init(&lc->sd.entity, 0, NULL);
	if (ret)
		goto err_free_ctrls;
	lc->sd.entity.function = MEDIA_ENT_F_LENS;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&lc->sd);
	if (ret)
		goto err_pm;

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_put_autosuspend(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
	media_entity_cleanup(&lc->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(&lc->ctrls);
err_power_off:
	lc898129_power_off(lc);
	return ret;
}

static void lc898129_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lc898129 *lc = to_lc898129(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&lc->ctrls);
	media_entity_cleanup(&lc->sd.entity);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		lc898129_power_off(lc);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id lc898129_of_match[] = {
	{ .compatible = "onnn,lc898129" },
	{ }
};
MODULE_DEVICE_TABLE(of, lc898129_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(lc898129_pm_ops, lc898129_runtime_suspend,
				 lc898129_runtime_resume, NULL);

static struct i2c_driver lc898129_driver = {
	.driver = {
		.name = "lc898129",
		.of_match_table = lc898129_of_match,
		.pm = pm_ptr(&lc898129_pm_ops),
	},
	.probe = lc898129_probe,
	.remove = lc898129_remove,
};
module_i2c_driver(lc898129_driver);

MODULE_DESCRIPTION("onsemi LC898129 lens focus driver");
MODULE_LICENSE("GPL");
