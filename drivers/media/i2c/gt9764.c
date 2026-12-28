// SPDX-License-Identifier: GPL-2.0
/* GT9764 / AW86016 compatible 10-bit VCM lens driver. */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-async.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

#define GT9764_MOVE_US 7000
#define GT9764_PARK_STEP 16

struct gt9764_cfg {
	const struct cci_reg_sequence *init;
	unsigned int n_init;
};

static const struct cci_reg_sequence gt9764_liuqin_init[] = {
	{ CCI_REG8(0x02), 0x02 },
	{ CCI_REG8(0x06), 0x40 },
	{ CCI_REG8(0x07), 0x6a },
};

static const struct gt9764_cfg gt9764_liuqin_cfg = {
	.init = gt9764_liuqin_init,
	.n_init = ARRAY_SIZE(gt9764_liuqin_init),
};

static const struct cci_reg_sequence gt9764_pudding_gt9764v_init[] = {
	{ CCI_REG8(0x02), 0x00 },
	{ CCI_REG8(0x0b), 0x23 },
	{ CCI_REG8(0x02), 0x02 },
	{ CCI_REG8(0x06), 0x80 },
	{ CCI_REG8(0x07), 0x63 },
};

static const struct gt9764_cfg gt9764_pudding_gt9764v_cfg = {
	.init = gt9764_pudding_gt9764v_init,
	.n_init = ARRAY_SIZE(gt9764_pudding_gt9764v_init),
};

static const struct cci_reg_sequence gt9764_pudding_aw86016_init[] = {
	{ CCI_REG8(0x02), 0x01 },
	{ CCI_REG8(0x02), 0x00 },
	{ CCI_REG8(0x02), 0x02 },
	{ CCI_REG8(0x06), 0x40 },
	{ CCI_REG8(0x07), 0x67 },
};

static const struct gt9764_cfg gt9764_pudding_aw86016_cfg = {
	.init = gt9764_pudding_aw86016_init,
	.n_init = ARRAY_SIZE(gt9764_pudding_aw86016_init),
};

static const struct cci_reg_sequence gt9772b_init[] = {
	{ CCI_REG8(0xed), 0xab },
};

static const struct gt9764_cfg gt9772b_cfg = {
	.init = gt9772b_init,
	.n_init = ARRAY_SIZE(gt9772b_init),
};

struct gt9764 {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
	struct regmap *regmap;
	const struct gt9764_cfg *cfg;
	struct regulator_bulk_data supplies[2];
	u16 position;
};

static inline struct gt9764 *to_gt9764(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gt9764, sd);
}

static int gt9764_move(struct gt9764 *lens, unsigned int position)
{
	int ret = cci_write(lens->regmap, CCI_REG16(0x03), position, NULL);

	if (!ret)
		lens->position = position;
	return ret;
}

/* Approach/leave the requested code gradually when enabling/disabling power. */
static int gt9764_ramp(struct gt9764 *lens, unsigned int target)
{
	int position = lens->position;
	int ret;

	while (position != target) {
		position += clamp_t(int, (int)target - position,
				    -GT9764_PARK_STEP, GT9764_PARK_STEP);
		ret = gt9764_move(lens, position);
		if (ret)
			return ret;
		usleep_range(GT9764_MOVE_US, GT9764_MOVE_US + 500);
	}
	return 0;
}

static int gt9764_resume(struct device *dev)
{
	struct gt9764 *lens = to_gt9764(dev_get_drvdata(dev));
	unsigned int i;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(lens->supplies), lens->supplies);
	if (ret)
		return ret;
	usleep_range(3000, 3500);
	/* Stock actuatorDriverData: each init write is followed by 100 us. */
	for (i = 0; i < lens->cfg->n_init && !ret; i++) {
		cci_write(lens->regmap, lens->cfg->init[i].reg,
			  lens->cfg->init[i].val, &ret);
		usleep_range(100, 200);
	}
	lens->position = 0;
	if (!ret)
		ret = gt9764_ramp(lens, lens->focus->val);
	if (ret)
		regulator_bulk_disable(ARRAY_SIZE(lens->supplies), lens->supplies);
	return ret;
}

static int gt9764_suspend(struct device *dev)
{
	struct gt9764 *lens = to_gt9764(dev_get_drvdata(dev));
	int ret;

	ret = gt9764_ramp(lens, 0);
	if (ret)
		dev_warn(dev, "lens parking failed: %d\n", ret);
	cci_write(lens->regmap, CCI_REG8(0x02), 0x01, NULL);
	usleep_range(1000, 1500);
	return regulator_bulk_disable(ARRAY_SIZE(lens->supplies), lens->supplies);
}

static int gt9764_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gt9764 *lens = container_of(ctrl->handler, struct gt9764, ctrls);
	int ret;

	ret = pm_runtime_get_if_in_use(lens->sd.dev);
	if (ret <= 0)
		return ret;
	ret = gt9764_move(lens, ctrl->val);
	pm_runtime_put(lens->sd.dev);
	return ret;
}

static const struct v4l2_ctrl_ops gt9764_ctrl_ops = {
	.s_ctrl = gt9764_set_ctrl,
};

static int gt9764_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int gt9764_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put_autosuspend(sd->dev);
	return 0;
}

static const struct v4l2_subdev_internal_ops gt9764_internal_ops = {
	.open = gt9764_open,
	.close = gt9764_close,
};
static const struct v4l2_subdev_ops gt9764_ops = { };

static int gt9764_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gt9764 *lens;
	int ret;

	lens = devm_kzalloc(dev, sizeof(*lens), GFP_KERNEL);
	if (!lens)
		return -ENOMEM;
	lens->cfg = device_get_match_data(dev);
	if (!lens->cfg)
		return -EINVAL;
	v4l2_i2c_subdev_init(&lens->sd, client, &gt9764_ops);
	lens->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(lens->regmap))
		return PTR_ERR(lens->regmap);
	lens->supplies[0].supply = "vdd";
	lens->supplies[1].supply = "vddio";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(lens->supplies), lens->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get lens supplies\n");
	v4l2_ctrl_handler_init(&lens->ctrls, 1);
	lens->focus = v4l2_ctrl_new_std(&lens->ctrls, &gt9764_ctrl_ops,
				      V4L2_CID_FOCUS_ABSOLUTE, 0, 1023, 1, 0);
	ret = lens->ctrls.error;
	if (ret)
		goto free_ctrls;
	lens->sd.ctrl_handler = &lens->ctrls;
	lens->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	lens->sd.internal_ops = &gt9764_internal_ops;
	lens->sd.entity.function = MEDIA_ENT_F_LENS;
	ret = media_entity_pads_init(&lens->sd.entity, 0, NULL);
	if (ret)
		goto free_ctrls;

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);
	if (!IS_ENABLED(CONFIG_PM)) {
		ret = gt9764_resume(dev);
		if (ret)
			goto disable_pm;
	}
	ret = v4l2_async_register_subdev(&lens->sd);
	if (ret)
		goto power_off;
	return 0;

power_off:
	if (!IS_ENABLED(CONFIG_PM))
		gt9764_suspend(dev);
disable_pm:
	pm_runtime_disable(dev);
	media_entity_cleanup(&lens->sd.entity);
free_ctrls:
	v4l2_ctrl_handler_free(&lens->ctrls);
	return ret;
}

static void gt9764_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gt9764 *lens = to_gt9764(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gt9764_suspend(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&lens->ctrls);
}

static const struct dev_pm_ops gt9764_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	SET_RUNTIME_PM_OPS(gt9764_suspend, gt9764_resume, NULL)
};
static const struct of_device_id gt9764_of_match[] = {
	{ .compatible = "qtech,liuqin-gt9764", .data = &gt9764_liuqin_cfg },
	{ .compatible = "xiaomi,pudding-gt9764v", .data = &gt9764_pudding_gt9764v_cfg },
	{ .compatible = "xiaomi,pudding-aw86016", .data = &gt9764_pudding_aw86016_cfg },
	{ .compatible = "mediatek,gt9772b", .data = &gt9772b_cfg },
	{ }
};
MODULE_DEVICE_TABLE(of, gt9764_of_match);

static struct i2c_driver gt9764_driver = {
	.driver = {
		.name = "gt9764",
		.pm = &gt9764_pm_ops,
		.of_match_table = gt9764_of_match,
	},
	.probe = gt9764_probe,
	.remove = gt9764_remove,
};
module_i2c_driver(gt9764_driver);

MODULE_DESCRIPTION("GT9764 / AW86016 compatible VCM lens driver");
MODULE_LICENSE("GPL");
