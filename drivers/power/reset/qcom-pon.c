// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2017-18 Linaro Limited

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/reboot-mode.h>
#include <linux/regmap.h>
#include <linux/spmi.h>

/* What the PMIC does when PS_HOLD drops */
#define PON_PS_HOLD_RST_CTL		0x5a
#define PON_PS_HOLD_TYPE_MASK		GENMASK(3, 0)
#define PON_PS_HOLD_TYPE_WARM_RESET	0x01
#define PON_PS_HOLD_TYPE_SHUTDOWN	0x04
#define PON_PS_HOLD_RST_CTL2		0x5b
#define PON_PS_HOLD_ENABLE		BIT(7)

/* Sudden momentary power loss: power on again after a short loss of power */
#define PON_SMPL_CTL			0x7f
#define PON_SMPL_EN			BIT(7)

#define PON_SOFT_RB_SPARE		0x8f

#define GEN1_REASON_SHIFT		2
#define GEN2_REASON_SHIFT		1

#define NO_REASON_SHIFT			0

struct qcom_pon {
	struct device *dev;
	struct regmap *regmap;
	struct reboot_mode_driver reboot_mode;
	struct notifier_block reboot_nb;
	long reason_shift;
};

static int qcom_pon_reboot_mode_write(struct reboot_mode_driver *reboot,
				    unsigned int magic)
{
	struct qcom_pon *pon = container_of
			(reboot, struct qcom_pon, reboot_mode);
	int ret;

	ret = regmap_update_bits(pon->regmap,
				 PON_SOFT_RB_SPARE,
				 GENMASK(7, pon->reason_shift),
				 magic << pon->reason_shift);
	if (ret < 0)
		dev_err(pon->dev, "update reboot mode bits failed\n");

	return ret;
}

static int qcom_pon_set_ps_hold_type(struct qcom_pon *pon, unsigned int type)
{
	int ret;

	/* As the vendor driver does: disable, wait, change, enable. */
	ret = regmap_clear_bits(pon->regmap, PON_PS_HOLD_RST_CTL2,
				PON_PS_HOLD_ENABLE);
	if (ret)
		return ret;

	udelay(100);

	ret = regmap_update_bits(pon->regmap, PON_PS_HOLD_RST_CTL,
				 PON_PS_HOLD_TYPE_MASK, type);
	if (ret)
		return ret;

	return regmap_set_bits(pon->regmap, PON_PS_HOLD_RST_CTL2,
			       PON_PS_HOLD_ENABLE);
}

/*
 * A reboot notifier, because the SPMI controller is shut down by the time a
 * sys-off handler runs. The type stays in the PMIC over a reset, so select it
 * for a restart as well.
 */
static int qcom_pon_reboot_notify(struct notifier_block *nb,
				  unsigned long action, void *data)
{
	struct qcom_pon *pon = container_of(nb, struct qcom_pon, reboot_nb);
	int ret, err;

	if (action == SYS_POWER_OFF) {
		ret = qcom_pon_set_ps_hold_type(pon, PON_PS_HOLD_TYPE_SHUTDOWN);
		/* The PMIC takes the release for a loss of power otherwise. */
		err = regmap_clear_bits(pon->regmap, PON_SMPL_CTL, PON_SMPL_EN);
		if (!ret)
			ret = err;
	} else {
		ret = qcom_pon_set_ps_hold_type(pon, PON_PS_HOLD_TYPE_WARM_RESET);
	}

	if (ret)
		dev_err(pon->dev, "failed to select the PS_HOLD action: %d\n", ret);

	return NOTIFY_DONE;
}

static int qcom_pon_probe(struct platform_device *pdev)
{
	struct regmap_config qcom_pon_regmap_config = {
		.reg_bits = 16,
		.val_bits = 8,
		.max_register = 0xff,
		.fast_io = true,
	};
	struct device *dev = &pdev->dev;
	struct spmi_subdevice *sub_sdev;
	struct spmi_device *sparent;
	struct qcom_pon *pon;
	long reason_shift;
	int error;

	pon = devm_kzalloc_obj(&pdev->dev, *pon);
	if (!pon)
		return -ENOMEM;

	pon->dev = &pdev->dev;

	sparent = spmi_get_parent_spmi_device(dev);
	if (!sparent)
		return -ENODEV;

	sub_sdev = devm_spmi_subdevice_alloc_and_add(dev, sparent);
	if (IS_ERR(sub_sdev))
		return PTR_ERR(sub_sdev);

	error = device_property_read_u32(dev, "reg", &qcom_pon_regmap_config.reg_base);
	if (error)
		return error;

	pon->regmap = devm_regmap_init_spmi_ext(&sub_sdev->sdev, &qcom_pon_regmap_config);
	if (IS_ERR(pon->regmap))
		return PTR_ERR(pon->regmap);

	reason_shift = (long)of_device_get_match_data(&pdev->dev);

	if (reason_shift != NO_REASON_SHIFT) {
		pon->reboot_mode.dev = &pdev->dev;
		pon->reason_shift = reason_shift;
		pon->reboot_mode.write = qcom_pon_reboot_mode_write;
		error = devm_reboot_mode_register(&pdev->dev, &pon->reboot_mode);
		if (error) {
			dev_err(&pdev->dev, "can't register reboot mode\n");
			return error;
		}
	}

	if (device_property_read_bool(dev, "qcom,select-ps-hold-action")) {
		pon->reboot_nb.notifier_call = qcom_pon_reboot_notify;
		error = devm_register_reboot_notifier(dev, &pon->reboot_nb);
		if (error)
			return dev_err_probe(dev, error,
					     "can't register reboot notifier\n");
	}

	platform_set_drvdata(pdev, pon);

	return devm_of_platform_populate(&pdev->dev);
}

static const struct of_device_id qcom_pon_id_table[] = {
	{ .compatible = "qcom,pm8916-pon", .data = (void *)GEN1_REASON_SHIFT },
	{ .compatible = "qcom,pm8941-pon", .data = (void *)NO_REASON_SHIFT },
	{ .compatible = "qcom,pms405-pon", .data = (void *)GEN1_REASON_SHIFT },
	{ .compatible = "qcom,pm8998-pon", .data = (void *)GEN2_REASON_SHIFT },
	{ .compatible = "qcom,pmk8350-pon", .data = (void *)GEN2_REASON_SHIFT },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_pon_id_table);

static struct platform_driver qcom_pon_driver = {
	.probe = qcom_pon_probe,
	.driver = {
		.name = "qcom-pon",
		.of_match_table = qcom_pon_id_table,
	},
};
module_platform_driver(qcom_pon_driver);

MODULE_DESCRIPTION("Qualcomm Power On driver");
MODULE_LICENSE("GPL v2");
MODULE_IMPORT_NS("SPMI");
