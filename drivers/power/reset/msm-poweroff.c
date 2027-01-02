// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2013, The Linux Foundation. All rights reserved.
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/kexec.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/module.h>
#include <linux/reboot.h>
#include <linux/pm.h>
#include <linux/syscore_ops.h>

static void __iomem *msm_ps_hold;

static int do_msm_poweroff(struct sys_off_data *data)
{
	writel(0, msm_ps_hold);
	mdelay(10000);

	return NOTIFY_DONE;
}

/*
 * Runs after the devices have shut down and before the kernel asks the
 * firmware, for a power-off, a restart and a halt alike.
 */
static void msm_ps_hold_shutdown(void *data)
{
	if (kexec_is_in_progress() || system_state < SYSTEM_HALT ||
	    system_state > SYSTEM_RESTART)
		return;

	writel(0, msm_ps_hold);
	mdelay(5000);
	pr_emerg("PS_HOLD did not cut the power, asking the firmware\n");
}

static const struct syscore_ops msm_ps_hold_syscore_ops = {
	.shutdown = msm_ps_hold_shutdown,
};

static struct syscore msm_ps_hold_syscore = {
	.ops = &msm_ps_hold_syscore_ops,
};

static void msm_ps_hold_unregister(void *data)
{
	unregister_syscore(&msm_ps_hold_syscore);
}

static int msm_restart_probe(struct platform_device *pdev)
{
	msm_ps_hold = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(msm_ps_hold))
		return PTR_ERR(msm_ps_hold);

	devm_register_sys_off_handler(&pdev->dev, SYS_OFF_MODE_RESTART,
				      128, do_msm_poweroff, NULL);

	devm_register_sys_off_handler(&pdev->dev, SYS_OFF_MODE_POWER_OFF,
				      SYS_OFF_PRIO_DEFAULT, do_msm_poweroff,
				      NULL);

	if (device_property_read_bool(&pdev->dev, "qcom,firmware-cannot-power-off")) {
		register_syscore(&msm_ps_hold_syscore);
		return devm_add_action_or_reset(&pdev->dev,
						msm_ps_hold_unregister, NULL);
	}

	return 0;
}

static const struct of_device_id of_msm_restart_match[] = {
	{ .compatible = "qcom,pshold", },
	{},
};
MODULE_DEVICE_TABLE(of, of_msm_restart_match);

static struct platform_driver msm_restart_driver = {
	.probe = msm_restart_probe,
	.driver = {
		.name = "msm-restart",
		.of_match_table = of_match_ptr(of_msm_restart_match),
	},
};
builtin_platform_driver(msm_restart_driver);
