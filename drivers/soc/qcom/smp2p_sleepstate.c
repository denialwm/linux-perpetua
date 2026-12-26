// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014-2022,2024 Qualcomm Innovation Center, Inc. All rights reserved.
 *
 * Tell a remote processor over SMP2P whether the APSS is awake or in
 * system sleep, as the vendor kernel does for the ADSP's sensors: the
 * outbound "sleepstate" entry carries an awake bit that is cleared when a
 * system sleep starts and set again when it ends. An edge on the inbound
 * entry is the remote side asking the APSS to stay awake for a while.
 */
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/soc/qcom/smem_state.h>
#include <linux/suspend.h>

#define SLEEPSTATE_AWAKE		BIT(12)
#define SLEEPSTATE_WAKE_HOLD_MS		200

struct smp2p_sleepstate {
	struct device *dev;
	struct qcom_smem_state *state;
	struct notifier_block pm_nb;
};

static int smp2p_sleepstate_pm_notify(struct notifier_block *nb,
				      unsigned long event, void *unused)
{
	struct smp2p_sleepstate *ss = container_of(nb, struct smp2p_sleepstate, pm_nb);

	switch (event) {
	case PM_SUSPEND_PREPARE:
		qcom_smem_state_update_bits(ss->state, SLEEPSTATE_AWAKE, 0);
		/* Let the DSP observe the clear before the system sleeps. */
		usleep_range(10000, 10500);
		break;
	case PM_POST_SUSPEND:
		qcom_smem_state_update_bits(ss->state, SLEEPSTATE_AWAKE,
					    SLEEPSTATE_AWAKE);
		break;
	}

	return NOTIFY_DONE;
}

static irqreturn_t smp2p_sleepstate_irq(int irq, void *data)
{
	struct smp2p_sleepstate *ss = data;

	pm_wakeup_dev_event(ss->dev, SLEEPSTATE_WAKE_HOLD_MS, false);

	return IRQ_HANDLED;
}

static void smp2p_sleepstate_unregister(void *data)
{
	struct smp2p_sleepstate *ss = data;

	unregister_pm_notifier(&ss->pm_nb);
}

static int smp2p_sleepstate_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct smp2p_sleepstate *ss;
	unsigned int bit;
	int irq, ret;

	ss = devm_kzalloc(dev, sizeof(*ss), GFP_KERNEL);
	if (!ss)
		return -ENOMEM;

	ss->dev = dev;
	ss->state = devm_qcom_smem_state_get(dev, NULL, &bit);
	if (IS_ERR(ss->state))
		return dev_err_probe(dev, PTR_ERR(ss->state),
				     "failed to get the sleepstate entry\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL, smp2p_sleepstate_irq,
					IRQF_ONESHOT, "smp2p-sleepstate", ss);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the IRQ\n");

	if (device_property_read_bool(dev, "wakeup-source")) {
		ret = devm_pm_set_wake_irq(dev, irq);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to set the wake IRQ\n");
	}

	qcom_smem_state_update_bits(ss->state, SLEEPSTATE_AWAKE,
				    SLEEPSTATE_AWAKE);

	ss->pm_nb.notifier_call = smp2p_sleepstate_pm_notify;
	ss->pm_nb.priority = INT_MAX;
	ret = register_pm_notifier(&ss->pm_nb);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, smp2p_sleepstate_unregister, ss);
}

static const struct of_device_id smp2p_sleepstate_of_match[] = {
	{ .compatible = "qcom,smp2p-sleepstate" },
	{ }
};
MODULE_DEVICE_TABLE(of, smp2p_sleepstate_of_match);

static struct platform_driver smp2p_sleepstate_driver = {
	.probe = smp2p_sleepstate_probe,
	.driver = {
		.name = "qcom-smp2p-sleepstate",
		.of_match_table = smp2p_sleepstate_of_match,
	},
};
module_platform_driver(smp2p_sleepstate_driver);

MODULE_DESCRIPTION("Qualcomm SMP2P APSS sleep state");
MODULE_LICENSE("GPL");
