// SPDX-License-Identifier: GPL-2.0-only
/*
 * SMP2P sleep state: tell the sensor core (SSC) on the ADSP whether the
 * application processor is awake, as the vendor kernel does.
 *
 * Without the outbound "sleepstate" entry the SSC keeps signalling on its
 * "sleepstate_see" entry and the ADSP never goes to sleep, which keeps the
 * whole SoC out of XO shutdown and VDD minimisation.
 *
 * Based on the vendor smp2p_sleepstate driver:
 * Copyright (c) 2014-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/bits.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/soc/qcom/smem_state.h>
#include <linux/suspend.h>

#define SLEEPSTATE_AWAKE		BIT(12)
#define SLEEPSTATE_WAKE_HOLD_MS		200

struct smp2p_sleepstate {
	struct qcom_smem_state *state;
	struct wakeup_source *ws;
	struct notifier_block pm_nb;
};

static int smp2p_sleepstate_pm_notifier(struct notifier_block *nb,
					unsigned long event, void *unused)
{
	struct smp2p_sleepstate *ss = container_of(nb, struct smp2p_sleepstate,
						   pm_nb);

	switch (event) {
	case PM_SUSPEND_PREPARE:
		qcom_smem_state_update_bits(ss->state, SLEEPSTATE_AWAKE, 0);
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

	/* Give whatever the remote signalled time to be handled */
	__pm_wakeup_event(ss->ws, SLEEPSTATE_WAKE_HOLD_MS);

	return IRQ_HANDLED;
}

static void smp2p_sleepstate_unregister(void *data)
{
	struct smp2p_sleepstate *ss = data;

	unregister_pm_notifier(&ss->pm_nb);
}

static void smp2p_sleepstate_ws_unregister(void *data)
{
	wakeup_source_unregister(data);
}

static int smp2p_sleepstate_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct smp2p_sleepstate *ss;
	unsigned int bit;
	int irq;
	int ret;

	ss = devm_kzalloc(dev, sizeof(*ss), GFP_KERNEL);
	if (!ss)
		return -ENOMEM;

	/* The entry's bit cell is unused: like the vendor driver, use bit 12 */
	ss->state = devm_qcom_smem_state_get(dev, NULL, &bit);
	if (IS_ERR(ss->state))
		return dev_err_probe(dev, PTR_ERR(ss->state),
				     "failed to get the sleepstate entry\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ss->ws = wakeup_source_register(dev, "smp2p-sleepstate");
	if (!ss->ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, smp2p_sleepstate_ws_unregister,
				       ss->ws);
	if (ret)
		return ret;

	qcom_smem_state_update_bits(ss->state, SLEEPSTATE_AWAKE,
				    SLEEPSTATE_AWAKE);

	ss->pm_nb.notifier_call = smp2p_sleepstate_pm_notifier;
	ss->pm_nb.priority = INT_MAX;
	ret = register_pm_notifier(&ss->pm_nb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register PM notifier\n");
	ret = devm_add_action_or_reset(dev, smp2p_sleepstate_unregister, ss);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL, smp2p_sleepstate_irq,
					IRQF_ONESHOT, "smp2p-sleepstate", ss);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	return 0;
}

static const struct of_device_id smp2p_sleepstate_of_match[] = {
	{ .compatible = "qcom,smp2p-sleepstate" },
	{ }
};
MODULE_DEVICE_TABLE(of, smp2p_sleepstate_of_match);

static struct platform_driver smp2p_sleepstate_driver = {
	.probe = smp2p_sleepstate_probe,
	.driver = {
		.name = "smp2p-sleepstate",
		.of_match_table = smp2p_sleepstate_of_match,
	},
};
module_platform_driver(smp2p_sleepstate_driver);

MODULE_DESCRIPTION("Qualcomm SMP2P sleep state");
MODULE_LICENSE("GPL");
