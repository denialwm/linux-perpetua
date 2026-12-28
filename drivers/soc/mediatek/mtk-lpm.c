// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek Low-Power Management (LPM) PSCI CPU idle enablement
 *
 * On MediaTek SoCs such as MT6897, Preloader/LK loads the SPM and MCUPM
 * firmware before Linux boots, but Trusted Firmware-A (TF-A) keeps PSCI
 * CPU_SUSPEND power-state validation locked until Linux finishes its LPM
 * handshake:
 *   1. Clear the CPU PM sysram payload area (preserving the 8-byte header).
 *   2. Register the SPM wakeup interrupt and pass its GIC hwirq to TF-A so
 *      SPM can pend it on system wakeup.
 *   3. Register CIRQ-preserved interrupts (irq-remain) with TF-A so wake
 *      interrupts are not lost when MCUSYS and the GIC power down.
 *   4. Initialize SPM resource-control defaults and resource constraints.
 *   5. Wrap cpuidle-psci ->enter_s2idle callbacks to bracket s2idle entries
 *      with SUSPEND_SRC SET/CLR SMCs, and add a CPU latency QoS barrier so
 *      runtime idle governors never select the suspend-only s2idle state.
 *   6. Unlock TF-A's PSCI power-state validation gate.
 *
 * The mtk_lpm.max_depth parameter (boot cmdline or sysfs) gates how deep
 * PSCI idle is allowed to go (0=WFI only, 1=cpu-off, 2=cluster-off,
 * 3=mcusys-off, 4=system-*, 5=s2idle) for staged bring-up on hardware.
 */

#include <linux/arm-smccc.h>
#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cpuidle.h>
#include <linux/cpumask.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/percpu.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/string.h>

#include <uapi/linux/psci.h>

#define MTK_LPM_SMC_MAGIC			0xDA000000UL
#define MTK_LPM_SMC_UID(user, id) \
	(MTK_LPM_SMC_MAGIC | (((unsigned long)(user) & 0xffUL) << 16) | \
	 ((unsigned long)(id) & 0xffffUL))

/* LPM SMC action flags */
#define MTK_LPM_SMC_ACT_SET			BIT(0)
#define MTK_LPM_SMC_ACT_CLR			BIT(1)
#define MTK_LPM_SMC_ACT_PUSH			BIT(3)
#define MTK_LPM_SMC_ACT_SUBMIT			BIT(5)

/* LPM SMC user groups */
#define MTK_LPM_USER_CPU_PM			0
#define MTK_LPM_USER_SPM_DBG			1
#define MTK_LPM_USER_SPM			2
#define MTK_LPM_USER_CPU_PM_LP			3

/* CPU_PM SMC IDs */
#define MTK_LPM_CPU_PM_IRQ_REMAIN_ALLOC		2
#define MTK_LPM_CPU_PM_IRQ_REMAIN_ADD		3
#define MTK_LPM_CPU_PM_IRQ_REMAIN_SUBMIT	4
#define MTK_LPM_CPU_PM_VALIDATE_PWR_STATE	5

/* SPM_DBG SMC IDs */
#define MTK_LPM_SPM_DBG_DOE_RESOURCE_CTRL	17
#define MTK_LPM_SPM_DBG_DOE_RC			18

/* SPM SMC IDs */
#define MTK_LPM_SPM_SET_PENDING_IRQ_INIT	5

/* CPU_PM_LP SMC IDs */
#define MTK_LPM_CPU_PM_LP_IRQS_REMAIN_ALLOC	1
#define MTK_LPM_CPU_PM_LP_IRQS_REMAIN_CTRL	2
#define MTK_LPM_CPU_PM_LP_IRQS_REMAIN_IRQ	3
#define MTK_LPM_CPU_PM_LP_IRQS_REMAIN_WAKE_CAT	4
#define MTK_LPM_CPU_PM_LP_IRQS_REMAIN_WAKE_SRC	5
#define MTK_LPM_CPU_PM_LP_SUSPEND_SRC		6

/* PSCI extended state-ID fields used by MediaTek TF-A */
#define MTK_PSCI_AFFINITY_MASK			GENMASK(25, 24)
#define MTK_PSCI_AFFINITY_CLUSTER		1U
#define MTK_PSCI_AFFINITY_SYSTEM		2U
#define MTK_PSCI_SUSPEND_BIT			BIT(15)
#define MTK_PSCI_RES_MASK			GENMASK(7, 0)
#define MTK_PSCI_RES_MCUSYS_MAX			0x07U

/* Staged PSCI idle depth levels */
enum mtk_lpm_depth {
	MTK_LPM_DEPTH_WFI = 0,
	MTK_LPM_DEPTH_CPU = 1,
	MTK_LPM_DEPTH_CLUSTER = 2,
	MTK_LPM_DEPTH_MCUSYS = 3,
	MTK_LPM_DEPTH_SYSTEM = 4,
	MTK_LPM_DEPTH_S2IDLE = 5,
	MTK_LPM_DEPTH_MAX = MTK_LPM_DEPTH_S2IDLE,
};

struct mtk_lpm_irq_remain {
	u32 hwirq;
	u32 wakeup_cat;
	u32 wakeup_src;
};

struct mtk_lpm_soc_data {
	u32 sysram_info_offset;
	u32 resource_ctrl_count;
	u32 rc_enable_mask;
	const struct mtk_lpm_irq_remain *irq_remain;
	size_t num_irq_remain;
};

typedef int (*mtk_lpm_s2idle_fn_t)(struct cpuidle_device *dev,
				   struct cpuidle_driver *drv, int idx);

struct mtk_lpm_cpu_state {
	mtk_lpm_s2idle_fn_t orig_s2idle[CPUIDLE_STATE_MAX];
	u8 state_depth[CPUIDLE_STATE_MAX];
	bool bound;
};

struct mtk_lpm {
	struct device *dev;
	struct pm_qos_request s2idle_qos_req;
	bool s2idle_qos_active;
	bool psci_unlocked;
};

static DEFINE_PER_CPU(struct mtk_lpm_cpu_state, mtk_lpm_cpu_states);
static DEFINE_MUTEX(mtk_lpm_lock);
static struct mtk_lpm *mtk_lpm_active;

/*
 * Default to cpu-off (depth 1) so first hardware bring-up verifies TF-A's
 * PSCI unlock safely before stepping up to cluster-off (2), mcusys-off (3),
 * system deep idle (4), and s2idle (5) at runtime or via kernel cmdline.
 */
static unsigned int mtk_lpm_max_depth = MTK_LPM_DEPTH_CPU;

static __cpuidle long mtk_lpm_smc(u8 user, u16 id, unsigned long a2,
				  unsigned long a3, unsigned long a4)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_MTK_LPM_CONTROL, MTK_LPM_SMC_UID(user, id),
		      a2, a3, a4, 0, 0, 0, &res);

	return (long)res.a0;
}

static __cpuidle int mtk_lpm_enter_s2idle(struct cpuidle_device *dev,
					  struct cpuidle_driver *drv, int idx)
{
	struct mtk_lpm_cpu_state *cs = this_cpu_ptr(&mtk_lpm_cpu_states);
	mtk_lpm_s2idle_fn_t orig;
	int ret;

	if (unlikely(idx <= 0 || idx >= CPUIDLE_STATE_MAX))
		return -EINVAL;

	orig = cs->orig_s2idle[idx];
	if (unlikely(!orig))
		return -EBUSY;

	mtk_lpm_smc(MTK_LPM_USER_CPU_PM_LP, MTK_LPM_CPU_PM_LP_SUSPEND_SRC,
		    MTK_LPM_SMC_ACT_SET, smp_processor_id(), 0);
	ret = orig(dev, drv, idx);
	mtk_lpm_smc(MTK_LPM_USER_CPU_PM_LP, MTK_LPM_CPU_PM_LP_SUSPEND_SRC,
		    MTK_LPM_SMC_ACT_CLR, smp_processor_id(), 0);

	return ret;
}

static irqreturn_t mtk_lpm_spm_irq(int irq, void *data)
{
	return IRQ_HANDLED;
}

static u8 mtk_lpm_psci_state_depth(u32 psci_param)
{
	u32 affinity = FIELD_GET(MTK_PSCI_AFFINITY_MASK, psci_param);

	if (psci_param & MTK_PSCI_SUSPEND_BIT)
		return MTK_LPM_DEPTH_S2IDLE;

	if (affinity >= MTK_PSCI_AFFINITY_SYSTEM) {
		if (FIELD_GET(MTK_PSCI_RES_MASK, psci_param) >
		    MTK_PSCI_RES_MCUSYS_MAX)
			return MTK_LPM_DEPTH_SYSTEM;
		return MTK_LPM_DEPTH_MCUSYS;
	}

	if (affinity == MTK_PSCI_AFFINITY_CLUSTER)
		return MTK_LPM_DEPTH_CLUSTER;

	return MTK_LPM_DEPTH_CPU;
}

static void mtk_lpm_register_irq_remain(const struct mtk_lpm_soc_data *soc)
{
	size_t i;

	if (!soc->num_irq_remain)
		return;

	mtk_lpm_smc(MTK_LPM_USER_CPU_PM, MTK_LPM_CPU_PM_IRQ_REMAIN_ALLOC,
		    soc->num_irq_remain, 0, 0);
	mtk_lpm_smc(MTK_LPM_USER_CPU_PM_LP, MTK_LPM_CPU_PM_LP_IRQS_REMAIN_ALLOC,
		    MTK_LPM_SMC_ACT_SET, soc->num_irq_remain, 0);

	for (i = 0; i < soc->num_irq_remain; i++) {
		const struct mtk_lpm_irq_remain *ent = &soc->irq_remain[i];

		mtk_lpm_smc(MTK_LPM_USER_CPU_PM, MTK_LPM_CPU_PM_IRQ_REMAIN_ADD,
			    ent->hwirq, ent->wakeup_cat, ent->wakeup_src);

		mtk_lpm_smc(MTK_LPM_USER_CPU_PM_LP,
			    MTK_LPM_CPU_PM_LP_IRQS_REMAIN_IRQ,
			    MTK_LPM_SMC_ACT_SET, ent->hwirq, 0);
		mtk_lpm_smc(MTK_LPM_USER_CPU_PM_LP,
			    MTK_LPM_CPU_PM_LP_IRQS_REMAIN_WAKE_CAT,
			    MTK_LPM_SMC_ACT_SET, ent->wakeup_cat, 0);
		mtk_lpm_smc(MTK_LPM_USER_CPU_PM_LP,
			    MTK_LPM_CPU_PM_LP_IRQS_REMAIN_WAKE_SRC,
			    MTK_LPM_SMC_ACT_SET, ent->wakeup_src, 0);
		mtk_lpm_smc(MTK_LPM_USER_CPU_PM_LP,
			    MTK_LPM_CPU_PM_LP_IRQS_REMAIN_CTRL,
			    MTK_LPM_SMC_ACT_PUSH, 0, 0);
	}

	mtk_lpm_smc(MTK_LPM_USER_CPU_PM, MTK_LPM_CPU_PM_IRQ_REMAIN_SUBMIT,
		    0, 0, 0);
	mtk_lpm_smc(MTK_LPM_USER_CPU_PM_LP, MTK_LPM_CPU_PM_LP_IRQS_REMAIN_CTRL,
		    MTK_LPM_SMC_ACT_SUBMIT, 0, 0);
}

static void mtk_lpm_init_spm_constraints(const struct mtk_lpm_soc_data *soc)
{
	u32 id;

	for (id = 0; id < soc->resource_ctrl_count; id++)
		mtk_lpm_smc(MTK_LPM_USER_SPM_DBG,
			    MTK_LPM_SPM_DBG_DOE_RESOURCE_CTRL,
			    MTK_LPM_SMC_ACT_SET, id, 0);

	for (id = 0; id < 32; id++) {
		if (!(soc->rc_enable_mask & BIT(id)))
			continue;

		mtk_lpm_smc(MTK_LPM_USER_SPM_DBG, MTK_LPM_SPM_DBG_DOE_RC,
			    MTK_LPM_SMC_ACT_SET, id, 0);
	}
}

static int mtk_lpm_apply_depth_locked(struct mtk_lpm *lpm, unsigned int depth)
{
	unsigned int cpu;
	int idx;

	if (depth >= MTK_LPM_DEPTH_CPU && !lpm->psci_unlocked) {
		long smc_ret;

		cpuidle_pause_and_lock();
		smc_ret = mtk_lpm_smc(MTK_LPM_USER_CPU_PM,
				      MTK_LPM_CPU_PM_VALIDATE_PWR_STATE,
				      MTK_LPM_SMC_ACT_SET, PSCI_RET_SUCCESS, 0);
		cpuidle_resume_and_unlock();

		if (smc_ret < 0) {
			dev_err(lpm->dev,
				"TF-A rejected PSCI power-state unlock: %ld\n",
				smc_ret);
			return -EOPNOTSUPP;
		}

		lpm->psci_unlocked = true;
		dev_info(lpm->dev,
			 "unlocked PSCI CPU_SUSPEND validation (smc=%ld)\n",
			 smc_ret);
	}

	for_each_possible_cpu(cpu) {
		struct mtk_lpm_cpu_state *cs = per_cpu_ptr(&mtk_lpm_cpu_states, cpu);
		struct cpuidle_device *dev = per_cpu(cpuidle_devices, cpu);
		struct cpuidle_driver *drv;

		if (!cs->bound || !dev)
			continue;

		drv = cpuidle_get_cpu_driver(dev);
		if (!drv)
			continue;

		for (idx = 1; idx < drv->state_count && idx < CPUIDLE_STATE_MAX; idx++) {
			bool disable = !lpm->psci_unlocked ||
				       cs->state_depth[idx] > depth;

			cpuidle_driver_state_disabled(drv, idx, disable);
		}
	}

	/* Wake idle CPUs so newly disabled deeper states take effect immediately. */
	cpuidle_pause_and_lock();
	cpuidle_resume_and_unlock();

	dev_info(lpm->dev, "PSCI idle max_depth set to %u\n", depth);
	return 0;
}

static int mtk_lpm_setup_cpuidle(struct mtk_lpm *lpm)
{
	unsigned int cpu, bound_cpus = 0;
	u32 s2idle_barrier_us = 0;

	for_each_possible_cpu(cpu) {
		struct mtk_lpm_cpu_state *cs = per_cpu_ptr(&mtk_lpm_cpu_states, cpu);
		struct cpuidle_device *dev = per_cpu(cpuidle_devices, cpu);
		struct cpuidle_driver *drv;
		struct device_node *cpu_np;
		int dt_idx = 0, state_idx = 1;

		if (!dev)
			continue;

		drv = cpuidle_get_cpu_driver(dev);
		if (!drv || !drv->name || strcmp(drv->name, "psci_idle"))
			continue;

		cpu_np = of_cpu_device_node_get(cpu);
		if (!cpu_np)
			continue;

		while (state_idx < drv->state_count &&
		       state_idx < CPUIDLE_STATE_MAX) {
			struct device_node *state_np;
			u32 param = 0;

			state_np = of_get_cpu_state_node(cpu_np, dt_idx++);
			if (!state_np)
				break;

			if (!of_device_is_available(state_np)) {
				of_node_put(state_np);
				continue;
			}

			if (!of_property_read_u32(state_np,
						  "arm,psci-suspend-param",
						  &param))
				cs->state_depth[state_idx] =
					mtk_lpm_psci_state_depth(param);
			else
				cs->state_depth[state_idx] = MTK_LPM_DEPTH_CPU;

			of_node_put(state_np);

			/* Keep every PSCI state disabled until TF-A is unlocked. */
			cpuidle_driver_state_disabled(drv, state_idx, true);

			if (cs->state_depth[state_idx] == MTK_LPM_DEPTH_S2IDLE &&
			    state_idx > 1 && !s2idle_barrier_us &&
			    drv->states[state_idx].exit_latency >
			    drv->states[state_idx - 1].exit_latency) {
				s2idle_barrier_us =
					(drv->states[state_idx].exit_latency +
					 drv->states[state_idx - 1].exit_latency) / 2;
			}

			state_idx++;
		}

		of_node_put(cpu_np);

		if (state_idx > 1) {
			cs->bound = true;
			bound_cpus++;
		}
	}

	if (!bound_cpus) {
		dev_warn(lpm->dev,
			 "psci_idle driver not registered; skipping PSCI unlock\n");
		return -ENODEV;
	}

	cpuidle_pause_and_lock();
	for_each_possible_cpu(cpu) {
		struct mtk_lpm_cpu_state *cs = per_cpu_ptr(&mtk_lpm_cpu_states, cpu);
		struct cpuidle_device *dev = per_cpu(cpuidle_devices, cpu);
		struct cpuidle_driver *drv;
		int idx;

		if (!cs->bound || !dev)
			continue;

		drv = cpuidle_get_cpu_driver(dev);
		if (!drv)
			continue;

		for (idx = 1; idx < drv->state_count && idx < CPUIDLE_STATE_MAX; idx++) {
			if (!drv->states[idx].enter_s2idle)
				continue;

			cs->orig_s2idle[idx] = drv->states[idx].enter_s2idle;
			drv->states[idx].enter_s2idle = mtk_lpm_enter_s2idle;
		}
	}
	cpuidle_resume_and_unlock();

	if (s2idle_barrier_us) {
		cpu_latency_qos_add_request(&lpm->s2idle_qos_req,
					    s2idle_barrier_us);
		lpm->s2idle_qos_active = true;
	}

	return 0;
}

static int mtk_lpm_max_depth_set(const char *val, const struct kernel_param *kp)
{
	unsigned int depth;
	int ret;

	ret = kstrtouint(val, 0, &depth);
	if (ret)
		return ret;

	if (depth > MTK_LPM_DEPTH_MAX)
		return -EINVAL;

	mutex_lock(&mtk_lpm_lock);
	if (mtk_lpm_active)
		ret = mtk_lpm_apply_depth_locked(mtk_lpm_active, depth);
	if (!ret)
		mtk_lpm_max_depth = depth;
	mutex_unlock(&mtk_lpm_lock);

	return ret;
}

static const struct kernel_param_ops mtk_lpm_max_depth_ops = {
	.set = mtk_lpm_max_depth_set,
	.get = param_get_uint,
};

module_param_cb(max_depth, &mtk_lpm_max_depth_ops, &mtk_lpm_max_depth, 0644);
MODULE_PARM_DESC(max_depth,
		 "Maximum enabled PSCI idle depth: 0=WFI, 1=cpu-off, 2=cluster-off, 3=mcusys-off, 4=system, 5=s2idle");

static int mtk_lpm_probe(struct platform_device *pdev)
{
	const struct mtk_lpm_soc_data *soc;
	struct device *dev = &pdev->dev;
	struct resource *res;
	void __iomem *sysram;
	struct irq_data *irq_d;
	struct mtk_lpm *lpm;
	int spm_irq, ret;
	long smc_ret;

	soc = of_device_get_match_data(dev);
	if (!soc)
		return -EINVAL;

	lpm = devm_kzalloc(dev, sizeof(*lpm), GFP_KERNEL);
	if (!lpm)
		return -ENOMEM;
	lpm->dev = dev;

	sysram = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(sysram))
		return PTR_ERR(sysram);

	if (resource_size(res) > soc->sysram_info_offset) {
		memset_io(sysram + soc->sysram_info_offset, 0,
			  resource_size(res) - soc->sysram_info_offset);
	}

	spm_irq = platform_get_irq(pdev, 0);
	if (spm_irq < 0)
		return spm_irq;

	ret = devm_request_irq(dev, spm_irq, mtk_lpm_spm_irq, 0,
			       "mtk-lpm-spm", lpm);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request SPM IRQ\n");

	ret = enable_irq_wake(spm_irq);
	if (ret)
		dev_warn(dev, "failed to enable SPM IRQ wake: %d\n", ret);

	irq_d = irq_get_irq_data(spm_irq);
	if (!irq_d)
		return -EINVAL;

	smc_ret = mtk_lpm_smc(MTK_LPM_USER_SPM, MTK_LPM_SPM_SET_PENDING_IRQ_INIT,
			      MTK_LPM_SMC_ACT_SET, irqd_to_hwirq(irq_d), 0);
	if (smc_ret < 0)
		dev_warn(dev, "TF-A rejected SPM pending IRQ %lu: %ld\n",
			 irqd_to_hwirq(irq_d), smc_ret);

	mtk_lpm_register_irq_remain(soc);
	mtk_lpm_init_spm_constraints(soc);

	mutex_lock(&mtk_lpm_lock);
	ret = mtk_lpm_setup_cpuidle(lpm);
	if (!ret) {
		ret = mtk_lpm_apply_depth_locked(lpm, mtk_lpm_max_depth);
		if (!ret)
			mtk_lpm_active = lpm;
	}
	mutex_unlock(&mtk_lpm_lock);

	if (ret && lpm->s2idle_qos_active) {
		cpu_latency_qos_remove_request(&lpm->s2idle_qos_req);
		lpm->s2idle_qos_active = false;
	}

	return ret;
}

#define MT6897_GIC_SPI(n)		((n) + 32)
#define MT6897_R12_KP_IRQ_B		BIT(2)

/*
 * Interrupts TF-A preserves in CIRQ while MCUSYS and the GIC are powered down.
 * Matches the stock MT6897 irq-remain-list (GIC hardware INTID = SPI + 32).
 */
static const struct mtk_lpm_irq_remain mt6897_irq_remain[] = {
	{ MT6897_GIC_SPI(138), 0, MT6897_R12_KP_IRQ_B }, /* keypad */
	{ MT6897_GIC_SPI(242), 0, 0 }, /* spi0 */
	{ MT6897_GIC_SPI(243), 0, 0 }, /* spi1 */
	{ MT6897_GIC_SPI(244), 0, 0 }, /* spi2 */
	{ MT6897_GIC_SPI(245), 0, 0 }, /* spi3 */
	{ MT6897_GIC_SPI(246), 0, 0 }, /* spi4 */
	{ MT6897_GIC_SPI(247), 0, 0 }, /* spi5 */
	{ MT6897_GIC_SPI(248), 0, 0 }, /* spi6 */
	{ MT6897_GIC_SPI(249), 0, 0 }, /* spi7 */
	{ MT6897_GIC_SPI(368), 0, 0 }, /* dsi0 */
	{ MT6897_GIC_SPI(615), 0, 0 }, /* apusys-rv ce-exp */
	{ MT6897_GIC_SPI(616), 0, 0 }, /* apusys-rv wdt */
	{ MT6897_GIC_SPI(625), 0, 0 }, /* apusys hw-logger */
	{ MT6897_GIC_SPI(636), 0, 0 }, /* apusys-rv mbox0 */
	{ MT6897_GIC_SPI(637), 0, 0 }, /* apusys-rv mbox1 */
};

static const struct mtk_lpm_soc_data mt6897_lpm_data = {
	.sysram_info_offset = 0x8,
	/* bus26m, infra, syspll, dram-s0/s1, spm-vcore, spm-emi, spm-pmic */
	.resource_ctrl_count = 8,
	/* Enable SPM resource constraints: vcore (0), bus26m (1), syspll (2) */
	.rc_enable_mask = BIT(0) | BIT(1) | BIT(2),
	.irq_remain = mt6897_irq_remain,
	.num_irq_remain = ARRAY_SIZE(mt6897_irq_remain),
};

static const struct of_device_id mtk_lpm_of_match[] = {
	{ .compatible = "mediatek,mt6897-lpm", .data = &mt6897_lpm_data },
	{ }
};

static struct platform_driver mtk_lpm_driver = {
	.probe = mtk_lpm_probe,
	.driver = {
		.name = "mtk-lpm",
		.of_match_table = mtk_lpm_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mtk_lpm_driver);
