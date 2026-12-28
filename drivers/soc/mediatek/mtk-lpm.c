// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek Low-Power Management (LPM) PSCI CPU idle enablement
 *
 * On MediaTek SoCs such as MT6897, Preloader/LK loads the SPM and MCUPM
 * firmware before Linux boots, and Trusted Firmware-A (TF-A) gates PSCI
 * CPU_SUSPEND power-state validation behind both a post-reset boot delay
 * (CNTPCT_EL0 >= 0x1efe9201, 40.0 s at 13 MHz) and an AP/MCUPM handshake:
 *   1. Clear the CPU PM sysram payload area (preserving the 8-byte header).
 *   2. Synchronize the arch-counter / sched_clock base into MCUPM MBOX 4
 *      (slots 12..15) so MCUPM's MCDI task completes initialization and
 *      moves TASK_STA from INIT (1) to INIT_FINISH/WAIT (2/3) once TF-A
 *      sets AP_READY=1 in MBOX 3.
 *   3. Register the SPM wakeup interrupt and pass its GIC hwirq to TF-A so
 *      SPM can pend it on system wakeup.
 *   4. Register CIRQ-preserved interrupts (irq-remain) with TF-A so wake
 *      interrupts are not lost when MCUSYS and the GIC power down.
 *   5. Initialize SPM resource-control defaults and resource constraints.
 *   6. Wrap cpuidle-psci ->enter_s2idle callbacks to bracket s2idle entries
 *      with SUSPEND_SRC SET/CLR SMCs, and add a CPU latency QoS barrier so
 *      runtime idle governors never select the suspend-only s2idle state.
 *   7. Keep runtime PSCI states disabled until both TF-A's boot delay and
 *      MCUPM's MCDI ready state are satisfied, then arm the requested depth.
 *
 * The mtk_lpm.max_depth parameter (boot cmdline or sysfs) gates how deep
 * PSCI idle is allowed to go (0=WFI only, 1=cpu-off, 2=cluster-off,
 * 3=mcusys-off, 4=system-*, 5=s2idle) for staged bring-up on hardware.
 */

#include <linux/arm-smccc.h>
#include <linux/array_size.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clocksource.h>
#include <linux/cpu_pm.h>
#include <linux/cpuidle.h>
#include <linux/cpumask.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/percpu.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_qos.h>
#include <linux/psci.h>
#include <linux/sched/clock.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/timecounter.h>
#include <linux/workqueue.h>

#include <asm/arch_timer.h>
#include <asm/cpuidle.h>
#include <uapi/linux/psci.h>

#define MTK_LPM_SMC_MAGIC			0xDA000000UL
#define MTK_LPM_SMC_UID(user, id) \
	(MTK_LPM_SMC_MAGIC | (((unsigned long)(user) & 0xffUL) << 16) | \
	 ((unsigned long)(id) & 0xffffUL))

/* LPM SMC action flags */
#define MTK_LPM_SMC_ACT_SET			BIT(0)
#define MTK_LPM_SMC_ACT_CLR			BIT(1)
#define MTK_LPM_SMC_ACT_GET			BIT(2)
#define MTK_LPM_SMC_ACT_PUSH			BIT(3)
#define MTK_LPM_SMC_ACT_SUBMIT			BIT(5)

/* LPM SMC user groups */
#define MTK_LPM_USER_CPU_PM			0
#define MTK_LPM_USER_SPM_DBG			1
#define MTK_LPM_USER_SPM			2
#define MTK_LPM_USER_CPU_PM_LP			3

/* CPU_PM SMC IDs */
#define MTK_LPM_CPU_PM_MCUSYS_STATUS		0
#define MTK_LPM_CPU_PM_IRQ_REMAIN_ALLOC		2
#define MTK_LPM_CPU_PM_IRQ_REMAIN_ADD		3
#define MTK_LPM_CPU_PM_IRQ_REMAIN_SUBMIT	4
#define MTK_LPM_CPU_PM_VALIDATE_PWR_STATE	5

/* SPM_DBG SMC IDs */
#define MTK_LPM_SPM_DBG_DOE_RESOURCE_CTRL	17
#define MTK_LPM_SPM_DBG_DOE_RC			18

/* SPM SMC IDs */
#define MTK_LPM_SPM_FW_TYPE			3
#define MTK_LPM_SPM_SET_PENDING_IRQ_INIT	5

/* CPU_PM_LP SMC IDs */
#define MTK_LPM_CPU_PM_LP_CPC_COMMAND		0
#define MTK_LPM_CPU_PM_LP_IRQS_REMAIN_ALLOC	1
#define MTK_LPM_CPU_PM_LP_IRQS_REMAIN_CTRL	2
#define MTK_LPM_CPU_PM_LP_IRQS_REMAIN_IRQ	3
#define MTK_LPM_CPU_PM_LP_IRQS_REMAIN_WAKE_CAT	4
#define MTK_LPM_CPU_PM_LP_IRQS_REMAIN_WAKE_SRC	5
#define MTK_LPM_CPU_PM_LP_SUSPEND_SRC		6

/* CPC configuration sub-commands */
#define MTK_LPM_CPC_EVENT_CONFIG		2
#define MTK_LPM_CPC_CONFIG_TIME_SYNC		2

/* CPU PM sysram debug offsets (lpm_dbg_syssram_v1) */
#define MTK_LPM_SYSRAM_CPUSYS_CNT		0x1e8
#define MTK_LPM_SYSRAM_CPU_ONLINE		0x1f8

/*
 * MCUPM shared mailbox SRAM window (MBOX 3 at +0x00 and MBOX 4 at +0xa0):
 *   - MBOX 3 holds the AP/MCUPM MCDI ready and task-state slots.
 *   - MBOX 4 slots 12..15 hold the 64-bit arch-counter / sched_clock base;
 *     MCUPM's MCDI task waits for a non-zero version header in TS_H before
 *     advancing TASK_STA from INIT (1) to INIT_FINISH (2) / WAIT (3).
 */
#define MTK_MCUPM_MBOX_AP_READY			0x00
#define MTK_MCUPM_MBOX_TASK_STA			0x20
#define MTK_MCUPM_MBOX_TS_TICK_H		0xd0
#define MTK_MCUPM_MBOX_TS_TICK_L		0xd4
#define MTK_MCUPM_MBOX_TS_H			0xd8
#define MTK_MCUPM_MBOX_TS_L			0xdc
#define MTK_MCUPM_MBOX_MIN_SIZE			0xe0

#define MTK_MCUPM_TASK_INIT			1U
#define MTK_MCUPM_TASK_INIT_FINISH		2U

#define MTK_MCUPM_TS_HEADER_FREEZE		BIT(31)
#define MTK_MCUPM_TS_HEADER_VER_MASK		GENMASK(30, 28)
#define MTK_MCUPM_TS_VAL_HI_MASK		GENMASK(27, 0)
#define MTK_MCUPM_TS_MAX_VER			7U
#define MTK_MCUPM_TS_REFRESH_MS			(30U * 60U * MSEC_PER_SEC)

/*
 * MT6897 TF-A rejects PSCI CPU_SUSPEND until CNTPCT_EL0 reaches 0x1efe9201
 * (40.0 s post-reset at 13 MHz) and MCUPM reports TASK_STA >= INIT_FINISH.
 */
#define MT6897_TFA_BOOT_DELAY_TICKS		0x1efe9201ULL
#define MTK_LPM_ARM_MARGIN_MS			50U
#define MTK_LPM_MCUPM_POLL_MS			200U
#define MTK_LPM_MCUPM_POLL_RETRIES		25U

/* Consecutive rejections with zero successes before disabling a state */
#define MTK_LPM_MAX_REJECT_STREAK		8U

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
	u64 tfa_boot_delay_ticks;
	const struct mtk_lpm_irq_remain *irq_remain;
	size_t num_irq_remain;
};

struct mtk_lpm_cpu_state {
	u32 state_param[CPUIDLE_STATE_MAX];
	u8 state_depth[CPUIDLE_STATE_MAX];
	u16 reject_streak[CPUIDLE_STATE_MAX];
	int reject_err[CPUIDLE_STATE_MAX];
	bool reject_from_cpu_pm[CPUIDLE_STATE_MAX];
	bool succeeded[CPUIDLE_STATE_MAX];
	bool tripped[CPUIDLE_STATE_MAX];
	atomic_t trip_pending[CPUIDLE_STATE_MAX];
	bool bound;
};

struct mtk_lpm {
	struct device *dev;
	const struct mtk_lpm_soc_data *soc;
	void __iomem *sysram;
	resource_size_t sysram_size;
	void __iomem *mcupm_mbox;
	struct pm_qos_request s2idle_qos_req;
	struct work_struct reject_work;
	struct delayed_work arm_work;
	struct delayed_work ts_work;
	/* Protects ts_tc, ts_ver, and MBOX 4 timesync slot updates */
	spinlock_t ts_lock;
	struct cyclecounter ts_cc;
	struct timecounter ts_tc;
	u8 ts_ver;
	unsigned int mcupm_poll_retries;
	unsigned int active_depth;
	bool boot_armed;
	bool s2idle_qos_active;
	bool psci_unlocked;
};

static DEFINE_PER_CPU(struct mtk_lpm_cpu_state, mtk_lpm_cpu_states);
static DEFINE_MUTEX(mtk_lpm_lock);
static struct mtk_lpm *mtk_lpm_active;

/*
 * Default to system deep idle (depth 4); can be overridden via kernel cmdline
 * or sysfs (0=WFI, 1=cpu-off, 2=cluster-off, 3=mcusys-off, 4=system-*, 5=s2idle).
 * A per-CPU circuit breaker disables any state that repeatedly fails with
 * zero successes, preventing rejected-SMC spin loops.
 */
static unsigned int mtk_lpm_max_depth = MTK_LPM_DEPTH_SYSTEM;

static __cpuidle unsigned long mtk_lpm_smc(u8 user, u16 id, unsigned long a2,
					   unsigned long a3, unsigned long a4)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_MTK_LPM_CONTROL, MTK_LPM_SMC_UID(user, id),
		      a2, a3, a4, 0, 0, 0, &res);

	return res.a0;
}

static bool mtk_lpm_smc_failed(unsigned long ret)
{
	return (long)ret < 0 || (s32)ret < 0;
}

static __cpuidle void mtk_lpm_wfi_fallback(void)
{
	ct_cpuidle_enter();
	cpu_do_idle();
	ct_cpuidle_exit();
}

static __cpuidle int mtk_lpm_enter_idle(struct cpuidle_device *dev,
					struct cpuidle_driver *drv, int idx)
{
	struct mtk_lpm_cpu_state *cs = this_cpu_ptr(&mtk_lpm_cpu_states);
	struct mtk_lpm *lpm = READ_ONCE(mtk_lpm_active);
	bool from_cpu_pm = false;
	int ret;

	if (unlikely(idx <= 0 || idx >= CPUIDLE_STATE_MAX))
		return -1;

	/*
	 * Never invoke the suspend-only s2idle state from runtime idle, and
	 * stop hitting TF-A as soon as this state's rejection breaker trips.
	 */
	if (unlikely(cs->state_depth[idx] == MTK_LPM_DEPTH_S2IDLE ||
		     READ_ONCE(cs->tripped[idx]))) {
		mtk_lpm_wfi_fallback();
		return 0;
	}

	ret = cpu_pm_enter();
	if (unlikely(ret)) {
		from_cpu_pm = true;
	} else {
		ret = psci_cpu_suspend_enter(cs->state_param[idx]);
		cpu_pm_exit();
	}

	if (unlikely(ret)) {
		if (!cs->succeeded[idx] &&
		    ++cs->reject_streak[idx] >= MTK_LPM_MAX_REJECT_STREAK) {
			cs->reject_err[idx] = ret;
			cs->reject_from_cpu_pm[idx] = from_cpu_pm;
			WRITE_ONCE(cs->tripped[idx], true);
			atomic_set(&cs->trip_pending[idx], 1);
			if (lpm)
				schedule_work(&lpm->reject_work);
			mtk_lpm_wfi_fallback();
		}
		return -1;
	}

	cs->reject_streak[idx] = 0;
	cs->succeeded[idx] = true;
	return idx;
}

static __cpuidle int mtk_lpm_enter_s2idle(struct cpuidle_device *dev,
					  struct cpuidle_driver *drv, int idx)
{
	struct mtk_lpm_cpu_state *cs = this_cpu_ptr(&mtk_lpm_cpu_states);
	struct mtk_lpm *lpm = READ_ONCE(mtk_lpm_active);
	int target = 0, j, ret;

	if (unlikely(idx <= 0 || idx >= CPUIDLE_STATE_MAX)) {
		mtk_lpm_wfi_fallback();
		return idx;
	}

	if (lpm && READ_ONCE(lpm->psci_unlocked)) {
		unsigned int depth = READ_ONCE(lpm->active_depth);

		for (j = idx; j >= 1; j--) {
			if (cs->state_depth[j] > depth)
				continue;
			if (READ_ONCE(cs->tripped[j]))
				continue;
			if (cs->state_depth[j] != MTK_LPM_DEPTH_S2IDLE &&
			    dev->states_usage[j].disable)
				continue;
			target = j;
			break;
		}
	}

	if (target > 0) {
		bool is_s2idle = cs->state_depth[target] == MTK_LPM_DEPTH_S2IDLE;

		if (is_s2idle)
			mtk_lpm_smc(MTK_LPM_USER_CPU_PM_LP,
				    MTK_LPM_CPU_PM_LP_SUSPEND_SRC,
				    MTK_LPM_SMC_ACT_SET,
				    smp_processor_id(), 0);

		ret = cpu_pm_enter();
		if (!ret) {
			ret = psci_cpu_suspend_enter(cs->state_param[target]);
			cpu_pm_exit();
		}

		if (is_s2idle)
			mtk_lpm_smc(MTK_LPM_USER_CPU_PM_LP,
				    MTK_LPM_CPU_PM_LP_SUSPEND_SRC,
				    MTK_LPM_SMC_ACT_CLR,
				    smp_processor_id(), 0);

		if (!ret)
			return idx;
	}

	/*
	 * Always wait for an interrupt in WFI if PSCI is disabled or rejected
	 * so s2idle never spins tick_freeze()/tick_unfreeze() in a tight loop.
	 */
	mtk_lpm_wfi_fallback();
	return idx;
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

static void mtk_lpm_register_irq_remain(struct device *dev,
					const struct mtk_lpm_soc_data *soc)
{
	unsigned long ret_pm, ret_lp;
	size_t i;

	if (!soc->num_irq_remain)
		return;

	ret_pm = mtk_lpm_smc(MTK_LPM_USER_CPU_PM,
			     MTK_LPM_CPU_PM_IRQ_REMAIN_ALLOC,
			     soc->num_irq_remain, 0, 0);
	ret_lp = mtk_lpm_smc(MTK_LPM_USER_CPU_PM_LP,
			     MTK_LPM_CPU_PM_LP_IRQS_REMAIN_ALLOC,
			     MTK_LPM_SMC_ACT_SET, soc->num_irq_remain, 0);
	if (mtk_lpm_smc_failed(ret_pm) || mtk_lpm_smc_failed(ret_lp))
		dev_warn(dev, "irq-remain alloc returned pm=%#lx lp=%#lx\n",
			 ret_pm, ret_lp);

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

	ret_pm = mtk_lpm_smc(MTK_LPM_USER_CPU_PM,
			     MTK_LPM_CPU_PM_IRQ_REMAIN_SUBMIT, 0, 0, 0);
	ret_lp = mtk_lpm_smc(MTK_LPM_USER_CPU_PM_LP,
			     MTK_LPM_CPU_PM_LP_IRQS_REMAIN_CTRL,
			     MTK_LPM_SMC_ACT_SUBMIT, 0, 0);
	if (mtk_lpm_smc_failed(ret_pm) || mtk_lpm_smc_failed(ret_lp))
		dev_warn(dev, "irq-remain submit returned pm=%#lx lp=%#lx\n",
			 ret_pm, ret_lp);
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

static void mtk_lpm_reject_work(struct work_struct *work)
{
	struct mtk_lpm *lpm = container_of(work, struct mtk_lpm, reject_work);
	bool disabled_any = false;
	unsigned int cpu;

	mutex_lock(&mtk_lpm_lock);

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
			unsigned long val_get;
			u32 online = 0, cpusys = 0;

			if (!atomic_xchg(&cs->trip_pending[idx], 0))
				continue;

			if (cs->state_depth[idx] != MTK_LPM_DEPTH_S2IDLE) {
				cpuidle_driver_state_disabled(drv, idx, true);
				disabled_any = true;
			}

			val_get = mtk_lpm_smc(MTK_LPM_USER_CPU_PM,
					      MTK_LPM_CPU_PM_VALIDATE_PWR_STATE,
					      MTK_LPM_SMC_ACT_GET, 0, 0);
			if (lpm->sysram &&
			    lpm->sysram_size >= MTK_LPM_SYSRAM_CPU_ONLINE + 4) {
				cpusys = readl(lpm->sysram +
					       MTK_LPM_SYSRAM_CPUSYS_CNT);
				online = readl(lpm->sysram +
					       MTK_LPM_SYSRAM_CPU_ONLINE);
			}

			dev_warn(lpm->dev,
				 "cpu%u state%d (%s, param=%#x) rejected %u times (ret=%d, src=%s, valid=%d, validate=%#lx, online=%#x, cpusys=%#x); disabled\n",
				 cpu, idx, drv->states[idx].name,
				 cs->state_param[idx], cs->reject_streak[idx],
				 cs->reject_err[idx],
				 cs->reject_from_cpu_pm[idx] ? "cpu_pm" : "psci",
				 psci_power_state_is_valid(cs->state_param[idx]),
				 val_get, online, cpusys);
		}
	}

	if (disabled_any) {
		cpuidle_pause_and_lock();
		cpuidle_resume_and_unlock();
	}

	mutex_unlock(&mtk_lpm_lock);
}

static int mtk_lpm_apply_depth_locked(struct mtk_lpm *lpm, unsigned int depth)
{
	unsigned int cpu;
	int idx;

	if (depth >= MTK_LPM_DEPTH_CPU && !lpm->psci_unlocked) {
		unsigned long val_before, smc_ret, val_after, spm_fw, mcusys_sta;

		val_before = mtk_lpm_smc(MTK_LPM_USER_CPU_PM,
					 MTK_LPM_CPU_PM_VALIDATE_PWR_STATE,
					 MTK_LPM_SMC_ACT_GET, 0, 0);

		cpuidle_pause_and_lock();
		smc_ret = mtk_lpm_smc(MTK_LPM_USER_CPU_PM,
				      MTK_LPM_CPU_PM_VALIDATE_PWR_STATE,
				      MTK_LPM_SMC_ACT_SET, PSCI_RET_SUCCESS, 0);
		cpuidle_resume_and_unlock();

		val_after = mtk_lpm_smc(MTK_LPM_USER_CPU_PM,
					MTK_LPM_CPU_PM_VALIDATE_PWR_STATE,
					MTK_LPM_SMC_ACT_GET, 0, 0);
		spm_fw = mtk_lpm_smc(MTK_LPM_USER_SPM, MTK_LPM_SPM_FW_TYPE,
				     MTK_LPM_SMC_ACT_GET, 0, 0);
		mcusys_sta = mtk_lpm_smc(MTK_LPM_USER_CPU_PM,
					 MTK_LPM_CPU_PM_MCUSYS_STATUS,
					 MTK_LPM_SMC_ACT_GET, 0, 0);

		dev_info(lpm->dev,
			 "TF-A unlock: validate %#lx->%#lx (set=%#lx), spm_fw=%#lx, mcusys=%#lx\n",
			 val_before, val_after, smc_ret, spm_fw, mcusys_sta);

		if (mtk_lpm_smc_failed(smc_ret) || smc_ret) {
			dev_err(lpm->dev,
				"TF-A rejected PSCI power-state unlock: %#lx (s32=%d)\n",
				smc_ret, (s32)smc_ret);
			return -EOPNOTSUPP;
		}

		WRITE_ONCE(lpm->psci_unlocked, true);
	}

	/* Reset rejection breakers and update active depth while CPUs are out of idle. */
	cpuidle_pause_and_lock();
	for_each_possible_cpu(cpu) {
		struct mtk_lpm_cpu_state *cs = per_cpu_ptr(&mtk_lpm_cpu_states, cpu);

		if (!cs->bound)
			continue;

		for (idx = 1; idx < CPUIDLE_STATE_MAX; idx++) {
			cs->reject_streak[idx] = 0;
			WRITE_ONCE(cs->tripped[idx], false);
			atomic_set(&cs->trip_pending[idx], 0);
		}
	}
	WRITE_ONCE(lpm->active_depth, depth);
	cpuidle_resume_and_unlock();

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
			bool disable;

			/*
			 * Keep the suspend-only s2idle state enabled so s2idle
			 * always enters mtk_lpm_enter_s2idle() with the tick
			 * frozen (falling back to WFI when depth < 5).
			 */
			if (cs->state_depth[idx] == MTK_LPM_DEPTH_S2IDLE)
				disable = false;
			else
				disable = !lpm->psci_unlocked ||
					  cs->state_depth[idx] > depth;

			cpuidle_driver_state_disabled(drv, idx, disable);
		}
	}

	/* Wake idle CPUs so newly disabled deeper states take effect immediately. */
	cpuidle_pause_and_lock();
	cpuidle_resume_and_unlock();

	if (lpm->boot_armed)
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
						  &param)) {
				cs->state_param[state_idx] = param;
				cs->state_depth[state_idx] =
					mtk_lpm_psci_state_depth(param);
			} else {
				cs->state_param[state_idx] = 0;
				cs->state_depth[state_idx] = MTK_LPM_DEPTH_CPU;
			}

			of_node_put(state_np);

			/* Keep every PSCI state disabled until callbacks are bound. */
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
		struct device_node *idle_np;

		idle_np = of_find_compatible_node(NULL, NULL, "arm,idle-state");
		if (idle_np) {
			of_node_put(idle_np);
			return -EPROBE_DEFER;
		}
		dev_warn(lpm->dev,
			 "psci_idle driver not registered; skipping PSCI unlock\n");
		return -ENODEV;
	}

	if (s2idle_barrier_us) {
		cpu_latency_qos_add_request(&lpm->s2idle_qos_req,
					    s2idle_barrier_us);
		lpm->s2idle_qos_active = true;
	}

	cpuidle_pause_and_lock();
	WRITE_ONCE(mtk_lpm_active, lpm);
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
			drv->states[idx].enter = mtk_lpm_enter_idle;
			if (drv->states[idx].enter_s2idle)
				drv->states[idx].enter_s2idle = mtk_lpm_enter_s2idle;
		}
	}
	cpuidle_resume_and_unlock();

	return 0;
}

static u64 mtk_lpm_read_cntpct(void)
{
#ifdef CONFIG_ARM64
	return __arch_counter_get_cntpct_stable();
#else
	return arch_timer_read_counter();
#endif
}

static u64 mtk_lpm_ts_read(struct cyclecounter *cc)
{
	return mtk_lpm_read_cntpct();
}

static void mtk_lpm_timesync_update(struct mtk_lpm *lpm, bool freeze)
{
	unsigned long flags;
	u32 header;
	u64 tick, ts;

	if (!lpm->mcupm_mbox || !lpm->ts_cc.mult)
		return;

	spin_lock_irqsave(&lpm->ts_lock, flags);

	ts = timecounter_read(&lpm->ts_tc);
	tick = lpm->ts_tc.cycle_last;

	lpm->ts_ver = (lpm->ts_ver % MTK_MCUPM_TS_MAX_VER) + 1;
	header = FIELD_PREP(MTK_MCUPM_TS_HEADER_VER_MASK, lpm->ts_ver);
	if (freeze)
		header |= MTK_MCUPM_TS_HEADER_FREEZE;

	/*
	 * MCUPM polls TS_H for a version change and then verifies that TICK_H
	 * and TS_H carry the same version. Device MMIO writel() orders all
	 * four stores so TS_H becomes visible last.
	 */
	writel(header | (u32)((tick >> 32) & MTK_MCUPM_TS_VAL_HI_MASK),
	       lpm->mcupm_mbox + MTK_MCUPM_MBOX_TS_TICK_H);
	writel(lower_32_bits(tick),
	       lpm->mcupm_mbox + MTK_MCUPM_MBOX_TS_TICK_L);
	writel(lower_32_bits(ts),
	       lpm->mcupm_mbox + MTK_MCUPM_MBOX_TS_L);
	writel(header | (u32)((ts >> 32) & MTK_MCUPM_TS_VAL_HI_MASK),
	       lpm->mcupm_mbox + MTK_MCUPM_MBOX_TS_H);

	spin_unlock_irqrestore(&lpm->ts_lock, flags);
}

static void mtk_lpm_ts_work(struct work_struct *work)
{
	struct mtk_lpm *lpm = container_of(work, struct mtk_lpm, ts_work.work);

	mtk_lpm_timesync_update(lpm, false);
	schedule_delayed_work(&lpm->ts_work,
			      msecs_to_jiffies(MTK_MCUPM_TS_REFRESH_MS));
}

static void mtk_lpm_timesync_init(struct mtk_lpm *lpm)
{
	u32 freq;

	if (!lpm->mcupm_mbox)
		return;

	freq = arch_timer_get_cntfrq();
	if (!freq) {
		dev_warn(lpm->dev,
			 "arch timer frequency is zero; skipping MCUPM timesync\n");
		return;
	}

	lpm->ts_cc.read = mtk_lpm_ts_read;
	lpm->ts_cc.mask = CLOCKSOURCE_MASK(56);
	clocks_calc_mult_shift(&lpm->ts_cc.mult, &lpm->ts_cc.shift,
			       freq, NSEC_PER_SEC, 3600);
	timecounter_init(&lpm->ts_tc, &lpm->ts_cc, sched_clock());

	mtk_lpm_timesync_update(lpm, false);
	schedule_delayed_work(&lpm->ts_work,
			      msecs_to_jiffies(MTK_MCUPM_TS_REFRESH_MS));
}

static void mtk_lpm_kick_mcupm_handshake(struct mtk_lpm *lpm)
{
	unsigned long flags;
	u32 ap_ready, task_sta;

	if (!lpm->mcupm_mbox || !psci_ops.cpu_suspend)
		return;

	ap_ready = readl(lpm->mcupm_mbox + MTK_MCUPM_MBOX_AP_READY);
	task_sta = readl(lpm->mcupm_mbox + MTK_MCUPM_MBOX_TASK_STA);
	if (ap_ready || task_sta != MTK_MCUPM_TASK_INIT)
		return;

	/*
	 * TF-A writes AP_READY=1 to MBOX 3 during its first PSCI CPU_SUSPEND
	 * validation pass (returning -EINVAL while its boot gate is closed).
	 * Issue one standby-state probe so MCUPM finishes MCDI initialization
	 * well before runtime PSCI idle states are armed.
	 */
	local_irq_save(flags);
	psci_ops.cpu_suspend(0, 0);
	local_irq_restore(flags);
}

static unsigned int mtk_lpm_remaining_boot_delay_ms(const struct mtk_lpm *lpm)
{
	u64 now, delta, freq;

	if (!lpm->soc->tfa_boot_delay_ticks)
		return 0;

	now = mtk_lpm_read_cntpct();
	if (now >= lpm->soc->tfa_boot_delay_ticks)
		return 0;

	freq = arch_timer_get_cntfrq();
	if (!freq)
		return 0;

	delta = lpm->soc->tfa_boot_delay_ticks - now;
	return (unsigned int)div64_u64(delta * MSEC_PER_SEC, freq) +
	       MTK_LPM_ARM_MARGIN_MS;
}

static void mtk_lpm_arm_work(struct work_struct *work)
{
	struct mtk_lpm *lpm = container_of(work, struct mtk_lpm, arm_work.work);
	unsigned int delay_ms;
	u32 task_sta = 0;

	mutex_lock(&mtk_lpm_lock);

	if (!mtk_lpm_max_depth) {
		mutex_unlock(&mtk_lpm_lock);
		return;
	}

	delay_ms = mtk_lpm_remaining_boot_delay_ms(lpm);
	if (delay_ms) {
		schedule_delayed_work(&lpm->arm_work, msecs_to_jiffies(delay_ms));
		mutex_unlock(&mtk_lpm_lock);
		return;
	}

	if (lpm->mcupm_mbox) {
		mtk_lpm_kick_mcupm_handshake(lpm);
		task_sta = readl(lpm->mcupm_mbox + MTK_MCUPM_MBOX_TASK_STA);
		if (task_sta < MTK_MCUPM_TASK_INIT_FINISH) {
			if (++lpm->mcupm_poll_retries <= MTK_LPM_MCUPM_POLL_RETRIES) {
				schedule_delayed_work(&lpm->arm_work,
						      msecs_to_jiffies(MTK_LPM_MCUPM_POLL_MS));
				mutex_unlock(&mtk_lpm_lock);
				return;
			}
			dev_warn(lpm->dev,
				 "MCUPM MCDI not ready after %u ms (ap_ready=%u, task_sta=%u); keeping WFI\n",
				 MTK_LPM_MCUPM_POLL_RETRIES * MTK_LPM_MCUPM_POLL_MS,
				 readl(lpm->mcupm_mbox + MTK_MCUPM_MBOX_AP_READY),
				 task_sta);
			mutex_unlock(&mtk_lpm_lock);
			return;
		}
	}

	if (mtk_lpm_apply_depth_locked(lpm, mtk_lpm_max_depth)) {
		mtk_lpm_max_depth = MTK_LPM_DEPTH_WFI;
		mtk_lpm_apply_depth_locked(lpm, MTK_LPM_DEPTH_WFI);
		lpm->boot_armed = true;
	} else {
		lpm->boot_armed = true;
		dev_info(lpm->dev,
			 "armed PSCI idle max_depth=%u (mcupm task_sta=%u)\n",
			 mtk_lpm_max_depth, task_sta);
	}

	mutex_unlock(&mtk_lpm_lock);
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
	if (!mtk_lpm_active) {
		mtk_lpm_max_depth = depth;
		mutex_unlock(&mtk_lpm_lock);
		return 0;
	}

	if (depth == MTK_LPM_DEPTH_WFI) {
		cancel_delayed_work(&mtk_lpm_active->arm_work);
		ret = mtk_lpm_apply_depth_locked(mtk_lpm_active, depth);
		if (!ret)
			mtk_lpm_max_depth = depth;
		mutex_unlock(&mtk_lpm_lock);
		return ret;
	}

	if (!mtk_lpm_active->boot_armed) {
		unsigned int delay_ms =
			mtk_lpm_remaining_boot_delay_ms(mtk_lpm_active);

		mtk_lpm_max_depth = depth;
		mtk_lpm_active->mcupm_poll_retries = 0;
		mod_delayed_work(system_wq, &mtk_lpm_active->arm_work,
				 msecs_to_jiffies(delay_ms));
		mutex_unlock(&mtk_lpm_lock);
		return 0;
	}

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

static int mtk_lpm_check_psci_idle(struct device *dev)
{
	struct device_node *idle_np;
	unsigned int cpu;

	for_each_possible_cpu(cpu) {
		struct cpuidle_device *cdev = per_cpu(cpuidle_devices, cpu);
		struct cpuidle_driver *drv;

		if (!cdev)
			continue;

		drv = cpuidle_get_cpu_driver(cdev);
		if (drv && drv->name && !strcmp(drv->name, "psci_idle") &&
		    drv->state_count > 1)
			return 0;
	}

	idle_np = of_find_compatible_node(NULL, NULL, "arm,idle-state");
	if (idle_np) {
		of_node_put(idle_np);
		return -EPROBE_DEFER;
	}

	dev_warn(dev, "psci_idle driver not registered; skipping PSCI unlock\n");
	return -ENODEV;
}

static int mtk_lpm_probe(struct platform_device *pdev)
{
	const struct mtk_lpm_soc_data *soc;
	struct device *dev = &pdev->dev;
	struct arm_smccc_res psci_res;
	struct resource *res;
	void __iomem *sysram;
	struct irq_data *irq_d;
	struct mtk_lpm *lpm;
	unsigned long spm_irq_ret, cpc_sync_ret;
	u32 hdr0 = 0, hdr1 = 0;
	int spm_irq, migrate_type, ret;
	bool spm_irq_wake = false;

	soc = of_device_get_match_data(dev);
	if (!soc)
		return -EINVAL;

	ret = mtk_lpm_check_psci_idle(dev);
	if (ret)
		return ret;

	lpm = devm_kzalloc(dev, sizeof(*lpm), GFP_KERNEL);
	if (!lpm)
		return -ENOMEM;
	lpm->dev = dev;
	lpm->soc = soc;
	spin_lock_init(&lpm->ts_lock);
	INIT_WORK(&lpm->reject_work, mtk_lpm_reject_work);
	INIT_DELAYED_WORK(&lpm->arm_work, mtk_lpm_arm_work);
	INIT_DELAYED_WORK(&lpm->ts_work, mtk_lpm_ts_work);
	platform_set_drvdata(pdev, lpm);

	sysram = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(sysram))
		return PTR_ERR(sysram);
	lpm->sysram = sysram;
	lpm->sysram_size = resource_size(res);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res) {
		resource_size_t mbox_size = resource_size(res);

		if (mbox_size < MTK_MCUPM_MBOX_MIN_SIZE) {
			dev_warn(dev, "mcupm-mbox resource too small (%pa)\n",
				 &mbox_size);
		} else {
			void __iomem *mbox;

			mbox = devm_ioremap_resource(dev, res);
			if (IS_ERR(mbox))
				return PTR_ERR(mbox);
			lpm->mcupm_mbox = mbox;
		}
	}

	if (lpm->sysram_size >= 8) {
		hdr0 = readl(sysram);
		hdr1 = readl(sysram + 4);
	}

	if (lpm->sysram_size > soc->sysram_info_offset) {
		memset_io(sysram + soc->sysram_info_offset, 0,
			  lpm->sysram_size - soc->sysram_info_offset);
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
	else
		spm_irq_wake = true;

	irq_d = irq_get_irq_data(spm_irq);
	if (!irq_d) {
		if (spm_irq_wake)
			disable_irq_wake(spm_irq);
		return -EINVAL;
	}

	spm_irq_ret = mtk_lpm_smc(MTK_LPM_USER_SPM,
				  MTK_LPM_SPM_SET_PENDING_IRQ_INIT,
				  MTK_LPM_SMC_ACT_SET,
				  irqd_to_hwirq(irq_d), 0);
	if (mtk_lpm_smc_failed(spm_irq_ret) || spm_irq_ret)
		dev_warn(dev, "TF-A rejected SPM pending IRQ %lu: %#lx\n",
			 irqd_to_hwirq(irq_d), spm_irq_ret);

	mtk_lpm_register_irq_remain(dev, soc);
	mtk_lpm_init_spm_constraints(soc);

	cpc_sync_ret = mtk_lpm_smc(MTK_LPM_USER_CPU_PM_LP,
				   MTK_LPM_CPU_PM_LP_CPC_COMMAND,
				   MTK_LPM_CPC_EVENT_CONFIG,
				   MTK_LPM_CPC_CONFIG_TIME_SYNC, 0);

	arm_smccc_smc(PSCI_1_0_FN_PSCI_FEATURES, PSCI_0_2_FN64_CPU_SUSPEND,
		      0, 0, 0, 0, 0, 0, &psci_res);
	migrate_type = psci_ops.migrate_info_type ?
		       psci_ops.migrate_info_type() : -1;

	dev_info(dev,
		 "init: sysram=%#x/%#x, spm_irq=%lu(ret=%#lx), cpc_sync=%#lx, psci_feat=%#lx, migrate=%d, tos_cpu0=%d\n",
		 hdr0, hdr1, irqd_to_hwirq(irq_d), spm_irq_ret, cpc_sync_ret,
		 psci_res.a0, migrate_type, psci_tos_resident_on(0));

	mtk_lpm_timesync_init(lpm);
	mtk_lpm_kick_mcupm_handshake(lpm);

	mutex_lock(&mtk_lpm_lock);
	ret = mtk_lpm_setup_cpuidle(lpm);
	if (!ret) {
		unsigned int delay_ms = mtk_lpm_remaining_boot_delay_ms(lpm);
		u32 task_sta = lpm->mcupm_mbox ?
			readl(lpm->mcupm_mbox + MTK_MCUPM_MBOX_TASK_STA) :
			MTK_MCUPM_TASK_INIT_FINISH;

		/* Start cleanly at WFI with s2idle state bound before arming. */
		mtk_lpm_apply_depth_locked(lpm, MTK_LPM_DEPTH_WFI);

		if (mtk_lpm_max_depth == MTK_LPM_DEPTH_WFI) {
			lpm->boot_armed = true;
		} else if (!delay_ms && task_sta >= MTK_MCUPM_TASK_INIT_FINISH) {
			lpm->boot_armed = true;
			if (mtk_lpm_apply_depth_locked(lpm, mtk_lpm_max_depth)) {
				mtk_lpm_max_depth = MTK_LPM_DEPTH_WFI;
				mtk_lpm_apply_depth_locked(lpm, MTK_LPM_DEPTH_WFI);
			}
		} else {
			unsigned int wait_ms = delay_ms ? delay_ms :
					       MTK_LPM_MCUPM_POLL_MS;

			dev_info(dev,
				 "deferring PSCI depth %u for %u ms (mcupm ap_ready=%u, task_sta=%u)\n",
				 mtk_lpm_max_depth, wait_ms,
				 lpm->mcupm_mbox ?
				 readl(lpm->mcupm_mbox + MTK_MCUPM_MBOX_AP_READY) : 0,
				 task_sta);
			schedule_delayed_work(&lpm->arm_work,
					      msecs_to_jiffies(wait_ms));
		}
	}
	mutex_unlock(&mtk_lpm_lock);

	if (ret) {
		cancel_delayed_work_sync(&lpm->ts_work);
		if (lpm->s2idle_qos_active) {
			cpu_latency_qos_remove_request(&lpm->s2idle_qos_req);
			lpm->s2idle_qos_active = false;
		}
		if (spm_irq_wake)
			disable_irq_wake(spm_irq);
	}

	return ret;
}

static int mtk_lpm_suspend_noirq(struct device *dev)
{
	struct mtk_lpm *lpm = dev_get_drvdata(dev);

	if (lpm && lpm->mcupm_mbox) {
		cancel_delayed_work_sync(&lpm->ts_work);
		mtk_lpm_timesync_update(lpm, true);
	}

	return 0;
}

static int mtk_lpm_resume_noirq(struct device *dev)
{
	struct mtk_lpm *lpm = dev_get_drvdata(dev);

	if (lpm && lpm->mcupm_mbox && lpm->ts_cc.mult) {
		unsigned long flags;

		spin_lock_irqsave(&lpm->ts_lock, flags);
		timecounter_init(&lpm->ts_tc, &lpm->ts_cc, sched_clock());
		spin_unlock_irqrestore(&lpm->ts_lock, flags);

		mtk_lpm_timesync_update(lpm, false);
		schedule_delayed_work(&lpm->ts_work,
				      msecs_to_jiffies(MTK_MCUPM_TS_REFRESH_MS));
	}

	return 0;
}

static DEFINE_NOIRQ_DEV_PM_OPS(mtk_lpm_pm_ops,
			       mtk_lpm_suspend_noirq,
			       mtk_lpm_resume_noirq);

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
	.tfa_boot_delay_ticks = MT6897_TFA_BOOT_DELAY_TICKS,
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
		.pm = pm_sleep_ptr(&mtk_lpm_pm_ops),
		.suppress_bind_attrs = true,
	},
};

/*
 * Register right after cpuidle-psci (subsys_initcall) and before timer-mediatek
 * (device_initcall) so PSCI states are gated before the broadcast timer probes.
 */
static int __init mtk_lpm_init(void)
{
	return platform_driver_register(&mtk_lpm_driver);
}
subsys_initcall_sync(mtk_lpm_init);
