/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_USB4_STARTUP_H
#define QCOM_USB4_STARTUP_H

#include "qcom-usb4-mcu.h"
#include "qcom-usb4-typec.h"

enum qcom_usb4_start_profile {
	QCOM_USB4_START_PROFILE_UNSET,
	QCOM_USB4_START_SURFACE_A8_PORT0,
	QCOM_USB4_START_GLYMUR_V2_PORT1,
};

enum qcom_usb4_start_pcie_policy {
	QCOM_USB4_START_PCIE_UNSET,
	QCOM_USB4_START_PCIE_SKIP,
	QCOM_USB4_START_PCIE_ENABLE,
};

enum qcom_usb4_start_phase {
	QCOM_USB4_START_NEW,
	QCOM_USB4_START_RUNNING,
	QCOM_USB4_START_FAILED,
	QCOM_USB4_START_COMPLETE,
};

enum qcom_usb4_start_step {
	QCOM_USB4_START_NONE,
	QCOM_USB4_START_VALIDATE,
	QCOM_USB4_START_OWNER_CHECK,
	QCOM_USB4_START_RX_PAD_PREPARE,
	QCOM_USB4_START_TX_B_PAD_PREPARE,
	QCOM_USB4_START_TX_A_PAD_PREPARE,
	QCOM_USB4_START_RX_CLOCKS_REFERENCE,
	QCOM_USB4_START_USB4_RESET_ASSERT,
	QCOM_USB4_START_COMBO_RESET_ASSERT,
	QCOM_USB4_START_DP_RESET_ASSERT,
	QCOM_USB4_START_ASSERT_STALL,
	QCOM_USB4_START_ASSERT_SETTLE,
	QCOM_USB4_START_DP_RESET_DEASSERT,
	QCOM_USB4_START_COMBO_RESET_DEASSERT,
	QCOM_USB4_START_USB4_RESET_DEASSERT,
	QCOM_USB4_START_CLOCK_READY,
	QCOM_USB4_START_DEASSERT_SETTLE,
	QCOM_USB4_START_RX_CLOCKS_PHY,
	QCOM_USB4_START_ROUTER_1200C_CLEAR,
	QCOM_USB4_START_RX_PAD_ACTIVE,
	QCOM_USB4_START_TX_B_PAD_ACTIVE,
	QCOM_USB4_START_TX_A_PAD_ACTIVE,
	QCOM_USB4_START_ROUTER_81000_SET,
	QCOM_USB4_START_GCC_600C0_BIT3_SET,
	QCOM_USB4_START_CONTROL_ASSERT_STALL,
	QCOM_USB4_START_CONTROL_ASSERT_SETTLE,
	QCOM_USB4_START_ROUTER_81018_SET,
	QCOM_USB4_START_GCC_600C0_BIT3_CLEAR,
	QCOM_USB4_START_CONTROL_DEASSERT_STALL,
	QCOM_USB4_START_CONTROL_DEASSERT_SETTLE,
	QCOM_USB4_START_ROUTER_81000_CLEAR,
	QCOM_USB4_START_FIRMWARE_UPLOAD,
	QCOM_USB4_START_SYS_MEMORY_FORCE,
	QCOM_USB4_START_DROM,
	QCOM_USB4_START_TCSR_ROUTE,
	QCOM_USB4_START_PIPE_HWCG_OFF,
	QCOM_USB4_START_ROUTER_81004_SET,
	QCOM_USB4_START_TIMER_HIGH,
	QCOM_USB4_START_TIMER_LOW,
	QCOM_USB4_START_TIMER_8148,
	QCOM_USB4_START_TIMER_8144,
	QCOM_USB4_START_PHY_COMPOSITE,
	QCOM_USB4_START_ADAPTER_BIT23,
	QCOM_USB4_START_ADAPTER_BIT22,
	QCOM_USB4_START_ADAPTER_BIT21,
	QCOM_USB4_START_V2_PRE_MCU,
	QCOM_USB4_START_MCU,
	QCOM_USB4_START_PRESET,
	QCOM_USB4_START_PCIE_POLICY,
	QCOM_USB4_START_ROUTER_81010_RESTORE,
};

struct qcom_usb4_start_config {
	enum qcom_usb4_start_profile profile;
	enum qcom_usb4_start_pcie_policy pcie_policy;
	struct qcom_usb4_mcu *mcu;
	const u8 *firmware;
	size_t firmware_size;
	u32 serial;
	u32 preset;
	unsigned int command_timeout_us;
	struct qcom_usb4_pan_connect connection;
};

/*
 * Zero-initialize once for a fresh, owner-established cold-start attempt.
 * Failure may have partial hardware effects, including in active_step itself.
 * This state is not a rollback log or proof that firmware/DMA has halted.
 */
struct qcom_usb4_start_state {
	enum qcom_usb4_start_phase phase;
	enum qcom_usb4_start_step active_step;
	enum qcom_usb4_start_step last_completed_step;
	int error;
	u32 shared_offset;
	/* Router 0x81014 saved by the owner when the MCU is halted for sleep. */
	u32 sleep_81014;
};

/*
 * Integer callbacks return 0 on completed success or a negative errno.
 * Positive statuses are rejected. The caller serializes the sleepable operation,
 * retains immutable inputs, and owns all mappings/providers until recovery.
 *
 * owner_check must verify this exact board/image, empty PHYC, powered/exclusive
 * cold state and inactive shared DP before any effectful callback. Holding the
 * shared owners' locks is required; merely observing MODE clear is insufficient.
 * No MCU/DMA/NHI traffic or Type-C command may race this sequence.
 *
 * provider implements only the typed provider steps in the source table, using
 * the owning pinctrl/clock/reset/PHY interfaces. CLOCK_READY needs a finite,
 * explicit readiness policy; the vendor's impossible clock predicate is not
 * copied. PHY_COMPOSITE must include common PHY setup, then the separate DP
 * producer/AUX operation, then table/start/calibration. The existing bare PHY
 * callback does not yet supply that composite operation. RX clock transitions
 * must establish both selectors, with both gates off around the switch.
 *
 * Router offsets below refer to the expanded router window, never GCC/TLMM.
 * update_router preserves bits outside mask. delay_us must honor the requested
 * minimum delay and return only when complete. No provider backend is supplied.
 */
struct qcom_usb4_start_ops {
	int (*owner_check)(void *context, const struct qcom_usb4_start_config *cfg);
	int (*provider)(void *context, enum qcom_usb4_start_step step,
			const struct qcom_usb4_start_config *cfg);
	int (*read_router)(void *context, u32 offset, u32 *value);
	int (*update_router)(void *context, u32 offset, u32 mask, u32 value);
	void (*delay_us)(void *context, unsigned int usec);
};

/*
 * One attempt only: no automatic restart, rollback, connect command, NHI
 * registration, event consumer, suspend or shutdown. Success means only this
 * forward sequence completed. On failure no later step is attempted. The owner
 * must decide recovery, even when a callback reports failure before completion.
 * The existing MCU-start helper locally clears RUN/host-ready after a timeout
 * or bad shared pointer. This is not whole-sequence rollback or physical halt.
 */
int qcom_usb4_startup_run(struct qcom_usb4_start_state *state,
			const struct qcom_usb4_start_config *cfg,
			const struct qcom_usb4_start_ops *ops, void *context);

/*
 * Warm restart of a router whose cold start completed and whose MCU the owner
 * halted for system sleep (after the firmware stop command), with the router
 * and PHY powered throughout. Restores the RX clocks, pulses the router
 * control, restores 0x81010 from @state->sleep_81014 and restarts the MCU
 * from its retained RAM. The owner then re-enables the MCU interrupt and
 * resumes the link. On failure the owner must stop the router.
 */
int qcom_usb4_startup_resume(struct qcom_usb4_start_state *state,
			     const struct qcom_usb4_start_config *cfg,
			     const struct qcom_usb4_start_ops *ops, void *context);

#endif
