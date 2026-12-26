// SPDX-License-Identifier: GPL-2.0-only
/* Original, unbound forward sequence for the captured Surface A8 router 0. */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/errno.h>

#include "qcom-usb4-drom.h"
#include "qcom-usb4-fw.h"
#include "qcom-usb4-startup.h"

enum start_kind {
	START_PROVIDER,
	START_UPDATE,
	START_DELAY,
	START_CLEAR_1200C,
	START_UPLOAD,
	START_DROM,
	START_ADAPTER_BITS,
	START_V2_PRE_MCU,
	START_MCU,
	START_PRESET,
	START_PCIE,
	START_RESTORE_81010,
};

struct start_operation {
	enum qcom_usb4_start_step step;
	enum start_kind kind;
	u32 offset;
	u32 mask;
	u32 value;
};

#define PROVIDER(s) { .step = QCOM_USB4_START_##s, .kind = START_PROVIDER }
#define UPDATE(s, o, m, v) { QCOM_USB4_START_##s, START_UPDATE, o, m, v }
#define DELAY(s, us) { QCOM_USB4_START_##s, START_DELAY, 0, 0, us }
#define SPECIAL(s, k) { .step = QCOM_USB4_START_##s, .kind = k }

static const struct start_operation start_operations[] = {
	PROVIDER(RX_PAD_PREPARE),
	PROVIDER(TX_B_PAD_PREPARE),
	PROVIDER(TX_A_PAD_PREPARE),
	PROVIDER(RX_CLOCKS_REFERENCE),
	PROVIDER(USB4_RESET_ASSERT),
	PROVIDER(COMBO_RESET_ASSERT),
	PROVIDER(DP_RESET_ASSERT),
	DELAY(ASSERT_STALL, 1),
	DELAY(ASSERT_SETTLE, 100),
	PROVIDER(DP_RESET_DEASSERT),
	PROVIDER(COMBO_RESET_DEASSERT),
	PROVIDER(USB4_RESET_DEASSERT),
	PROVIDER(CLOCK_READY),
	DELAY(DEASSERT_SETTLE, 100),
	PROVIDER(RX_CLOCKS_PHY),
	SPECIAL(ROUTER_1200C_CLEAR, START_CLEAR_1200C),
	PROVIDER(RX_PAD_ACTIVE),
	PROVIDER(TX_B_PAD_ACTIVE),
	PROVIDER(TX_A_PAD_ACTIVE),
	UPDATE(ROUTER_81000_SET, 0x81000, BIT(0), BIT(0)),
	PROVIDER(GCC_600C0_BIT3_SET),
	DELAY(CONTROL_ASSERT_STALL, 1000),
	DELAY(CONTROL_ASSERT_SETTLE, 100),
	UPDATE(ROUTER_81018_SET, 0x81018, BIT(0), BIT(0)),
	PROVIDER(GCC_600C0_BIT3_CLEAR),
	DELAY(CONTROL_DEASSERT_STALL, 1000),
	DELAY(CONTROL_DEASSERT_SETTLE, 100),
	UPDATE(ROUTER_81000_CLEAR, 0x81000, BIT(0), 0),
	SPECIAL(FIRMWARE_UPLOAD, START_UPLOAD),
	PROVIDER(SYS_MEMORY_FORCE),
	/* The captured Surface PHYC extension is empty, verified by owner_check. */
	SPECIAL(DROM, START_DROM),
	PROVIDER(TCSR_ROUTE),
	PROVIDER(PIPE_HWCG_OFF),
	UPDATE(ROUTER_81004_SET, 0x81004, BIT(0), BIT(0)),
	UPDATE(TIMER_HIGH, 0x80c8, 0xffff0000, 0x00040000),
	UPDATE(TIMER_LOW, 0x80c8, 0x0000ffff, 0),
	UPDATE(TIMER_8148, 0x8148, 0xffffffff, 250000),
	UPDATE(TIMER_8144, 0x8144, 0xffffffff, 4000),
	PROVIDER(PHY_COMPOSITE),
	SPECIAL(ADAPTER_BIT23, START_ADAPTER_BITS),
	SPECIAL(V2_PRE_MCU, START_V2_PRE_MCU),
	SPECIAL(MCU, START_MCU),
	SPECIAL(PRESET, START_PRESET),
	SPECIAL(PCIE_POLICY, START_PCIE),
};

/*
 * Warm restart after system sleep, from the vendor's resume path. The router
 * kept its configuration and the halted MCU its RAM, so no reset, firmware
 * upload or DROM write is repeated. The vendor also writes the whole GCC
 * 0x600c0 register (0xfffff6bf, then 0) first; that partial block reset is
 * left out, as the hardware tests that kept the dock connected did.
 */
static const struct start_operation resume_operations[] = {
	PROVIDER(RX_CLOCKS_PHY),
	UPDATE(ROUTER_81000_SET, 0x81000, BIT(0), BIT(0)),
	PROVIDER(GCC_600C0_BIT3_SET),
	DELAY(CONTROL_ASSERT_STALL, 1000),
	DELAY(CONTROL_ASSERT_SETTLE, 100),
	UPDATE(ROUTER_81018_SET, 0x81018, BIT(0), BIT(0)),
	PROVIDER(GCC_600C0_BIT3_CLEAR),
	DELAY(CONTROL_DEASSERT_STALL, 1000),
	DELAY(CONTROL_DEASSERT_SETTLE, 100),
	UPDATE(ROUTER_81000_CLEAR, 0x81000, BIT(0), 0),
	SPECIAL(ROUTER_81010_RESTORE, START_RESTORE_81010),
	SPECIAL(ADAPTER_BIT23, START_ADAPTER_BITS),
	SPECIAL(V2_PRE_MCU, START_V2_PRE_MCU),
	SPECIAL(MCU, START_MCU),
	SPECIAL(PCIE_POLICY, START_PCIE),
};

struct v2_reg_write {
	u32 offset;
	u32 mask;
	u32 value;
};

/*
 * USB4v2 (router 1) pre-MCU configuration sequence (Gen4 disabled default),
 * applied right before starting the MCU on both cold start and resume.
 */
static const struct v2_reg_write v2_pre_mcu_writes[] = {
	{ 0x8010,  0xff000000, 0x20000000 },
	{ 0x8018,  0x00100000, 0x00000000 },
	{ 0x9304,  0x00ff0000, 0x00000000 },
	{ 0x9290,  0x00500000, 0x00000000 },
	{ 0xd000,  0x0c0e7800, 0x00006000 },
	{ 0xe030,  0x00500000, 0x00000000 },
	{ 0xf030,  0x00500000, 0x00000000 },
	{ 0x84058, 0x00500000, 0x00000000 },
	{ 0x84070, 0x000e000f, 0x00000004 },
	{ 0x87058, 0x00500000, 0x00000000 },
	{ 0x87070, 0x000e000f, 0x00000004 },
	{ 0x2058,  0x000000c0, 0x00000000 },
	{ 0x3058,  0x000000c0, 0x00000000 },
	{ 0x82008, 0x00000006, 0x00000000 },
	{ 0xd000,  0x00007800, 0x00006000 },
	{ 0x2058,  0x0000000f, 0x0000000c },
	{ 0x3058,  0x0000000f, 0x0000000c },
};

static bool start_is_v2(const struct qcom_usb4_start_config *cfg)
{
	return cfg->profile == QCOM_USB4_START_GLYMUR_V2_PORT1;
}

static u8 start_router_index(const struct qcom_usb4_start_config *cfg)
{
	return start_is_v2(cfg) ? 1 : 0;
}

static int start_validate(const struct qcom_usb4_start_config *cfg,
			  const struct qcom_usb4_start_ops *ops)
{
	const struct qcom_usb4_mcu *mcu;
	u8 drom[QCOM_USB4_DROM_SIZE];
	u32 command;
	int ret;

	if (!cfg || !ops || !ops->owner_check || !ops->provider ||
	    !ops->read_router || !ops->update_router || !ops->delay_us)
		return -EINVAL;
	if ((cfg->profile != QCOM_USB4_START_SURFACE_A8_PORT0 &&
	     cfg->profile != QCOM_USB4_START_GLYMUR_V2_PORT1) ||
	    (cfg->pcie_policy != QCOM_USB4_START_PCIE_SKIP &&
	     cfg->pcie_policy != QCOM_USB4_START_PCIE_ENABLE))
		return -EINVAL;
	if (!cfg->preset || cfg->preset > 0xffff || !cfg->command_timeout_us ||
	    cfg->command_timeout_us > 1000000 || cfg->connection.board_retimer != 1)
		return -EINVAL;
	mcu = cfg->mcu;
	if (!mcu || !mcu->base || (unsigned long)mcu->base % sizeof(u32))
		return -EINVAL;
	if (start_is_v2(cfg)) {
		if (mcu->ram_offset != 0x1e000 || mcu->control_offset != 0x14000 ||
		    mcu->shared_offset_reg != 0x14010 || mcu->drom_offset != 0xff20 ||
		    mcu->ram_size < 0xff20 + sizeof(drom) || mcu->ram_size > 0x10000)
			return -EINVAL;
	} else {
		if (mcu->ram_offset != 0x13000 || mcu->control_offset != 0x22000 ||
		    mcu->shared_offset_reg != 0x22010 || mcu->drom_offset != 0xdf20 ||
		    mcu->ram_size < 0xdf20 + sizeof(drom) || mcu->ram_size > 0xf000)
			return -EINVAL;
	}
	ret = qcom_usb4_typec_connect_command(&cfg->connection, &command);
	if (ret)
		return ret;
	ret = qcom_usb4_drom_build(drom, sizeof(drom), cfg->serial,
				   start_router_index(cfg));
	if (ret)
		return ret;
	return qcom_usb4_fw_validate(cfg->firmware, cfg->firmware_size, mcu->ram_size);
}

static int start_clear_1200c(const struct qcom_usb4_start_ops *ops, void *ctx)
{
	u32 value;
	unsigned int i;
	int ret;

	ret = ops->read_router(ctx, 0x1200c, &value);
	if (ret)
		return ret;
	for (i = 0; value & BIT(31); i++) {
		if (i == 11)
			return -ETIMEDOUT;
		ret = ops->update_router(ctx, 0x1200c, BIT(31), 0);
		if (ret)
			return ret;
		ops->delay_us(ctx, 1);
		/* Explicit final verification, unlike the vendor's fallthrough. */
		ret = ops->read_router(ctx, 0x1200c, &value);
		if (ret)
			return ret;
	}
	ops->delay_us(ctx, 10000);
	return 0;
}

static int start_execute(const struct start_operation *op,
			 struct qcom_usb4_start_state *state,
			 const struct qcom_usb4_start_config *cfg,
			 const struct qcom_usb4_start_ops *ops, void *ctx)
{
	u32 command;
	int ret;

	switch (op->kind) {
	case START_PROVIDER:
		return ops->provider(ctx, op->step, cfg);
	case START_UPDATE:
		return ops->update_router(ctx, op->offset, op->mask, op->value);
	case START_DELAY:
		ops->delay_us(ctx, op->value);
		return 0;
	case START_CLEAR_1200C:
		return start_clear_1200c(ops, ctx);
	case START_UPLOAD:
		return qcom_usb4_mcu_upload(cfg->mcu, cfg->firmware, cfg->firmware_size);
	case START_DROM:
		return qcom_usb4_mcu_write_drom(cfg->mcu, cfg->serial,
						start_router_index(cfg));
	case START_ADAPTER_BITS: {
		u32 shift = start_is_v2(cfg) ? 19 : 21;
		int bit;

		for (bit = 2; bit >= 0; bit--) {
			ret = ops->update_router(ctx, 0xd000, BIT(shift + bit), 0);
			if (ret)
				return ret;
		}
		return 0;
	}
	case START_V2_PRE_MCU: {
		unsigned int i;

		if (!start_is_v2(cfg))
			return 0;
		for (i = 0; i < ARRAY_SIZE(v2_pre_mcu_writes); i++) {
			ret = ops->update_router(ctx, v2_pre_mcu_writes[i].offset,
						 v2_pre_mcu_writes[i].mask,
						 v2_pre_mcu_writes[i].value);
			if (ret)
				return ret;
		}
		return 0;
	}
	case START_MCU:
		return qcom_usb4_mcu_start(cfg->mcu, &state->shared_offset);
	case START_PRESET:
		ret = qcom_usb4_typec_preset_command(cfg->preset, &command);
		if (ret)
			return ret;
		return qcom_usb4_mcu_command(cfg->mcu, command, cfg->command_timeout_us);
	case START_PCIE:
		if (cfg->pcie_policy == QCOM_USB4_START_PCIE_SKIP)
			return 0;
		ret = ops->update_router(ctx, 0x82010, 0xc, 0xc);
		if (ret)
			return ret;
		ret = ops->update_router(ctx, 0xe008, BIT(0), BIT(0));
		if (ret)
			return ret;
		usleep_range(1000, 1500);
		return ops->update_router(ctx, 0xe008, BIT(1), BIT(1));
	case START_RESTORE_81010:
		return ops->update_router(ctx, 0x81010, BIT(0),
					  state->sleep_81014 & BIT(0));
	}
	return -EINVAL;
}

static int start_run_table(struct qcom_usb4_start_state *state,
			   const struct start_operation *table, unsigned int count,
			   const struct qcom_usb4_start_config *cfg,
			   const struct qcom_usb4_start_ops *ops, void *context)
{
	unsigned int i;
	int ret;

	for (i = 0; i < count; i++) {
		state->active_step = table[i].step;
		ret = start_execute(&table[i], state, cfg, ops, context);
		if (ret) {
			state->error = ret < 0 ? ret : -EPROTO;
			state->phase = QCOM_USB4_START_FAILED;
			return state->error;
		}
		state->last_completed_step = state->active_step;
	}
	state->active_step = QCOM_USB4_START_NONE;
	state->phase = QCOM_USB4_START_COMPLETE;
	return 0;
}

int qcom_usb4_startup_run(struct qcom_usb4_start_state *state,
			const struct qcom_usb4_start_config *cfg,
			const struct qcom_usb4_start_ops *ops, void *context)
{
	int ret;

	if (!state)
		return -EINVAL;
	if (state->phase != QCOM_USB4_START_NEW)
		return state->phase == QCOM_USB4_START_RUNNING ? -EBUSY : -EALREADY;
	state->phase = QCOM_USB4_START_RUNNING;
	state->active_step = QCOM_USB4_START_VALIDATE;
	state->last_completed_step = QCOM_USB4_START_NONE;
	state->shared_offset = 0;
	state->error = 0;
	ret = start_validate(cfg, ops);
	if (ret)
		goto failed;
	state->last_completed_step = state->active_step;
	state->active_step = QCOM_USB4_START_OWNER_CHECK;
	ret = ops->owner_check(context, cfg);
	if (ret)
		goto failed;
	state->last_completed_step = state->active_step;

	return start_run_table(state, start_operations, ARRAY_SIZE(start_operations),
			       cfg, ops, context);

failed:
	state->error = ret < 0 ? ret : -EPROTO;
	state->phase = QCOM_USB4_START_FAILED;
	return state->error;
}

int qcom_usb4_startup_resume(struct qcom_usb4_start_state *state,
			     const struct qcom_usb4_start_config *cfg,
			     const struct qcom_usb4_start_ops *ops, void *context)
{
	if (!state || !cfg || !cfg->mcu || !ops || !ops->provider ||
	    !ops->update_router || !ops->delay_us)
		return -EINVAL;
	if (state->phase != QCOM_USB4_START_COMPLETE)
		return -EINVAL;
	state->phase = QCOM_USB4_START_RUNNING;
	state->last_completed_step = QCOM_USB4_START_NONE;
	state->error = 0;
	return start_run_table(state, resume_operations, ARRAY_SIZE(resume_operations),
			       cfg, ops, context);
}
