/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) Qualcomm Innovation Center, Inc. All rights reserved.
 */

#ifndef __IRIS_PLATFORM_SM8450_H__
#define __IRIS_PLATFORM_SM8450_H__

static const char * const sm8450_clk_reset_table[] = { "bus", "core" };

/* Waipio/Iris2 capabilities from the released Qualcomm SM8450 driver. */
static struct platform_inst_caps platform_inst_cap_sm8450 = {
	.min_frame_width = 96,
	.max_frame_width = 8192,
	.min_frame_height = 96,
	.max_frame_height = 8192,
	.max_mbpf = ((8192 * 4320) / 256) * 2,
	.mb_cycles_vpp = 200,
	.mb_cycles_fw = 326389,
	.mb_cycles_fw_vpp = 44156,
	.max_frame_rate = MAXIMUM_FPS,
	.max_operating_rate = MAXIMUM_FPS,
};

#endif
