/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) Qualcomm Innovation Center, Inc. All rights reserved.
 */

#ifndef __MEDIA_IRIS_PLATFORM_GLYMUR_H__
#define __MEDIA_IRIS_PLATFORM_GLYMUR_H__

static const char * const iris_glymur_pmdomain_table[] = {
	"venus", "vcodec0", "vcodec1"
};

static const char * const iris_glymur_clk_reset_table[] = {
	"core_bus",
	"vcodec0_bus",
	"core",
	"vcodec0_core",
	"vcodec1_bus",
	"vcodec1_core",
};

static const struct platform_clk_data iris_glymur_clk_table[] = {
	{IRIS_AXI1_CLK,		"core_iface"		},
	{IRIS_CTRL_CLK,		"core"			},
	{IRIS_CTRL_FREERUN_CLK,	"core_freerun"		},
	{IRIS_AXI_CLK,		"vcodec0_iface"		},
	{IRIS_HW_CLK,		"vcodec0_core"		},
	{IRIS_HW_FREERUN_CLK,	"vcodec0_core_freerun"	},
	{IRIS_HW1_AXI_CLK,	"vcodec1_iface"		},
	{IRIS_HW1_CLK,		"vcodec1_core"		},
	{IRIS_HW1_FREERUN_CLK,	"vcodec1_core_freerun"	},
};

static const char * const iris_glymur_opp_clk_table[] = {
	"vcodec0_core",
	"vcodec1_core",
	"core",
	NULL,
};

static const struct tz_cp_config iris_glymur_tz_cp_config[] = {
	{
		.cp_start = VIDEO_REGION_SECURE_FW_REGION_ID,
		.cp_size = 0,
		.cp_nonpixel_start = 0,
		.cp_nonpixel_size = 0x1000000,
	},
	{
		.cp_start = VIDEO_REGION_VM0_SECURE_NP_ID,
		.cp_size = 0,
		.cp_nonpixel_start = 0x1000000,
		.cp_nonpixel_size = 0x24800000,
	},
	{
		.cp_start = VIDEO_REGION_VM0_NONSECURE_NP_ID,
		.cp_size = 0,
		.cp_nonpixel_start = 0x25800000,
		.cp_nonpixel_size = 0xda600000,
	},
};

#endif /* __MEDIA_IRIS_PLATFORM_GLYMUR_H__ */
