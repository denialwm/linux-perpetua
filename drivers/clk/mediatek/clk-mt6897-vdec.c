// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2023 MediaTek Inc.
 *
 * MediaTek MT6897 VDEC (vdecsys, vdecsys_soc) and MMINFRA clock gates.
 */

#include <dt-bindings/clock/mediatek,mt6897-clk.h>

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs vde0_cg_regs = {
	.set_ofs = 0x0,
	.clr_ofs = 0x4,
	.sta_ofs = 0x0,
};

static const struct mtk_gate_regs vde1_cg_regs = {
	.set_ofs = 0x200,
	.clr_ofs = 0x204,
	.sta_ofs = 0x200,
};

#define GATE_VDE0(_id, _name, _parent, _shift) {	\
		.id = _id,				\
		.name = _name,				\
		.parent_name = _parent,			\
		.regs = &vde0_cg_regs,			\
		.shift = _shift,			\
		.ops = &mtk_clk_gate_ops_setclr_inv,	\
	}

#define GATE_VDE1(_id, _name, _parent, _shift) {	\
		.id = _id,				\
		.name = _name,				\
		.parent_name = _parent,			\
		.regs = &vde1_cg_regs,			\
		.shift = _shift,			\
		.ops = &mtk_clk_gate_ops_setclr_inv,	\
	}

static const struct mtk_gate vde2_clks[] = {
	/* VDE20 (core) */
	GATE_VDE0(CLK_VDE2_VDEC_CKEN, "vde2_vdec_cken", "vdec_ck", 0),
	GATE_VDE0(CLK_VDE2_VDEC_ACTIVE, "vde2_vdec_active", "vdec_ck", 4),
	GATE_VDE0(CLK_VDE2_VDEC_CKEN_ENG, "vde2_vdec_cken_eng", "vdec_ck", 8),
	/* VDE21 (lat) */
	GATE_VDE1(CLK_VDE2_LAT_CKEN, "vde2_lat_cken", "vdec_ck", 0),
	GATE_VDE1(CLK_VDE2_LAT_ACTIVE, "vde2_lat_active", "vdec_ck", 4),
	GATE_VDE1(CLK_VDE2_LAT_CKEN_ENG, "vde2_lat_cken_eng", "vdec_ck", 8),
};

static const struct mtk_clk_desc vde2_mcd = {
	.clks = vde2_clks,
	.num_clks = ARRAY_SIZE(vde2_clks),
};

static const struct mtk_gate vde1_clks[] = {
	/* VDE10 (soc core) */
	GATE_VDE0(CLK_VDE1_VDEC_CKEN, "vde1_vdec_cken", "vdec_ck", 0),
	GATE_VDE0(CLK_VDE1_VDEC_ACTIVE, "vde1_vdec_active", "vdec_ck", 4),
	GATE_VDE0(CLK_VDE1_VDEC_CKEN_ENG, "vde1_vdec_cken_eng", "vdec_ck", 8),
	/* VDE11 (soc lat) */
	GATE_VDE1(CLK_VDE1_LAT_CKEN, "vde1_lat_cken", "vdec_ck", 0),
	GATE_VDE1(CLK_VDE1_LAT_ACTIVE, "vde1_lat_active", "vdec_ck", 4),
	GATE_VDE1(CLK_VDE1_LAT_CKEN_ENG, "vde1_lat_cken_eng", "vdec_ck", 8),
};

static const struct mtk_clk_desc vde1_mcd = {
	.clks = vde1_clks,
	.num_clks = ARRAY_SIZE(vde1_clks),
};

static const struct mtk_gate_regs mminfra_cfg0_cg_regs = {
	.set_ofs = 0x104,
	.clr_ofs = 0x108,
	.sta_ofs = 0x100,
};

static const struct mtk_gate_regs mminfra_cfg0_hwv_regs = {
	.set_ofs = 0x0058,
	.clr_ofs = 0x005c,
	.sta_ofs = 0x1c2c,
};

static const struct mtk_gate_regs mminfra_cfg1_cg_regs = {
	.set_ofs = 0x114,
	.clr_ofs = 0x118,
	.sta_ofs = 0x110,
};

static const struct mtk_gate_regs mminfra_cfg1_hwv_regs = {
	.set_ofs = 0x0060,
	.clr_ofs = 0x0064,
	.sta_ofs = 0x1c30,
};

#define GATE_HWV_MMINFRA0(_id, _name, _parent, _shift) {	\
		.id = _id,					\
		.name = _name,					\
		.parent_name = _parent,				\
		.regs = &mminfra_cfg0_cg_regs,			\
		.hwv_regs = &mminfra_cfg0_hwv_regs,		\
		.shift = _shift,				\
		.ops = &mtk_clk_gate_hwv_ops_setclr,		\
		.flags = CLK_IS_CRITICAL,			\
	}

#define GATE_HWV_MMINFRA1(_id, _name, _parent, _shift) {	\
		.id = _id,					\
		.name = _name,					\
		.parent_name = _parent,				\
		.regs = &mminfra_cfg1_cg_regs,			\
		.hwv_regs = &mminfra_cfg1_hwv_regs,		\
		.shift = _shift,				\
		.ops = &mtk_clk_gate_hwv_ops_setclr,		\
		.flags = CLK_IS_CRITICAL,			\
	}

static const struct mtk_gate mminfra_config_clks[] = {
	GATE_HWV_MMINFRA0(CLK_MMINFRA_GCE_D, "mminfra_gce_d", "mminfra_ck", 0),
	GATE_HWV_MMINFRA0(CLK_MMINFRA_GCE_M, "mminfra_gce_m", "mminfra_ck", 1),
	GATE_HWV_MMINFRA0(CLK_MMINFRA_SMI, "mminfra_smi", "mminfra_ck", 2),
	GATE_HWV_MMINFRA1(CLK_MMINFRA_GCE_26M, "mminfra_gce_26m", "mminfra_ck", 17),
};

static const struct mtk_clk_desc mminfra_config_mcd = {
	.clks = mminfra_config_clks,
	.num_clks = ARRAY_SIZE(mminfra_config_clks),
};

static const struct of_device_id of_match_clk_mt6897_vdec[] = {
	{ .compatible = "mediatek,mt6897-vdecsys", .data = &vde2_mcd },
	{ .compatible = "mediatek,mt6897-vdecsys-soc", .data = &vde1_mcd },
	{ .compatible = "mediatek,mt6897-mminfra-config", .data = &mminfra_config_mcd },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6897_vdec);

static struct platform_driver clk_mt6897_vdec_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6897-vdec",
		.of_match_table = of_match_clk_mt6897_vdec,
	},
};
module_platform_driver(clk_mt6897_vdec_drv);

MODULE_DESCRIPTION("MediaTek MT6897 VDEC and MMINFRA clocks driver");
MODULE_LICENSE("GPL");
