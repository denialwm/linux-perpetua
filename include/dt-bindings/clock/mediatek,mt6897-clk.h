/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * Device Tree binding constants for MediaTek MT6897 clocks.
 * Uses canonical MT6897 baseline clock IDs so independent subsystems merge cleanly.
 */

#ifndef _DT_BINDINGS_CLK_MT6897_H
#define _DT_BINDINGS_CLK_MT6897_H

/* TOPCKGEN */
#define CLK_TOP_MSDC30_1_SEL				24
#define CLK_TOP_MAINPLL_D6_D2				125
#define CLK_TOP_UNIVPLL_D6_D4				141
#define CLK_TOP_NR_CLK					343

/* PERICFG_AO */
#define CLK_PERAOP_MSDC1				22
#define CLK_PERAOP_MSDC1_FCLK				23
#define CLK_PERAOP_MSDC1_HCLK				24
#define CLK_PERAO_NR_CLK				31

/* VDEC_SOC_GCON_BASE (0x1600f000) */
#define CLK_VDE1_LAT_CKEN				0
#define CLK_VDE1_LAT_ACTIVE				1
#define CLK_VDE1_LAT_CKEN_ENG				2
#define CLK_VDE1_VDEC_CKEN				3
#define CLK_VDE1_VDEC_ACTIVE				4
#define CLK_VDE1_VDEC_CKEN_ENG				5
#define CLK_VDE1_NR_CLK					6

/* VDEC_GCON_BASE (0x1602f000) */
#define CLK_VDE2_LAT_CKEN				0
#define CLK_VDE2_LAT_ACTIVE				1
#define CLK_VDE2_LAT_CKEN_ENG				2
#define CLK_VDE2_VDEC_CKEN				3
#define CLK_VDE2_VDEC_ACTIVE				4
#define CLK_VDE2_VDEC_CKEN_ENG				5
#define CLK_VDE2_NR_CLK					6

/* MMINFRA_CONFIG (0x1e800000) */
#define CLK_MMINFRA_GCE_D				0
#define CLK_MMINFRA_GCE_M				1
#define CLK_MMINFRA_SMI					2
#define CLK_MMINFRA_GCE_26M				3
#define CLK_MMINFRA_CONFIG_NR_CLK			4

#endif /* _DT_BINDINGS_CLK_MT6897_H */
