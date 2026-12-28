/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * Device Tree binding constants for MediaTek MT6897 clocks.
 * Uses canonical MT6897 baseline clock IDs so independent subsystems merge cleanly.
 */

#ifndef _DT_BINDINGS_CLK_MT6897_H
#define _DT_BINDINGS_CLK_MT6897_H

/* TOPCKGEN */
#define CLK_TOP_MSDC30_1_SEL		24
#define CLK_TOP_MAINPLL_D6_D2		125
#define CLK_TOP_UNIVPLL_D6_D4		141
#define CLK_TOP_NR_CLK			343

/* PERICFG_AO */
#define CLK_PERAOP_MSDC1		22
#define CLK_PERAOP_MSDC1_FCLK		23
#define CLK_PERAOP_MSDC1_HCLK		24
#define CLK_PERAO_NR_CLK		31

#endif /* _DT_BINDINGS_CLK_MT6897_H */
