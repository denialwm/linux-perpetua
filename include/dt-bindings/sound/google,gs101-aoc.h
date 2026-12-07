/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * The DAIs of the gs101 Always-on Compute (AoC) audio, by index.
 */

#ifndef _DT_BINDINGS_SOUND_GOOGLE_GS101_AOC_H
#define _DT_BINDINGS_SOUND_GOOGLE_GS101_AOC_H

/* Front ends: the AoC's playback entry points */
#define GS101_AOC_EP1_RX	0
#define GS101_AOC_EP2_RX	1
#define GS101_AOC_EP3_RX	2
#define GS101_AOC_EP4_RX	3
#define GS101_AOC_EP5_RX	4
#define GS101_AOC_EP6_RX	5
#define GS101_AOC_EP7_RX	6

/* Front end: the built-in microphones' record stream */
#define GS101_AOC_EP1_TX	7

/* Back ends */
#define GS101_AOC_TDM_0_RX	8
#define GS101_AOC_INTERNAL_MIC_TX	9

/*
 * Front end with no stream: while it runs, the speaker amplifiers send the
 * AoC their voltage and current on TDM_0, the reference of its echo
 * canceller.
 */
#define GS101_AOC_FEEDBACK_TX	10

#endif
