/* SPDX-License-Identifier: GPL-2.0-only */
/* Panel timing and DSC constants. No kernel headers. */
#ifndef BERLNA_TIANMA_H
#define BERLNA_TIANMA_H

/*
 * The stock timing@0 tuple, the only complete one: 144 Hz. It alone can
 * match a stream ABL started from the same tuple (VTOTAL is compared at
 * takeover).
 */
enum {
	TM_W = 1080, TM_HFP = 32, TM_HSW = 4, TM_HBP = 16,
	TM_H = 2460, TM_VFP = 60, TM_VSW = 10, TM_VBP = 10,
	TM_HTOTAL = TM_W + TM_HFP + TM_HSW + TM_HBP,
	TM_VTOTAL = TM_H + TM_VFP + TM_VSW + TM_VBP,
	/* 1132 x 2540 x 144 = 414,040,320 Hz, truncated to kHz. */
	TM_CLOCK_KHZ = TM_HTOTAL * TM_VTOTAL * 144 / 1000,
	TM_LANES = 4, TM_BPC = 8, TM_BPP_X16 = 128,
	TM_SLICE_W = 540, TM_SLICE_H = 20,
	TM_ON_COUNT = 46, TM_OFF_COUNT = 2,
	TM_WIDTH_MM = 69, TM_HEIGHT_MM = 157,
};

/* One DSI packet of panel-motorola-berlna-tianma-cmds.h. */
struct packet {
	unsigned char type, last, vc, ack, wait_ms, length, payload[6];
};

#endif
