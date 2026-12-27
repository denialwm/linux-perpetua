/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __Q6BT_CP_H__
#define __Q6BT_CP_H__

#include <linux/types.h>

/* Stream direction IDs for bt_cp_ctrl GLINK messages */
#define Q6BT_CP_STREAM_SCO_TX		1
#define Q6BT_CP_STREAM_SCO_RX		2
#define Q6BT_CP_STREAM_A2DP_RX		3
#define Q6BT_CP_STREAM_A2DP_TX		4

/* Codec IDs for bt_cp_ctrl GLINK messages */
#define Q6BT_CP_CODEC_CVSD_SBC		0
#define Q6BT_CP_CODEC_MSBC_AAC		1
#define Q6BT_CP_CODEC_SWB_APTX		3
#define Q6BT_CP_CODEC_APTX_ADAPTIVE	5
#define Q6BT_CP_CODEC_LC3		6

#if IS_REACHABLE(CONFIG_SND_SOC_QDSP6_BT_CP)
int q6bt_cp_prepare_stream(u8 stream_dir_id, u32 sample_rate,
			   u8 codec_id, bool use_v2);
#else
static inline int q6bt_cp_prepare_stream(u8 stream_dir_id, u32 sample_rate,
					 u8 codec_id, bool use_v2)
{
	return 0;
}
#endif

#endif /* __Q6BT_CP_H__ */
