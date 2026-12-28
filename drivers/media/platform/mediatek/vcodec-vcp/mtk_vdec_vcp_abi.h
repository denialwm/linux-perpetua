/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6897 VCP stateful video decoder wire ABI.
 *
 * Structure layouts and enum values match the MT6897 RV55 VCP firmware
 * (vdec_ipi_msg.h / vcodec_ipi_msg.h on 64-bit AP).
 */

#ifndef __MTK_VDEC_VCP_ABI_H__
#define __MTK_VDEC_VCP_ABI_H__

#include <linux/types.h>
#include <linux/videodev2.h>

/* VCP firmware defines VIDEO_MAX_FRAME = 64 (larger than kernel's 32). */
#define MTK_VDEC_VCP_MAX_FB_NUM		64
#define MTK_VDEC_VCP_MAX_BS_NUM		64
#define MTK_VDEC_VCP_MAX_CODECS		128
#define MTK_VDEC_VCP_SHARE_BUF_SIZE	64
#define MTK_VDEC_VCP_HDR10PLUS_MAX	128

/* MediaTek VCP firmware vendor fourccs that differ from mainline V4L2. */
#define MTK_VCP_FOURCC_H265		v4l2_fourcc('H', '2', '6', '5')
#define MTK_VCP_FOURCC_AV1		v4l2_fourcc('A', 'V', '1', '0')
#define MTK_VCP_FOURCC_HEIF		v4l2_fourcc('H', 'E', 'I', 'F')
#define MTK_VCP_FOURCC_WMV1		v4l2_fourcc('W', 'M', 'V', '1')
#define MTK_VCP_FOURCC_WMV2		v4l2_fourcc('W', 'M', 'V', '2')
#define MTK_VCP_FOURCC_WMV3		v4l2_fourcc('W', 'M', 'V', '3')
#define MTK_VCP_FOURCC_WMVA		v4l2_fourcc('W', 'M', 'V', 'A')
#define MTK_VCP_FOURCC_WVC1		v4l2_fourcc('W', 'V', 'C', '1')
#define MTK_VCP_FOURCC_RV30		v4l2_fourcc('R', 'V', '3', '0')
#define MTK_VCP_FOURCC_RV40		v4l2_fourcc('R', 'V', '4', '0')
#define MTK_VCP_FOURCC_N12H		v4l2_fourcc('N', '1', '2', 'H')
#define MTK_VCP_FOURCC_P01H		v4l2_fourcc('P', '0', '1', 'H')
#define MTK_VCP_FOURCC_M21S		v4l2_fourcc('M', '2', '1', 'S')
#define MTK_VCP_FOURCC_M2CS		v4l2_fourcc('M', '2', 'C', 'S')

static inline u32 mtk_vcp_to_v4l2_fourcc(u32 fourcc)
{
	switch (fourcc) {
	case MTK_VCP_FOURCC_H265:
		return V4L2_PIX_FMT_HEVC;
	case MTK_VCP_FOURCC_AV1:
		return V4L2_PIX_FMT_AV1;
	default:
		return fourcc;
	}
}

static inline u32 mtk_v4l2_to_vcp_fourcc(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_HEVC:
		return MTK_VCP_FOURCC_H265;
	case V4L2_PIX_FMT_AV1:
		return MTK_VCP_FOURCC_AV1;
	default:
		return fourcc;
	}
}

/* Logical VCU/VCP channel IDs embedded in struct mtk_vdec_share_obj.id. */
enum mtk_vdec_ipi_chan {
	MTK_VDEC_IPI_INIT = 0,
	MTK_VDEC_IPI_COMMON = 1,
	MTK_VDEC_IPI_RESOURCE = 2,
};

/* 72-byte (18 x u32) mailbox packet sent on VCP mbox0 (IPI_OUT/IN_VDEC_1). */
struct mtk_vdec_share_obj {
	s32 id;
	u32 len;
	u8 share_buf[MTK_VDEC_VCP_SHARE_BUF_SIZE];
};

enum mtk_vdec_hw_id {
	MTK_VDEC_HW_CORE = 0,
	MTK_VDEC_HW_LAT = 1,
	MTK_VDEC_HW_NUM = 2,
};

enum mtk_vdec_fmt_type {
	MTK_VDEC_FMT_DEC = 0,
	MTK_VDEC_FMT_ENC = 1,
	MTK_VDEC_FMT_FRAME = 2,
};

enum mtk_vdec_frame_type {
	MTK_VDEC_FRAME_NONE = 0,
	MTK_VDEC_FRAME_I = 1,
	MTK_VDEC_FRAME_P = 2,
	MTK_VDEC_FRAME_B = 3,
};

enum mtk_vdec_codec_id {
	MTK_VDEC_CODEC_UNKNOWN = 0,
	MTK_VDEC_CODEC_H264 = 1,
	MTK_VDEC_CODEC_H265 = 2,
	MTK_VDEC_CODEC_HEIF = 3,
	MTK_VDEC_CODEC_VP8 = 4,
	MTK_VDEC_CODEC_VP9 = 5,
	MTK_VDEC_CODEC_MPEG4 = 6,
	MTK_VDEC_CODEC_H263 = 7,
	MTK_VDEC_CODEC_MPEG12 = 8,
	MTK_VDEC_CODEC_WMV = 9,
	MTK_VDEC_CODEC_RV30 = 10,
	MTK_VDEC_CODEC_RV40 = 11,
	MTK_VDEC_CODEC_AV1 = 12,
};

enum mtk_vdec_input_driven_mode {
	MTK_VDEC_NON_INPUT_DRIVEN = 0,
	MTK_VDEC_INPUT_DRIVEN_CB_FRM = 1,
	MTK_VDEC_INPUT_DRIVEN_PUT_FRM = 2,
};

enum mtk_vdec_src_chg {
	MTK_VDEC_NO_CHANGE = 0,
	MTK_VDEC_RES_CHANGE = BIT(0),
	MTK_VDEC_REALLOC_MV_BUF = BIT(1),
	MTK_VDEC_HW_NOT_SUPPORT = BIT(2),
	MTK_VDEC_NEED_SEQ_HEADER = BIT(3),
	MTK_VDEC_NEED_MORE_OUTPUT_BUF = BIT(4),
	MTK_VDEC_CROP_CHANGED = BIT(5),
	MTK_VDEC_OUTPUT_NOT_GENERATED = BIT(6),
	MTK_VDEC_COLOR_ASPECT_CHANGED = BIT(7),
};

enum mtk_vdec_ipi_status {
	MTK_VDEC_IPI_OK = 0,
	MTK_VDEC_IPI_FAIL = -1,
	MTK_VDEC_IPI_MAX_INST = -2,
	MTK_VDEC_IPI_ILSEQ = -3,
	MTK_VDEC_IPI_INVALID_ID = -4,
	MTK_VDEC_IPI_DMA_FAIL = -5,
};

#define AP_IPIMSG_VDEC_SEND_BASE	0xA000U
#define VCU_IPIMSG_VDEC_ACK_BASE	0xB000U
#define VCU_IPIMSG_VDEC_SEND_BASE	0xC000U
#define AP_IPIMSG_VDEC_ACK_BASE		0xD000U

enum mtk_vdec_ipi_msg_id {
	AP_IPIMSG_DEC_INIT = AP_IPIMSG_VDEC_SEND_BASE,
	AP_IPIMSG_DEC_START,
	AP_IPIMSG_DEC_DEINIT,
	AP_IPIMSG_DEC_RESET,
	AP_IPIMSG_DEC_SET_PARAM,
	AP_IPIMSG_DEC_QUERY_CAP,
	AP_IPIMSG_DEC_FRAME_BUFFER,
	AP_IPIMSG_DEC_BACKUP,
	AP_IPIMSG_DEC_RESUME,

	VCU_IPIMSG_DEC_INIT_DONE = VCU_IPIMSG_VDEC_ACK_BASE,
	VCU_IPIMSG_DEC_START_DONE,
	VCU_IPIMSG_DEC_DEINIT_DONE,
	VCU_IPIMSG_DEC_RESET_DONE,
	VCU_IPIMSG_DEC_SET_PARAM_DONE,
	VCU_IPIMSG_DEC_QUERY_CAP_DONE,
	VCU_IPIMSG_DEC_DONE,
	VCU_IPIMSG_DEC_BACKUP_DONE,
	VCU_IPIMSG_DEC_RESUME_DONE,

	VCU_IPIMSG_DEC_PUT_FRAME_BUFFER = VCU_IPIMSG_VDEC_SEND_BASE,
	VCU_IPIMSG_DEC_LOCK_CORE,
	VCU_IPIMSG_DEC_UNLOCK_CORE,
	VCU_IPIMSG_DEC_LOCK_LAT,
	VCU_IPIMSG_DEC_UNLOCK_LAT,
	VCU_IPIMSG_DEC_MEM_ALLOC,
	VCU_IPIMSG_DEC_MEM_FREE,
	VCU_IPIMSG_DEC_WAITISR,
	VCU_IPIMSG_DEC_GET_FRAME_BUFFER,
	VCU_IPIMSG_DEC_CHECK_CODEC_ID,
	VCU_IPIMSG_DEC_SLICE_DONE_ISR,

	AP_IPIMSG_DEC_PUT_FRAME_BUFFER_DONE = AP_IPIMSG_VDEC_ACK_BASE,
	AP_IPIMSG_DEC_LOCK_CORE_DONE,
	AP_IPIMSG_DEC_UNLOCK_CORE_DONE,
	AP_IPIMSG_DEC_LOCK_LAT_DONE,
	AP_IPIMSG_DEC_UNLOCK_LAT_DONE,
	AP_IPIMSG_DEC_MEM_ALLOC_DONE,
	AP_IPIMSG_DEC_MEM_FREE_DONE,
	AP_IPIMSG_DEC_WAITISR_DONE,
	AP_IPIMSG_DEC_CHECK_CODEC_ID_DONE,
};

enum mtk_vdec_flush_type {
	MTK_VDEC_FLUSH_BITSTREAM = BIT(0),
	MTK_VDEC_FLUSH_FRAME = BIT(1),
};

enum mtk_vdec_reset_type {
	MTK_VDEC_FLUSH = 0,
	MTK_VDEC_DRAIN = 1,
	MTK_VDEC_DRAIN_EOS = 2,
};

enum mtk_vdec_get_param_type {
	GET_PARAM_DISP_FRAME_BUFFER = 0,
	GET_PARAM_FREE_FRAME_BUFFER,
	GET_PARAM_FREE_BITSTREAM_BUFFER,
	GET_PARAM_PIC_INFO,
	GET_PARAM_CROP_INFO,
	GET_PARAM_DPB_SIZE,
	GET_PARAM_FRAME_INTERVAL,
	GET_PARAM_ERRORMB_MAP,
	GET_PARAM_VDEC_CAP_SUPPORTED_FORMATS,
	GET_PARAM_VDEC_CAP_FRAME_SIZES,
	GET_PARAM_COLOR_DESC,
	GET_PARAM_ASPECT_RATIO,
	GET_PARAM_PLATFORM_SUPPORTED_FIX_BUFFERS,
	GET_PARAM_PLATFORM_SUPPORTED_FIX_BUFFERS_SVP,
	GET_PARAM_INTERLACING,
	GET_PARAM_CODEC_TYPE,
	GET_PARAM_INPUT_DRIVEN,
	GET_PARAM_OUTPUT_ASYNC,
	GET_PARAM_LOW_POWER_MODE,
	GET_PARAM_INTERLACING_FIELD_SEQ,
	GET_PARAM_CAPABILITY_FRAMEINTERVALS,
	GET_PARAM_VDEC_VCU_VPUD_LOG,
};

enum mtk_vdec_set_param_type {
	SET_PARAM_DECODE_MODE = 0,
	SET_PARAM_FRAME_SIZE,
	SET_PARAM_SET_FIXED_MAX_OUTPUT_BUFFER,
	SET_PARAM_UFO_MODE,
	SET_PARAM_CRC_PATH,
	SET_PARAM_GOLDEN_PATH,
	SET_PARAM_FB_NUM_PLANES,
	SET_PARAM_WAIT_KEY_FRAME,
	SET_PARAM_NAL_SIZE_LENGTH,
	SET_PARAM_OPERATING_RATE,
	SET_PARAM_TOTAL_FRAME_BUFQ_COUNT,
	SET_PARAM_TOTAL_BITSTREAM_BUFQ_COUNT,
	SET_PARAM_FRAME_BUFFER,
	SET_PARAM_VDEC_PROPERTY,
	SET_PARAM_VDEC_VCP_LOG_INFO,
	SET_PARAM_SET_DV,
	SET_PARAM_PUT_FB,
	SET_PARAM_CROP_INFO,
	SET_PARAM_HDR10_INFO,
	SET_PARAM_TRICK_MODE,
	SET_PARAM_NO_REORDER,
	SET_PARAM_DECODE_ERROR_HANDLE_MODE,
	SET_PARAM_DEC_PARAMS,
	SET_PARAM_MMDVFS,
};

enum mtk_vdec_mem_type {
	MEM_TYPE_FOR_SW = 0,
	MEM_TYPE_FOR_HW = 1,
	MEM_TYPE_FOR_UBE_HW = 2,
	MEM_TYPE_FOR_SEC_SW = 3,
	MEM_TYPE_FOR_SEC_HW = 4,
	MEM_TYPE_FOR_SEC_UBE_HW = 5,
	MEM_TYPE_FOR_SHM = 6,
	MEM_TYPE_FOR_SEC_WFD_HW = 7,
};

enum mtk_vdec_param_mask {
	MTK_DEC_PARAM_FRAME_SIZE = BIT(1),
};

struct mtk_vdec_video_fmt {
	__u32 fourcc;
	__u32 type;
	__u32 num_planes;
	__u32 reserved;
};

struct mtk_vdec_framesizes {
	__u32 fourcc;
	__u32 profile;
	__u32 level;
	__u32 reserved;
	struct v4l2_frmsize_stepwise stepwise;
};

struct mtk_vdec_color_desc {
	__u32 color_primaries;
	__u32 transform_character;
	__u32 matrix_coeffs;
	__u32 display_primaries_x[3];
	__u32 display_primaries_y[3];
	__u32 white_point_x;
	__u32 white_point_y;
	__u32 max_display_mastering_luminance;
	__u32 min_display_mastering_luminance;
	__u32 max_content_light_level;
	__u32 max_pic_light_level;
	__u32 is_hdr;
	__u32 full_range;
	__u32 reserved;
};

struct mtk_vdec_hdr10_info {
	__u8 matrix_coefficients;
	__u8 bits_per_channel;
	__u8 chroma_subsampling_horz;
	__u8 chroma_subsampling_vert;
	__u8 cb_subsampling_horz;
	__u8 cb_subsampling_vert;
	__u8 chroma_siting_horz;
	__u8 chroma_siting_vert;
	__u8 color_range;
	__u8 transfer_characteristics;
	__u8 colour_primaries;
	__u16 max_cll;
	__u16 max_fall;
	__u16 primaries[3][2];
	__u16 white_point[2];
	__u32 max_luminance;
	__u32 min_luminance;
};

struct mtk_vdec_hdr10plus_info {
	__u8 data[MTK_VDEC_VCP_HDR10PLUS_MAX];
	__u32 size;
};

struct mtk_vdec_params_abi {
	__u32 dec_param_change;
	__u32 decode_mode;
	__u32 frame_size_width;
	__u32 frame_size_height;
	__u32 fixed_max_frame_size_width;
	__u32 fixed_max_frame_size_height;
	__u32 fixed_max_frame_buffer_mode;
	__u64 crc_path_64;
	__u64 golden_path_64;
	__u32 wait_key_frame;
	__u32 nal_size_length;
	__u32 svp_mode;
	__u32 operating_rate;
	__u32 decode_error_handle_mode;
	__u32 queued_frame_buf_count;
	__s32 priority;
	__s32 slice_count;
	__u32 vpeek;
};

struct mtk_vdec_pic_info {
	__u32 pic_w;
	__u32 pic_h;
	__u32 buf_w;
	__u32 buf_h;
	__u32 fb_sz[VIDEO_MAX_PLANES];
	__u32 bitdepth;
	__u32 layout_mode;
	__u32 fourcc;
	__u32 field;
};

struct mtk_vdec_dec_info {
	__u32 dpb_sz;
	__u32 vdec_changed_info;
	__u64 bs_dma;
	__u64 bs_fd;
	__u64 fb_dma[VIDEO_MAX_PLANES];
	__u64 fb_fd[VIDEO_MAX_PLANES];
	__u64 vdec_bs_va;
	__u64 vdec_fb_va;
	__u32 fb_num_planes;
	__u32 index;
	__u32 error_map;
	__u64 timestamp;
	__u32 queued_frame_buf_count;
};

struct mtk_vdec_mem_obj {
	__u32 type;
	__u32 len;
	__u64 iova;
	__u64 pa;
	__u64 va;
};

struct mtk_vdec_ap_ipi_cmd {
	__u32 msg_id;
	__u32 ctx_id;
	__u64 vcu_inst_addr;
	__u32 drain_type;
	__u32 reserved;
};

struct mtk_vdec_vcu_ipi_ack {
	__u32 msg_id;
	__u32 ctx_id;
	__s32 status;
	__u32 reserved;
	__u64 ap_inst_addr;
	__s32 codec_id;
	__u32 no_need_put;
	__u64 payload;
};

struct mtk_vdec_vcu_ipi_mem_op {
	__u32 msg_id;
	__u32 ctx_id;
	__s32 status;
	__u32 reserved;
	__u64 ap_inst_addr;
	struct mtk_vdec_mem_obj mem;
	__u32 vcp_addr[2];
};

struct mtk_vdec_ap_ipi_init {
	__u32 msg_id;
	__u32 ctx_id;
	__s32 status;
	__u32 reserved;
	__u64 ap_inst_addr;
};

struct mtk_vdec_vcu_ipi_init_ack {
	__u32 msg_id;
	__u32 ctx_id;
	__s32 status;
	__u32 reserved;
	__u64 ap_inst_addr;
	__u64 vcu_inst_addr;
};

struct mtk_vdec_ap_ipi_dec_start {
	__u32 msg_id;
	__u32 ctx_id;
	__u64 vcu_inst_addr;
	__u32 data[6];
};

struct mtk_vdec_ap_ipi_set_param {
	__u32 msg_id;
	__u32 ctx_id;
	__u64 vcu_inst_addr;
	__u32 id;
	__u32 reserved;
	__u32 data[10];
};

struct mtk_vdec_ap_ipi_query_cap {
	__u32 msg_id;
	__u32 ctx_id;
	__s32 status;
	__u32 reserved;
	__u64 ap_inst_addr;
	__u64 ap_data_addr;
	__u32 id;
};

struct mtk_vdec_vcu_ipi_query_cap_ack {
	__u32 msg_id;
	__u32 ctx_id;
	__s32 status;
	__u32 reserved;
	__u64 ap_inst_addr;
	__u64 ap_data_addr;
	__u64 vcu_data_addr;
	__u32 id;
};

struct mtk_vdec_ipi_fb {
	__u64 vdec_fb_va;
	__u64 y_fb_dma;
	__u64 c_fb_dma;
	__u64 dma_general_addr;
	__s32 general_size;
	__u32 reserved;
};

struct mtk_vdec_fb_entry {
	__u64 vdec_fb_va;
	__u64 timestamp;
	__u16 field;
	__u16 frame_type;
	__u32 reserved;
};

struct mtk_vdec_ring_bs_list {
	__u64 vdec_bs_va_list[MTK_VDEC_VCP_MAX_BS_NUM];
	__u32 read_idx;
	__u32 write_idx;
	__u32 count;
	__u32 reserved;
};

struct mtk_vdec_ring_fb_list {
	struct mtk_vdec_fb_entry fb_list[MTK_VDEC_VCP_MAX_FB_NUM];
	__u32 read_idx;
	__u32 write_idx;
	__u32 count;
	__u32 reserved;
};

struct mtk_vdec_vsi {
	struct mtk_vdec_ring_bs_list list_free_bs;
	struct mtk_vdec_ring_fb_list list_free;
	struct mtk_vdec_ring_fb_list list_disp;
	struct mtk_vdec_params_abi dec_params;
	struct mtk_vdec_dec_info dec;
	struct mtk_vdec_pic_info pic;
	struct mtk_vdec_color_desc color_desc;
	struct v4l2_rect crop;
	struct v4l2_fract time_per_frame;
	struct mtk_vdec_video_fmt video_formats[MTK_VDEC_VCP_MAX_CODECS];
	struct mtk_vdec_framesizes vdec_framesizes[MTK_VDEC_VCP_MAX_CODECS];
	__u32 aspect_ratio;
	__u32 fix_buffers;
	__u32 fix_buffers_svp;
	__u32 interlacing;
	__u32 codec_type;
	__u8 input_driven;
	__u8 output_async;
	__u8 low_pw_mode;
	__u8 in_group;
	__u8 cpu_hint;
	__s8 crc_path[256];
	__s8 golden_path[256];
	__u64 general_buf_dma;
	__s32 general_buf_fd;
	__u32 general_buf_size;
	__u64 meta_buf_dma;
	__s32 meta_buf_fd;
	__u32 meta_buf_size;
	__u32 ipi_blocked;
	__u32 interlacing_fieldseq;
	struct mtk_vdec_hdr10plus_info hdr10plus_buf;
	struct mtk_vdec_hdr10_info hdr10_info;
	__u8 hdr10_info_valid;
	__u8 trick_mode;
	__u8 flush_type;
	__u32 ctx_id;
	__s32 op_rate;
	__s32 op_rate_adaptive;
	__s32 priority;
	__u32 codec_fmt;
	__s32 target_freq;
	__u32 is_active;
	__u64 vp_mode_src_buf[2];
};

#endif /* __MTK_VDEC_VCP_ABI_H__ */
