// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6877 (MD6297) CCCI kernel RPC responder
 */

#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "mtk_ccci.h"

#define RPC_API_RESP_ID			0xFFFF0000
#define RPC_MAX_ARG_NUM			6
#define RPC_MAX_BUF_SIZE		2048

#define IPC_RPC_GET_TDD_EINT_NUM_OP	0x4001
#define IPC_RPC_GET_GPIO_NUM_OP		0x4002
#define IPC_RPC_GET_ADC_NUM_OP		0x4003
#define IPC_RPC_GET_EMI_CLK_TYPE_OP	0x4004
#define IPC_RPC_GET_EINT_ATTR_OP	0x4005
#define IPC_RPC_GET_GPIO_VAL_OP		0x4006
#define IPC_RPC_GET_ADC_VAL_OP		0x4007
#define IPC_RPC_GET_RF_CLK_BUF_OP	0x4008
#define IPC_RPC_GET_GPIO_ADC_OP		0x4009
#define IPC_RPC_USIM2NFC_OP		0x400A
#define IPC_RPC_CCCI_LHIF_MAPPING	0x400D
#define IPC_RPC_DTSI_QUERY_OP		0x400E
#define IPC_RPC_QUERY_AP_SYS_PROPERTY	0x400F
#define IPC_RPC_SAR_TABLE_IDX_QUERY_OP	0x4010
#define IPC_RPC_QUERY_CARD_TYPE		0x4013

#define FS_NO_ERROR			0
#define FS_NO_OP			(-1)
#define FS_PARAM_ERROR			(-2)
#define FS_FUNC_FAIL			(-5)

enum sim_eint_query_type {
	SIM_EINT_NUM		= 0,
	SIM_EINT_DEBOUNCE	= 1,
	SIM_EINT_POLA		= 2,
	SIM_EINT_SENS		= 3,
	SIM_EINT_SOCKE		= 4,
	SIM_EINT_DEDICATEDEN	= 5,
	SIM_EINT_SRCPIN		= 6,
};

struct rpc_buffer {
	struct ccci_header header;
	u32 op_id;
	u32 para_num;
	u8 buffer[];
} __packed;

struct rpc_pkt {
	u32 len;
	const void *buf;
};

struct ccci_rpc_clkbuf_input {
	u16 clkbuf_num;
	u32 afc_cw_data;
} __packed;

struct ccci_rpc_clkbuf_result {
	u16 clkbuf_count;
	u8 clkbuf_status[4];
	u8 clkbuf_swctrl_status[4];
	u16 clkbuf_driving[4];
} __packed;

struct ccci_rpc_md_dtsi_input {
	u8 req;
	u8 index;
	char str_name[64];
} __packed;

struct ccci_rpc_md_dtsi_output {
	u32 ret_value;
	char ret_string[64];
} __packed;

struct ccci_rpc_usim2nfc {
	u8 lock_vsim1;
} __packed;

/*
 * Stock MD GPIO mapping from OnePlus Nord CE 2 (ivan) DTB gpio_usage_mapping.
 * Both MD-side names and DTS property names are matched.
 */
struct md_gpio_map {
	const char *name;
	u32 md_gpio;
};

static const struct md_gpio_map ivan_md_gpios[] = {
	{ "GPIO_FDD_Band_Support_Detection_1",		71 },
	{ "GPIO_FDD_BAND_SUPPORT_DETECT_1ST_PIN",	71 },
	{ "GPIO_FDD_Band_Support_Detection_2",		72 },
	{ "GPIO_FDD_BAND_SUPPORT_DETECT_2ND_PIN",	72 },
	{ "GPIO_FDD_Band_Support_Detection_3",		73 },
	{ "GPIO_FDD_BAND_SUPPORT_DETECT_3RD_PIN",	73 },
	{ "GPIO_FDD_Band_Support_Detection_4",		74 },
	{ "GPIO_FDD_BAND_SUPPORT_DETECT_4TH_PIN",	74 },
	{ "GPIO_RF_PWREN_RST_PIN",			75 },
	{ "GPIO_SIM2_SIO",				170 },
	{ "GPIO_SIM2_SCLK",				171 },
	{ "GPIO_SIM2_SRST",				172 },
	{ "GPIO_SIM1_SRST",				173 },
	{ "GPIO_SIM1_SCLK",				174 },
	{ "GPIO_SIM1_SIO",				175 },
	{ "GPIO_SIM1_HOT_PLUG",				176 },
	{ "GPIO_SIM2_HOT_PLUG",				177 },
};

static int lookup_md_gpio(const char *name)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(ivan_md_gpios); i++) {
		if (!strcmp(name, ivan_md_gpios[i].name))
			return ivan_md_gpios[i].md_gpio;
	}
	return -ENOENT;
}

/*
 * Stock SIM hot-plug EINT attributes from OnePlus Nord CE 2 (ivan) DTB:
 *   SIM1: interrupts=<0 8>, debounce=<0 10000>, dedicated=<0 0>, src_pin=<0 1>, sockettype=<0 0>
 *   SIM2: interrupts=<1 8>, debounce=<1 10000>, dedicated=<1 0>, src_pin=<1 2>, sockettype=<1 0>
 * Note: AP debounce is in us (10000), MD expects ms (10000 / 1000 = 10).
 *       IRQ_TYPE_LEVEL_LOW (8) -> pola = (8 & 0x5) ? 1 : 0 = 0, sens = (8 & 0x3) ? 1 : 0 = 0.
 */
static int get_sim_eint_attr(const char *name, u32 type, u32 *val_out)
{
	int sim_idx = -1;

	if (strstr(name, "SIM1") || strstr(name, "sim1"))
		sim_idx = 0;
	else if (strstr(name, "SIM2") || strstr(name, "sim2"))
		sim_idx = 1;
	else
		return -EINVAL;

	switch (type) {
	case SIM_EINT_NUM:
		*val_out = sim_idx;
		return 0;
	case SIM_EINT_DEBOUNCE:
		*val_out = 10;
		return 0;
	case SIM_EINT_POLA:
		/* IRQ_TYPE_LEVEL_LOW (8) -> active low polarity (0) */
		*val_out = 0;
		return 0;
	case SIM_EINT_SENS:
		/* IRQ_TYPE_LEVEL_LOW (8) -> level-sensitive (0) */
		*val_out = 0;
		return 0;
	case SIM_EINT_SOCKE:
		*val_out = 0;
		return 0;
	case SIM_EINT_DEDICATEDEN:
		*val_out = 0;
		return 0;
	case SIM_EINT_SRCPIN:
		*val_out = sim_idx + 1;
		return 0;
	default:
		return -EINVAL;
	}
}

static void rpc_send_reply(struct mtk_ccci *md, const struct rpc_buffer *req,
			   struct rpc_pkt *out_pkts, u32 out_num)
{
	u8 *resp_buf;
	struct ccci_header hdr;
	u32 *hdr_op;
	u8 *ptr;
	size_t payload_len;
	u32 i;
	int ret;

	resp_buf = kzalloc(RPC_MAX_BUF_SIZE, GFP_KERNEL);
	if (!resp_buf)
		return;

	hdr_op = (u32 *)resp_buf;
	hdr_op[0] = req->op_id | RPC_API_RESP_ID;
	hdr_op[1] = out_num;

	ptr = resp_buf + 8;
	payload_len = 8;

	for (i = 0; i < out_num; i++) {
		u32 aligned = ALIGN(out_pkts[i].len, 4);

		if (payload_len + 4 + aligned > RPC_MAX_BUF_SIZE - sizeof(hdr)) {
			dev_err(md->dev, "RPC reply overflow op=0x%x\n", req->op_id);
			kfree(resp_buf);
			return;
		}
		*(u32 *)ptr = out_pkts[i].len;
		ptr += 4;
		if (out_pkts[i].len)
			memcpy(ptr, out_pkts[i].buf, out_pkts[i].len);
		ptr += aligned;
		payload_len += 4 + aligned;
	}

	hdr.data[0] = 0;
	hdr.data[1] = sizeof(hdr) + payload_len;
	hdr.channel = CCCI_RPC_TX;
	hdr.seq_num = 0;
	hdr.assert_bit = 0;
	hdr.reserved = req->header.reserved;

	ret = mtk_ccci_ccif_send_pkt(md, 1, &hdr, resp_buf, payload_len);
	if (ret)
		dev_err(md->dev, "RPC reply send failed op=0x%x ret=%d\n",
			req->op_id, ret);

	kfree(resp_buf);
}

/*
 * Returns true if handled in kernel, false if it should be routed to userspace
 * (/dev/ccci_rpc).
 */
bool mtk_ccci_rpc_handle(struct mtk_ccci *md, struct sk_buff *skb)
{
	const struct rpc_buffer *rpc;
	struct rpc_pkt in_pkt[RPC_MAX_ARG_NUM];
	struct rpc_pkt out_pkt[RPC_MAX_ARG_NUM];
	u32 tmp[64];
	u32 out_num = 0;
	const u8 *ptr;
	size_t off;
	u32 i;

	if (skb->len < sizeof(*rpc))
		return true;

	rpc = (const struct rpc_buffer *)skb->data;

	/* Route userspace-owned RPC ops to /dev/ccci_rpc if open, else log */
	if (rpc->op_id == IPC_RPC_QUERY_AP_SYS_PROPERTY ||
	    rpc->op_id == IPC_RPC_SAR_TABLE_IDX_QUERY_OP) {
		dev_info(md->dev, "RPC userspace op=0x%04x para_num=%u resv=%u\n",
			 rpc->op_id, rpc->para_num, rpc->header.reserved);
		return false;
	}

	if (rpc->para_num > RPC_MAX_ARG_NUM) {
		dev_err(md->dev, "RPC invalid para_num=%u op=0x%04x\n",
			rpc->para_num, rpc->op_id);
		return true;
	}

	ptr = rpc->buffer;
	off = sizeof(*rpc);
	for (i = 0; i < rpc->para_num; i++) {
		u32 len, aligned;

		if (off + 4 > skb->len)
			return true;
		len = *(const u32 *)ptr;
		aligned = ALIGN(len, 4);
		if (off + 4 + aligned > skb->len)
			return true;
		in_pkt[i].len = len;
		in_pkt[i].buf = ptr + 4;
		ptr += 4 + aligned;
		off += 4 + aligned;
	}

	memset(tmp, 0, sizeof(tmp));

	switch (rpc->op_id) {
	case IPC_RPC_GET_EINT_ATTR_OP: {
		char name[64];
		u32 type = 0, val = 0;
		int ret = FS_PARAM_ERROR;

		if (rpc->para_num >= 3 && in_pkt[0].len > 0 && in_pkt[2].len >= 4) {
			size_t n = min_t(size_t, in_pkt[0].len, sizeof(name) - 1);

			memcpy(name, in_pkt[0].buf, n);
			name[n] = '\0';
			type = *(const u32 *)in_pkt[2].buf;
			if (!get_sim_eint_attr(name, type, &val))
				ret = FS_NO_ERROR;
			else
				ret = FS_FUNC_FAIL;
			dev_info(md->dev, "RPC EINT_ATTR name='%s' type=%u -> ret=%d val=%u\n",
				 name, type, ret, val);
		}
		tmp[0] = (u32)ret;
		tmp[1] = val;
		out_pkt[0].len = sizeof(u32);
		out_pkt[0].buf = &tmp[0];
		out_pkt[1].len = sizeof(u32);
		out_pkt[1].buf = &tmp[1];
		out_num = 2;
		break;
	}

	case IPC_RPC_GET_RF_CLK_BUF_OP: {
		struct ccci_rpc_clkbuf_result *res = (struct ccci_rpc_clkbuf_result *)&tmp[1];

		/* MT6877 uses PMIC RF clock buffer (clkbuf_status/swctrl/driving = 0) */
		tmp[0] = FS_NO_ERROR;
		res->clkbuf_count = 4;
		dev_info(md->dev, "RPC RF_CLK_BUF -> PMIC count=4\n");
		out_pkt[0].len = sizeof(u32);
		out_pkt[0].buf = &tmp[0];
		out_pkt[1].len = sizeof(*res);
		out_pkt[1].buf = res;
		out_num = 2;
		break;
	}

	case IPC_RPC_DTSI_QUERY_OP: {
		struct ccci_rpc_md_dtsi_output *out = (struct ccci_rpc_md_dtsi_output *)&tmp[1];

		memset(out, 0x0F, sizeof(*out));
		if (rpc->para_num >= 1 && in_pkt[0].len >= sizeof(struct ccci_rpc_md_dtsi_input)) {
			const struct ccci_rpc_md_dtsi_input *in = in_pkt[0].buf;
			char prop[65];

			memcpy(prop, in->str_name, 64);
			prop[64] = '\0';
			if (!strcmp(prop, "mediatek,md_drdi_rf_set_idx")) {
				u32 val = 0xfffffff1;

				of_property_read_u32(md->dev->of_node, prop, &val);
				out->ret_value = val;
			}
			dev_info(md->dev, "RPC DTSI_QUERY req=%u idx=%u prop='%s' -> 0x%x\n",
				 in->req, in->index, prop, out->ret_value);
		}
		tmp[0] = FS_NO_ERROR;
		out_pkt[0].len = sizeof(u32);
		out_pkt[0].buf = &tmp[0];
		out_pkt[1].len = sizeof(*out);
		out_pkt[1].buf = out;
		out_num = 2;
		break;
	}

	case IPC_RPC_USIM2NFC_OP: {
		struct ccci_rpc_usim2nfc *out = (struct ccci_rpc_usim2nfc *)&tmp[1];

		if (rpc->para_num >= 1 && in_pkt[0].len >= 1)
			out->lock_vsim1 = *(const u8 *)in_pkt[0].buf;
		dev_info(md->dev, "RPC USIM2NFC lock_vsim1=%u\n", out->lock_vsim1);
		tmp[0] = FS_NO_ERROR;
		out_pkt[0].len = sizeof(u32);
		out_pkt[0].buf = &tmp[0];
		out_pkt[1].len = sizeof(*out);
		out_pkt[1].buf = out;
		out_num = 2;
		break;
	}

	case IPC_RPC_CCCI_LHIF_MAPPING: {
		dev_info(md->dev, "RPC LHIF_MAPPING acknowledged\n");
		tmp[0] = FS_NO_ERROR;
		out_pkt[0].len = sizeof(u32);
		out_pkt[0].buf = &tmp[0];
		out_pkt[1].len = sizeof(u32);
		out_pkt[1].buf = &tmp[0];
		out_num = 2;
		break;
	}

	case IPC_RPC_GET_EMI_CLK_TYPE_OP: {
		/* LPDDR4X default type=0, clk=0 */
		dev_info(md->dev, "RPC EMI_CLK_TYPE -> 0, 0\n");
		tmp[0] = FS_NO_ERROR;
		tmp[1] = 0;
		tmp[2] = 0;
		out_pkt[0].len = sizeof(u32);
		out_pkt[0].buf = &tmp[0];
		out_pkt[1].len = sizeof(u32);
		out_pkt[1].buf = &tmp[1];
		out_pkt[2].len = sizeof(u32);
		out_pkt[2].buf = &tmp[2];
		out_num = 3;
		break;
	}

	case IPC_RPC_GET_GPIO_NUM_OP: {
		char name[64] = "";
		int gpio_num = FS_FUNC_FAIL;

		if (rpc->para_num >= 1 && in_pkt[0].len > 0) {
			size_t n = min_t(size_t, in_pkt[0].len, sizeof(name) - 1);

			memcpy(name, in_pkt[0].buf, n);
			name[n] = '\0';
			gpio_num = lookup_md_gpio(name);
			if (gpio_num < 0)
				gpio_num = FS_FUNC_FAIL;
		}
		dev_info(md->dev, "RPC GET_GPIO_NUM name='%s' -> %d\n",
			 name, gpio_num);
		tmp[0] = (u32)gpio_num;
		out_pkt[0].len = sizeof(u32);
		out_pkt[0].buf = &tmp[0];
		out_pkt[1].len = sizeof(u32);
		out_pkt[1].buf = &tmp[0];
		out_num = 2;
		break;
	}

	case IPC_RPC_GET_TDD_EINT_NUM_OP:
	case IPC_RPC_GET_ADC_NUM_OP: {
		char name[64] = "";

		if (rpc->para_num >= 1 && in_pkt[0].len > 0) {
			size_t n = min_t(size_t, in_pkt[0].len, sizeof(name) - 1);

			memcpy(name, in_pkt[0].buf, n);
			name[n] = '\0';
		}
		dev_info(md->dev, "RPC op=0x%04x name='%s' -> FUNC_FAIL\n",
			 rpc->op_id, name);
		tmp[0] = (u32)FS_FUNC_FAIL;
		out_pkt[0].len = sizeof(u32);
		out_pkt[0].buf = &tmp[0];
		out_pkt[1].len = sizeof(u32);
		out_pkt[1].buf = &tmp[0];
		out_num = 2;
		break;
	}

	case IPC_RPC_GET_GPIO_VAL_OP:
	case IPC_RPC_GET_ADC_VAL_OP: {
		u32 num = (rpc->para_num >= 1 && in_pkt[0].len >= 4) ?
			  *(const u32 *)in_pkt[0].buf : 0;

		dev_info(md->dev, "RPC op=0x%04x num=%u -> 0\n", rpc->op_id, num);
		tmp[0] = 0;
		out_pkt[0].len = sizeof(u32);
		out_pkt[0].buf = &tmp[0];
		out_pkt[1].len = sizeof(u32);
		out_pkt[1].buf = &tmp[0];
		out_num = 2;
		break;
	}

	case IPC_RPC_QUERY_CARD_TYPE:
		dev_info(md->dev, "RPC QUERY_CARD_TYPE\n");
		out_num = 0;
		break;

	default:
		dev_warn(md->dev, "RPC unhandled op=0x%04x para_num=%u len=%u\n",
			 rpc->op_id, rpc->para_num, skb->len);
		tmp[0] = (u32)FS_NO_OP;
		out_pkt[0].len = sizeof(u32);
		out_pkt[0].buf = &tmp[0];
		out_num = 1;
		break;
	}

	rpc_send_reply(md, rpc, out_pkt, out_num);
	return true;
}
