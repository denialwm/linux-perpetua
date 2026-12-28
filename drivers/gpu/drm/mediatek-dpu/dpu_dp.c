// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6897 DisplayPort TX and USB-C DP Alt Mode controller
 *
 * Drives dp-tx@11e10000, usb-dp-selector@10005600, and the optional Parade
 * PS5170 redriver on i2c2, exposing a Type-C orientation/mode switch and a
 * DRM DP AUX / link-training / video-output backend for mediatek-dpu.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/hdmi.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/usb/typec.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/workqueue.h>

#include <drm/display/drm_dp_helper.h>
#include <drm/drm_edid.h>
#include <drm/drm_modes.h>
#include <drm/drm_probe_helper.h>
#include <sound/hdmi-codec.h>

#include "dpu.h"

/* ATF SMC64 call for MT6897 DP video unmute */
#define MTK_SIP_DP_CONTROL			0xC2000523UL
#define MTK_DP_CMD_VIDEO_UNMUTE			0x21U

/* usb-dp-selector@10005600 (uds_V2) bits */
#define UDS_V2_ORIENTATION_FLIP			BIT(18)
#define UDS_V2_DP_4LANE				BIT(19)

/* PMIC VS voter register offsets */
#define VS_VOTER_EN_SET				0x1
#define VS_VOTER_EN_CLR				0x2

/* DP PHY / TOP registers */
#define DP_PHY_GLB_DPAUX_TX			0x0008
#define DP_PHY_0034				0x0034
#define DP_PHY_0038				0x0038
#define DP_PHY_003C				0x003C
#define DP_PHY_0054				0x0054
#define DP_PHY_DIG_PLL_CTL_1			0x1014
#define DP_PHY_DIG_SW_RST			0x1038
#define DP_PHY_DIG_BIT_RATE			0x103C
#define DP_PHY_1040				0x1040
#define DP_PHY_LANE_PARAM(lane, idx)		(0x1138 + (lane) * 0x100 + (idx) * 4)

#define DP_TOP_PWR_STATE			0x2000
#define DP_TOP_SWING_EMP			0x2004
#define DP_TOP_APB_WSTRB			0x2010
#define DP_TOP_RESET_AND_PROBE			0x2020
#define DP_TOP_IRQ_MASK				0x202C

/* DP ENCODER0 registers */
#define DP_ENC0_3000				0x3000
#define DP_ENC0_3004				0x3004
#define DP_ENC0_3010				0x3010
#define DP_ENC0_3014				0x3014
#define DP_ENC0_3018				0x3018
#define DP_ENC0_301C				0x301C
#define DP_ENC0_3020				0x3020
#define DP_ENC0_3024				0x3024
#define DP_ENC0_3028				0x3028
#define DP_ENC0_302C				0x302C
#define DP_ENC0_3030				0x3030
#define DP_ENC0_3034				0x3034
#define DP_ENC0_3038				0x3038
#define DP_ENC0_303C				0x303C
#define DP_ENC0_3040				0x3040
#define DP_ENC0_304C				0x304C
#define DP_ENC0_3064				0x3064
#define DP_ENC0_3088				0x3088
#define DP_ENC0_308C				0x308C
#define DP_ENC0_3090				0x3090
#define DP_ENC0_3094				0x3094
#define DP_ENC0_30A4				0x30A4
#define DP_ENC0_30A8				0x30A8
#define DP_ENC0_30BC				0x30BC
#define DP_ENC0_30D8				0x30D8
#define DP_ENC0_312C				0x312C
#define DP_ENC0_3154				0x3154
#define DP_ENC0_3158				0x3158
#define DP_ENC0_315C				0x315C
#define DP_ENC0_3160				0x3160
#define DP_ENC0_3164				0x3164
#define DP_ENC0_3168				0x3168
#define DP_ENC0_316C				0x316C
#define DP_ENC0_3170				0x3170
#define DP_ENC0_3174				0x3174
#define DP_ENC0_3178				0x3178
#define DP_ENC0_31B0				0x31B0
#define DP_ENC0_31EC				0x31EC

/* DP ENCODER1 registers */
#define DP_ENC1_3200				0x3200
#define DP_ENC1_3280				0x3280
#define DP_ENC1_3300				0x3300
#define DP_ENC1_3304				0x3304
#define DP_ENC1_331C				0x331C
#define DP_ENC1_3324				0x3324
#define DP_ENC1_3364				0x3364
#define DP_ENC1_3368				0x3368
#define DP_ENC1_3374				0x3374
#define DP_ENC1_33F4				0x33F4

/* DP audio / SDP bitfields */
#define DP_ENC0_3004_SDP_RESET_SW		BIT(13)
#define DP_ENC0_3030_VBID_AUDIO_MUTE_SW		BIT(11)
#define DP_ENC0_3030_VBID_AUDIO_MUTE_SEL	BIT(12)
#define DP_ENC0_3040_AUDIO_32CH_EN		BIT(12)
#define DP_ENC0_3040_AUDIO_32CH_SEL		BIT(13)
#define DP_ENC0_3040_AUDIO_16CH_EN		BIT(14)
#define DP_ENC0_3040_AUDIO_16CH_SEL		BIT(15)
#define DP_ENC0_3088_AU_EN			BIT(6)
#define DP_ENC0_3088_AUDIO_8CH_EN		BIT(7)
#define DP_ENC0_3088_AUDIO_8CH_SEL		BIT(8)
#define DP_ENC0_3088_AU_GEN_EN			BIT(9)
#define DP_ENC0_3088_AUDIO_MN_GEN_EN		BIT(12)
#define DP_ENC0_3088_AUDIO_2CH_EN		BIT(14)
#define DP_ENC0_3088_AUDIO_2CH_SEL		BIT(15)
#define DP_ENC0_30BC_AUDIO_M_DIV		GENMASK(10, 8)

#define DP_ENC1_3304_AU_PRTY_REGEN		BIT(8)
#define DP_ENC1_3304_AU_CH_STS_REGEN		BIT(9)
#define DP_ENC1_3304_SAMPLE_PRESENT_REGEN	BIT(12)
#define DP_ENC1_331C_TDM_EN			BIT(0)
#define DP_ENC1_331C_TDM_RST			BIT(1)
#define DP_ENC1_331C_TDM_CH_NUM			GENMASK(6, 4)
#define DP_ENC1_331C_TDM_DATA_BIT		GENMASK(12, 8)
#define DP_ENC1_3324_AUDIO_SRC_MUX		GENMASK(10, 8)

#define DP_SDP_TYPE_AUI				0x04
#define DP_ENC0_SDP_AUI_HDR			(DP_ENC0_30D8 + (DP_SDP_TYPE_AUI - 1) * 8)

/* DP TRANS registers */
#define DP_TRANS_3400				0x3400
#define DP_TRANS_3404				0x3404
#define DP_TRANS_340C				0x340C
#define DP_TRANS_3410				0x3410
#define DP_TRANS_3414				0x3414
#define DP_TRANS_342C				0x342C
#define DP_TRANS_3430				0x3430
#define DP_TRANS_34A4				0x34A4
#define DP_TRANS_3540				0x3540
#define DP_TRANS_3580				0x3580
#define DP_TRANS_35F0				0x35F0

/* DP AUX TX registers */
#define DP_AUX_360C				0x360C
#define DP_AUX_3614				0x3614
#define DP_AUX_3620				0x3620
#define DP_AUX_3624				0x3624
#define DP_AUX_3628				0x3628
#define DP_AUX_362C				0x362C
#define DP_AUX_3630				0x3630
#define DP_AUX_3634				0x3634
#define DP_AUX_3640				0x3640
#define DP_AUX_3644				0x3644
#define DP_AUX_3648				0x3648
#define DP_AUX_364C				0x364C
#define DP_AUX_3650				0x3650
#define DP_AUX_3658				0x3658
#define DP_AUX_3670				0x3670
#define DP_AUX_367C				0x367C
#define DP_AUX_3680				0x3680
#define DP_AUX_3690				0x3690
#define DP_AUX_3704				0x3704
#define DP_AUX_3708				0x3708
#define DP_AUX_37C8				0x37C8

/* DP SEC register */
#define DP_SEC_402C				0x402C

/* AUX IRQ bits in DP_AUX_3640 */
#define AUX_IRQ_400US_TIMEOUT			BIT(0)
#define AUX_IRQ_RX_EDID_COMPLETE		BIT(5)
#define AUX_IRQ_RX_RECV_COMPLETE		BIT(6)

/* PS5170 I2C address & orientation codes */
#define PS5170_I2C_ADDR				0x28
#define PS5170_ORIENTATION_NONE			0x80
#define PS5170_ORIENTATION_NORMAL_USB		0xC0
#define PS5170_ORIENTATION_FLIP_USB		0xD0
#define PS5170_ORIENTATION_NORMAL_DP		0xA0
#define PS5170_ORIENTATION_FLIP_DP		0xB0
#define PS5170_ORIENTATION_NORMAL_USBDP		0xE0
#define PS5170_ORIENTATION_FLIP_USBDP		0xF0

struct dp_vs_voter {
	struct regmap *regmap;
	u32 reg;
	u32 mask;
};

struct dpu_dp {
	struct device *dev;
	struct dpu *dpu;
	void __iomem *regs;
	void __iomem *uds_reg;

	struct dp_vs_voter vs2_voter;
	struct dp_vs_voter ps5170_voter;
	struct i2c_adapter *ps5170_adap;
	struct gpio_desc *ps5170_en_gpio;
	bool ps5170_probed;
	bool has_ps5170;
	bool ps5170_powered;
	bool ps5170_aux_en;
	u8 ps5170_mode;

	u32 phy_params[6];
	bool has_dt_phy_params;

	struct typec_switch_dev *sw;
	struct typec_mux_dev *mux;
	struct drm_dp_aux aux;
	bool aux_registered;

	struct mutex lock;
	struct mutex aux_lock;
	struct work_struct hpd_work;

	enum typec_orientation orientation;
	unsigned int typec_lanes;
	bool aux_swap;
	bool safe_mode;
	bool dp_altmode_active;
	bool hpd_high;
	bool irq_hpd_pending;
	bool connected;
	bool powered;

	u8 rx_cap[DP_RECEIVER_CAP_SIZE];
	u8 link_rate;
	unsigned int link_lanes;
	bool link_trained;
	u16 cur_hblank;
	u32 cur_pix_clk_khz;
	u8 last_aux_irq;
	u8 last_aux_phy;
	unsigned int last_aux_wait;

	/* DisplayPort audio (hdmi-codec) state */
	struct platform_device *audio_pdev;
	struct mutex audio_cb_lock;
	hdmi_codec_plugged_cb plugged_cb;
	struct device *codec_dev;
	bool plugged_state;
	bool audio_configured;
	bool audio_muted;
	u8 audio_channels;
	u8 audio_slot_bits;
	u8 audio_ca;
	unsigned int audio_rate;
	unsigned int audio_sample_width;
	u8 audio_iec_status[5];
};

/* Direct PHY driving table when PS5170 redriver is not populated. */
static const u32 dp_phy_params_no_redriver[6] = {
	0x20161410, 0x26221c18, 0x00003028,
	0x10060400, 0x080e0400, 0x00000008,
};

static void dp_write32(struct dpu_dp *dp, u32 off, u32 val)
{
	writel(val, dp->regs + off);
}

static void dp_mask32(struct dpu_dp *dp, u32 off, u32 val, u32 mask)
{
	u32 tmp = readl(dp->regs + off);

	writel((tmp & ~mask) | (val & mask), dp->regs + off);
}

static u8 dp_read8(struct dpu_dp *dp, u32 off)
{
	u32 aligned = off & ~3U;
	u32 shift = (off & 3U) * 8;

	return (readl(dp->regs + aligned) >> shift) & 0xff;
}

static void dp_write8_mask(struct dpu_dp *dp, u32 off, u8 val, u8 mask)
{
	if (off & 1U) {
		dp_write32(dp, DP_TOP_APB_WSTRB, 0x12);
		dp_mask32(dp, off - 1, (u32)val << 8, (u32)mask << 8);
	} else {
		dp_write32(dp, DP_TOP_APB_WSTRB, 0x11);
		dp_mask32(dp, off, val, mask);
	}
	dp_write32(dp, DP_TOP_APB_WSTRB, 0x00);
}

static void dp_write8(struct dpu_dp *dp, u32 off, u8 val)
{
	dp_write8_mask(dp, off, val, 0xff);
}

static void dp_write16(struct dpu_dp *dp, u32 off, u16 val)
{
	dp_mask32(dp, off, val, 0xffff);
}

static void dp_mask16(struct dpu_dp *dp, u32 off, u16 val, u16 mask)
{
	dp_mask32(dp, off, val, mask);
}

static void dp_atf_video_mute(bool mute)
{
	struct arm_smccc_res res;
	u32 para = mute ? 1 : 0;
	u32 x3 = (MTK_DP_CMD_VIDEO_UNMUTE << 16) | para;

	arm_smccc_smc(MTK_SIP_DP_CONTROL, MTK_DP_CMD_VIDEO_UNMUTE, para,
		      x3, 0xFEFD, 0, 0, 0, &res);
}

static void dp_voter_set(struct dp_vs_voter *v)
{
	if (!v->regmap)
		return;
	regmap_update_bits(v->regmap, v->reg + VS_VOTER_EN_SET,
			   v->mask, v->mask);
}

static void dp_voter_clr(struct dp_vs_voter *v)
{
	if (!v->regmap)
		return;
	regmap_update_bits(v->regmap, v->reg + VS_VOTER_EN_CLR,
			   v->mask, v->mask);
}

static int dp_voter_parse(struct device *dev, const char *prop,
			  struct dp_vs_voter *v)
{
	struct of_phandle_args args;
	struct device_node *child;
	struct regmap *rm = NULL;
	int ret;

	if (!of_property_present(dev->of_node, prop))
		return 0;

	ret = of_parse_phandle_with_fixed_args(dev->of_node, prop, 2, 0, &args);
	if (ret)
		return ret;

	for_each_child_of_node(args.np, child) {
		struct platform_device *pdev = of_find_device_by_node(child);

		if (pdev) {
			rm = dev_get_regmap(pdev->dev.parent, NULL);
			put_device(&pdev->dev);
			if (rm) {
				of_node_put(child);
				break;
			}
		}
	}
	of_node_put(args.np);

	if (!rm)
		return -EPROBE_DEFER;

	v->regmap = rm;
	v->reg = args.args[0];
	v->mask = args.args[1];
	return 0;
}

static int ps5170_write_reg(struct i2c_adapter *adap, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = {
		.addr = PS5170_I2C_ADDR,
		.flags = 0,
		.len = 2,
		.buf = buf,
	};
	int ret = i2c_transfer(adap, &msg, 1);

	return ret == 1 ? 0 : (ret < 0 ? ret : -EIO);
}

static int ps5170_read_reg(struct i2c_adapter *adap, u8 reg, u8 *val)
{
	struct i2c_msg msgs[2] = {
		{
			.addr = PS5170_I2C_ADDR,
			.flags = 0,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = PS5170_I2C_ADDR,
			.flags = I2C_M_RD,
			.len = 1,
			.buf = val,
		},
	};
	int ret = i2c_transfer(adap, msgs, 2);

	return ret == 2 ? 0 : (ret < 0 ? ret : -EIO);
}

static int dp_ps5170_init_regs(struct dpu_dp *dp)
{
	static const struct {
		u8 reg;
		u8 val;
	} init_seq[] = {
		{ 0x40, 0x80 }, { 0x9f, 0x02 }, { 0x51, 0x87 }, { 0x50, 0x20 },
		{ 0x54, 0x11 }, { 0x5d, 0x66 }, { 0x52, 0x20 }, { 0x55, 0x00 },
		{ 0x56, 0x00 }, { 0x57, 0x00 }, { 0x58, 0x00 }, { 0x59, 0x00 },
		{ 0x5a, 0x00 }, { 0x5b, 0x00 }, { 0x5e, 0x06 }, { 0x5f, 0x00 },
		{ 0x60, 0x00 }, { 0x61, 0x03 }, { 0x65, 0x40 }, { 0x66, 0x00 },
		{ 0x67, 0x03 }, { 0x75, 0x0c }, { 0x77, 0x00 }, { 0x78, 0x7c },
	};
	u8 val = 0;
	int i, ret;

	ret = ps5170_write_reg(dp->ps5170_adap, 0x9d, 0x80);
	if (ret)
		return ret;
	msleep(20);
	ret = ps5170_write_reg(dp->ps5170_adap, 0x9d, 0x00);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(init_seq); i++) {
		ret = ps5170_write_reg(dp->ps5170_adap,
				       init_seq[i].reg, init_seq[i].val);
		if (ret)
			return ret;
	}

	ret = ps5170_read_reg(dp->ps5170_adap, 0x52, &val);
	if (ret)
		return ret;

	return val == 0x20 ? 0 : -ENODEV;
}

static void dp_ps5170_power_off(struct dpu_dp *dp)
{
	if (!dp->has_ps5170 || !dp->ps5170_powered)
		return;

	ps5170_write_reg(dp->ps5170_adap, 0x40, PS5170_ORIENTATION_NONE);
	ps5170_write_reg(dp->ps5170_adap, 0xa0, 0x02);
	ps5170_write_reg(dp->ps5170_adap, 0xa1, 0x00);
	if (dp->ps5170_en_gpio)
		gpiod_set_value_cansleep(dp->ps5170_en_gpio, 0);
	dp_voter_clr(&dp->ps5170_voter);
	dp->ps5170_powered = false;
	dp->ps5170_aux_en = false;
	dp->ps5170_mode = PS5170_ORIENTATION_NONE;
}

static void dp_ps5170_update(struct dpu_dp *dp)
{
	bool want_aux = false;
	bool need_init = false;
	u8 mode_val;

	if (!dp->ps5170_adap)
		return;

	if (dp->orientation == TYPEC_ORIENTATION_NONE) {
		dp_ps5170_power_off(dp);
		return;
	}

	if (!dp->ps5170_probed) {
		dp->ps5170_probed = true;
		dp_voter_set(&dp->ps5170_voter);
		if (dp->ps5170_en_gpio) {
			gpiod_set_value_cansleep(dp->ps5170_en_gpio, 1);
			msleep(20);
		}
		if (dp_ps5170_init_regs(dp) == 0) {
			dp->has_ps5170 = true;
			dp->ps5170_powered = true;
			dp->ps5170_mode = PS5170_ORIENTATION_NONE;
			dp->ps5170_aux_en = false;
			dev_info(dp->dev, "PS5170 redriver detected at 0x%02x\n",
				 PS5170_I2C_ADDR);
		} else {
			dp->has_ps5170 = false;
			dev_info(dp->dev, "PS5170 redriver absent, using direct PHY tuning\n");
			if (dp->ps5170_en_gpio)
				gpiod_set_value_cansleep(dp->ps5170_en_gpio, 0);
			dp_voter_clr(&dp->ps5170_voter);
		}
	}

	if (!dp->has_ps5170)
		return;

	if (dp->safe_mode) {
		mode_val = PS5170_ORIENTATION_NONE;
	} else if (dp->dp_altmode_active && dp->typec_lanes == 4) {
		mode_val = (dp->orientation == TYPEC_ORIENTATION_REVERSE) ?
			   PS5170_ORIENTATION_FLIP_DP :
			   PS5170_ORIENTATION_NORMAL_DP;
		want_aux = true;
	} else if (dp->dp_altmode_active && dp->typec_lanes == 2) {
		mode_val = (dp->orientation == TYPEC_ORIENTATION_REVERSE) ?
			   PS5170_ORIENTATION_FLIP_USBDP :
			   PS5170_ORIENTATION_NORMAL_USBDP;
		want_aux = true;
	} else {
		mode_val = (dp->orientation == TYPEC_ORIENTATION_REVERSE) ?
			   PS5170_ORIENTATION_FLIP_USB :
			   PS5170_ORIENTATION_NORMAL_USB;
	}

	if (dp->ps5170_powered && dp->ps5170_mode == mode_val &&
	    dp->ps5170_aux_en == want_aux)
		return;

	if (!dp->ps5170_powered) {
		dp_voter_set(&dp->ps5170_voter);
		if (dp->ps5170_en_gpio) {
			gpiod_set_value_cansleep(dp->ps5170_en_gpio, 1);
			msleep(20);
		}
		need_init = true;
	} else if (want_aux && !dp->ps5170_aux_en) {
		need_init = true;
	}

	if (need_init) {
		dp_ps5170_init_regs(dp);
		msleep(20);
		dp->ps5170_powered = true;
	}

	ps5170_write_reg(dp->ps5170_adap, 0x40, mode_val);
	if (want_aux) {
		ps5170_write_reg(dp->ps5170_adap, 0xa0, 0x00);
		ps5170_write_reg(dp->ps5170_adap, 0xa1, 0x04);
	} else {
		ps5170_write_reg(dp->ps5170_adap, 0xa0, 0x02);
		ps5170_write_reg(dp->ps5170_adap, 0xa1, 0x00);
	}

	dp->ps5170_mode = mode_val;
	dp->ps5170_aux_en = want_aux;
}

static void dp_tx_set_idle_pattern(struct dpu_dp *dp, bool enable)
{
	dp_write8_mask(dp, DP_TRANS_3580 + 1, enable ? 0x0f : 0x00, 0x0f);
}

static void dp_tx_set_aux_swap(struct dpu_dp *dp, bool swap)
{
	if (swap) {
		dp_mask32(dp, DP_AUX_360C, 0, BIT(15));
		dp_mask32(dp, DP_AUX_3680, 0, BIT(0));
	} else {
		dp_mask32(dp, DP_AUX_360C, BIT(15), BIT(15));
		dp_mask32(dp, DP_AUX_3680, BIT(0), BIT(0));
	}
}

static void dp_tx_video_mute(struct dpu_dp *dp, bool mute)
{
	if (mute)
		dp_write8_mask(dp, DP_ENC0_3000, BIT(3) | BIT(2),
			       BIT(3) | BIT(2));
	else
		dp_write8_mask(dp, DP_ENC0_3000, BIT(3), BIT(3) | BIT(2));

	dp_atf_video_mute(mute);
	dp_write8_mask(dp, DP_SEC_402C, 0, BIT(4));
	dp_write8_mask(dp, DP_SEC_402C, BIT(4), BIT(4));
}

static void dp_tx_audio_mute(struct dpu_dp *dp, bool mute)
{
	if (mute) {
		dp_mask16(dp, DP_ENC0_3030,
			  DP_ENC0_3030_VBID_AUDIO_MUTE_SW |
			  DP_ENC0_3030_VBID_AUDIO_MUTE_SEL,
			  DP_ENC0_3030_VBID_AUDIO_MUTE_SW |
			  DP_ENC0_3030_VBID_AUDIO_MUTE_SEL);
		dp_write8_mask(dp, DP_ENC0_3088, 0, DP_ENC0_3088_AU_EN);
		dp_write8(dp, DP_ENC0_30A4, 0x00);
	} else {
		dp_mask16(dp, DP_ENC0_3030, 0,
			  DP_ENC0_3030_VBID_AUDIO_MUTE_SW |
			  DP_ENC0_3030_VBID_AUDIO_MUTE_SEL);
		dp_write8_mask(dp, DP_ENC0_3088, DP_ENC0_3088_AU_EN,
			       DP_ENC0_3088_AU_EN);
		dp_write8(dp, DP_ENC0_30A4, 0x0f);
	}
}

static void dp_tx_audio_sdp_aui(struct dpu_dp *dp, const struct dp_sdp *sdp,
				bool enable)
{
	u8 hb[4];
	unsigned int i, b;

	dp_write8(dp, DP_ENC0_30A8, 0x00);
	if (!enable || !sdp)
		return;

	for (i = 0; i < 16; i++) {
		for (b = 0; b < 2; b++)
			dp_write8(dp, DP_ENC1_3200 + i * 4 + b,
				  sdp->db[i * 2 + b]);
	}

	hb[0] = sdp->sdp_header.HB0;
	hb[1] = sdp->sdp_header.HB1;
	hb[2] = sdp->sdp_header.HB2;
	hb[3] = sdp->sdp_header.HB3;

	for (i = 0; i < 2; i++) {
		for (b = 0; b < 2; b++)
			dp_write8(dp, DP_ENC0_SDP_AUI_HDR + i * 4 + b,
				  hb[i * 2 + b]);
	}

	dp_write8_mask(dp, DP_ENC1_3280, DP_SDP_TYPE_AUI, GENMASK(4, 0));
	dp_write8_mask(dp, DP_ENC1_3280, BIT(5), BIT(5));
	dp_write8(dp, DP_ENC0_30A8, 0x05);
}

static void dp_tx_audio_sample_arrange(struct dpu_dp *dp, bool enable)
{
	u32 val;

	if (!enable || !dp->cur_pix_clk_khz) {
		dp_mask32(dp, DP_ENC1_3374, 0, BIT(12) | GENMASK(11, 0));
		return;
	}

	/*
	 * 0x3374[12] = enable
	 * 0x3374[11:0] = hblank * link_rate(MHz) / pix_clk(MHz) / 4 * 0.8
	 *              = hblank * link_rate_code * 27 * 200 / pix_clk_khz
	 */
	val = div_u64((u64)dp->cur_hblank * dp->link_rate * 27ULL * 200ULL,
		      dp->cur_pix_clk_khz);
	val = min_t(u32, val, 0xfff);
	dp_mask32(dp, DP_ENC1_3374, BIT(12) | val, BIT(12) | GENMASK(11, 0));
}

static enum hdmi_audio_sample_frequency dp_tx_hdmi_sf(unsigned int rate)
{
	switch (rate) {
	case 32000:
		return HDMI_AUDIO_SAMPLE_FREQUENCY_32000;
	case 44100:
		return HDMI_AUDIO_SAMPLE_FREQUENCY_44100;
	case 48000:
		return HDMI_AUDIO_SAMPLE_FREQUENCY_48000;
	case 88200:
		return HDMI_AUDIO_SAMPLE_FREQUENCY_88200;
	case 96000:
		return HDMI_AUDIO_SAMPLE_FREQUENCY_96000;
	case 176400:
		return HDMI_AUDIO_SAMPLE_FREQUENCY_176400;
	case 192000:
		return HDMI_AUDIO_SAMPLE_FREQUENCY_192000;
	default:
		return HDMI_AUDIO_SAMPLE_FREQUENCY_STREAM;
	}
}

static enum hdmi_audio_sample_size dp_tx_hdmi_ss(unsigned int width)
{
	switch (width) {
	case 16:
		return HDMI_AUDIO_SAMPLE_SIZE_16;
	case 20:
		return HDMI_AUDIO_SAMPLE_SIZE_20;
	case 24:
	case 32:
		return HDMI_AUDIO_SAMPLE_SIZE_24;
	default:
		return HDMI_AUDIO_SAMPLE_SIZE_STREAM;
	}
}

static void dp_tx_audio_apply_locked(struct dpu_dp *dp)
{
	struct hdmi_audio_infoframe frame;
	struct dp_sdp sdp;
	u8 ch = clamp_t(u8, dp->audio_channels, 2, 8);
	u8 slot_bits = clamp_t(u8, dp->audio_slot_bits, 16, 32);

	/* Audio Sample Packet (ASP) header: HB2 = 0, HB3 = channels - 1 */
	dp_write8(dp, DP_ENC0_312C, 0x00);
	dp_write8(dp, DP_ENC0_312C + 1, ch - 1);

	/* Audio InfoFrame SDP (DP 1.2+) */
	hdmi_audio_infoframe_init(&frame);
	frame.coding_type = HDMI_AUDIO_CODING_TYPE_PCM;
	frame.channels = ch;
	frame.sample_frequency = dp_tx_hdmi_sf(dp->audio_rate);
	frame.sample_size = dp_tx_hdmi_ss(dp->audio_sample_width);
	frame.channel_allocation = dp->audio_ca;
	if (hdmi_audio_infoframe_pack_for_dp(&frame, &sdp, 0x12) >= 0)
		dp_tx_audio_sdp_aui(dp, &sdp, true);

	/* IEC958 channel status bytes [0..4] */
	dp_write16(dp, DP_ENC0_308C,
		   ((u16)dp->audio_iec_status[1] << 8) | dp->audio_iec_status[0]);
	dp_write16(dp, DP_ENC0_3090,
		   ((u16)dp->audio_iec_status[3] << 8) | dp->audio_iec_status[2]);
	dp_write8(dp, DP_ENC0_3094, dp->audio_iec_status[4]);

	/* Select AFE TDM audio source (0x4) and enable TDM RX on MT6897 */
	dp_mask16(dp, DP_ENC0_3088, 0, DP_ENC0_3088_AU_GEN_EN);
	dp_mask16(dp, DP_ENC1_3324,
		  FIELD_PREP(DP_ENC1_3324_AUDIO_SRC_MUX, 0x4),
		  DP_ENC1_3324_AUDIO_SRC_MUX);
	dp_mask16(dp, DP_ENC1_331C,
		  DP_ENC1_331C_TDM_EN |
		  FIELD_PREP(DP_ENC1_331C_TDM_DATA_BIT, slot_bits - 1),
		  DP_ENC1_331C_TDM_EN | DP_ENC1_331C_TDM_DATA_BIT);
	dp_write8_mask(dp, DP_ENC1_33F4, 0, BIT(0));

	/* Assert audio channel count change reset while updating ch config */
	dp_write8_mask(dp, DP_ENC1_33F4 + 1, BIT(1), BIT(1));

	dp_mask16(dp, DP_ENC1_3304,
		  DP_ENC1_3304_AU_PRTY_REGEN |
		  DP_ENC1_3304_AU_CH_STS_REGEN |
		  DP_ENC1_3304_SAMPLE_PRESENT_REGEN,
		  DP_ENC1_3304_AU_PRTY_REGEN |
		  DP_ENC1_3304_AU_CH_STS_REGEN |
		  DP_ENC1_3304_SAMPLE_PRESENT_REGEN);

	dp_mask16(dp, DP_ENC0_3088,
		  DP_ENC0_3088_AUDIO_2CH_SEL |
		  DP_ENC0_3088_AUDIO_8CH_SEL |
		  DP_ENC0_3088_AUDIO_MN_GEN_EN,
		  DP_ENC0_3088_AUDIO_2CH_SEL |
		  DP_ENC0_3088_AUDIO_8CH_SEL |
		  DP_ENC0_3088_AUDIO_MN_GEN_EN |
		  DP_ENC0_3088_AUDIO_2CH_EN |
		  DP_ENC0_3088_AUDIO_8CH_EN);
	dp_mask16(dp, DP_ENC0_3040,
		  DP_ENC0_3040_AUDIO_16CH_SEL |
		  DP_ENC0_3040_AUDIO_32CH_SEL,
		  DP_ENC0_3040_AUDIO_16CH_SEL |
		  DP_ENC0_3040_AUDIO_32CH_SEL |
		  DP_ENC0_3040_AUDIO_16CH_EN |
		  DP_ENC0_3040_AUDIO_32CH_EN);

	if (ch <= 2) {
		dp_mask16(dp, DP_ENC0_3088,
			  DP_ENC0_3088_AUDIO_2CH_EN,
			  DP_ENC0_3088_AUDIO_2CH_EN);
		dp_mask16(dp, DP_ENC1_331C,
			  FIELD_PREP(DP_ENC1_331C_TDM_CH_NUM, 1),
			  DP_ENC1_331C_TDM_CH_NUM);
	} else {
		dp_mask16(dp, DP_ENC0_3088,
			  DP_ENC0_3088_AUDIO_8CH_EN,
			  DP_ENC0_3088_AUDIO_8CH_EN);
		dp_mask16(dp, DP_ENC1_331C,
			  FIELD_PREP(DP_ENC1_331C_TDM_CH_NUM, ch - 1),
			  DP_ENC1_331C_TDM_CH_NUM);
	}

	/* Reset TDM RX and SDP state machines */
	dp_write8_mask(dp, DP_ENC1_331C, DP_ENC1_331C_TDM_RST,
		       DP_ENC1_331C_TDM_RST);
	dp_mask16(dp, DP_ENC0_3004, DP_ENC0_3004_SDP_RESET_SW,
		  DP_ENC0_3004_SDP_RESET_SW);
	udelay(5);
	dp_write8_mask(dp, DP_ENC1_331C, 0, DP_ENC1_331C_TDM_RST);
	dp_mask16(dp, DP_ENC0_3004, 0, DP_ENC0_3004_SDP_RESET_SW);

	dp_write8_mask(dp, DP_ENC1_33F4 + 1, 0, BIT(1));

	/* Enable audio sample arrange and MT6897 M-code /2 divider */
	dp_tx_audio_sample_arrange(dp, true);
	dp_mask16(dp, DP_ENC0_30BC,
		  FIELD_PREP(DP_ENC0_30BC_AUDIO_M_DIV, 4),
		  DP_ENC0_30BC_AUDIO_M_DIV);

	dp_tx_audio_mute(dp, dp->audio_muted);
}

static void dp_tx_audio_stop_locked(struct dpu_dp *dp)
{
	dp_tx_audio_mute(dp, true);
	dp_tx_audio_sdp_aui(dp, NULL, false);
	dp_tx_audio_sample_arrange(dp, false);
	dp_mask16(dp, DP_ENC1_331C, 0, DP_ENC1_331C_TDM_EN);
}

static void dp_tx_update_plugged(struct dpu_dp *dp, bool plugged)
{
	mutex_lock(&dp->audio_cb_lock);
	if (dp->plugged_state != plugged) {
		dp->plugged_state = plugged;
		if (dp->plugged_cb && dp->codec_dev)
			dp->plugged_cb(dp->codec_dev, plugged);
	}
	mutex_unlock(&dp->audio_cb_lock);
}

static bool dp_tx_sink_has_audio(struct dpu_dp *dp)
{
	return dp->dpu && dp->dpu->dp_connector.display_info.has_audio;
}

static u8 dp_tx_tdm_slot_bits(const struct hdmi_codec_daifmt *fmt,
			      int sample_width)
{
	switch (fmt->bit_fmt) {
	case SNDRV_PCM_FORMAT_S16_LE:
		return 16;
	case SNDRV_PCM_FORMAT_S20_3LE:
		return 20;
	case SNDRV_PCM_FORMAT_S24_3LE:
		return 24;
	case SNDRV_PCM_FORMAT_S24_LE:
	case SNDRV_PCM_FORMAT_S32_LE:
		return 32;
	default:
		return sample_width <= 16 ? 16 : 32;
	}
}

static int dpu_dp_audio_startup(struct device *dev, void *data)
{
	/*
	 * Userspace (PipeWire) probes every UCM PCM at startup even when no
	 * display is connected. Allow open so the HiFi verb stays intact;
	 * hardware programming is gated on powered && link_trained.
	 */
	return 0;
}

static int dpu_dp_audio_hw_params(struct device *dev, void *data,
				  struct hdmi_codec_daifmt *daifmt,
				  struct hdmi_codec_params *hparms)
{
	struct dpu_dp *dp = data;

	if (!hparms || hparms->channels < 2 || hparms->channels > 8)
		return -EINVAL;

	mutex_lock(&dp->lock);
	dp->audio_channels = hparms->channels;
	dp->audio_rate = hparms->sample_rate;
	dp->audio_sample_width = hparms->sample_width;
	dp->audio_slot_bits = dp_tx_tdm_slot_bits(daifmt, hparms->sample_width);
	dp->audio_ca = hparms->cea.channel_allocation;
	memcpy(dp->audio_iec_status, hparms->iec.status,
	       sizeof(dp->audio_iec_status));
	dp->audio_configured = true;

	if (dp->powered && dp->link_trained)
		dp_tx_audio_apply_locked(dp);
	dev_dbg(dp->dev, "DP audio hw_params: %u Hz, %u ch, %u-bit (slot %u)\n",
		hparms->sample_rate, hparms->channels, hparms->sample_width,
		dp->audio_slot_bits);
	mutex_unlock(&dp->lock);
	return 0;
}

static void dpu_dp_audio_shutdown(struct device *dev, void *data)
{
	struct dpu_dp *dp = data;

	mutex_lock(&dp->lock);
	dp->audio_configured = false;
	dp->audio_muted = true;
	if (dp->powered)
		dp_tx_audio_stop_locked(dp);
	mutex_unlock(&dp->lock);
}

static int dpu_dp_audio_mute_stream(struct device *dev, void *data,
				    bool enable, int direction)
{
	struct dpu_dp *dp = data;

	if (direction != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	mutex_lock(&dp->lock);
	dp->audio_muted = enable;
	if (dp->powered && dp->link_trained)
		dp_tx_audio_mute(dp, enable);
	mutex_unlock(&dp->lock);
	return 0;
}

static int dpu_dp_audio_get_eld(struct device *dev, void *data,
				u8 *buf, size_t len)
{
	struct dpu_dp *dp = data;
	size_t copy;
	bool connected;

	mutex_lock(&dp->lock);
	connected = dp->connected;
	mutex_unlock(&dp->lock);

	if (!connected || !dp->dpu) {
		memset(buf, 0, len);
		return 0;
	}

	copy = min(len, sizeof(dp->dpu->dp_connector.eld));
	mutex_lock(&dp->dpu->dp_connector.eld_mutex);
	memcpy(buf, dp->dpu->dp_connector.eld, copy);
	mutex_unlock(&dp->dpu->dp_connector.eld_mutex);
	if (len > copy)
		memset(buf + copy, 0, len - copy);
	return 0;
}

static int dpu_dp_audio_hook_plugged_cb(struct device *dev, void *data,
					hdmi_codec_plugged_cb fn,
					struct device *codec_dev)
{
	struct dpu_dp *dp = data;

	mutex_lock(&dp->audio_cb_lock);
	dp->plugged_cb = fn;
	dp->codec_dev = codec_dev;
	if (dp->plugged_cb && dp->codec_dev)
		dp->plugged_cb(dp->codec_dev, dp->plugged_state);
	mutex_unlock(&dp->audio_cb_lock);
	return 0;
}

static const struct hdmi_codec_ops dpu_dp_audio_ops = {
	.audio_startup = dpu_dp_audio_startup,
	.hw_params = dpu_dp_audio_hw_params,
	.audio_shutdown = dpu_dp_audio_shutdown,
	.mute_stream = dpu_dp_audio_mute_stream,
	.get_eld = dpu_dp_audio_get_eld,
	.hook_plugged_cb = dpu_dp_audio_hook_plugged_cb,
};

static void dp_tx_phy_init(struct dpu_dp *dp)
{
	const u32 *params = (dp->has_ps5170 && dp->has_dt_phy_params) ?
			    dp->phy_params : dp_phy_params_no_redriver;
	unsigned int lane, idx;

	dp_mask32(dp, DP_TOP_PWR_STATE, 0x3, 0x3);
	dp_write32(dp, DP_TOP_PWR_STATE, 0x1);
	dp_write32(dp, DP_PHY_DIG_BIT_RATE, 0x0);
	dp_write32(dp, DP_TOP_PWR_STATE, 0x3);

	for (lane = 0; lane < 4; lane++) {
		for (idx = 0; idx < 6; idx++)
			dp_write32(dp, DP_PHY_LANE_PARAM(lane, idx),
				   params[idx]);
	}

	/* MT6897 CTP analog PHY calibration defaults */
	dp_mask32(dp, DP_PHY_003C, 4U << 24, GENMASK(28, 24));
	dp_mask32(dp, DP_PHY_GLB_DPAUX_TX, 7U << 3, GENMASK(6, 3));
	dp_mask32(dp, DP_PHY_003C, BIT(23), BIT(23));
	dp_mask32(dp, DP_PHY_0054, BIT(23), BIT(23));
	dp_mask32(dp, DP_PHY_0054, 4U << 24, GENMASK(28, 24));
	dp_mask32(dp, DP_AUX_3690, BIT(8), BIT(8));
}

static int dp_tx_power_on(struct dpu_dp *dp)
{
	int ret;

	if (dp->powered)
		return 0;

	ret = pm_runtime_resume_and_get(dp->dev);
	if (ret < 0) {
		dev_err(dp->dev, "failed to power on DP_TX domain: %d\n", ret);
		return ret;
	}

	dp_voter_set(&dp->vs2_voter);
	dp_ps5170_update(dp);

	dp_tx_set_idle_pattern(dp, true);

	/* Initial TX/ENC/AUX settings */
	dp_write8(dp, DP_TRANS_342C, 0x69);
	dp_mask32(dp, DP_TRANS_3540, BIT(3), BIT(3));
	dp_mask32(dp, DP_ENC0_31EC, BIT(4), BIT(4));
	dp_mask32(dp, DP_ENC0_304C, 0, BIT(8));
	dp_mask32(dp, DP_TOP_IRQ_MASK, BIT(2), BIT(2));

	/* AUX timing for 26 MHz reference clock */
	dp_mask16(dp, DP_AUX_360C, 0x1ffe, 0x1fff);
	dp_write8_mask(dp, DP_AUX_3658, 0, BIT(0));
	dp_write8(dp, DP_AUX_3634 + 1, 0x19);
	dp_write8_mask(dp, DP_AUX_3614, 0x0d, 0x7f);
	dp_mask32(dp, DP_AUX_37C8, BIT(0), BIT(0));
	dp_tx_set_aux_swap(dp, dp->aux_swap);

	/* Digital encoder init: RGB 8-bit */
	dp_write8_mask(dp, DP_ENC0_304C, 0, BIT(2));
	dp_write8_mask(dp, DP_ENC0_3034, 0x20, 0xe6);
	dp_write8_mask(dp, DP_ENC0_303C + 1, 0x03, 0x77);
	dp_write8_mask(dp, DP_ENC1_3368 + 1, BIT(4), BIT(5) | BIT(4));
	dp_write8_mask(dp, DP_ENC0_3004 + 1, BIT(1), BIT(1));
	mdelay(1);
	dp_write8_mask(dp, DP_ENC0_3004 + 1, 0, BIT(1));

	/* Analog reset & PHY init */
	dp_write8_mask(dp, DP_TOP_RESET_AND_PROBE, 0, BIT(4));
	udelay(10);
	dp_write8_mask(dp, DP_TOP_RESET_AND_PROBE, BIT(4), BIT(4));
	dp_tx_phy_init(dp);

	/* HPD detect thresholds & USB-C software HPD override */
	dp_write8(dp, DP_TRANS_3410, 0xa8);
	dp_write8(dp, DP_TRANS_3410 + 1, 0x55);
	dp_write8(dp, DP_TRANS_3430, 0x02);

	/* Digital SW reset */
	dp_write8_mask(dp, DP_TRANS_340C + 1, BIT(5), BIT(5));
	mdelay(1);
	dp_write8_mask(dp, DP_TRANS_340C + 1, 0, BIT(5));

	/* Assert software HPD high for USB-C DP Alt Mode */
	dp_write8_mask(dp, DP_TRANS_3414, BIT(0) | BIT(1), BIT(0) | BIT(1));

	dev_info(dp->dev,
		 "DP TX powered on: pwr=0x%x hpd=0x%x aux360c=0x%x aux3680=0x%x uds=0x%x vsv=%d\n",
		 readl(dp->regs + DP_TOP_PWR_STATE),
		 dp_read8(dp, DP_TRANS_3414),
		 readl(dp->regs + DP_AUX_360C),
		 readl(dp->regs + DP_AUX_3680),
		 dp->uds_reg ? readl(dp->uds_reg) : 0,
		 dp->vs2_voter.regmap != NULL);

	mutex_lock(&dp->aux_lock);
	dp->powered = true;
	mutex_unlock(&dp->aux_lock);
	return 0;
}

static void dp_tx_power_off(struct dpu_dp *dp)
{
	if (!dp->powered)
		return;

	mutex_lock(&dp->aux_lock);
	dp->powered = false;
	mutex_unlock(&dp->aux_lock);

	dp_write8_mask(dp, DP_TRANS_3414, BIT(0), BIT(0) | BIT(1));
	dp_tx_audio_stop_locked(dp);
	dp_tx_video_mute(dp, true);
	dp_tx_set_idle_pattern(dp, true);

	/* Shut down AUX and analog PHY */
	dp_write8_mask(dp, DP_AUX_367C + 1, 0, BIT(4));
	dp_write8_mask(dp, DP_AUX_3670 + 1, BIT(2), BIT(2));

	dp_write16(dp, DP_TOP_PWR_STATE, 0x0);
	udelay(10);
	dp_write16(dp, DP_PHY_0034, 0x4aa);
	dp_write16(dp, DP_PHY_1040, 0x0);
	dp_write16(dp, DP_PHY_0038, 0x555);

	dp_ps5170_update(dp);
	dp_voter_clr(&dp->vs2_voter);
	pm_runtime_put_sync(dp->dev);

	dp->link_trained = false;
}

static int dp_aux_read_bytes(struct dpu_dp *dp, u8 cmd, u32 addr,
			     u8 *buf, size_t len, u8 *reply_out)
{
	unsigned int wait = 2000;
	bool valid = false;
	u8 irq_sta, reply;
	size_t i;

	dp_write8(dp, DP_AUX_3640, 0x7f);
	udelay(40);

	dp_write8(dp, DP_AUX_3650 + 1, 0x01);
	dp_write8(dp, DP_AUX_3644, cmd);
	dp_write16(dp, DP_AUX_3648, addr & 0xffff);
	dp_write8(dp, DP_AUX_364C, (addr >> 16) & 0x0f);

	if (len > 0) {
		dp_mask16(dp, DP_AUX_3650, (len - 1) << 12, 0xf000);
		dp_write8(dp, DP_AUX_362C, 0x00);
	} else {
		dp_mask16(dp, DP_AUX_362C, BIT(0), BIT(0));
	}

	dp_mask16(dp, DP_AUX_3630, BIT(3), BIT(3));

	while (--wait) {
		irq_sta = dp_read8(dp, DP_AUX_3640);
		if (irq_sta & (AUX_IRQ_RX_RECV_COMPLETE |
			       AUX_IRQ_RX_EDID_COMPLETE)) {
			valid = true;
			break;
		}
		if (irq_sta & AUX_IRQ_400US_TIMEOUT) {
			udelay(400);
			break;
		}
		udelay(2);
	}

	if (!valid) {
		dp->last_aux_irq = irq_sta;
		dp->last_aux_phy = dp_read8(dp, DP_AUX_3628);
		dp->last_aux_wait = wait;
		dp_mask16(dp, DP_AUX_3650, BIT(8), BIT(8));
		dp_write8(dp, DP_AUX_3640, 0x7f);
		dp_write8(dp, DP_AUX_362C, 0x00);
		return -ETIMEDOUT;
	}

	reply = dp_read8(dp, DP_AUX_3624) & 0x0f;
	*reply_out = reply;

	if (len == 0)
		dp_write8(dp, DP_AUX_362C, 0x00);

	if (reply == 0 && len > 0) {
		dp_mask16(dp, DP_AUX_3620, 0, BIT(9));
		for (i = 0; i < len; i++) {
			dp_mask16(dp, DP_AUX_3620, BIT(8), BIT(8));
			buf[i] = dp_read8(dp, DP_AUX_3620);
		}
	}

	dp_mask16(dp, DP_AUX_3650, BIT(8), BIT(8));
	dp_write8(dp, DP_AUX_3640, 0x7f);
	return 0;
}

static int dp_aux_write_bytes(struct dpu_dp *dp, u8 cmd, u32 addr,
			      const u8 *buf, size_t len, u8 *reply_out)
{
	unsigned int wait = 2000;
	bool valid = false;
	u8 irq_sta, reply;
	size_t i;

	dp_write8_mask(dp, DP_AUX_3704, BIT(2), BIT(2));
	dp_write8(dp, DP_AUX_3650 + 1, 0x01);
	dp_write8(dp, DP_AUX_3640, 0x7f);
	udelay(40);

	dp_write8(dp, DP_AUX_3650 + 1, 0x01);
	dp_write8(dp, DP_AUX_3644, cmd);
	dp_write8(dp, DP_AUX_3648, addr & 0xff);
	dp_write8(dp, DP_AUX_3648 + 1, (addr >> 8) & 0xff);
	dp_write8(dp, DP_AUX_364C, (addr >> 16) & 0x0f);

	if (len > 0) {
		dp_write8(dp, DP_AUX_362C, 0x00);
		for (i = 0; i < len; i++) {
			u32 reg = DP_AUX_3708 + (i / 2) * 4 + (i % 2);

			dp_write8(dp, reg, buf[i]);
		}
		dp_write8(dp, DP_AUX_3650 + 1, ((len - 1) & 0x0f) << 4);
	} else {
		dp_write8(dp, DP_AUX_362C, 0x01);
	}

	dp_write8_mask(dp, DP_AUX_3704, BIT(1), BIT(1));
	dp_write8(dp, DP_AUX_3630, BIT(3));

	while (--wait) {
		irq_sta = dp_read8(dp, DP_AUX_3640);
		if (irq_sta & AUX_IRQ_RX_RECV_COMPLETE) {
			valid = true;
			break;
		}
		if (irq_sta & AUX_IRQ_400US_TIMEOUT) {
			udelay(400);
			break;
		}
		udelay(2);
	}

	if (!valid) {
		dp_write8(dp, DP_AUX_3650 + 1, 0x01);
		dp_write8(dp, DP_AUX_3640, 0x7f);
		dp_write8(dp, DP_AUX_362C, 0x00);
		return -ETIMEDOUT;
	}

	reply = dp_read8(dp, DP_AUX_3624) & 0x0f;
	*reply_out = reply;

	dp_write8(dp, DP_AUX_3650 + 1, 0x01);
	if (len == 0)
		dp_write8(dp, DP_AUX_362C, 0x00);
	dp_write8(dp, DP_AUX_3640, 0x7f);
	return 0;
}

static ssize_t dp_aux_transfer(struct drm_dp_aux *aux,
			       struct drm_dp_aux_msg *msg)
{
	struct dpu_dp *dp = container_of(aux, struct dpu_dp, aux);
	u8 req = msg->request & ~DP_AUX_I2C_MOT;
	u8 hw_cmd = msg->request;
	u8 reply = 0;
	bool is_read;
	int ret;

	if (msg->size > DP_AUX_MAX_PAYLOAD_BYTES)
		return -EINVAL;

	switch (req) {
	case DP_AUX_NATIVE_READ:
	case DP_AUX_I2C_READ:
		is_read = true;
		break;
	case DP_AUX_NATIVE_WRITE:
	case DP_AUX_I2C_WRITE:
	case DP_AUX_I2C_WRITE_STATUS_UPDATE:
		is_read = false;
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&dp->aux_lock);
	if (!dp->powered) {
		mutex_unlock(&dp->aux_lock);
		return -ENODEV;
	}

	if (is_read)
		ret = dp_aux_read_bytes(dp, hw_cmd, msg->address,
					msg->buffer, msg->size, &reply);
	else
		ret = dp_aux_write_bytes(dp, hw_cmd, msg->address,
					 msg->buffer, msg->size, &reply);
	mutex_unlock(&dp->aux_lock);

	if (ret)
		return ret;

	/*
	 * DP AUX reply register bits [3:0] hold the raw 4-bit AUX reply command
	 * (0x0 = ACK, 0x1 = NATIVE_NACK, 0x2 = NATIVE_DEFER, 0x4 = I2C_NACK,
	 * 0x8 = I2C_DEFER), matching DRM_DP_AUX_*_REPLY_* constants directly.
	 */
	msg->reply = reply;
	return msg->size;
}

static void dp_tx_set_rate(struct dpu_dp *dp, u8 link_rate)
{
	u32 rate_sel, phy_trim;

	switch (link_rate) {
	case DP_LINK_BW_1_62:
		rate_sel = 0;
		phy_trim = 3;
		break;
	case DP_LINK_BW_2_7:
		rate_sel = 1;
		phy_trim = 5;
		break;
	case DP_LINK_BW_5_4:
		rate_sel = 2;
		phy_trim = 5;
		break;
	case DP_LINK_BW_8_1:
		rate_sel = 3;
		phy_trim = 2;
		break;
	default:
		rate_sel = 1;
		phy_trim = 5;
		break;
	}

	dp_write32(dp, DP_TOP_PWR_STATE, 0x1);
	dp_mask32(dp, DP_PHY_003C, BIT(23), BIT(23));
	dp_mask32(dp, DP_PHY_003C, phy_trim << 24, GENMASK(28, 24));
	dp_write32(dp, DP_PHY_DIG_BIT_RATE, rate_sel);
	dp_write32(dp, DP_TOP_PWR_STATE, 0x3);

	/* Reset PHYD after rate change */
	dp_write8_mask(dp, DP_PHY_DIG_SW_RST, 0, BIT(0));
	udelay(50);
	dp_write8_mask(dp, DP_PHY_DIG_SW_RST, BIT(0), BIT(0));
}

static void dp_tx_set_lanes(struct dpu_dp *dp, unsigned int lanes)
{
	u8 enc_val;

	switch (lanes) {
	case 4:
		enc_val = 2;
		break;
	case 2:
		enc_val = 1;
		break;
	default:
		enc_val = 0;
		break;
	}

	dp_write8_mask(dp, DP_TRANS_35F0, enc_val ? BIT(3) : 0, BIT(3) | BIT(2));
	dp_write8_mask(dp, DP_ENC0_3000, enc_val, BIT(1) | BIT(0));
	dp_write8_mask(dp, DP_TRANS_34A4, enc_val << 2, BIT(3) | BIT(2));
}

static void dp_tx_set_swing_pre(struct dpu_dp *dp, unsigned int lanes,
				const u8 *train_set)
{
	u32 val = 0;
	unsigned int i;

	for (i = 0; i < lanes; i++) {
		u32 swing = train_set[i] & DP_TRAIN_VOLTAGE_SWING_MASK;
		u32 pre = (train_set[i] & DP_TRAIN_PRE_EMPHASIS_MASK) >>
			  DP_TRAIN_PRE_EMPHASIS_SHIFT;

		val |= (swing | (pre << 2)) << (i * 8);
	}

	dp_write32(dp, DP_TOP_SWING_EMP, val);
}

static void dp_tx_set_training_pattern(struct dpu_dp *dp, u8 hw_pat)
{
	if (hw_pat == BIT(4))
		dp_tx_set_idle_pattern(dp, false);
	dp_write8_mask(dp, DP_TRANS_3400 + 1, hw_pat, GENMASK(7, 4));
}

static void dp_tx_set_scramble(struct dpu_dp *dp, bool enable)
{
	dp_write8_mask(dp, DP_TRANS_3404, enable ? BIT(0) : 0, BIT(0));
}

static void dp_tx_set_enhanced_frame(struct dpu_dp *dp, bool enable)
{
	dp_write8_mask(dp, DP_ENC0_3000, enable ? BIT(4) : 0, BIT(4));
}

static int dp_train_rate_lanes(struct dpu_dp *dp, u8 rate, unsigned int lanes)
{
	u8 link_cfg[2];
	u8 train_set[4] = { 0 };
	u8 link_status[DP_LINK_STATUS_SIZE];
	u8 prev_vswing[4] = { 0xff, 0xff, 0xff, 0xff };
	u8 eq_dpcd_pat, eq_hw_pat;
	bool cr_done = false, eq_done = false;
	int tries, voltage_tries = 0, i;

	dp_tx_set_lanes(dp, lanes);
	dp_tx_set_rate(dp, rate);
	dp_tx_set_enhanced_frame(dp, drm_dp_enhanced_frame_cap(dp->rx_cap));
	dp_tx_set_scramble(dp, false);
	dp_tx_set_swing_pre(dp, lanes, train_set);

	link_cfg[0] = rate;
	link_cfg[1] = lanes;
	if (drm_dp_enhanced_frame_cap(dp->rx_cap))
		link_cfg[1] |= DP_LANE_COUNT_ENHANCED_FRAME_EN;

	if (drm_dp_dpcd_write(&dp->aux, DP_LINK_BW_SET, link_cfg, 2) < 0)
		return -EIO;

	/* Clock recovery: TPS1 */
	dp_tx_set_training_pattern(dp, BIT(4));
	if (drm_dp_dpcd_writeb(&dp->aux, DP_TRAINING_PATTERN_SET,
			       DP_TRAINING_PATTERN_1 |
			       DP_LINK_SCRAMBLING_DISABLE) < 0)
		goto fail;

	for (tries = 0; tries < 20; tries++) {
		if (drm_dp_dpcd_write(&dp->aux, DP_TRAINING_LANE0_SET,
				      train_set, lanes) < 0)
			goto fail;

		drm_dp_link_train_clock_recovery_delay(&dp->aux, dp->rx_cap);

		if (drm_dp_dpcd_read_link_status(&dp->aux, link_status) < 0)
			goto fail;

		if (drm_dp_clock_recovery_ok(link_status, lanes)) {
			cr_done = true;
			break;
		}

		bool same_vswing = true;

		for (i = 0; i < lanes; i++) {
			u8 v = drm_dp_get_adjust_request_voltage(link_status, i);
			u8 p = drm_dp_get_adjust_request_pre_emphasis(link_status, i);

			if ((v & DP_TRAIN_VOLTAGE_SWING_MASK) >=
			    DP_TRAIN_VOLTAGE_SWING_LEVEL_3)
				v |= DP_TRAIN_MAX_SWING_REACHED;
			if ((p & DP_TRAIN_PRE_EMPHASIS_MASK) >=
			    DP_TRAIN_PRE_EMPH_LEVEL_3)
				p |= DP_TRAIN_MAX_PRE_EMPHASIS_REACHED;

			if ((v & DP_TRAIN_VOLTAGE_SWING_MASK) != prev_vswing[i])
				same_vswing = false;
			prev_vswing[i] = v & DP_TRAIN_VOLTAGE_SWING_MASK;
			train_set[i] = v | p;
		}

		if (same_vswing) {
			if (++voltage_tries >= 5)
				break;
		} else {
			voltage_tries = 1;
		}

		dp_tx_set_swing_pre(dp, lanes, train_set);
	}

	if (!cr_done)
		goto fail;

	/* Channel equalization: TPS4 / TPS3 / TPS2 */
	if (drm_dp_tps4_supported(dp->rx_cap)) {
		eq_dpcd_pat = DP_TRAINING_PATTERN_4;
		eq_hw_pat = BIT(7);
	} else if (drm_dp_tps3_supported(dp->rx_cap)) {
		eq_dpcd_pat = DP_TRAINING_PATTERN_3 | DP_LINK_SCRAMBLING_DISABLE;
		eq_hw_pat = BIT(6);
	} else {
		eq_dpcd_pat = DP_TRAINING_PATTERN_2 | DP_LINK_SCRAMBLING_DISABLE;
		eq_hw_pat = BIT(5);
	}

	dp_tx_set_training_pattern(dp, eq_hw_pat);
	if (drm_dp_dpcd_writeb(&dp->aux, DP_TRAINING_PATTERN_SET,
			       eq_dpcd_pat) < 0)
		goto fail;

	for (tries = 0; tries < 6; tries++) {
		if (drm_dp_dpcd_write(&dp->aux, DP_TRAINING_LANE0_SET,
				      train_set, lanes) < 0)
			goto fail;

		drm_dp_link_train_channel_eq_delay(&dp->aux, dp->rx_cap);

		if (drm_dp_dpcd_read_link_status(&dp->aux, link_status) < 0)
			goto fail;

		if (!drm_dp_clock_recovery_ok(link_status, lanes))
			break;

		if (drm_dp_channel_eq_ok(link_status, lanes)) {
			eq_done = true;
			break;
		}

		for (i = 0; i < lanes; i++) {
			u8 v = drm_dp_get_adjust_request_voltage(link_status, i);
			u8 p = drm_dp_get_adjust_request_pre_emphasis(link_status, i);

			if ((v & DP_TRAIN_VOLTAGE_SWING_MASK) >=
			    DP_TRAIN_VOLTAGE_SWING_LEVEL_3)
				v |= DP_TRAIN_MAX_SWING_REACHED;
			if ((p & DP_TRAIN_PRE_EMPHASIS_MASK) >=
			    DP_TRAIN_PRE_EMPH_LEVEL_3)
				p |= DP_TRAIN_MAX_PRE_EMPHASIS_REACHED;

			train_set[i] = v | p;
		}
		dp_tx_set_swing_pre(dp, lanes, train_set);
	}

	if (!eq_done)
		goto fail;

	/* Finish training: stop pattern, enable scrambling */
	dp_tx_set_training_pattern(dp, 0);
	dp_tx_set_scramble(dp, true);
	drm_dp_dpcd_writeb(&dp->aux, DP_TRAINING_PATTERN_SET,
			   DP_TRAINING_PATTERN_DISABLE);

	dp->link_rate = rate;
	dp->link_lanes = lanes;
	dp->link_trained = true;
	dev_info(dp->dev, "DP link trained: %u lanes @ %u Mbps\n",
		 lanes, drm_dp_bw_code_to_link_rate(rate) / 100);
	return 0;

fail:
	dp_tx_set_training_pattern(dp, 0);
	drm_dp_dpcd_writeb(&dp->aux, DP_TRAINING_PATTERN_SET,
			   DP_TRAINING_PATTERN_DISABLE);
	return -EIO;
}

int dpu_dp_enable(struct dpu_dp *dp, const struct drm_display_mode *mode)
{
	static const u8 rates[] = {
		DP_LINK_BW_8_1, DP_LINK_BW_5_4, DP_LINK_BW_2_7, DP_LINK_BW_1_62,
	};
	unsigned int max_lanes, lanes;
	u8 max_rate;
	u64 req_kbps;
	u32 hsw, hbp, hfp, vsw, vbp, vfp;
	u16 hsp, vsp, sram_rd_start, sdp_dc_init, sdp_dc_hblank;
	int i, ret = -EIO;

	mutex_lock(&dp->lock);
	if (!dp->connected) {
		mutex_unlock(&dp->lock);
		return -ENODEV;
	}

	ret = dp_tx_power_on(dp);
	if (ret) {
		mutex_unlock(&dp->lock);
		return ret;
	}

	/* Wake sink and refresh DPCD caps (including DP 1.4 extended caps) */
	drm_dp_dpcd_writeb(&dp->aux, DP_SET_POWER, DP_SET_POWER_D0);
	usleep_range(1000, 2000);
	ret = drm_dp_read_dpcd_caps(&dp->aux, dp->rx_cap);
	if (ret < 0) {
		dev_err(dp->dev, "DPCD read failed: %d\n", ret);
		mutex_unlock(&dp->lock);
		return ret;
	}

	max_lanes = min_t(unsigned int, dp->typec_lanes ? dp->typec_lanes : 4,
			  drm_dp_max_lane_count(dp->rx_cap));
	max_rate = min_t(u8, dp->rx_cap[DP_MAX_LINK_RATE], DP_LINK_BW_8_1);
	req_kbps = (u64)mode->clock * 24ULL; /* 8bpc RGB = 24 bits/pixel */

	/* Train at a supported (lanes, rate) that meets mode bandwidth */
	ret = -EIO;
	for (lanes = max_lanes; lanes >= 1; lanes >>= 1) {
		for (i = 0; i < ARRAY_SIZE(rates); i++) {
			u64 link_kbps;

			if (rates[i] > max_rate)
				continue;
			link_kbps = (u64)drm_dp_bw_code_to_link_rate(rates[i]) *
				    lanes * 8ULL;
			if (link_kbps * 97ULL / 100ULL < req_kbps)
				continue;
			ret = dp_train_rate_lanes(dp, rates[i], lanes);
			if (!ret)
				goto trained;
		}
	}

	/* Fallback: train at highest link possible if exact check failed */
	for (lanes = max_lanes; lanes >= 1; lanes >>= 1) {
		for (i = 0; i < ARRAY_SIZE(rates); i++) {
			if (rates[i] > max_rate)
				continue;
			ret = dp_train_rate_lanes(dp, rates[i], lanes);
			if (!ret)
				goto trained;
		}
	}

	dev_err(dp->dev, "DP link training failed for %dx%d@%d\n",
		mode->hdisplay, mode->vdisplay, drm_mode_vrefresh(mode));
	mutex_unlock(&dp->lock);
	return ret;

trained:
	/* Program MSA and encoder timing from drm_display_mode */
	hfp = mode->hsync_start - mode->hdisplay;
	hsw = mode->hsync_end - mode->hsync_start;
	hbp = mode->htotal - mode->hsync_end;
	vfp = mode->vsync_start - mode->vdisplay;
	vsw = mode->vsync_end - mode->vsync_start;
	vbp = mode->vtotal - mode->vsync_end;
	hsp = (mode->flags & DRM_MODE_FLAG_NHSYNC) ? BIT(15) : 0;
	vsp = (mode->flags & DRM_MODE_FLAG_NVSYNC) ? BIT(15) : 0;

	/* Disable bypass MSA, progressive mode */
	dp_mask16(dp, DP_ENC0_3030, 0x03ff, 0x03ff);
	dp_write8_mask(dp, DP_ENC0_3030 + 1, BIT(6), BIT(6) | BIT(5));

	/* Color format: RGB 8-bit (MISC0 = 0x20, MISC1 = 0x00) */
	dp_write8(dp, DP_ENC0_3034, 0x20);
	dp_write8(dp, DP_ENC0_3034 + 1, 0x00);
	dp_write8_mask(dp, DP_ENC0_303C + 1, 0x03, 0x77);

	/* MSA registers */
	dp_write16(dp, DP_ENC0_3010, mode->htotal);
	dp_write16(dp, DP_ENC0_3018, hsw + hbp);
	dp_write16(dp, DP_ENC0_3028, (hsw & 0x7fff) | hsp);
	dp_write16(dp, DP_ENC0_3020, mode->hdisplay);
	dp_write16(dp, DP_ENC0_3014, mode->vtotal);
	dp_write16(dp, DP_ENC0_301C, vsw + vbp);
	dp_write16(dp, DP_ENC0_302C, (vsw & 0x7fff) | vsp);
	dp_write16(dp, DP_ENC0_3024, mode->vdisplay);
	dp_write16(dp, DP_ENC0_3064, mode->hdisplay);

	dp_write16(dp, DP_ENC0_3154, mode->htotal);
	dp_write16(dp, DP_ENC0_3158, hfp);
	dp_write16(dp, DP_ENC0_315C, hsw);
	dp_write16(dp, DP_ENC0_3160, hbp + hsw);
	dp_write16(dp, DP_ENC0_3164, mode->hdisplay);
	dp_write16(dp, DP_ENC0_3168, mode->vtotal);
	dp_write16(dp, DP_ENC0_316C, vfp);
	dp_write16(dp, DP_ENC0_3170, vsw);
	dp_write16(dp, DP_ENC0_3174, vbp + vsw);
	dp_write16(dp, DP_ENC0_3178, mode->vdisplay);

	/* Select DP_INTF0 input (pattern generator off) */
	dp_write8_mask(dp, DP_ENC0_3038 + 1, 0, BIT(3));
	dp_write8_mask(dp, DP_ENC0_31B0, BIT(6), BIT(6));

	/* Program TU / SRAM read start / MT6897 encoder1 config (0xC111) */
	sram_rd_start = mode->hdisplay / (dp->link_lanes * 16);
	if (sram_rd_start > 8)
		sram_rd_start = 8;
	dp_write8_mask(dp, DP_ENC0_303C, sram_rd_start, 0x3f);
	dp_write8_mask(dp, DP_ENC0_303C + 1, BIT(7), BIT(7));
	dp_write8_mask(dp, DP_ENC1_3300 + 1, 0x02, 0x03);
	dp_write8_mask(dp, DP_ENC1_3364 + 1, 0x40, 0x70);
	dp_write16(dp, DP_ENC1_3368, 0xc111);

	/* SDP down-count init */
	sdp_dc_init = mode->clock ?
		div_u64((u64)sram_rd_start * dp->link_rate * 2700ULL * 8ULL,
			(u64)mode->clock * 4ULL) : 0x10;
	if (dp->link_lanes == 1)
		sdp_dc_init = max_t(u16, sdp_dc_init, 0x1a);
	else if (dp->link_lanes == 2)
		sdp_dc_init = max_t(u16, sdp_dc_init,
				    mode->vtotal <= 525 ? 0x14 : 0x10);
	else
		sdp_dc_init = max_t(u16, sdp_dc_init, 0x06);

	if (dp->link_lanes == 1) {
		sdp_dc_hblank = 0x20;
	} else if (dp->link_lanes == 2) {
		sdp_dc_hblank = mode->vtotal <= 525 ? 0x2c : 0x18;
	} else {
		if ((mode->clock / 1000) > (dp->link_rate * 27))
			sdp_dc_hblank = 0x08;
		else
			sdp_dc_hblank = mode->vtotal <= 525 ? 0x18 : 0x10;
	}

	dp_mask16(dp, DP_ENC0_3040, sdp_dc_init, 0x0fff);
	dp_mask16(dp, DP_ENC1_3364, sdp_dc_hblank, 0x0fff);

	dp->cur_hblank = mode->htotal - mode->hdisplay;
	dp->cur_pix_clk_khz = mode->clock;

	if (dp->audio_configured)
		dp_tx_audio_apply_locked(dp);
	else
		dp_tx_audio_mute(dp, true);

	/* Keep video muted until DP_INTF0 is streaming */
	dp_tx_video_mute(dp, true);

	mutex_unlock(&dp->lock);

	dp_tx_update_plugged(dp, dp_tx_sink_has_audio(dp));
	return 0;
}

void dpu_dp_edid_updated(struct dpu_dp *dp)
{
	bool active;

	mutex_lock(&dp->lock);
	active = dp->powered && dp->link_trained;
	mutex_unlock(&dp->lock);

	if (active)
		dp_tx_update_plugged(dp, dp_tx_sink_has_audio(dp));
}

void dpu_dp_unmute(struct dpu_dp *dp)
{
	mutex_lock(&dp->lock);
	if (dp->powered && dp->link_trained) {
		dp_tx_video_mute(dp, false);
		dev_info(dp->dev, "DP video unmuted\n");
	}
	mutex_unlock(&dp->lock);
}

void dpu_dp_disable(struct dpu_dp *dp)
{
	mutex_lock(&dp->lock);
	if (dp->powered) {
		dp_tx_audio_stop_locked(dp);
		dp_tx_video_mute(dp, true);
		dp_tx_set_idle_pattern(dp, true);
		dp->link_trained = false;
	}
	mutex_unlock(&dp->lock);

	dp_tx_update_plugged(dp, false);
}

bool dpu_dp_is_connected(struct dpu_dp *dp)
{
	bool conn;

	mutex_lock(&dp->lock);
	conn = dp->connected;
	mutex_unlock(&dp->lock);
	return conn;
}

enum drm_mode_status dpu_dp_mode_valid(struct dpu_dp *dp,
				       const struct drm_display_mode *mode)
{
	unsigned int max_lanes;
	u8 max_rate;
	u64 link_kbps, req_kbps;

	if (mode->hdisplay > 3840 || mode->vdisplay > 2160)
		return MODE_BAD;

	mutex_lock(&dp->lock);
	if (!dp->connected) {
		mutex_unlock(&dp->lock);
		return MODE_OK;
	}
	max_lanes = min_t(unsigned int, dp->typec_lanes ? dp->typec_lanes : 4,
			  drm_dp_max_lane_count(dp->rx_cap));
	max_rate = min_t(u8, dp->rx_cap[DP_MAX_LINK_RATE], DP_LINK_BW_8_1);
	mutex_unlock(&dp->lock);

	if (!max_lanes || !max_rate)
		return MODE_CLOCK_HIGH;

	/* 8bpc RGB = 24 bpp, with 3% margin for DP TU framing overhead */
	link_kbps = (u64)drm_dp_bw_code_to_link_rate(max_rate) *
		    max_lanes * 8ULL;
	req_kbps = (u64)mode->clock * 24ULL;
	if (req_kbps > link_kbps * 97ULL / 100ULL)
		return MODE_CLOCK_HIGH;

	return MODE_OK;
}

const struct drm_edid *dpu_dp_read_edid(struct dpu_dp *dp,
					struct drm_connector *connector)
{
	const struct drm_edid *edid;

	mutex_lock(&dp->lock);
	if (!dp->connected || !dp->powered) {
		mutex_unlock(&dp->lock);
		return NULL;
	}
	mutex_unlock(&dp->lock);

	edid = drm_edid_read_ddc(connector, &dp->aux.ddc);
	if (!edid)
		dev_warn(dp->dev, "failed to read EDID over DP AUX\n");
	return edid;
}

static void dp_hpd_work(struct work_struct *work)
{
	struct dpu_dp *dp = container_of(work, struct dpu_dp, hpd_work);
	bool want_conn, changed = false, disconnected = false;
	bool check_irq_hpd = false;

	mutex_lock(&dp->lock);
	want_conn = dp->dp_altmode_active && dp->hpd_high;
	if (dp->irq_hpd_pending) {
		check_irq_hpd = true;
		dp->irq_hpd_pending = false;
	}

	if (want_conn && !dp->connected) {
		if (dp_tx_power_on(dp) == 0) {
			/* Wake sink (D0) and probe DPCD over AUX */
			int ret;

			mutex_unlock(&dp->lock);
			drm_dp_dpcd_writeb(&dp->aux, DP_SET_POWER,
					   DP_SET_POWER_D0);
			mdelay(2);
			ret = drm_dp_read_dpcd_caps(&dp->aux, dp->rx_cap);
			mutex_lock(&dp->lock);
			if (ret < 0) {
				dev_warn(dp->dev,
					 "DP HPD high but DPCD read failed (%d, irq=0x%x phy=0x%x wait=%u), toggling aux_swap\n",
					 ret, dp->last_aux_irq, dp->last_aux_phy,
					 dp->last_aux_wait);
				dp->aux_swap = !dp->aux_swap;
				dp_tx_set_aux_swap(dp, dp->aux_swap);
				mutex_unlock(&dp->lock);
				drm_dp_dpcd_writeb(&dp->aux, DP_SET_POWER,
						   DP_SET_POWER_D0);
				mdelay(2);
				ret = drm_dp_read_dpcd_caps(&dp->aux,
							    dp->rx_cap);
				mutex_lock(&dp->lock);
			}
			if (ret >= 0) {
				dev_info(dp->dev,
					 "DP sink detected: DPCD rev %u.%u, max %u lanes @ %u Mbps (aux_swap=%d)\n",
					 dp->rx_cap[0] >> 4, dp->rx_cap[0] & 0xf,
					 drm_dp_max_lane_count(dp->rx_cap),
					 drm_dp_bw_code_to_link_rate(dp->rx_cap[1]) / 100,
					 dp->aux_swap);
				dp->connected = true;
				changed = true;
			} else {
				dev_err(dp->dev,
					"DP sink unresponsive on AUX: %d (irq=0x%x phy=0x%x wait=%u)\n",
					ret, dp->last_aux_irq, dp->last_aux_phy,
					dp->last_aux_wait);
				dp_tx_power_off(dp);
			}
		}
	} else if (!want_conn && (dp->connected || dp->powered)) {
		dev_info(dp->dev, "DP sink disconnected\n");
		dp->connected = false;
		dp_tx_power_off(dp);
		disconnected = true;
		changed = true;
	}
	mutex_unlock(&dp->lock);

	if (disconnected)
		dp_tx_update_plugged(dp, false);

	if (check_irq_hpd && dp->connected && dp->powered) {
		u8 status[DP_LINK_STATUS_SIZE];

		if (drm_dp_dpcd_read_link_status(&dp->aux, status) >= 0) {
			if (dp->link_trained &&
			    !drm_dp_channel_eq_ok(status, dp->link_lanes)) {
				dev_info(dp->dev, "IRQ_HPD: link lost, triggering hotplug\n");
				changed = true;
			}
		}
	}

	if (changed && dp->dpu && dp->dpu->drm.registered)
		drm_kms_helper_hotplug_event(&dp->dpu->drm);
}

static void uds_update_bits(struct dpu_dp *dp, u32 mask, u32 val)
{
	u32 tmp;

	if (!dp->uds_reg)
		return;
	tmp = readl(dp->uds_reg);
	writel((tmp & ~mask) | (val & mask), dp->uds_reg);
}

static int dp_typec_switch_set(struct typec_switch_dev *sw,
			       enum typec_orientation orientation)
{
	struct dpu_dp *dp = typec_switch_get_drvdata(sw);

	mutex_lock(&dp->lock);
	dp->orientation = orientation;

	switch (orientation) {
	case TYPEC_ORIENTATION_NORMAL:
		uds_update_bits(dp, UDS_V2_ORIENTATION_FLIP, 0);
		dp->safe_mode = false;
		dp->aux_swap = true;
		if (dp->powered)
			dp_tx_set_aux_swap(dp, true);
		break;
	case TYPEC_ORIENTATION_REVERSE:
		uds_update_bits(dp, UDS_V2_ORIENTATION_FLIP,
				UDS_V2_ORIENTATION_FLIP);
		dp->safe_mode = false;
		dp->aux_swap = false;
		if (dp->powered)
			dp_tx_set_aux_swap(dp, false);
		break;
	case TYPEC_ORIENTATION_NONE:
	default:
		uds_update_bits(dp, UDS_V2_DP_4LANE, 0);
		dp->safe_mode = false;
		dp->dp_altmode_active = false;
		dp->hpd_high = false;
		dp->typec_lanes = 0;
		schedule_work(&dp->hpd_work);
		break;
	}

	dp_ps5170_update(dp);

	dev_info(dp->dev, "Type-C orientation=%d aux_swap=%d\n",
		 orientation, dp->aux_swap);
	mutex_unlock(&dp->lock);
	return 0;
}

static int dp_typec_mux_set(struct typec_mux_dev *mux,
			    struct typec_mux_state *state)
{
	struct dpu_dp *dp = typec_mux_get_drvdata(mux);
	struct typec_displayport_data *data = state->data;

	mutex_lock(&dp->lock);

	if (state->mode == TYPEC_STATE_SAFE ||
	    state->mode == TYPEC_STATE_USB ||
	    !state->alt || state->alt->svid != USB_TYPEC_DP_SID || !data) {
		uds_update_bits(dp, UDS_V2_DP_4LANE, 0);
		dp->safe_mode = (state->mode == TYPEC_STATE_SAFE);
		dp->dp_altmode_active = false;
		dp->hpd_high = false;
		dp->typec_lanes = 0;
		dp_ps5170_update(dp);
		schedule_work(&dp->hpd_work);
		mutex_unlock(&dp->lock);
		return 0;
	}

	dp->safe_mode = false;
	switch (state->mode) {
	case TYPEC_DP_STATE_C:
	case TYPEC_DP_STATE_E:
		dp->typec_lanes = 4;
		uds_update_bits(dp, UDS_V2_DP_4LANE, UDS_V2_DP_4LANE);
		break;
	case TYPEC_DP_STATE_D:
	case TYPEC_DP_STATE_F:
		dp->typec_lanes = 2;
		uds_update_bits(dp, UDS_V2_DP_4LANE, 0);
		break;
	default:
		break;
	}

	dp->dp_altmode_active = (dp->typec_lanes != 0);
	dp->hpd_high = !!(data->status & DP_STATUS_HPD_STATE);
	if (data->status & DP_STATUS_IRQ_HPD)
		dp->irq_hpd_pending = true;

	dp_ps5170_update(dp);

	dev_info(dp->dev, "DP Alt Mode: mode=%lu conf=0x%x status=0x%x lanes=%u hpd=%d\n",
		 state->mode, data->conf, data->status, dp->typec_lanes, dp->hpd_high);

	schedule_work(&dp->hpd_work);
	mutex_unlock(&dp->lock);
	return 0;
}

void dpu_dp_attach_dpu(struct dpu_dp *dp, struct dpu *dpu)
{
	dp->dpu = dpu;
	dp->aux.drm_dev = &dpu->drm;
	if (!dp->aux_registered) {
		if (drm_dp_aux_register(&dp->aux) == 0)
			dp->aux_registered = true;
	}
}

struct dpu_dp *dpu_dp_find_by_of_node(struct device_node *np)
{
	struct platform_device *pdev;
	struct dpu_dp *dp;

	pdev = of_find_device_by_node(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	dp = platform_get_drvdata(pdev);
	put_device(&pdev->dev);
	if (!dp)
		return ERR_PTR(-EPROBE_DEFER);

	return dp;
}

static int dpu_dp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct typec_switch_desc sw_desc = {};
	struct typec_mux_desc mux_desc = {};
	struct hdmi_codec_pdata codec_data = {
		.ops = &dpu_dp_audio_ops,
		.max_i2s_channels = 8,
		.i2s = 1,
		.no_i2s_capture = 1,
		.no_capture_mute = 1,
	};
	struct resource *uds_res;
	struct device_node *i2c_np;
	struct dpu_dp *dp;
	int ret;

	dp = devm_kzalloc(dev, sizeof(*dp), GFP_KERNEL);
	if (!dp)
		return -ENOMEM;

	dp->dev = dev;
	dp->audio_muted = true;
	mutex_init(&dp->lock);
	mutex_init(&dp->aux_lock);
	mutex_init(&dp->audio_cb_lock);
	INIT_WORK(&dp->hpd_work, dp_hpd_work);

	dp->regs = devm_platform_ioremap_resource_byname(pdev, "dp-tx");
	if (IS_ERR(dp->regs))
		return PTR_ERR(dp->regs);

	/*
	 * usb-dp-selector@10005600 sits inside the pinctrl@10005000 page, so
	 * map it without requesting the region exclusively.
	 */
	uds_res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
					       "usb-dp-selector");
	if (!uds_res)
		return dev_err_probe(dev, -ENODEV, "missing usb-dp-selector reg\n");
	dp->uds_reg = devm_ioremap(dev, uds_res->start, resource_size(uds_res));
	if (!dp->uds_reg)
		return -ENOMEM;

	ret = dp_voter_parse(dev, "mediatek,vs-voter", &dp->vs2_voter);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse vs-voter\n");

	ret = dp_voter_parse(dev, "mediatek,ps5170-vs-voter", &dp->ps5170_voter);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse ps5170 vs-voter\n");

	dp->ps5170_en_gpio = devm_gpiod_get_optional(dev, "ps5170-enable",
						     GPIOD_OUT_LOW);
	if (IS_ERR(dp->ps5170_en_gpio))
		return dev_err_probe(dev, PTR_ERR(dp->ps5170_en_gpio),
				     "failed to get ps5170 enable gpio\n");

	i2c_np = of_parse_phandle(dev->of_node, "mediatek,ps5170-i2c", 0);
	if (i2c_np) {
		dp->ps5170_adap = of_get_i2c_adapter_by_node(i2c_np);
		of_node_put(i2c_np);
		if (!dp->ps5170_adap)
			return dev_err_probe(dev, -EPROBE_DEFER,
					     "waiting for ps5170 i2c adapter\n");
	}

	if (of_property_read_u32_array(dev->of_node, "dptx,phy-params",
				       dp->phy_params,
				       ARRAY_SIZE(dp->phy_params)) == 0)
		dp->has_dt_phy_params = true;

	dp->aux.name = "mt6897-dp-aux";
	dp->aux.dev = dev;
	dp->aux.transfer = dp_aux_transfer;
	drm_dp_aux_init(&dp->aux);

	pm_runtime_enable(dev);

	sw_desc.fwnode = dev_fwnode(dev);
	sw_desc.drvdata = dp;
	sw_desc.set = dp_typec_switch_set;
	dp->sw = typec_switch_register(dev, &sw_desc);
	if (IS_ERR(dp->sw)) {
		ret = dev_err_probe(dev, PTR_ERR(dp->sw),
				    "failed to register typec switch\n");
		goto err_pm;
	}

	mux_desc.fwnode = dev_fwnode(dev);
	mux_desc.drvdata = dp;
	mux_desc.set = dp_typec_mux_set;
	dp->mux = typec_mux_register(dev, &mux_desc);
	if (IS_ERR(dp->mux)) {
		ret = dev_err_probe(dev, PTR_ERR(dp->mux),
				    "failed to register typec mux\n");
		goto err_sw;
	}

	codec_data.data = dp;
	dp->audio_pdev = platform_device_register_data(dev,
						       HDMI_CODEC_DRV_NAME,
						       PLATFORM_DEVID_AUTO,
						       &codec_data,
						       sizeof(codec_data));
	if (IS_ERR(dp->audio_pdev)) {
		ret = dev_err_probe(dev, PTR_ERR(dp->audio_pdev),
				    "failed to register hdmi-audio-codec\n");
		goto err_mux;
	}

	platform_set_drvdata(pdev, dp);
	dev_info(dev, "MT6897 DP TX ready\n");
	return 0;

err_mux:
	typec_mux_unregister(dp->mux);
err_sw:
	typec_switch_unregister(dp->sw);
err_pm:
	pm_runtime_disable(dev);
	if (dp->ps5170_adap)
		i2c_put_adapter(dp->ps5170_adap);
	return ret;
}

static void dpu_dp_remove(struct platform_device *pdev)
{
	struct dpu_dp *dp = platform_get_drvdata(pdev);

	typec_mux_unregister(dp->mux);
	typec_switch_unregister(dp->sw);
	cancel_work_sync(&dp->hpd_work);
	dp_tx_update_plugged(dp, false);
	platform_device_unregister(dp->audio_pdev);

	mutex_lock(&dp->lock);
	dp_tx_power_off(dp);
	dp_ps5170_power_off(dp);
	mutex_unlock(&dp->lock);

	pm_runtime_disable(dp->dev);
	if (dp->aux_registered)
		drm_dp_aux_unregister(&dp->aux);
	if (dp->ps5170_adap)
		i2c_put_adapter(dp->ps5170_adap);
}

static int dpu_dp_suspend(struct device *dev)
{
	struct dpu_dp *dp = dev_get_drvdata(dev);

	mutex_lock(&dp->lock);
	if (!dp->powered)
		dp_ps5170_power_off(dp);
	mutex_unlock(&dp->lock);
	return 0;
}

static int dpu_dp_resume(struct device *dev)
{
	struct dpu_dp *dp = dev_get_drvdata(dev);

	mutex_lock(&dp->lock);
	if (dp->orientation == TYPEC_ORIENTATION_REVERSE)
		uds_update_bits(dp, UDS_V2_ORIENTATION_FLIP,
				UDS_V2_ORIENTATION_FLIP);
	else if (dp->orientation == TYPEC_ORIENTATION_NORMAL)
		uds_update_bits(dp, UDS_V2_ORIENTATION_FLIP, 0);

	uds_update_bits(dp, UDS_V2_DP_4LANE,
			(dp->dp_altmode_active && dp->typec_lanes == 4) ?
			UDS_V2_DP_4LANE : 0);
	dp_ps5170_update(dp);
	mutex_unlock(&dp->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(dpu_dp_pm_ops, dpu_dp_suspend, dpu_dp_resume);

static const struct of_device_id dpu_dp_of_match[] = {
	{ .compatible = "mediatek,mt6897-dp-tx" },
	{ }
};
MODULE_DEVICE_TABLE(of, dpu_dp_of_match);

struct platform_driver dpu_dp_platform_driver = {
	.probe = dpu_dp_probe,
	.remove = dpu_dp_remove,
	.driver = {
		.name = "mediatek-dpu-dp",
		.pm = pm_sleep_ptr(&dpu_dp_pm_ops),
		.of_match_table = dpu_dp_of_match,
	},
};
