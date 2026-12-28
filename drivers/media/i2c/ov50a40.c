// SPDX-License-Identifier: GPL-2.0
/*
 * OmniVision OV50A40 image sensor driver
 *
 * Register tables are the Motorola Edge 40 Pro (rtwo) stock module settings
 * for its main camera. Driver structure follows ov50e40.c.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

/*
 * The MIPI PLL makes 1924 Msymbol/s per trio from the 24 MHz MCLK, a
 * 962 MHz C-PHY link frequency. Three trios carry 16 bits per 7 symbols
 * each: 1319 Mpixel/s of 10 bits.
 */
#define OV50A40_LINK_FREQ_962MHZ	(962 * HZ_PER_MHZ)
#define OV50A40_PIXEL_RATE		(OV50A40_LINK_FREQ_962MHZ * 2 * \
					 OV50A40_TRIOS * 16 / 7 / 10)
#define OV50A40_MCLK_FREQ_24MHZ	(24 * HZ_PER_MHZ)
#define OV50A40_TRIOS			3

#define OV50A40_REG_CHIP_ID		CCI_REG16(0x300b)
#define OV50A40_CHIP_ID			0x5041

#define OV50A40_REG_SOFTWARE_RESET	CCI_REG8(0x0103)

#define OV50A40_REG_MODE_SELECT		CCI_REG8(0x0100)
#define OV50A40_MODE_STREAMING		BIT(0)

#define OV50A40_REG_EXPOSURE		CCI_REG24(0x3500)
#define OV50A40_EXPOSURE_MIN		4
#define OV50A40_EXPOSURE_STEP		1
#define OV50A40_EXPOSURE_MARGIN		32

/*
 * Analogue gain, 1/256 steps from 0x0100 = 1x. Stock lets this mode go to
 * 255x; the driver stops at 64x.
 */
#define OV50A40_REG_AGAIN		CCI_REG16(0x3508)
#define OV50A40_AGAIN_MIN		0x0100
#define OV50A40_AGAIN_MAX		0x4000
#define OV50A40_AGAIN_STEP		1
#define OV50A40_AGAIN_DEFAULT		0x0100

#define OV50A40_REG_VTS			CCI_REG16(0x380e)
#define OV50A40_VTS_MAX			0x7fff

#define to_ov50a40(_sd)			container_of(_sd, struct ov50a40, sd)

static const s64 ov50a40_link_freq_menu[] = {
	OV50A40_LINK_FREQ_962MHZ,
};

struct ov50a40_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct ov50a40_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	u32 exposure;

	const struct ov50a40_reg_list reg_list;
};

/* Stock power-up order */
static const char * const ov50a40_supply_names[] = {
	"avdd",		/* Analog power */
	"dvdd",		/* Digital core power */
	"dovdd",	/* Digital I/O power */
};

#define OV50A40_NUM_SUPPLIES	ARRAY_SIZE(ov50a40_supply_names)

struct ov50a40 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[OV50A40_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct ov50a40_mode *mode;
};

/* Global init, after the software reset */
static const struct cci_reg_sequence ov50a40_init[] = {
	{ CCI_REG8(0x0102), 0x01 },
	{ CCI_REG8(0x0304), 0x01 },
	{ CCI_REG8(0x0305), 0xe1 },
	{ CCI_REG8(0x0306), 0x03 },
	{ CCI_REG8(0x0307), 0x00 },
	{ CCI_REG8(0x0324), 0x01 },
	{ CCI_REG8(0x0325), 0xf4 },
	{ CCI_REG8(0x0326), 0xd9 },
	{ CCI_REG8(0x0327), 0x0b },
	{ CCI_REG8(0x032c), 0x01 },
	{ CCI_REG8(0x032e), 0x01 },
	{ CCI_REG8(0x300d), 0x11 },
	{ CCI_REG8(0x300e), 0x11 },
	{ CCI_REG8(0x3012), 0x31 },
	{ CCI_REG8(0x3025), 0x03 },
	{ CCI_REG8(0x3027), 0x2c },
	{ CCI_REG8(0x3107), 0x85 },
	{ CCI_REG8(0x3201), 0x10 },
	{ CCI_REG8(0x3202), 0x20 },
	{ CCI_REG8(0x3203), 0x30 },
	{ CCI_REG8(0x3400), 0x04 },
	{ CCI_REG8(0x340e), 0x40 },
	{ CCI_REG8(0x3421), 0x01 },
	{ CCI_REG8(0x3424), 0x40 },
	{ CCI_REG8(0x3425), 0x00 },
	{ CCI_REG8(0x3426), 0x00 },
	{ CCI_REG8(0x3427), 0x00 },
	{ CCI_REG8(0x3428), 0x04 },
	{ CCI_REG8(0x342a), 0x01 },
	{ CCI_REG8(0x342b), 0x14 },
	{ CCI_REG8(0x3504), 0x4c },
	{ CCI_REG8(0x3506), 0x58 },
	{ CCI_REG8(0x3508), 0x01 },
	{ CCI_REG8(0x3509), 0x00 },
	{ CCI_REG8(0x350d), 0x01 },
	{ CCI_REG8(0x350e), 0x00 },
	{ CCI_REG8(0x350f), 0x00 },
	{ CCI_REG8(0x3544), 0x4c },
	{ CCI_REG8(0x3546), 0x58 },
	{ CCI_REG8(0x354d), 0x01 },
	{ CCI_REG8(0x354e), 0x00 },
	{ CCI_REG8(0x354f), 0x00 },
	{ CCI_REG8(0x3584), 0x4c },
	{ CCI_REG8(0x3586), 0x58 },
	{ CCI_REG8(0x358d), 0x01 },
	{ CCI_REG8(0x358e), 0x00 },
	{ CCI_REG8(0x358f), 0x00 },
	{ CCI_REG8(0x3600), 0x3f },
	{ CCI_REG8(0x3601), 0xff },
	{ CCI_REG8(0x3602), 0xff },
	{ CCI_REG8(0x3603), 0x3f },
	{ CCI_REG8(0x3604), 0x3f },
	{ CCI_REG8(0x3605), 0x3f },
	{ CCI_REG8(0x3606), 0x08 },
	{ CCI_REG8(0x3607), 0x8f },
	{ CCI_REG8(0x3608), 0xf0 },
	{ CCI_REG8(0x3609), 0x46 },
	{ CCI_REG8(0x360a), 0x3f },
	{ CCI_REG8(0x360c), 0x1f },
	{ CCI_REG8(0x360d), 0xf9 },
	{ CCI_REG8(0x3614), 0x0c },
	{ CCI_REG8(0x3615), 0x87 },
	{ CCI_REG8(0x3616), 0x88 },
	{ CCI_REG8(0x3619), 0x11 },
	{ CCI_REG8(0x361a), 0xd3 },
	{ CCI_REG8(0x361b), 0x31 },
	{ CCI_REG8(0x361c), 0xa1 },
	{ CCI_REG8(0x361d), 0x0c },
	{ CCI_REG8(0x361e), 0x10 },
	{ CCI_REG8(0x361f), 0x81 },
	{ CCI_REG8(0x3622), 0xb9 },
	{ CCI_REG8(0x3625), 0x50 },
	{ CCI_REG8(0x3628), 0x81 },
	{ CCI_REG8(0x362a), 0x8f },
	{ CCI_REG8(0x3630), 0x86 },
	{ CCI_REG8(0x3642), 0x17 },
	{ CCI_REG8(0x3643), 0x01 },
	{ CCI_REG8(0x3645), 0x0c },
	{ CCI_REG8(0x3647), 0x8a },
	{ CCI_REG8(0x3648), 0x1d },
	{ CCI_REG8(0x364d), 0x10 },
	{ CCI_REG8(0x3684), 0x00 },
	{ CCI_REG8(0x3688), 0x00 },
	{ CCI_REG8(0x368a), 0x3e },
	{ CCI_REG8(0x3694), 0x6f },
	{ CCI_REG8(0x3696), 0x41 },
	{ CCI_REG8(0x3700), 0x1a },
	{ CCI_REG8(0x3701), 0x13 },
	{ CCI_REG8(0x3702), 0x2c },
	{ CCI_REG8(0x3703), 0x31 },
	{ CCI_REG8(0x3704), 0x03 },
	{ CCI_REG8(0x3706), 0x28 },
	{ CCI_REG8(0x3707), 0x04 },
	{ CCI_REG8(0x3708), 0x25 },
	{ CCI_REG8(0x3709), 0x70 },
	{ CCI_REG8(0x370b), 0x58 },
	{ CCI_REG8(0x3711), 0x00 },
	{ CCI_REG8(0x3712), 0x51 },
	{ CCI_REG8(0x3714), 0x74 },
	{ CCI_REG8(0x3716), 0x40 },
	{ CCI_REG8(0x3717), 0x82 },
	{ CCI_REG8(0x371d), 0x01 },
	{ CCI_REG8(0x371f), 0x01 },
	{ CCI_REG8(0x3721), 0x01 },
	{ CCI_REG8(0x3724), 0x18 },
	{ CCI_REG8(0x3729), 0x80 },
	{ CCI_REG8(0x3732), 0x07 },
	{ CCI_REG8(0x3734), 0x25 },
	{ CCI_REG8(0x373e), 0x12 },
	{ CCI_REG8(0x3743), 0xc6 },
	{ CCI_REG8(0x3744), 0x24 },
	{ CCI_REG8(0x374b), 0x01 },
	{ CCI_REG8(0x374c), 0x08 },
	{ CCI_REG8(0x374d), 0x01 },
	{ CCI_REG8(0x374e), 0x01 },
	{ CCI_REG8(0x3763), 0x30 },
	{ CCI_REG8(0x3764), 0x00 },
	{ CCI_REG8(0x3767), 0x28 },
	{ CCI_REG8(0x376c), 0x30 },
	{ CCI_REG8(0x3770), 0x04 },
	{ CCI_REG8(0x3772), 0xba },
	{ CCI_REG8(0x3780), 0x4f },
	{ CCI_REG8(0x3791), 0x1e },
	{ CCI_REG8(0x3797), 0x3b },
	{ CCI_REG8(0x379f), 0x21 },
	{ CCI_REG8(0x37a0), 0xa0 },
	{ CCI_REG8(0x37af), 0x00 },
	{ CCI_REG8(0x37b3), 0x01 },
	{ CCI_REG8(0x37b4), 0x08 },
	{ CCI_REG8(0x37b5), 0x01 },
	{ CCI_REG8(0x37b6), 0x01 },
	{ CCI_REG8(0x37b7), 0x02 },
	{ CCI_REG8(0x37b8), 0x0c },
	{ CCI_REG8(0x37be), 0x12 },
	{ CCI_REG8(0x37ca), 0x00 },
	{ CCI_REG8(0x37cb), 0x0a },
	{ CCI_REG8(0x37cd), 0x04 },
	{ CCI_REG8(0x37d0), 0x00 },
	{ CCI_REG8(0x37d1), 0x20 },
	{ CCI_REG8(0x37d2), 0x88 },
	{ CCI_REG8(0x37d4), 0x00 },
	{ CCI_REG8(0x37db), 0x0e },
	{ CCI_REG8(0x37dc), 0x18 },
	{ CCI_REG8(0x37e4), 0x76 },
	{ CCI_REG8(0x37e9), 0x01 },
	{ CCI_REG8(0x37eb), 0x0a },
	{ CCI_REG8(0x37ec), 0x01 },
	{ CCI_REG8(0x37ee), 0x2d },
	{ CCI_REG8(0x37f0), 0x00 },
	{ CCI_REG8(0x37f1), 0xe0 },
	{ CCI_REG8(0x37f8), 0x2d },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x00 },
	{ CCI_REG8(0x3803), 0x00 },
	{ CCI_REG8(0x3804), 0x20 },
	{ CCI_REG8(0x3805), 0x1f },
	{ CCI_REG8(0x3806), 0x18 },
	{ CCI_REG8(0x3807), 0x1f },
	{ CCI_REG8(0x3808), 0x20 },
	{ CCI_REG8(0x3809), 0x00 },
	{ CCI_REG8(0x380a), 0x18 },
	{ CCI_REG8(0x380b), 0x00 },
	{ CCI_REG8(0x380c), 0x01 },
	{ CCI_REG8(0x380d), 0x86 },
	{ CCI_REG8(0x380e), 0x19 },
	{ CCI_REG8(0x380f), 0x0c },
	{ CCI_REG8(0x3810), 0x00 },
	{ CCI_REG8(0x3811), 0x0f },
	{ CCI_REG8(0x3812), 0x00 },
	{ CCI_REG8(0x3813), 0x10 },
	{ CCI_REG8(0x3814), 0x11 },
	{ CCI_REG8(0x3815), 0x11 },
	{ CCI_REG8(0x3820), 0x40 },
	{ CCI_REG8(0x3821), 0x04 },
	{ CCI_REG8(0x3822), 0x00 },
	{ CCI_REG8(0x3823), 0x04 },
	{ CCI_REG8(0x3828), 0x14 },
	{ CCI_REG8(0x382a), 0x80 },
	{ CCI_REG8(0x382e), 0x49 },
	{ CCI_REG8(0x3830), 0x1b },
	{ CCI_REG8(0x3831), 0x00 },
	{ CCI_REG8(0x3837), 0x1c },
	{ CCI_REG8(0x383c), 0x00 },
	{ CCI_REG8(0x383f), 0x08 },
	{ CCI_REG8(0x384c), 0x01 },
	{ CCI_REG8(0x384d), 0x86 },
	{ CCI_REG8(0x3858), 0x00 },
	{ CCI_REG8(0x386d), 0x7c },
	{ CCI_REG8(0x3888), 0x00 },
	{ CCI_REG8(0x3889), 0x10 },
	{ CCI_REG8(0x388a), 0x00 },
	{ CCI_REG8(0x388b), 0x10 },
	{ CCI_REG8(0x388c), 0x20 },
	{ CCI_REG8(0x388d), 0x00 },
	{ CCI_REG8(0x388e), 0x18 },
	{ CCI_REG8(0x388f), 0x00 },
	{ CCI_REG8(0x3894), 0x00 },
	{ CCI_REG8(0x3896), 0x00 },
	{ CCI_REG8(0x3900), 0x40 },
	{ CCI_REG8(0x3901), 0x00 },
	{ CCI_REG8(0x3902), 0x00 },
	{ CCI_REG8(0x3903), 0x01 },
	{ CCI_REG8(0x3904), 0xf7 },
	{ CCI_REG8(0x3905), 0xc5 },
	{ CCI_REG8(0x3907), 0x0c },
	{ CCI_REG8(0x390a), 0x11 },
	{ CCI_REG8(0x3917), 0x03 },
	{ CCI_REG8(0x391c), 0xfe },
	{ CCI_REG8(0x391d), 0xb4 },
	{ CCI_REG8(0x3929), 0x1e },
	{ CCI_REG8(0x392b), 0x31 },
	{ CCI_REG8(0x392c), 0x52 },
	{ CCI_REG8(0x394e), 0x0f },
	{ CCI_REG8(0x394f), 0x0f },
	{ CCI_REG8(0x3952), 0x01 },
	{ CCI_REG8(0x395f), 0x02 },
	{ CCI_REG8(0x3963), 0x02 },
	{ CCI_REG8(0x3991), 0x04 },
	{ CCI_REG8(0x3992), 0x01 },
	{ CCI_REG8(0x3994), 0x08 },
	{ CCI_REG8(0x399d), 0x04 },
	{ CCI_REG8(0x399e), 0x01 },
	{ CCI_REG8(0x39a0), 0x08 },
	{ CCI_REG8(0x39ad), 0x02 },
	{ CCI_REG8(0x39bc), 0x03 },
	{ CCI_REG8(0x39c0), 0x03 },
	{ CCI_REG8(0x39c4), 0x03 },
	{ CCI_REG8(0x39c8), 0x03 },
	{ CCI_REG8(0x39cc), 0x03 },
	{ CCI_REG8(0x39d0), 0x03 },
	{ CCI_REG8(0x39d4), 0x03 },
	{ CCI_REG8(0x39d8), 0x03 },
	{ CCI_REG8(0x39e0), 0x00 },
	{ CCI_REG8(0x39f5), 0x10 },
	{ CCI_REG8(0x39f6), 0x15 },
	{ CCI_REG8(0x39f7), 0x10 },
	{ CCI_REG8(0x39f8), 0x15 },
	{ CCI_REG8(0x39fb), 0x19 },
	{ CCI_REG8(0x39fc), 0x19 },
	{ CCI_REG8(0x39fd), 0x19 },
	{ CCI_REG8(0x39fe), 0x19 },
	{ CCI_REG8(0x3a14), 0x00 },
	{ CCI_REG8(0x3a15), 0x00 },
	{ CCI_REG8(0x3a16), 0x00 },
	{ CCI_REG8(0x3a1d), 0x19 },
	{ CCI_REG8(0x3a1e), 0x19 },
	{ CCI_REG8(0x3a21), 0x19 },
	{ CCI_REG8(0x3a22), 0x19 },
	{ CCI_REG8(0x3a2a), 0x01 },
	{ CCI_REG8(0x3a2b), 0x01 },
	{ CCI_REG8(0x3a2d), 0x01 },
	{ CCI_REG8(0x3a2e), 0x01 },
	{ CCI_REG8(0x3a2f), 0x01 },
	{ CCI_REG8(0x3a30), 0x01 },
	{ CCI_REG8(0x3a31), 0x01 },
	{ CCI_REG8(0x3a32), 0x01 },
	{ CCI_REG8(0x3a33), 0x04 },
	{ CCI_REG8(0x3a34), 0x01 },
	{ CCI_REG8(0x3a35), 0x01 },
	{ CCI_REG8(0x3a36), 0x01 },
	{ CCI_REG8(0x3a37), 0x01 },
	{ CCI_REG8(0x3a3f), 0x01 },
	{ CCI_REG8(0x3a40), 0x01 },
	{ CCI_REG8(0x3a41), 0x01 },
	{ CCI_REG8(0x3a42), 0x01 },
	{ CCI_REG8(0x3a43), 0x01 },
	{ CCI_REG8(0x3a44), 0x01 },
	{ CCI_REG8(0x3a45), 0x01 },
	{ CCI_REG8(0x3a46), 0x01 },
	{ CCI_REG8(0x3a48), 0x01 },
	{ CCI_REG8(0x3a49), 0x01 },
	{ CCI_REG8(0x3a4a), 0x01 },
	{ CCI_REG8(0x3a4b), 0x01 },
	{ CCI_REG8(0x3a5b), 0x02 },
	{ CCI_REG8(0x3a5e), 0x3a },
	{ CCI_REG8(0x3a69), 0x00 },
	{ CCI_REG8(0x3a6c), 0x08 },
	{ CCI_REG8(0x3a6d), 0x18 },
	{ CCI_REG8(0x3a6f), 0x0c },
	{ CCI_REG8(0x3a8c), 0xff },
	{ CCI_REG8(0x3a99), 0x3f },
	{ CCI_REG8(0x3ab1), 0x43 },
	{ CCI_REG8(0x3ab4), 0x00 },
	{ CCI_REG8(0x3ab5), 0x00 },
	{ CCI_REG8(0x3ab6), 0x19 },
	{ CCI_REG8(0x3ab7), 0x19 },
	{ CCI_REG8(0x3ab8), 0x19 },
	{ CCI_REG8(0x3ab9), 0x19 },
	{ CCI_REG8(0x3b1e), 0x30 },
	{ CCI_REG8(0x3b27), 0x1f },
	{ CCI_REG8(0x3b28), 0x1f },
	{ CCI_REG8(0x3b2b), 0x00 },
	{ CCI_REG8(0x3b3c), 0x70 },
	{ CCI_REG8(0x3b3d), 0x70 },
	{ CCI_REG8(0x3b56), 0x06 },
	{ CCI_REG8(0x3b57), 0x06 },
	{ CCI_REG8(0x3b58), 0x06 },
	{ CCI_REG8(0x3b59), 0x06 },
	{ CCI_REG8(0x3b5a), 0x13 },
	{ CCI_REG8(0x3b5b), 0x13 },
	{ CCI_REG8(0x3b5c), 0x13 },
	{ CCI_REG8(0x3b5d), 0x13 },
	{ CCI_REG8(0x3b82), 0x13 },
	{ CCI_REG8(0x3b96), 0xff },
	{ CCI_REG8(0x3b97), 0xcf },
	{ CCI_REG8(0x3ba0), 0x07 },
	{ CCI_REG8(0x3ba1), 0x06 },
	{ CCI_REG8(0x3ba2), 0x11 },
	{ CCI_REG8(0x3ba3), 0x0f },
	{ CCI_REG8(0x3ba4), 0x77 },
	{ CCI_REG8(0x3ba5), 0x77 },
	{ CCI_REG8(0x3ba6), 0x77 },
	{ CCI_REG8(0x3ba7), 0x77 },
	{ CCI_REG8(0x3baa), 0x1e },
	{ CCI_REG8(0x3bab), 0x16 },
	{ CCI_REG8(0x3bba), 0x62 },
	{ CCI_REG8(0x3bc8), 0x16 },
	{ CCI_REG8(0x3bc9), 0x03 },
	{ CCI_REG8(0x3bcb), 0x91 },
	{ CCI_REG8(0x3bcc), 0x04 },
	{ CCI_REG8(0x3bce), 0x04 },
	{ CCI_REG8(0x3bd0), 0x24 },
	{ CCI_REG8(0x3bd1), 0x04 },
	{ CCI_REG8(0x3bd3), 0x04 },
	{ CCI_REG8(0x3bd8), 0x04 },
	{ CCI_REG8(0x3bda), 0x03 },
	{ CCI_REG8(0x3be5), 0x44 },
	{ CCI_REG8(0x3bf8), 0x0a },
	{ CCI_REG8(0x3d85), 0x0f },
	{ CCI_REG8(0x3d8c), 0x9b },
	{ CCI_REG8(0x3d8d), 0xa0 },
	{ CCI_REG8(0x3daa), 0x90 },
	{ CCI_REG8(0x3dab), 0x10 },
	{ CCI_REG8(0x3dac), 0x99 },
	{ CCI_REG8(0x3dad), 0x90 },
	{ CCI_REG8(0x3dae), 0x9b },
	{ CCI_REG8(0x3daf), 0x27 },
	{ CCI_REG8(0x4008), 0x00 },
	{ CCI_REG8(0x4009), 0x02 },
	{ CCI_REG8(0x4010), 0xe8 },
	{ CCI_REG8(0x4011), 0x01 },
	{ CCI_REG8(0x4012), 0xfc },
	{ CCI_REG8(0x4015), 0x00 },
	{ CCI_REG8(0x4016), 0x1f },
	{ CCI_REG8(0x4017), 0x00 },
	{ CCI_REG8(0x4018), 0x0f },
	{ CCI_REG8(0x401a), 0x40 },
	{ CCI_REG8(0x401b), 0x04 },
	{ CCI_REG8(0x401e), 0x01 },
	{ CCI_REG8(0x401f), 0x08 },
	{ CCI_REG8(0x4020), 0x04 },
	{ CCI_REG8(0x4021), 0x00 },
	{ CCI_REG8(0x4022), 0x04 },
	{ CCI_REG8(0x4023), 0x00 },
	{ CCI_REG8(0x4024), 0x04 },
	{ CCI_REG8(0x4025), 0x00 },
	{ CCI_REG8(0x4026), 0x04 },
	{ CCI_REG8(0x4027), 0x00 },
	{ CCI_REG8(0x4030), 0x00 },
	{ CCI_REG8(0x4031), 0x00 },
	{ CCI_REG8(0x4032), 0x00 },
	{ CCI_REG8(0x4033), 0x00 },
	{ CCI_REG8(0x4034), 0x00 },
	{ CCI_REG8(0x4035), 0x00 },
	{ CCI_REG8(0x4036), 0x00 },
	{ CCI_REG8(0x4037), 0x00 },
	{ CCI_REG8(0x4038), 0x00 },
	{ CCI_REG8(0x4039), 0x00 },
	{ CCI_REG8(0x403a), 0x00 },
	{ CCI_REG8(0x403b), 0x00 },
	{ CCI_REG8(0x403c), 0x00 },
	{ CCI_REG8(0x403d), 0x00 },
	{ CCI_REG8(0x403e), 0x00 },
	{ CCI_REG8(0x403f), 0x00 },
	{ CCI_REG8(0x4040), 0x00 },
	{ CCI_REG8(0x4041), 0x18 },
	{ CCI_REG8(0x4042), 0x00 },
	{ CCI_REG8(0x4043), 0x18 },
	{ CCI_REG8(0x4044), 0x00 },
	{ CCI_REG8(0x4045), 0x18 },
	{ CCI_REG8(0x4046), 0x00 },
	{ CCI_REG8(0x4047), 0x18 },
	{ CCI_REG8(0x4058), 0x01 },
	{ CCI_REG8(0x4059), 0x00 },
	{ CCI_REG8(0x405a), 0x3f },
	{ CCI_REG8(0x405b), 0x4f },
	{ CCI_REG8(0x405c), 0x03 },
	{ CCI_REG8(0x405d), 0x80 },
	{ CCI_REG8(0x40fc), 0x10 },
	{ CCI_REG8(0x4288), 0xa7 },
	{ CCI_REG8(0x4506), 0x00 },
	{ CCI_REG8(0x450c), 0x00 },
	{ CCI_REG8(0x450d), 0x30 },
	{ CCI_REG8(0x4510), 0x01 },
	{ CCI_REG8(0x4511), 0x18 },
	{ CCI_REG8(0x4514), 0x55 },
	{ CCI_REG8(0x4515), 0x55 },
	{ CCI_REG8(0x4516), 0xaa },
	{ CCI_REG8(0x4517), 0xaa },
	{ CCI_REG8(0x4518), 0xff },
	{ CCI_REG8(0x4519), 0xff },
	{ CCI_REG8(0x4580), 0x01 },
	{ CCI_REG8(0x45c0), 0x00 },
	{ CCI_REG8(0x45c1), 0x00 },
	{ CCI_REG8(0x45c2), 0x00 },
	{ CCI_REG8(0x45c3), 0x80 },
	{ CCI_REG8(0x45c4), 0x10 },
	{ CCI_REG8(0x45c5), 0x00 },
	{ CCI_REG8(0x45c6), 0x00 },
	{ CCI_REG8(0x45c7), 0x00 },
	{ CCI_REG8(0x45c8), 0x00 },
	{ CCI_REG8(0x45c9), 0x00 },
	{ CCI_REG8(0x45ca), 0x00 },
	{ CCI_REG8(0x45cb), 0x00 },
	{ CCI_REG8(0x45cc), 0x00 },
	{ CCI_REG8(0x45cd), 0x07 },
	{ CCI_REG8(0x45ce), 0x13 },
	{ CCI_REG8(0x45cf), 0x13 },
	{ CCI_REG8(0x45d0), 0x13 },
	{ CCI_REG8(0x45d3), 0x00 },
	{ CCI_REG8(0x45d4), 0x00 },
	{ CCI_REG8(0x45d5), 0x00 },
	{ CCI_REG8(0x45d6), 0x00 },
	{ CCI_REG8(0x45d7), 0x00 },
	{ CCI_REG8(0x45d8), 0x00 },
	{ CCI_REG8(0x45d9), 0x00 },
	{ CCI_REG8(0x45da), 0x00 },
	{ CCI_REG8(0x45dd), 0x00 },
	{ CCI_REG8(0x45d2), 0x00 },
	{ CCI_REG8(0x45de), 0x00 },
	{ CCI_REG8(0x45df), 0x00 },
	{ CCI_REG8(0x45e0), 0x00 },
	{ CCI_REG8(0x45e1), 0x00 },
	{ CCI_REG8(0x45e2), 0x00 },
	{ CCI_REG8(0x45e3), 0x00 },
	{ CCI_REG8(0x45e4), 0x00 },
	{ CCI_REG8(0x45e5), 0x00 },
	{ CCI_REG8(0x4602), 0x00 },
	{ CCI_REG8(0x460b), 0x07 },
	{ CCI_REG8(0x4640), 0x02 },
	{ CCI_REG8(0x4641), 0x00 },
	{ CCI_REG8(0x4643), 0x08 },
	{ CCI_REG8(0x4644), 0xe0 },
	{ CCI_REG8(0x4647), 0x02 },
	{ CCI_REG8(0x464c), 0x01 },
	{ CCI_REG8(0x4680), 0x11 },
	{ CCI_REG8(0x4684), 0x2b },
	{ CCI_REG8(0x4685), 0x17 },
	{ CCI_REG8(0x4690), 0x00 },
	{ CCI_REG8(0x4802), 0x02 },
	{ CCI_REG8(0x481b), 0x10 },
	{ CCI_REG8(0x4825), 0x38 },
	{ CCI_REG8(0x4837), 0x07 },
	{ CCI_REG8(0x4850), 0x42 },
	{ CCI_REG8(0x4851), 0xaa },
	{ CCI_REG8(0x4853), 0x10 },
	{ CCI_REG8(0x4854), 0x05 },
	{ CCI_REG8(0x4855), 0x1c },
	{ CCI_REG8(0x4860), 0x01 },
	{ CCI_REG8(0x4862), 0x25 },
	{ CCI_REG8(0x4883), 0x22 },
	{ CCI_REG8(0x4888), 0x80 },
	{ CCI_REG8(0x4908), 0x00 },
	{ CCI_REG8(0x4909), 0x02 },
	{ CCI_REG8(0x4910), 0xe8 },
	{ CCI_REG8(0x4911), 0x01 },
	{ CCI_REG8(0x4915), 0x00 },
	{ CCI_REG8(0x4916), 0x1f },
	{ CCI_REG8(0x4917), 0x00 },
	{ CCI_REG8(0x4918), 0x0f },
	{ CCI_REG8(0x491a), 0x40 },
	{ CCI_REG8(0x491b), 0x04 },
	{ CCI_REG8(0x491e), 0x01 },
	{ CCI_REG8(0x491f), 0x08 },
	{ CCI_REG8(0x4920), 0x04 },
	{ CCI_REG8(0x4921), 0x00 },
	{ CCI_REG8(0x4922), 0x04 },
	{ CCI_REG8(0x4923), 0x00 },
	{ CCI_REG8(0x4924), 0x04 },
	{ CCI_REG8(0x4925), 0x00 },
	{ CCI_REG8(0x4926), 0x04 },
	{ CCI_REG8(0x4927), 0x00 },
	{ CCI_REG8(0x4930), 0x00 },
	{ CCI_REG8(0x4931), 0x00 },
	{ CCI_REG8(0x4932), 0x00 },
	{ CCI_REG8(0x4933), 0x00 },
	{ CCI_REG8(0x4934), 0x00 },
	{ CCI_REG8(0x4935), 0x00 },
	{ CCI_REG8(0x4936), 0x00 },
	{ CCI_REG8(0x4937), 0x00 },
	{ CCI_REG8(0x4938), 0x00 },
	{ CCI_REG8(0x4939), 0x00 },
	{ CCI_REG8(0x493a), 0x00 },
	{ CCI_REG8(0x493b), 0x00 },
	{ CCI_REG8(0x493c), 0x00 },
	{ CCI_REG8(0x493d), 0x00 },
	{ CCI_REG8(0x493e), 0x00 },
	{ CCI_REG8(0x493f), 0x00 },
	{ CCI_REG8(0x4940), 0x00 },
	{ CCI_REG8(0x4941), 0x18 },
	{ CCI_REG8(0x4942), 0x00 },
	{ CCI_REG8(0x4943), 0x18 },
	{ CCI_REG8(0x4944), 0x00 },
	{ CCI_REG8(0x4945), 0x18 },
	{ CCI_REG8(0x4946), 0x00 },
	{ CCI_REG8(0x4947), 0x18 },
	{ CCI_REG8(0x4958), 0x01 },
	{ CCI_REG8(0x4959), 0x00 },
	{ CCI_REG8(0x495a), 0x3f },
	{ CCI_REG8(0x495b), 0x4f },
	{ CCI_REG8(0x495c), 0x03 },
	{ CCI_REG8(0x495d), 0x80 },
	{ CCI_REG8(0x49fc), 0x00 },
	{ CCI_REG8(0x4a08), 0x00 },
	{ CCI_REG8(0x4a09), 0x02 },
	{ CCI_REG8(0x4a10), 0xe8 },
	{ CCI_REG8(0x4a11), 0x01 },
	{ CCI_REG8(0x4a15), 0x00 },
	{ CCI_REG8(0x4a16), 0x1f },
	{ CCI_REG8(0x4a17), 0x00 },
	{ CCI_REG8(0x4a18), 0x0f },
	{ CCI_REG8(0x4a1a), 0x40 },
	{ CCI_REG8(0x4a1b), 0x04 },
	{ CCI_REG8(0x4a1e), 0x01 },
	{ CCI_REG8(0x4a1f), 0x08 },
	{ CCI_REG8(0x4a20), 0x04 },
	{ CCI_REG8(0x4a21), 0x00 },
	{ CCI_REG8(0x4a22), 0x04 },
	{ CCI_REG8(0x4a23), 0x00 },
	{ CCI_REG8(0x4a24), 0x04 },
	{ CCI_REG8(0x4a25), 0x00 },
	{ CCI_REG8(0x4a26), 0x04 },
	{ CCI_REG8(0x4a27), 0x00 },
	{ CCI_REG8(0x4a30), 0x00 },
	{ CCI_REG8(0x4a31), 0x00 },
	{ CCI_REG8(0x4a32), 0x00 },
	{ CCI_REG8(0x4a33), 0x00 },
	{ CCI_REG8(0x4a34), 0x00 },
	{ CCI_REG8(0x4a35), 0x00 },
	{ CCI_REG8(0x4a36), 0x00 },
	{ CCI_REG8(0x4a37), 0x00 },
	{ CCI_REG8(0x4a38), 0x00 },
	{ CCI_REG8(0x4a39), 0x00 },
	{ CCI_REG8(0x4a3a), 0x00 },
	{ CCI_REG8(0x4a3b), 0x00 },
	{ CCI_REG8(0x4a3c), 0x00 },
	{ CCI_REG8(0x4a3d), 0x00 },
	{ CCI_REG8(0x4a3e), 0x00 },
	{ CCI_REG8(0x4a3f), 0x00 },
	{ CCI_REG8(0x4a40), 0x00 },
	{ CCI_REG8(0x4a41), 0x18 },
	{ CCI_REG8(0x4a42), 0x00 },
	{ CCI_REG8(0x4a43), 0x18 },
	{ CCI_REG8(0x4a44), 0x00 },
	{ CCI_REG8(0x4a45), 0x18 },
	{ CCI_REG8(0x4a46), 0x00 },
	{ CCI_REG8(0x4a47), 0x18 },
	{ CCI_REG8(0x4a58), 0x01 },
	{ CCI_REG8(0x4a59), 0x00 },
	{ CCI_REG8(0x4a5a), 0x3f },
	{ CCI_REG8(0x4a5b), 0x4f },
	{ CCI_REG8(0x4a5c), 0x03 },
	{ CCI_REG8(0x4a5d), 0x80 },
	{ CCI_REG8(0x4afc), 0x00 },
	{ CCI_REG8(0x4d00), 0x04 },
	{ CCI_REG8(0x4d01), 0x9a },
	{ CCI_REG8(0x4d02), 0xbb },
	{ CCI_REG8(0x4d03), 0x33 },
	{ CCI_REG8(0x4d04), 0x61 },
	{ CCI_REG8(0x4d05), 0x9b },
	{ CCI_REG8(0xc210), 0x93 },
	{ CCI_REG8(0xc211), 0x94 },
	{ CCI_REG8(0xc231), 0x00 },
	{ CCI_REG8(0xc232), 0x00 },
	{ CCI_REG8(0xc233), 0x00 },
	{ CCI_REG8(0xc235), 0x10 },
	{ CCI_REG8(0xc236), 0x00 },
	{ CCI_REG8(0xc237), 0xaa },
	{ CCI_REG8(0xc238), 0x00 },
	{ CCI_REG8(0xc239), 0x00 },
	{ CCI_REG8(0xc23a), 0x00 },
	{ CCI_REG8(0xc23b), 0x00 },
	{ CCI_REG8(0xc23c), 0x00 },
	{ CCI_REG8(0xc23d), 0xd8 },
	{ CCI_REG8(0xc23e), 0x01 },
	{ CCI_REG8(0xc23f), 0x82 },
	{ CCI_REG8(0xc241), 0x00 },
	{ CCI_REG8(0xc242), 0x00 },
	{ CCI_REG8(0xc243), 0x00 },
	{ CCI_REG8(0xc245), 0x10 },
	{ CCI_REG8(0xc246), 0x00 },
	{ CCI_REG8(0xc247), 0xaa },
	{ CCI_REG8(0xc248), 0x00 },
	{ CCI_REG8(0xc249), 0x00 },
	{ CCI_REG8(0xc24a), 0x00 },
	{ CCI_REG8(0xc24b), 0x00 },
	{ CCI_REG8(0xc24c), 0x00 },
	{ CCI_REG8(0xc24d), 0xd8 },
	{ CCI_REG8(0xc24e), 0x01 },
	{ CCI_REG8(0xc24f), 0x82 },
	{ CCI_REG8(0xc407), 0x0c },
	{ CCI_REG8(0xc40e), 0x00 },
	{ CCI_REG8(0xc415), 0x05 },
	{ CCI_REG8(0xc417), 0x05 },
	{ CCI_REG8(0xc445), 0x01 },
	{ CCI_REG8(0xc448), 0x22 },
	{ CCI_REG8(0xc449), 0x01 },
	{ CCI_REG8(0xc44a), 0x0f },
	{ CCI_REG8(0xc44b), 0x01 },
	{ CCI_REG8(0xc44c), 0x0f },
	{ CCI_REG8(0xc44e), 0x03 },
	{ CCI_REG8(0xc44f), 0x03 },
	{ CCI_REG8(0xc452), 0x03 },
	{ CCI_REG8(0xc453), 0x03 },
	{ CCI_REG8(0xc450), 0x01 },
	{ CCI_REG8(0xc451), 0x03 },
	{ CCI_REG8(0xc454), 0x01 },
	{ CCI_REG8(0xc455), 0x03 },
	{ CCI_REG8(0xc48c), 0x80 },
	{ CCI_REG8(0xc48d), 0x80 },
	{ CCI_REG8(0xc491), 0x00 },
	{ CCI_REG8(0xc492), 0x00 },
	{ CCI_REG8(0xc493), 0x0f },
	{ CCI_REG8(0xc4a2), 0xf0 },
	{ CCI_REG8(0xc4aa), 0x1f },
	{ CCI_REG8(0xc4ab), 0x1f },
	{ CCI_REG8(0xc4ac), 0x1f },
	{ CCI_REG8(0xc4ad), 0x1f },
	{ CCI_REG8(0xc4ae), 0x00 },
	{ CCI_REG8(0xc4af), 0x00 },
	{ CCI_REG8(0xc4b0), 0x00 },
	{ CCI_REG8(0xc4b1), 0x00 },
	{ CCI_REG8(0xc4b2), 0x00 },
	{ CCI_REG8(0xc4c1), 0x07 },
	{ CCI_REG8(0xc4c2), 0x07 },
	{ CCI_REG8(0xc4c3), 0x17 },
	{ CCI_REG8(0xc4c4), 0x17 },
	{ CCI_REG8(0xc4d2), 0x20 },
	{ CCI_REG8(0xc4d3), 0x20 },
	{ CCI_REG8(0xc4d4), 0x20 },
	{ CCI_REG8(0xc4d5), 0x20 },
	{ CCI_REG8(0xc4e3), 0x13 },
	{ CCI_REG8(0xc4e4), 0x07 },
	{ CCI_REG8(0xc4e5), 0x12 },
	{ CCI_REG8(0xc4e6), 0x10 },
	{ CCI_REG8(0xc4e7), 0x0c },
	{ CCI_REG8(0xc4e8), 0x04 },
	{ CCI_REG8(0xc4e9), 0x06 },
	{ CCI_REG8(0xc4ea), 0x11 },
	{ CCI_REG8(0xc4eb), 0x11 },
	{ CCI_REG8(0xc4ec), 0x0f },
	{ CCI_REG8(0xc4ed), 0x0b },
	{ CCI_REG8(0xc4ee), 0x04 },
	{ CCI_REG8(0xc4ef), 0xaa },
	{ CCI_REG8(0xc4f0), 0xaa },
	{ CCI_REG8(0xc4f1), 0x0a },
	{ CCI_REG8(0xc50f), 0x58 },
	{ CCI_REG8(0xc510), 0x31 },
	{ CCI_REG8(0xc511), 0x1b },
	{ CCI_REG8(0xc512), 0x10 },
	{ CCI_REG8(0xc513), 0x62 },
	{ CCI_REG8(0xc514), 0x62 },
	{ CCI_REG8(0xc515), 0x35 },
	{ CCI_REG8(0xc516), 0x1b },
	{ CCI_REG8(0xc517), 0x14 },
	{ CCI_REG8(0xc518), 0x1e },
	{ CCI_REG8(0xc519), 0x1e },
	{ CCI_REG8(0xc51a), 0x1e },
	{ CCI_REG8(0xc51b), 0x1e },
	{ CCI_REG8(0xc51c), 0x1e },
	{ CCI_REG8(0xc51d), 0x16 },
	{ CCI_REG8(0xc51e), 0x16 },
	{ CCI_REG8(0xc51f), 0x16 },
	{ CCI_REG8(0xc520), 0x16 },
	{ CCI_REG8(0xc521), 0x16 },
	{ CCI_REG8(0xc57d), 0x00 },
	{ CCI_REG8(0xc58f), 0x2c },
	{ CCI_REG8(0xc590), 0x2c },
	{ CCI_REG8(0xc591), 0x2c },
	{ CCI_REG8(0xc592), 0x2c },
	{ CCI_REG8(0xc593), 0x2c },
	{ CCI_REG8(0xc594), 0x23 },
	{ CCI_REG8(0xc597), 0x2c },
	{ CCI_REG8(0xc598), 0x2c },
	{ CCI_REG8(0xc599), 0x2c },
	{ CCI_REG8(0xc59a), 0x2c },
	{ CCI_REG8(0xc59b), 0x2c },
	{ CCI_REG8(0xc59c), 0x23 },
	{ CCI_REG8(0xc5cb), 0x00 },
	{ CCI_REG8(0xc5cc), 0x00 },
	{ CCI_REG8(0xc5cd), 0x00 },
	{ CCI_REG8(0xc5ce), 0x00 },
	{ CCI_REG8(0xc5e3), 0x01 },
	{ CCI_REG8(0xc5e4), 0x0a },
	{ CCI_REG8(0xc5e5), 0x01 },
	{ CCI_REG8(0x5000), 0x55 },
	{ CCI_REG8(0x5001), 0x00 },
	{ CCI_REG8(0x5002), 0x0f },
	{ CCI_REG8(0x5003), 0x86 },
	{ CCI_REG8(0x5004), 0x1f },
	{ CCI_REG8(0x5007), 0x06 },
	{ CCI_REG8(0x5008), 0x00 },
	{ CCI_REG8(0x5009), 0x2e },
	{ CCI_REG8(0x5068), 0x03 },
	{ CCI_REG8(0x5069), 0x10 },
	{ CCI_REG8(0x506a), 0x20 },
	{ CCI_REG8(0x506b), 0x04 },
	{ CCI_REG8(0x506c), 0x04 },
	{ CCI_REG8(0x506d), 0x0c },
	{ CCI_REG8(0x506e), 0x0c },
	{ CCI_REG8(0x506f), 0x04 },
	{ CCI_REG8(0x5070), 0x0c },
	{ CCI_REG8(0x5071), 0x14 },
	{ CCI_REG8(0x5072), 0x1c },
	{ CCI_REG8(0x5073), 0x01 },
	{ CCI_REG8(0x5074), 0x01 },
	{ CCI_REG8(0x5075), 0xbe },
	{ CCI_REG8(0x50c1), 0x00 },
	{ CCI_REG8(0x5110), 0x00 },
	{ CCI_REG8(0x5111), 0x00 },
	{ CCI_REG8(0x5112), 0xff },
	{ CCI_REG8(0x5113), 0xff },
	{ CCI_REG8(0x5152), 0xa3 },
	{ CCI_REG8(0x5180), 0xc1 },
	{ CCI_REG8(0x518a), 0x04 },
	{ CCI_REG8(0x51d1), 0x08 },
	{ CCI_REG8(0x51d2), 0x84 },
	{ CCI_REG8(0x51d3), 0x04 },
	{ CCI_REG8(0x5250), 0x34 },
	{ CCI_REG8(0x5251), 0x00 },
	{ CCI_REG8(0x5252), 0x00 },
	{ CCI_REG8(0x5253), 0x00 },
	{ CCI_REG8(0x5254), 0x00 },
	{ CCI_REG8(0x526a), 0x10 },
	{ CCI_REG8(0x526b), 0x08 },
	{ CCI_REG8(0x526c), 0x01 },
	{ CCI_REG8(0x526d), 0x01 },
	{ CCI_REG8(0x526e), 0x04 },
	{ CCI_REG8(0x526f), 0x04 },
	{ CCI_REG8(0x5270), 0x0c },
	{ CCI_REG8(0x5271), 0x0c },
	{ CCI_REG8(0x5272), 0x02 },
	{ CCI_REG8(0x5273), 0x02 },
	{ CCI_REG8(0x5274), 0x06 },
	{ CCI_REG8(0x5275), 0x06 },
	{ CCI_REG8(0x527b), 0x47 },
	{ CCI_REG8(0x527d), 0x5f },
	{ CCI_REG8(0x5290), 0x01 },
	{ CCI_REG8(0x5291), 0x00 },
	{ CCI_REG8(0x5292), 0x01 },
	{ CCI_REG8(0x5293), 0x00 },
	{ CCI_REG8(0x5294), 0x01 },
	{ CCI_REG8(0x5295), 0x00 },
	{ CCI_REG8(0x5296), 0x01 },
	{ CCI_REG8(0x5297), 0x00 },
	{ CCI_REG8(0x5298), 0x01 },
	{ CCI_REG8(0x5299), 0x00 },
	{ CCI_REG8(0x529a), 0x01 },
	{ CCI_REG8(0x529b), 0x00 },
	{ CCI_REG8(0x529c), 0x01 },
	{ CCI_REG8(0x529d), 0x00 },
	{ CCI_REG8(0x529e), 0x01 },
	{ CCI_REG8(0x529f), 0x00 },
	{ CCI_REG8(0x52a0), 0x01 },
	{ CCI_REG8(0x52a1), 0x00 },
	{ CCI_REG8(0x52a2), 0x01 },
	{ CCI_REG8(0x52a3), 0x00 },
	{ CCI_REG8(0x52a4), 0x01 },
	{ CCI_REG8(0x52a5), 0x00 },
	{ CCI_REG8(0x52a6), 0x01 },
	{ CCI_REG8(0x52a7), 0x00 },
	{ CCI_REG8(0x52a8), 0x01 },
	{ CCI_REG8(0x52a9), 0x00 },
	{ CCI_REG8(0x52aa), 0x01 },
	{ CCI_REG8(0x52ab), 0x00 },
	{ CCI_REG8(0x52ac), 0x01 },
	{ CCI_REG8(0x52ad), 0x00 },
	{ CCI_REG8(0x52ae), 0x01 },
	{ CCI_REG8(0x52af), 0x00 },
	{ CCI_REG8(0x52b0), 0x01 },
	{ CCI_REG8(0x52b1), 0x00 },
	{ CCI_REG8(0x52b2), 0x01 },
	{ CCI_REG8(0x52b3), 0x00 },
	{ CCI_REG8(0x52b4), 0x01 },
	{ CCI_REG8(0x52b5), 0x00 },
	{ CCI_REG8(0x52b6), 0x01 },
	{ CCI_REG8(0x52b7), 0x00 },
	{ CCI_REG8(0x52b8), 0x01 },
	{ CCI_REG8(0x52b9), 0x00 },
	{ CCI_REG8(0x52ba), 0x01 },
	{ CCI_REG8(0x52bb), 0x00 },
	{ CCI_REG8(0x52bc), 0x01 },
	{ CCI_REG8(0x52bd), 0x00 },
	{ CCI_REG8(0x52be), 0x01 },
	{ CCI_REG8(0x52bf), 0x00 },
	{ CCI_REG8(0x52c0), 0x01 },
	{ CCI_REG8(0x52c1), 0x00 },
	{ CCI_REG8(0x52c2), 0x01 },
	{ CCI_REG8(0x52c3), 0x00 },
	{ CCI_REG8(0x52c4), 0x01 },
	{ CCI_REG8(0x52c5), 0x00 },
	{ CCI_REG8(0x52c6), 0x01 },
	{ CCI_REG8(0x52c7), 0x00 },
	{ CCI_REG8(0x52c8), 0x01 },
	{ CCI_REG8(0x52c9), 0x00 },
	{ CCI_REG8(0x52ca), 0x01 },
	{ CCI_REG8(0x52cb), 0x00 },
	{ CCI_REG8(0x52cc), 0x01 },
	{ CCI_REG8(0x52cd), 0x00 },
	{ CCI_REG8(0x52ce), 0x01 },
	{ CCI_REG8(0x52cf), 0x00 },
	{ CCI_REG8(0x52f0), 0x01 },
	{ CCI_REG8(0x52f1), 0x02 },
	{ CCI_REG8(0x52f2), 0x03 },
	{ CCI_REG8(0x52f3), 0x04 },
	{ CCI_REG8(0x52f4), 0x05 },
	{ CCI_REG8(0x52f5), 0x06 },
	{ CCI_REG8(0x52f6), 0x07 },
	{ CCI_REG8(0x52f7), 0x08 },
	{ CCI_REG8(0x52f8), 0x09 },
	{ CCI_REG8(0x52f9), 0x0a },
	{ CCI_REG8(0x52fa), 0x0b },
	{ CCI_REG8(0x52fb), 0x0c },
	{ CCI_REG8(0x52fc), 0x0d },
	{ CCI_REG8(0x52fd), 0x0e },
	{ CCI_REG8(0x52fe), 0x0f },
	{ CCI_REG8(0x52ff), 0x10 },
	{ CCI_REG8(0x5300), 0x11 },
	{ CCI_REG8(0x5301), 0x12 },
	{ CCI_REG8(0x5302), 0x13 },
	{ CCI_REG8(0x5303), 0x14 },
	{ CCI_REG8(0x5304), 0x15 },
	{ CCI_REG8(0x5305), 0x16 },
	{ CCI_REG8(0x5306), 0x17 },
	{ CCI_REG8(0x5307), 0x18 },
	{ CCI_REG8(0x5308), 0x19 },
	{ CCI_REG8(0x5309), 0x1a },
	{ CCI_REG8(0x530a), 0x1b },
	{ CCI_REG8(0x530b), 0x1c },
	{ CCI_REG8(0x530c), 0x1d },
	{ CCI_REG8(0x530d), 0x1e },
	{ CCI_REG8(0x530e), 0x1f },
	{ CCI_REG8(0x530f), 0x20 },
	{ CCI_REG8(0x5331), 0x02 },
	{ CCI_REG8(0x5332), 0x42 },
	{ CCI_REG8(0x5333), 0x24 },
	{ CCI_REG8(0x53c1), 0x00 },
	{ CCI_REG8(0x5452), 0xa3 },
	{ CCI_REG8(0x548a), 0x04 },
	{ CCI_REG8(0x54d1), 0x08 },
	{ CCI_REG8(0x54d2), 0x84 },
	{ CCI_REG8(0x54d3), 0x04 },
	{ CCI_REG8(0x56c1), 0x00 },
	{ CCI_REG8(0x5752), 0xa3 },
	{ CCI_REG8(0x578a), 0x04 },
	{ CCI_REG8(0x57d1), 0x08 },
	{ CCI_REG8(0x57d2), 0x84 },
	{ CCI_REG8(0x57d3), 0x04 },
	{ CCI_REG8(0x59c6), 0x08 },
	{ CCI_REG8(0x59c7), 0x08 },
	{ CCI_REG8(0x59c8), 0x08 },
	{ CCI_REG8(0x59c9), 0x08 },
	{ CCI_REG8(0x59ca), 0x08 },
	{ CCI_REG8(0x59da), 0x0d },
	{ CCI_REG8(0x59db), 0x0e },
	{ CCI_REG8(0x59df), 0x0d },
	{ CCI_REG8(0x59e7), 0x0d },
	{ CCI_REG8(0x5a12), 0x0c },
	{ CCI_REG8(0x5a1a), 0x1c },
	{ CCI_REG8(0x5a1b), 0xe0 },
	{ CCI_REG8(0x5a1c), 0x15 },
	{ CCI_REG8(0x5a1d), 0xa0 },
	{ CCI_REG8(0x5f00), 0x7f },
	{ CCI_REG8(0x5f02), 0x00 },
	{ CCI_REG8(0x5f03), 0x04 },
	{ CCI_REG8(0x5f04), 0x10 },
	{ CCI_REG8(0x5f05), 0x00 },
	{ CCI_REG8(0x5f30), 0x0b },
	{ CCI_REG8(0x5f3d), 0x00 },
	{ CCI_REG8(0x6524), 0x00 },
	{ CCI_REG8(0x6c10), 0x3c },
	{ CCI_REG8(0x6c11), 0x19 },
	{ CCI_REG8(0x6c12), 0xbe },
	{ CCI_REG8(0x6c13), 0x64 },
	{ CCI_REG8(0x6c19), 0x00 },
	{ CCI_REG8(0x6c1a), 0x04 },
	{ CCI_REG8(0x6c1b), 0x00 },
	{ CCI_REG8(0x6c6d), 0x0a },
	{ CCI_REG8(0x6c9c), 0x05 },
	{ CCI_REG8(0x6c9d), 0x00 },
	{ CCI_REG8(0x6c9e), 0x02 },
	{ CCI_REG8(0x6d00), 0x00 },
	{ CCI_REG8(0x6d01), 0x04 },
	{ CCI_REG8(0x6d02), 0x00 },
	{ CCI_REG8(0x6d03), 0x04 },
	{ CCI_REG8(0x6d04), 0x00 },
	{ CCI_REG8(0x6d05), 0x04 },
	{ CCI_REG8(0x6d0c), 0x00 },
	{ CCI_REG8(0x6d0d), 0x01 },
	{ CCI_REG8(0x6d0e), 0x00 },
	{ CCI_REG8(0x6d0f), 0x01 },
	{ CCI_REG8(0x6d10), 0x00 },
	{ CCI_REG8(0x6d11), 0x01 },
	{ CCI_REG8(0x6d12), 0x00 },
	{ CCI_REG8(0x6d13), 0x01 },
	{ CCI_REG8(0x6d14), 0x00 },
	{ CCI_REG8(0x6d15), 0x01 },
	{ CCI_REG8(0x6d16), 0x00 },
	{ CCI_REG8(0x6d17), 0x01 },
	{ CCI_REG8(0x6d18), 0x00 },
	{ CCI_REG8(0x6d19), 0x01 },
	{ CCI_REG8(0x6d1a), 0x00 },
	{ CCI_REG8(0x6d1b), 0x01 },
	{ CCI_REG8(0x6d1c), 0x00 },
	{ CCI_REG8(0x6d1d), 0x01 },
	{ CCI_REG8(0x6d1e), 0x00 },
	{ CCI_REG8(0x6d1f), 0x01 },
	{ CCI_REG8(0x6d20), 0x00 },
	{ CCI_REG8(0x6d21), 0x01 },
	{ CCI_REG8(0x6d22), 0x00 },
	{ CCI_REG8(0x6d23), 0x01 },
	{ CCI_REG8(0x6d24), 0x00 },
	{ CCI_REG8(0x6d25), 0x01 },
	{ CCI_REG8(0x6d26), 0x00 },
	{ CCI_REG8(0x6d27), 0x01 },
	{ CCI_REG8(0x6d28), 0x00 },
	{ CCI_REG8(0x6d29), 0x01 },
	{ CCI_REG8(0x6d2a), 0x00 },
	{ CCI_REG8(0x6d2b), 0x01 },
	{ CCI_REG8(0x6d2c), 0x00 },
	{ CCI_REG8(0x6d2d), 0x01 },
	{ CCI_REG8(0x6d2e), 0x00 },
	{ CCI_REG8(0x6d2f), 0x01 },
	{ CCI_REG8(0x6d30), 0x00 },
	{ CCI_REG8(0x6d31), 0x01 },
	{ CCI_REG8(0x6d32), 0x00 },
	{ CCI_REG8(0x6d33), 0x01 },
	{ CCI_REG8(0x6d34), 0x00 },
	{ CCI_REG8(0x6d35), 0x01 },
	{ CCI_REG8(0x6d36), 0x00 },
	{ CCI_REG8(0x6d37), 0x01 },
	{ CCI_REG8(0x6d38), 0x00 },
	{ CCI_REG8(0x6d39), 0x01 },
	{ CCI_REG8(0x6d3a), 0x00 },
	{ CCI_REG8(0x6d3b), 0x01 },
	{ CCI_REG8(0x6d3c), 0x00 },
	{ CCI_REG8(0x6d3d), 0x01 },
	{ CCI_REG8(0x6d3e), 0x00 },
	{ CCI_REG8(0x6d3f), 0x01 },
	{ CCI_REG8(0x6d40), 0x00 },
	{ CCI_REG8(0x6d41), 0x01 },
	{ CCI_REG8(0x6d42), 0x00 },
	{ CCI_REG8(0x6d43), 0x01 },
	{ CCI_REG8(0x6d44), 0x00 },
	{ CCI_REG8(0x6d45), 0x01 },
	{ CCI_REG8(0x6d46), 0x00 },
	{ CCI_REG8(0x6d47), 0x01 },
	{ CCI_REG8(0x6d48), 0x00 },
	{ CCI_REG8(0x6d49), 0x01 },
	{ CCI_REG8(0x6d4a), 0x00 },
	{ CCI_REG8(0x6d4b), 0x01 },
	{ CCI_REG8(0x6d4c), 0x00 },
	{ CCI_REG8(0x6d4d), 0x01 },
	{ CCI_REG8(0x7210), 0x03 },
	{ CCI_REG8(0x7211), 0x72 },
	{ CCI_REG8(0x7212), 0x03 },
	{ CCI_REG8(0x7213), 0x59 },
	{ CCI_REG8(0x7214), 0x03 },
	{ CCI_REG8(0x7215), 0xc8 },
	{ CCI_REG8(0x7216), 0x03 },
	{ CCI_REG8(0x7217), 0xc2 },
	{ CCI_REG8(0x7218), 0x03 },
	{ CCI_REG8(0x7219), 0x4e },
	{ CCI_REG8(0x721a), 0x03 },
	{ CCI_REG8(0x721b), 0x59 },
	{ CCI_REG8(0x721c), 0x03 },
	{ CCI_REG8(0x721d), 0xb5 },
	{ CCI_REG8(0x721e), 0x03 },
	{ CCI_REG8(0x721f), 0xb5 },
	{ CCI_REG8(0x7220), 0x03 },
	{ CCI_REG8(0x7221), 0xc1 },
	{ CCI_REG8(0x7222), 0x03 },
	{ CCI_REG8(0x7223), 0xaa },
	{ CCI_REG8(0x7224), 0x04 },
	{ CCI_REG8(0x7225), 0x56 },
	{ CCI_REG8(0x7226), 0x04 },
	{ CCI_REG8(0x7227), 0x50 },
	{ CCI_REG8(0x7228), 0x03 },
	{ CCI_REG8(0x7229), 0xa4 },
	{ CCI_REG8(0x722a), 0x03 },
	{ CCI_REG8(0x722b), 0xb6 },
	{ CCI_REG8(0x722c), 0x04 },
	{ CCI_REG8(0x722d), 0x4e },
	{ CCI_REG8(0x722e), 0x04 },
	{ CCI_REG8(0x722f), 0x56 },
	{ CCI_REG8(0x7230), 0x00 },
	{ CCI_REG8(0x7231), 0x5e },
	{ CCI_REG8(0x7232), 0x00 },
	{ CCI_REG8(0x7233), 0x5d },
	{ CCI_REG8(0x7234), 0x00 },
	{ CCI_REG8(0x7235), 0x46 },
	{ CCI_REG8(0x7236), 0x00 },
	{ CCI_REG8(0x7237), 0x3e },
	{ CCI_REG8(0x7238), 0x00 },
	{ CCI_REG8(0x7239), 0x66 },
	{ CCI_REG8(0x723a), 0x00 },
	{ CCI_REG8(0x723b), 0x71 },
	{ CCI_REG8(0x723c), 0x00 },
	{ CCI_REG8(0x723d), 0x45 },
	{ CCI_REG8(0x723e), 0x00 },
	{ CCI_REG8(0x723f), 0x52 },
	{ CCI_REG8(0x7240), 0x00 },
	{ CCI_REG8(0x7241), 0x34 },
	{ CCI_REG8(0x7242), 0x00 },
	{ CCI_REG8(0x7243), 0x2e },
	{ CCI_REG8(0x7244), 0xff },
	{ CCI_REG8(0x7245), 0xe3 },
	{ CCI_REG8(0x7246), 0xff },
	{ CCI_REG8(0x7247), 0xcc },
	{ CCI_REG8(0x7248), 0x00 },
	{ CCI_REG8(0x7249), 0x2c },
	{ CCI_REG8(0x724a), 0x00 },
	{ CCI_REG8(0x724b), 0x36 },
	{ CCI_REG8(0x724c), 0xff },
	{ CCI_REG8(0x724d), 0xc8 },
	{ CCI_REG8(0x724e), 0xff },
	{ CCI_REG8(0x724f), 0xe1 },
	{ CCI_REG8(0x7250), 0x00 },
	{ CCI_REG8(0x7251), 0x31 },
	{ CCI_REG8(0x7252), 0x00 },
	{ CCI_REG8(0x7253), 0x49 },
	{ CCI_REG8(0x7254), 0xff },
	{ CCI_REG8(0x7255), 0xf4 },
	{ CCI_REG8(0x7256), 0xff },
	{ CCI_REG8(0x7257), 0xfe },
	{ CCI_REG8(0x7258), 0x00 },
	{ CCI_REG8(0x7259), 0x4c },
	{ CCI_REG8(0x725a), 0x00 },
	{ CCI_REG8(0x725b), 0x34 },
	{ CCI_REG8(0x725c), 0x00 },
	{ CCI_REG8(0x725d), 0x07 },
	{ CCI_REG8(0x725e), 0xff },
	{ CCI_REG8(0x725f), 0xf7 },
	{ CCI_REG8(0x7260), 0x00 },
	{ CCI_REG8(0x7261), 0x0c },
	{ CCI_REG8(0x7262), 0x00 },
	{ CCI_REG8(0x7263), 0x28 },
	{ CCI_REG8(0x7264), 0xff },
	{ CCI_REG8(0x7265), 0xc8 },
	{ CCI_REG8(0x7266), 0xff },
	{ CCI_REG8(0x7267), 0xe5 },
	{ CCI_REG8(0x7268), 0x00 },
	{ CCI_REG8(0x7269), 0x30 },
	{ CCI_REG8(0x726a), 0x00 },
	{ CCI_REG8(0x726b), 0x12 },
	{ CCI_REG8(0x726c), 0xff },
	{ CCI_REG8(0x726d), 0xea },
	{ CCI_REG8(0x726e), 0xff },
	{ CCI_REG8(0x726f), 0xc8 },
	{ CCI_REG8(0x7270), 0x02 },
	{ CCI_REG8(0x7271), 0x23 },
	{ CCI_REG8(0x7272), 0x01 },
	{ CCI_REG8(0x7273), 0xc3 },
	{ CCI_REG8(0x7274), 0x01 },
	{ CCI_REG8(0x7275), 0x3d },
	{ CCI_REG8(0x7276), 0x02 },
	{ CCI_REG8(0x7277), 0xe8 },
	{ CCI_REG8(0x7278), 0xff },
	{ CCI_REG8(0x7279), 0x00 },
	{ CCI_REG8(0x727a), 0x02 },
	{ CCI_REG8(0x727b), 0x00 },
	{ CCI_REG8(0x7280), 0x06 },
	{ CCI_REG8(0x8080), 0x01 },
	{ CCI_REG8(0x8082), 0x03 },
	{ CCI_REG8(0x8083), 0xff },
	{ CCI_REG8(0x3002), 0x80 },
	{ CCI_REG8(0x3008), 0x00 },
	{ CCI_REG8(0x382e), 0x41 },
	{ CCI_REG8(0x368d), 0x10 },
	{ CCI_REG8(0x3687), 0x00 },
	{ CCI_REG8(0x3841), 0x00 },
	{ CCI_REG8(0x381a), 0x00 },
	{ CCI_REG8(0x381b), 0x08 },
	{ CCI_REG8(0x381c), 0x00 },
	{ CCI_REG8(0x381d), 0x08 },
	{ CCI_REG8(0x381e), 0x01 },
	{ CCI_REG8(0x381f), 0x80 },
};

/* 4096x3072, 30 fps */
static const struct cci_reg_sequence ov50a40_4096x3072_mode[] = {
	{ CCI_REG8(0x0304), 0x01 },
	{ CCI_REG8(0x0305), 0xe1 },
	{ CCI_REG8(0x4837), 0x07 },
	{ CCI_REG8(0x3504), 0x4c },
	{ CCI_REG8(0x3506), 0x78 },
	{ CCI_REG8(0x350e), 0x21 },
	{ CCI_REG8(0x350f), 0x40 },
	{ CCI_REG8(0x3544), 0x4c },
	{ CCI_REG8(0x3546), 0x78 },
	{ CCI_REG8(0x354e), 0x21 },
	{ CCI_REG8(0x354f), 0x40 },
	{ CCI_REG8(0x3584), 0x4c },
	{ CCI_REG8(0x3586), 0x78 },
	{ CCI_REG8(0x358e), 0x21 },
	{ CCI_REG8(0x358f), 0x40 },
	{ CCI_REG8(0x3600), 0x3f },
	{ CCI_REG8(0x3608), 0xf0 },
	{ CCI_REG8(0x3615), 0xd3 },
	{ CCI_REG8(0x361a), 0x13 },
	{ CCI_REG8(0x361b), 0x30 },
	{ CCI_REG8(0x361c), 0xa0 },
	{ CCI_REG8(0x361e), 0x10 },
	{ CCI_REG8(0x361f), 0xcb },
	{ CCI_REG8(0x3684), 0x01 },
	{ CCI_REG8(0x368a), 0x3e },
	{ CCI_REG8(0x3703), 0x33 },
	{ CCI_REG8(0x3706), 0x71 },
	{ CCI_REG8(0x3709), 0x90 },
	{ CCI_REG8(0x370b), 0x90 },
	{ CCI_REG8(0x3712), 0x50 },
	{ CCI_REG8(0x3714), 0x6a },
	{ CCI_REG8(0x3791), 0x71 },
	{ CCI_REG8(0x3797), 0x90 },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x00 },
	{ CCI_REG8(0x3803), 0x00 },
	{ CCI_REG8(0x3804), 0x20 },
	{ CCI_REG8(0x3805), 0x1f },
	{ CCI_REG8(0x3806), 0x18 },
	{ CCI_REG8(0x3807), 0x1f },
	{ CCI_REG8(0x3808), 0x10 },
	{ CCI_REG8(0x3809), 0x00 },
	{ CCI_REG8(0x380a), 0x0c },
	{ CCI_REG8(0x380b), 0x00 },
	{ CCI_REG8(0x380c), 0x02 },
	{ CCI_REG8(0x380d), 0x58 },
	{ CCI_REG8(0x380e), 0x10 },
	{ CCI_REG8(0x380f), 0x44 },
	{ CCI_REG8(0x3811), 0x07 },
	{ CCI_REG8(0x3813), 0x08 },
	{ CCI_REG8(0x3815), 0x11 },
	{ CCI_REG8(0x3820), 0x46 },
	{ CCI_REG8(0x3821), 0x00 },
	{ CCI_REG8(0x3822), 0x10 },
	{ CCI_REG8(0x3823), 0x04 },
	{ CCI_REG8(0x3828), 0x0a },
	{ CCI_REG8(0x3830), 0x0d },
	{ CCI_REG8(0x3837), 0x0e },
	{ CCI_REG8(0x384c), 0x02 },
	{ CCI_REG8(0x384d), 0x58 },
	{ CCI_REG8(0x3889), 0x08 },
	{ CCI_REG8(0x388b), 0x08 },
	{ CCI_REG8(0x388c), 0x10 },
	{ CCI_REG8(0x388d), 0x00 },
	{ CCI_REG8(0x388e), 0x0c },
	{ CCI_REG8(0x388f), 0x00 },
	{ CCI_REG8(0x3894), 0x00 },
	{ CCI_REG8(0x3896), 0x00 },
	{ CCI_REG8(0x390a), 0x10 },
	{ CCI_REG8(0x3929), 0x71 },
	{ CCI_REG8(0x392b), 0x33 },
	{ CCI_REG8(0x3a14), 0x00 },
	{ CCI_REG8(0x3a15), 0x00 },
	{ CCI_REG8(0x3a16), 0x00 },
	{ CCI_REG8(0x3a2a), 0x28 },
	{ CCI_REG8(0x3a2e), 0x28 },
	{ CCI_REG8(0x3a2f), 0x41 },
	{ CCI_REG8(0x3a30), 0x41 },
	{ CCI_REG8(0x3a31), 0x41 },
	{ CCI_REG8(0x3a32), 0x41 },
	{ CCI_REG8(0x3a34), 0x41 },
	{ CCI_REG8(0x3a35), 0x41 },
	{ CCI_REG8(0x3a36), 0x41 },
	{ CCI_REG8(0x3a37), 0x41 },
	{ CCI_REG8(0x3a40), 0x28 },
	{ CCI_REG8(0x3a42), 0x28 },
	{ CCI_REG8(0x3a43), 0x41 },
	{ CCI_REG8(0x3a44), 0x41 },
	{ CCI_REG8(0x3a45), 0x41 },
	{ CCI_REG8(0x3a46), 0x41 },
	{ CCI_REG8(0x3a48), 0x41 },
	{ CCI_REG8(0x3a49), 0x41 },
	{ CCI_REG8(0x3a4a), 0x41 },
	{ CCI_REG8(0x3a4b), 0x41 },
	{ CCI_REG8(0x3ab1), 0x5b },
	{ CCI_REG8(0x3ab4), 0x01 },
	{ CCI_REG8(0x3b56), 0x07 },
	{ CCI_REG8(0x3b57), 0x07 },
	{ CCI_REG8(0x3b58), 0x07 },
	{ CCI_REG8(0x3b59), 0x07 },
	{ CCI_REG8(0x3b5a), 0x11 },
	{ CCI_REG8(0x3b5b), 0x11 },
	{ CCI_REG8(0x3b5c), 0x11 },
	{ CCI_REG8(0x3b5d), 0x11 },
	{ CCI_REG8(0x3b82), 0x11 },
	{ CCI_REG8(0x3ba0), 0x13 },
	{ CCI_REG8(0x3ba1), 0x07 },
	{ CCI_REG8(0x3ba2), 0x15 },
	{ CCI_REG8(0x3bba), 0x62 },
	{ CCI_REG8(0x4010), 0xf8 },
	{ CCI_REG8(0x4011), 0x41 },
	{ CCI_REG8(0x4012), 0x8c },
	{ CCI_REG8(0x4016), 0x0f },
	{ CCI_REG8(0x4018), 0x07 },
	{ CCI_REG8(0x401f), 0x58 },
	{ CCI_REG8(0x4510), 0x00 },
	{ CCI_REG8(0x4511), 0x00 },
	{ CCI_REG8(0x4514), 0x00 },
	{ CCI_REG8(0x4515), 0x00 },
	{ CCI_REG8(0x4516), 0x00 },
	{ CCI_REG8(0x4517), 0x00 },
	{ CCI_REG8(0x4518), 0x00 },
	{ CCI_REG8(0x4519), 0x00 },
	{ CCI_REG8(0x45c0), 0x8e },
	{ CCI_REG8(0x45c1), 0x80 },
	{ CCI_REG8(0x45c2), 0x0a },
	{ CCI_REG8(0x45c3), 0x14 },
	{ CCI_REG8(0x45c4), 0x13 },
	{ CCI_REG8(0x45c5), 0x40 },
	{ CCI_REG8(0x45c6), 0x04 },
	{ CCI_REG8(0x45dd), 0x30 },
	{ CCI_REG8(0x4602), 0x00 },
	{ CCI_REG8(0x460b), 0x07 },
	{ CCI_REG8(0x4640), 0x01 },
	{ CCI_REG8(0x4641), 0x00 },
	{ CCI_REG8(0x4643), 0x0c },
	{ CCI_REG8(0x4680), 0x11 },
	{ CCI_REG8(0x4910), 0xf8 },
	{ CCI_REG8(0x4911), 0x41 },
	{ CCI_REG8(0x4916), 0x0f },
	{ CCI_REG8(0x4918), 0x07 },
	{ CCI_REG8(0x491f), 0x58 },
	{ CCI_REG8(0x4a10), 0xf8 },
	{ CCI_REG8(0x4a11), 0x41 },
	{ CCI_REG8(0x4a16), 0x0f },
	{ CCI_REG8(0x4a18), 0x07 },
	{ CCI_REG8(0x4a1f), 0x58 },
	{ CCI_REG8(0x518a), 0x04 },
	{ CCI_REG8(0x548a), 0x04 },
	{ CCI_REG8(0x578a), 0x04 },
	{ CCI_REG8(0xc210), 0x93 },
	{ CCI_REG8(0xc211), 0x94 },
	{ CCI_REG8(0xc231), 0x10 },
	{ CCI_REG8(0xc232), 0x01 },
	{ CCI_REG8(0xc233), 0x00 },
	{ CCI_REG8(0xc235), 0x00 },
	{ CCI_REG8(0xc237), 0x00 },
	{ CCI_REG8(0xc238), 0x01 },
	{ CCI_REG8(0xc239), 0x2e },
	{ CCI_REG8(0xc23a), 0x02 },
	{ CCI_REG8(0xc23b), 0x57 },
	{ CCI_REG8(0xc23d), 0x00 },
	{ CCI_REG8(0xc23e), 0x00 },
	{ CCI_REG8(0xc23f), 0x00 },
	{ CCI_REG8(0xc241), 0x10 },
	{ CCI_REG8(0xc242), 0x01 },
	{ CCI_REG8(0xc243), 0x00 },
	{ CCI_REG8(0xc245), 0x00 },
	{ CCI_REG8(0xc247), 0x00 },
	{ CCI_REG8(0xc248), 0x01 },
	{ CCI_REG8(0xc249), 0x2e },
	{ CCI_REG8(0xc24a), 0x02 },
	{ CCI_REG8(0xc24b), 0x57 },
	{ CCI_REG8(0xc24d), 0x00 },
	{ CCI_REG8(0xc24e), 0x00 },
	{ CCI_REG8(0xc24f), 0x00 },
	{ CCI_REG8(0xc448), 0x88 },
	{ CCI_REG8(0xc48c), 0x80 },
	{ CCI_REG8(0xc48d), 0x80 },
	{ CCI_REG8(0xc491), 0x00 },
	{ CCI_REG8(0xc492), 0x00 },
	{ CCI_REG8(0xc493), 0x0f },
	{ CCI_REG8(0xc4a2), 0xf0 },
	{ CCI_REG8(0xc4ae), 0x00 },
	{ CCI_REG8(0xc4af), 0x00 },
	{ CCI_REG8(0xc4b0), 0x00 },
	{ CCI_REG8(0xc4b1), 0x00 },
	{ CCI_REG8(0xc4b2), 0x00 },
	{ CCI_REG8(0xc4c1), 0x70 },
	{ CCI_REG8(0xc4d2), 0x00 },
	{ CCI_REG8(0xc4d3), 0x00 },
	{ CCI_REG8(0xc4d4), 0x00 },
	{ CCI_REG8(0xc4d5), 0x00 },
	{ CCI_REG8(0xc4e3), 0x11 },
	{ CCI_REG8(0xc4e4), 0x13 },
	{ CCI_REG8(0xc4e5), 0x13 },
	{ CCI_REG8(0xc4e6), 0x12 },
	{ CCI_REG8(0xc4e7), 0x11 },
	{ CCI_REG8(0xc4e8), 0x0d },
	{ CCI_REG8(0xc4e9), 0x07 },
	{ CCI_REG8(0xc4ea), 0x15 },
	{ CCI_REG8(0xc4eb), 0x13 },
	{ CCI_REG8(0xc4ec), 0x12 },
	{ CCI_REG8(0xc4ed), 0x11 },
	{ CCI_REG8(0xc4ee), 0x0d },
	{ CCI_REG8(0xc511), 0x18 },
	{ CCI_REG8(0xc512), 0x10 },
	{ CCI_REG8(0xc513), 0x62 },
	{ CCI_REG8(0xc514), 0x62 },
	{ CCI_REG8(0xc515), 0x35 },
	{ CCI_REG8(0xc516), 0x1b },
	{ CCI_REG8(0xc517), 0x0b },
	{ CCI_REG8(0xc5cb), 0x00 },
	{ CCI_REG8(0xc5cc), 0x00 },
	{ CCI_REG8(0xc5cd), 0x00 },
	{ CCI_REG8(0xc5ce), 0x00 },
	{ CCI_REG8(0x5001), 0x00 },
	{ CCI_REG8(0x5002), 0x98 },
	{ CCI_REG8(0x5003), 0x86 },
	{ CCI_REG8(0x5009), 0x16 },
	{ CCI_REG8(0x6524), 0x00 },
	{ CCI_REG8(0x3046), 0x01 },
	{ CCI_REG8(0x3501), 0x10 },
	{ CCI_REG8(0x3502), 0x28 },
	{ CCI_REG8(0x3508), 0x01 },
	{ CCI_REG8(0x3509), 0x00 },
	{ CCI_REG8(0x3723), 0x00 },
	{ CCI_REG8(0x3724), 0xff },
};

static const struct ov50a40_mode ov50a40_supported_modes[] = {
	{
		/*
		 * 2x2 binned full field of view, 30 fps: 4164 lines of
		 * 8.00 us, 10555 pixel periods
		 */
		.width = 4096,
		.height = 3072,
		.hts = 10555,
		.vts = 4164,
		.exposure = 4132,
		.reg_list = {
			.regs = ov50a40_4096x3072_mode,
			.num_regs = ARRAY_SIZE(ov50a40_4096x3072_mode),
		},
	},
};

static int ov50a40_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov50a40 *ov50a40 = container_of(ctrl->handler, struct ov50a40,
					       ctrl_handler);
	const struct ov50a40_mode *mode = ov50a40->mode;
	s64 exposure_max;
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = mode->height + ctrl->val - OV50A40_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(ov50a40->exposure,
					 ov50a40->exposure->minimum,
					 exposure_max,
					 ov50a40->exposure->step,
					 ov50a40->exposure->default_value);
	}

	if (!pm_runtime_get_if_active(ov50a40->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(ov50a40->regmap, OV50A40_REG_AGAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(ov50a40->regmap, OV50A40_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(ov50a40->regmap, OV50A40_REG_VTS,
				ctrl->val + mode->height, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(ov50a40->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov50a40_ctrl_ops = {
	.s_ctrl = ov50a40_set_ctrl,
};

static int ov50a40_init_controls(struct ov50a40 *ov50a40)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &ov50a40->ctrl_handler;
	const struct ov50a40_mode *mode = ov50a40->mode;
	s64 hblank, vblank, exposure_max;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 8);

	ov50a40->link_freq =
		v4l2_ctrl_new_int_menu(ctrl_hdlr, &ov50a40_ctrl_ops,
				       V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(ov50a40_link_freq_menu) - 1, 0,
				       ov50a40_link_freq_menu);
	if (ov50a40->link_freq)
		ov50a40->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov50a40->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &ov50a40_ctrl_ops,
						V4L2_CID_PIXEL_RATE,
						OV50A40_PIXEL_RATE,
						OV50A40_PIXEL_RATE, 1,
						OV50A40_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	ov50a40->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &ov50a40_ctrl_ops,
					    V4L2_CID_HBLANK, hblank,
					    hblank, 1, hblank);
	if (ov50a40->hblank)
		ov50a40->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	ov50a40->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &ov50a40_ctrl_ops,
					    V4L2_CID_VBLANK, vblank,
					    OV50A40_VTS_MAX - mode->height, 1,
					    vblank);

	v4l2_ctrl_new_std(ctrl_hdlr, &ov50a40_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OV50A40_AGAIN_MIN, OV50A40_AGAIN_MAX,
			  OV50A40_AGAIN_STEP, OV50A40_AGAIN_DEFAULT);

	exposure_max = mode->vts - OV50A40_EXPOSURE_MARGIN;
	ov50a40->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &ov50a40_ctrl_ops,
					      V4L2_CID_EXPOSURE,
					      OV50A40_EXPOSURE_MIN,
					      exposure_max,
					      OV50A40_EXPOSURE_STEP,
					      mode->exposure);

	ret = v4l2_fwnode_device_parse(ov50a40->dev, &props);
	if (ret)
		goto error_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &ov50a40_ctrl_ops,
					      &props);
	if (ret)
		goto error_free_hdlr;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error_free_hdlr;
	}

	ov50a40->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int ov50a40_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct ov50a40 *ov50a40 = to_ov50a40(sd);
	const struct ov50a40_reg_list *reg_list = &ov50a40->mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(ov50a40->dev);
	if (ret)
		return ret;

	ret = cci_write(ov50a40->regmap, OV50A40_REG_SOFTWARE_RESET, 0x01, NULL);
	if (ret)
		goto error;

	usleep_range(1000, 1500);

	cci_multi_reg_write(ov50a40->regmap, ov50a40_init,
			    ARRAY_SIZE(ov50a40_init), &ret);
	cci_multi_reg_write(ov50a40->regmap, reg_list->regs,
			    reg_list->num_regs, &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(ov50a40->sd.ctrl_handler);

	cci_write(ov50a40->regmap, OV50A40_REG_MODE_SELECT,
		  OV50A40_MODE_STREAMING, &ret);
	if (ret)
		goto error;

	return 0;

error:
	dev_err(ov50a40->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(ov50a40->dev);

	return ret;
}

static int ov50a40_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct ov50a40 *ov50a40 = to_ov50a40(sd);
	int ret;

	ret = cci_write(ov50a40->regmap, OV50A40_REG_MODE_SELECT, 0, NULL);
	if (ret)
		dev_err(ov50a40->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(ov50a40->dev);

	return ret;
}

static void ov50a40_update_pad_format(const struct ov50a40_mode *mode,
				      struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ov50a40_set_pad_format(struct v4l2_subdev *sd,
				  const struct v4l2_subdev_client_info *ci,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_format *fmt)
{
	struct ov50a40 *ov50a40 = to_ov50a40(sd);
	s64 hblank, vblank, exposure_max;
	const struct ov50a40_mode *mode;

	mode = v4l2_find_nearest_size(ov50a40_supported_modes,
				      ARRAY_SIZE(ov50a40_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	ov50a40_update_pad_format(mode, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || ov50a40->mode == mode)
		goto set_format;

	hblank = mode->hts - mode->width;
	__v4l2_ctrl_modify_range(ov50a40->hblank, hblank, hblank, 1, hblank);

	vblank = mode->vts - mode->height;
	__v4l2_ctrl_modify_range(ov50a40->vblank, vblank,
				 OV50A40_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(ov50a40->vblank, vblank);

	exposure_max = mode->vts - OV50A40_EXPOSURE_MARGIN;
	__v4l2_ctrl_modify_range(ov50a40->exposure, OV50A40_EXPOSURE_MIN,
				 exposure_max, OV50A40_EXPOSURE_STEP,
				 mode->exposure);
	__v4l2_ctrl_s_ctrl(ov50a40->exposure, mode->exposure);

	if (ov50a40->sd.ctrl_handler->error)
		return ov50a40->sd.ctrl_handler->error;

	ov50a40->mode = mode;

set_format:
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int ov50a40_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;

	return 0;
}

static int ov50a40_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(ov50a40_supported_modes))
		return -EINVAL;

	if (fse->code != MEDIA_BUS_FMT_SRGGB10_1X10)
		return -EINVAL;

	fse->min_width = ov50a40_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = ov50a40_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int ov50a40_get_selection(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		/* The mode reads the full 8192x6144 array */
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = 8192;
		sel->r.height = 6144;
		return 0;
	default:
		return -EINVAL;
	}
}

static int ov50a40_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct ov50a40 *ov50a40 = to_ov50a40(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = ov50a40->mode->width,
			.height = ov50a40->mode->height,
		},
	};

	ov50a40_set_pad_format(sd, NULL, state, &fmt);

	return 0;
}

static const struct v4l2_subdev_video_ops ov50a40_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov50a40_pad_ops = {
	.set_fmt = ov50a40_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = ov50a40_get_selection,
	.enum_mbus_code = ov50a40_enum_mbus_code,
	.enum_frame_size = ov50a40_enum_frame_size,
	.enable_streams = ov50a40_enable_streams,
	.disable_streams = ov50a40_disable_streams,
};

static const struct v4l2_subdev_ops ov50a40_subdev_ops = {
	.video = &ov50a40_video_ops,
	.pad = &ov50a40_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov50a40_internal_ops = {
	.init_state = ov50a40_init_state,
};

static const struct media_entity_operations ov50a40_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int ov50a40_identify_sensor(struct ov50a40 *ov50a40)
{
	u64 val;
	int ret;

	ret = cci_read(ov50a40->regmap, OV50A40_REG_CHIP_ID, &val, NULL);
	if (ret) {
		dev_err(ov50a40->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	if (val != OV50A40_CHIP_ID) {
		dev_err(ov50a40->dev, "chip id mismatch: %x!=%llx\n",
			OV50A40_CHIP_ID, val);
		return -ENODEV;
	}

	return 0;
}

static int ov50a40_check_hwcfg(struct ov50a40 *ov50a40)
{
	struct fwnode_handle *fwnode = dev_fwnode(ov50a40->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_CPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	if (!fwnode)
		return -ENODEV;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != OV50A40_TRIOS) {
		dev_err(ov50a40->dev, "Invalid number of trios: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(ov50a40->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       ov50a40_link_freq_menu,
				       ARRAY_SIZE(ov50a40_link_freq_menu),
				       &freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

/* Stock order: MCLK, rails 1 ms later, reset release 1 ms after them, 5 ms */
static int ov50a40_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov50a40 *ov50a40 = to_ov50a40(sd);
	int ret;

	ret = clk_prepare_enable(ov50a40->mclk);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(ov50a40->reset_gpio, 1);
	usleep_range(1000, 1500);

	ret = regulator_bulk_enable(OV50A40_NUM_SUPPLIES, ov50a40->supplies);
	if (ret)
		goto disable_clock;

	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(ov50a40->reset_gpio, 0);
	usleep_range(5000, 5500);

	return 0;

disable_clock:
	clk_disable_unprepare(ov50a40->mclk);

	return ret;
}

/* Stock order: MCLK, reset, rails */
static int ov50a40_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov50a40 *ov50a40 = to_ov50a40(sd);

	clk_disable_unprepare(ov50a40->mclk);
	gpiod_set_value_cansleep(ov50a40->reset_gpio, 1);
	regulator_bulk_disable(OV50A40_NUM_SUPPLIES, ov50a40->supplies);
	usleep_range(1000, 1500);

	return 0;
}

static int ov50a40_probe(struct i2c_client *client)
{
	struct ov50a40 *ov50a40;
	unsigned long freq;
	unsigned int i;
	int ret;

	ov50a40 = devm_kzalloc_obj(&client->dev, *ov50a40);
	if (!ov50a40)
		return -ENOMEM;

	ov50a40->dev = &client->dev;
	v4l2_i2c_subdev_init(&ov50a40->sd, client, &ov50a40_subdev_ops);

	ov50a40->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ov50a40->regmap))
		return dev_err_probe(ov50a40->dev, PTR_ERR(ov50a40->regmap),
				     "failed to init CCI\n");

	ov50a40->mclk = devm_v4l2_sensor_clk_get(ov50a40->dev, NULL);
	if (IS_ERR(ov50a40->mclk))
		return dev_err_probe(ov50a40->dev, PTR_ERR(ov50a40->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(ov50a40->mclk);
	if (freq != OV50A40_MCLK_FREQ_24MHZ)
		return dev_err_probe(ov50a40->dev, -EINVAL,
				     "MCLK clock frequency %lu is not supported\n",
				     freq);

	ret = ov50a40_check_hwcfg(ov50a40);
	if (ret)
		return dev_err_probe(ov50a40->dev, ret,
				     "failed to check HW configuration\n");

	ov50a40->reset_gpio = devm_gpiod_get_optional(ov50a40->dev, "reset",
						      GPIOD_OUT_HIGH);
	if (IS_ERR(ov50a40->reset_gpio))
		return dev_err_probe(ov50a40->dev, PTR_ERR(ov50a40->reset_gpio),
				     "cannot get reset GPIO\n");

	for (i = 0; i < OV50A40_NUM_SUPPLIES; i++)
		ov50a40->supplies[i].supply = ov50a40_supply_names[i];

	ret = devm_regulator_bulk_get(ov50a40->dev, OV50A40_NUM_SUPPLIES,
				      ov50a40->supplies);
	if (ret)
		return dev_err_probe(ov50a40->dev, ret,
				     "failed to get supply regulators\n");

	ret = ov50a40_power_on(ov50a40->dev);
	if (ret)
		return ret;

	ret = ov50a40_identify_sensor(ov50a40);
	if (ret) {
		dev_err_probe(ov50a40->dev, ret, "failed to find sensor\n");
		goto power_off;
	}

	ov50a40->mode = &ov50a40_supported_modes[0];
	ret = ov50a40_init_controls(ov50a40);
	if (ret) {
		dev_err_probe(ov50a40->dev, ret, "failed to init controls\n");
		goto power_off;
	}

	ov50a40->sd.state_lock = ov50a40->ctrl_handler.lock;
	ov50a40->sd.internal_ops = &ov50a40_internal_ops;
	ov50a40->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ov50a40->sd.entity.ops = &ov50a40_subdev_entity_ops;
	ov50a40->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov50a40->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&ov50a40->sd.entity, 1, &ov50a40->pad);
	if (ret) {
		dev_err_probe(ov50a40->dev, ret,
			      "failed to init media entity pads\n");
		goto v4l2_ctrl_handler_free;
	}

	ret = v4l2_subdev_init_finalize(&ov50a40->sd);
	if (ret < 0) {
		dev_err_probe(ov50a40->dev, ret, "failed to init subdev\n");
		goto media_entity_cleanup;
	}

	pm_runtime_set_active(ov50a40->dev);
	pm_runtime_enable(ov50a40->dev);

	ret = v4l2_async_register_subdev_sensor(&ov50a40->sd);
	if (ret < 0) {
		dev_err_probe(ov50a40->dev, ret,
			      "failed to register V4L2 subdev\n");
		goto subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(ov50a40->dev, 1000);
	pm_runtime_use_autosuspend(ov50a40->dev);
	pm_runtime_idle(ov50a40->dev);

	return 0;

subdev_cleanup:
	v4l2_subdev_cleanup(&ov50a40->sd);
	pm_runtime_disable(ov50a40->dev);
	pm_runtime_set_suspended(ov50a40->dev);

media_entity_cleanup:
	media_entity_cleanup(&ov50a40->sd.entity);

v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(ov50a40->sd.ctrl_handler);

power_off:
	ov50a40_power_off(ov50a40->dev);

	return ret;
}

static void ov50a40_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov50a40 *ov50a40 = to_ov50a40(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(ov50a40->dev);

	if (!pm_runtime_status_suspended(ov50a40->dev)) {
		ov50a40_power_off(ov50a40->dev);
		pm_runtime_set_suspended(ov50a40->dev);
	}
}

static const struct dev_pm_ops ov50a40_pm_ops = {
	SET_RUNTIME_PM_OPS(ov50a40_power_off, ov50a40_power_on, NULL)
};

static const struct of_device_id ov50a40_of_match[] = {
	{ .compatible = "ovti,ov50a40" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ov50a40_of_match);

static struct i2c_driver ov50a40_i2c_driver = {
	.driver = {
		.name = "ov50a40",
		.pm = &ov50a40_pm_ops,
		.of_match_table = ov50a40_of_match,
	},
	.probe = ov50a40_probe,
	.remove = ov50a40_remove,
};

module_i2c_driver(ov50a40_i2c_driver);

MODULE_DESCRIPTION("OmniVision OV50A40 image sensor driver");
MODULE_LICENSE("GPL");
