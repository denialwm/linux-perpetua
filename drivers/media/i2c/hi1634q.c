// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hynix Hi-1634Q image sensor driver
 *
 * The register tables, timings and power sequences are those of the vendor's
 * sensor module data for the Moto G42 (com.qti.sensormodule.mot_hawao_
 * hi1634q_ofilm.bin).
 *
 * The colour filter is a Quad Bayer one: each colour covers 2x2 pixels. The
 * vendor's 4640x3480 mode sends the pixels in that order, which no media bus
 * format describes. Only the 2x2 binned mode is here; it is plain Bayer.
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

#define HI1634Q_MCLK_FREQ		(24 * HZ_PER_MHZ)
#define HI1634Q_DATA_LANES		4

#define HI1634Q_REG_CHIP_ID		CCI_REG16(0x0716)
#define HI1634Q_CHIP_ID			0x1634

#define HI1634Q_REG_MODE_SELECT		CCI_REG16(0x0b00)
#define HI1634Q_MODE_STANDBY		0x0000
#define HI1634Q_MODE_STREAMING		0x0100

/* In lines */
#define HI1634Q_REG_EXPOSURE		CCI_REG16(0x020a)
#define HI1634Q_EXPOSURE_MIN		4
#define HI1634Q_EXPOSURE_STEP		1
#define HI1634Q_EXPOSURE_MARGIN		4

#define HI1634Q_REG_VTS			CCI_REG16(0x020e)
#define HI1634Q_VTS_MAX			0xfffb

/* Gain is 1 + code / 16, up to 16 */
#define HI1634Q_REG_AGAIN		CCI_REG16(0x0212)
#define HI1634Q_AGAIN_MIN		0
#define HI1634Q_AGAIN_MAX		240
#define HI1634Q_AGAIN_STEP		1
#define HI1634Q_AGAIN_DEFAULT		0

#define HI1634Q_REG_ISP			CCI_REG16(0x0b04)
#define HI1634Q_ISP_TEST_PATTERN	BIT(0)
#define HI1634Q_REG_TEST_PATTERN	CCI_REG16(0x0c0a)
#define HI1634Q_TEST_PATTERN_SHIFT	8

#define to_hi1634q(_sd)			container_of(_sd, struct hi1634q, sd)

static const s64 hi1634q_link_freq_menu[] = {
	420000000ULL,
};

static const char * const hi1634q_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"100% Colour Bars",
};

/* In the order they are switched on; off is the other way round */
static const char * const hi1634q_supply_names[] = {
	"vddio",	/* Digital I/O power */
	"vddd",		/* Digital core power */
	"vdda",		/* Analog power */
};

struct hi1634q_mode {
	u32 width;
	u32 height;
	u32 hts;	/* Line length, in pixels at the mode's pixel rate */
	u32 vts;	/* Frame length, in lines */
	u32 link_freq_index;
	u16 isp;	/* The mode's HI1634Q_REG_ISP */
	const struct cci_reg_sequence *regs;
	u32 num_regs;
};

struct hi1634q {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(hi1634q_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct hi1634q_mode *mode;
};

/* Written after each power up */
static const struct cci_reg_sequence hi1634q_init_regs[] = {
	{ CCI_REG16(0x0790), 0x0100 }, { CCI_REG16(0x2000), 0x1001 },
	{ CCI_REG16(0x2002), 0x0000 }, { CCI_REG16(0x2006), 0x40b2 },
	{ CCI_REG16(0x2008), 0xb038 }, { CCI_REG16(0x200a), 0x8430 },
	{ CCI_REG16(0x200c), 0x40b2 }, { CCI_REG16(0x200e), 0xb082 },
	{ CCI_REG16(0x2010), 0x8476 }, { CCI_REG16(0x2012), 0x40b2 },
	{ CCI_REG16(0x2014), 0xb0f4 }, { CCI_REG16(0x2016), 0x847a },
	{ CCI_REG16(0x2018), 0x40b2 }, { CCI_REG16(0x201a), 0xb128 },
	{ CCI_REG16(0x201c), 0x8434 }, { CCI_REG16(0x201e), 0x40b2 },
	{ CCI_REG16(0x2020), 0xb19c }, { CCI_REG16(0x2022), 0x8488 },
	{ CCI_REG16(0x2024), 0x40b2 }, { CCI_REG16(0x2026), 0xb236 },
	{ CCI_REG16(0x2028), 0x8486 }, { CCI_REG16(0x202a), 0x40b2 },
	{ CCI_REG16(0x202c), 0xb43e }, { CCI_REG16(0x202e), 0x871e },
	{ CCI_REG16(0x2030), 0x40b2 }, { CCI_REG16(0x2032), 0xb3b8 },
	{ CCI_REG16(0x2034), 0x86c8 }, { CCI_REG16(0x2036), 0x4130 },
	{ CCI_REG16(0x2038), 0x120b }, { CCI_REG16(0x203a), 0x120a },
	{ CCI_REG16(0x203c), 0x403b }, { CCI_REG16(0x203e), 0x0261 },
	{ CCI_REG16(0x2040), 0x4b6a }, { CCI_REG16(0x2042), 0xc3eb },
	{ CCI_REG16(0x2044), 0x0000 }, { CCI_REG16(0x2046), 0x1292 },
	{ CCI_REG16(0x2048), 0xd000 }, { CCI_REG16(0x204a), 0x4acb },
	{ CCI_REG16(0x204c), 0x0000 }, { CCI_REG16(0x204e), 0xb3eb },
	{ CCI_REG16(0x2050), 0x0000 }, { CCI_REG16(0x2052), 0x2411 },
	{ CCI_REG16(0x2054), 0x421f }, { CCI_REG16(0x2056), 0x85da },
	{ CCI_REG16(0x2058), 0xd21f }, { CCI_REG16(0x205a), 0x85d8 },
	{ CCI_REG16(0x205c), 0x930f }, { CCI_REG16(0x205e), 0x2404 },
	{ CCI_REG16(0x2060), 0x40f2 }, { CCI_REG16(0x2062), 0xff80 },
	{ CCI_REG16(0x2064), 0x0619 }, { CCI_REG16(0x2066), 0x3c07 },
	{ CCI_REG16(0x2068), 0x90f2 }, { CCI_REG16(0x206a), 0x0011 },
	{ CCI_REG16(0x206c), 0x0619 }, { CCI_REG16(0x206e), 0x2803 },
	{ CCI_REG16(0x2070), 0x50f2 }, { CCI_REG16(0x2072), 0xfff0 },
	{ CCI_REG16(0x2074), 0x0619 }, { CCI_REG16(0x2076), 0x40b2 },
	{ CCI_REG16(0x2078), 0xb3be }, { CCI_REG16(0x207a), 0x86d0 },
	{ CCI_REG16(0x207c), 0x413a }, { CCI_REG16(0x207e), 0x413b },
	{ CCI_REG16(0x2080), 0x4130 }, { CCI_REG16(0x2082), 0x120b },
	{ CCI_REG16(0x2084), 0x120a }, { CCI_REG16(0x2086), 0x8231 },
	{ CCI_REG16(0x2088), 0x430a }, { CCI_REG16(0x208a), 0x93c2 },
	{ CCI_REG16(0x208c), 0x0c0a }, { CCI_REG16(0x208e), 0x2404 },
	{ CCI_REG16(0x2090), 0xb3d2 }, { CCI_REG16(0x2092), 0x0b05 },
	{ CCI_REG16(0x2094), 0x2401 }, { CCI_REG16(0x2096), 0x431a },
	{ CCI_REG16(0x2098), 0x403b }, { CCI_REG16(0x209a), 0x8438 },
	{ CCI_REG16(0x209c), 0x422d }, { CCI_REG16(0x209e), 0x403e },
	{ CCI_REG16(0x20a0), 0x192a }, { CCI_REG16(0x20a2), 0x403f },
	{ CCI_REG16(0x20a4), 0x86ec }, { CCI_REG16(0x20a6), 0x12ab },
	{ CCI_REG16(0x20a8), 0x422d }, { CCI_REG16(0x20aa), 0x403e },
	{ CCI_REG16(0x20ac), 0x86ec }, { CCI_REG16(0x20ae), 0x410f },
	{ CCI_REG16(0x20b0), 0x12ab }, { CCI_REG16(0x20b2), 0x930a },
	{ CCI_REG16(0x20b4), 0x2003 }, { CCI_REG16(0x20b6), 0xd3d2 },
	{ CCI_REG16(0x20b8), 0x1921 }, { CCI_REG16(0x20ba), 0x3c09 },
	{ CCI_REG16(0x20bc), 0x403d }, { CCI_REG16(0x20be), 0x0200 },
	{ CCI_REG16(0x20c0), 0x422e }, { CCI_REG16(0x20c2), 0x403f },
	{ CCI_REG16(0x20c4), 0x86ec }, { CCI_REG16(0x20c6), 0x1292 },
	{ CCI_REG16(0x20c8), 0x8448 }, { CCI_REG16(0x20ca), 0xc3d2 },
	{ CCI_REG16(0x20cc), 0x1921 }, { CCI_REG16(0x20ce), 0x1292 },
	{ CCI_REG16(0x20d0), 0xd046 }, { CCI_REG16(0x20d2), 0x403b },
	{ CCI_REG16(0x20d4), 0x8438 }, { CCI_REG16(0x20d6), 0x422d },
	{ CCI_REG16(0x20d8), 0x410e }, { CCI_REG16(0x20da), 0x403f },
	{ CCI_REG16(0x20dc), 0x86ec }, { CCI_REG16(0x20de), 0x12ab },
	{ CCI_REG16(0x20e0), 0x422d }, { CCI_REG16(0x20e2), 0x403e },
	{ CCI_REG16(0x20e4), 0x86ec }, { CCI_REG16(0x20e6), 0x403f },
	{ CCI_REG16(0x20e8), 0x192a }, { CCI_REG16(0x20ea), 0x12ab },
	{ CCI_REG16(0x20ec), 0x5231 }, { CCI_REG16(0x20ee), 0x413a },
	{ CCI_REG16(0x20f0), 0x413b }, { CCI_REG16(0x20f2), 0x4130 },
	{ CCI_REG16(0x20f4), 0x4382 }, { CCI_REG16(0x20f6), 0x052c },
	{ CCI_REG16(0x20f8), 0x4f0d }, { CCI_REG16(0x20fa), 0x930d },
	{ CCI_REG16(0x20fc), 0x3402 }, { CCI_REG16(0x20fe), 0xe33d },
	{ CCI_REG16(0x2100), 0x531d }, { CCI_REG16(0x2102), 0xf03d },
	{ CCI_REG16(0x2104), 0x07f0 }, { CCI_REG16(0x2106), 0x4d0e },
	{ CCI_REG16(0x2108), 0xc312 }, { CCI_REG16(0x210a), 0x100e },
	{ CCI_REG16(0x210c), 0x110e }, { CCI_REG16(0x210e), 0x110e },
	{ CCI_REG16(0x2110), 0x110e }, { CCI_REG16(0x2112), 0x930f },
	{ CCI_REG16(0x2114), 0x3803 }, { CCI_REG16(0x2116), 0x4ec2 },
	{ CCI_REG16(0x2118), 0x052c }, { CCI_REG16(0x211a), 0x3c04 },
	{ CCI_REG16(0x211c), 0x4ec2 }, { CCI_REG16(0x211e), 0x052d },
	{ CCI_REG16(0x2120), 0xe33d }, { CCI_REG16(0x2122), 0x531d },
	{ CCI_REG16(0x2124), 0x4d0f }, { CCI_REG16(0x2126), 0x4130 },
	{ CCI_REG16(0x2128), 0x120b }, { CCI_REG16(0x212a), 0x425f },
	{ CCI_REG16(0x212c), 0x0205 }, { CCI_REG16(0x212e), 0xc312 },
	{ CCI_REG16(0x2130), 0x104f }, { CCI_REG16(0x2132), 0x114f },
	{ CCI_REG16(0x2134), 0x114f }, { CCI_REG16(0x2136), 0x114f },
	{ CCI_REG16(0x2138), 0x114f }, { CCI_REG16(0x213a), 0x114f },
	{ CCI_REG16(0x213c), 0x4f0b }, { CCI_REG16(0x213e), 0xf31b },
	{ CCI_REG16(0x2140), 0x5b0b }, { CCI_REG16(0x2142), 0x5b0b },
	{ CCI_REG16(0x2144), 0x5b0b }, { CCI_REG16(0x2146), 0x503b },
	{ CCI_REG16(0x2148), 0xd1cc }, { CCI_REG16(0x214a), 0x1292 },
	{ CCI_REG16(0x214c), 0xd004 }, { CCI_REG16(0x214e), 0x93c2 },
	{ CCI_REG16(0x2150), 0x86bf }, { CCI_REG16(0x2152), 0x240b },
	{ CCI_REG16(0x2154), 0xb2e2 }, { CCI_REG16(0x2156), 0x0400 },
	{ CCI_REG16(0x2158), 0x2008 }, { CCI_REG16(0x215a), 0x425f },
	{ CCI_REG16(0x215c), 0x86bb }, { CCI_REG16(0x215e), 0xd36f },
	{ CCI_REG16(0x2160), 0xf37f }, { CCI_REG16(0x2162), 0x5f0f },
	{ CCI_REG16(0x2164), 0x5f0b }, { CCI_REG16(0x2166), 0x4ba2 },
	{ CCI_REG16(0x2168), 0x0402 }, { CCI_REG16(0x216a), 0x93c2 },
	{ CCI_REG16(0x216c), 0x86c1 }, { CCI_REG16(0x216e), 0x2414 },
	{ CCI_REG16(0x2170), 0x421f }, { CCI_REG16(0x2172), 0x86c6 },
	{ CCI_REG16(0x2174), 0x4fa2 }, { CCI_REG16(0x2176), 0x8606 },
	{ CCI_REG16(0x2178), 0x425f }, { CCI_REG16(0x217a), 0x86bd },
	{ CCI_REG16(0x217c), 0x425e }, { CCI_REG16(0x217e), 0x86ba },
	{ CCI_REG16(0x2180), 0x5f0f }, { CCI_REG16(0x2182), 0x5e0f },
	{ CCI_REG16(0x2184), 0x5f0f }, { CCI_REG16(0x2186), 0x4f0e },
	{ CCI_REG16(0x2188), 0x521e }, { CCI_REG16(0x218a), 0x86ca },
	{ CCI_REG16(0x218c), 0x4ea2 }, { CCI_REG16(0x218e), 0x8600 },
	{ CCI_REG16(0x2190), 0x521f }, { CCI_REG16(0x2192), 0x86cc },
	{ CCI_REG16(0x2194), 0x4fa2 }, { CCI_REG16(0x2196), 0x8602 },
	{ CCI_REG16(0x2198), 0x413b }, { CCI_REG16(0x219a), 0x4130 },
	{ CCI_REG16(0x219c), 0x8231 }, { CCI_REG16(0x219e), 0xd3d2 },
	{ CCI_REG16(0x21a0), 0x7a12 }, { CCI_REG16(0x21a2), 0xc3d2 },
	{ CCI_REG16(0x21a4), 0x0f00 }, { CCI_REG16(0x21a6), 0x422d },
	{ CCI_REG16(0x21a8), 0x403e }, { CCI_REG16(0x21aa), 0x06d6 },
	{ CCI_REG16(0x21ac), 0x410f }, { CCI_REG16(0x21ae), 0x1292 },
	{ CCI_REG16(0x21b0), 0x8438 }, { CCI_REG16(0x21b2), 0x93c2 },
	{ CCI_REG16(0x21b4), 0x86c1 }, { CCI_REG16(0x21b6), 0x243b },
	{ CCI_REG16(0x21b8), 0x421f }, { CCI_REG16(0x21ba), 0x0402 },
	{ CCI_REG16(0x21bc), 0x0b00 }, { CCI_REG16(0x21be), 0x7304 },
	{ CCI_REG16(0x21c0), 0x0000 }, { CCI_REG16(0x21c2), 0x4f82 },
	{ CCI_REG16(0x21c4), 0x0402 }, { CCI_REG16(0x21c6), 0x421f },
	{ CCI_REG16(0x21c8), 0x7100 }, { CCI_REG16(0x21ca), 0xf03f },
	{ CCI_REG16(0x21cc), 0x0003 }, { CCI_REG16(0x21ce), 0x0800 },
	{ CCI_REG16(0x21d0), 0x7a10 }, { CCI_REG16(0x21d2), 0x931f },
	{ CCI_REG16(0x21d4), 0x2425 }, { CCI_REG16(0x21d6), 0x931f },
	{ CCI_REG16(0x21d8), 0x281c }, { CCI_REG16(0x21da), 0x932f },
	{ CCI_REG16(0x21dc), 0x2414 }, { CCI_REG16(0x21de), 0x903f },
	{ CCI_REG16(0x21e0), 0x0003 }, { CCI_REG16(0x21e2), 0x240b },
	{ CCI_REG16(0x21e4), 0x425e }, { CCI_REG16(0x21e6), 0x86bb },
	{ CCI_REG16(0x21e8), 0xee0f }, { CCI_REG16(0x21ea), 0xf31f },
	{ CCI_REG16(0x21ec), 0x5f0f }, { CCI_REG16(0x21ee), 0x4f1f },
	{ CCI_REG16(0x21f0), 0xb466 }, { CCI_REG16(0x21f2), 0x9382 },
	{ CCI_REG16(0x21f4), 0x7112 }, { CCI_REG16(0x21f6), 0x27e2 },
	{ CCI_REG16(0x21f8), 0x3c1c }, { CCI_REG16(0x21fa), 0x41a2 },
	{ CCI_REG16(0x21fc), 0x06d6 }, { CCI_REG16(0x21fe), 0x4192 },
	{ CCI_REG16(0x2200), 0x0002 }, { CCI_REG16(0x2202), 0x06d8 },
	{ CCI_REG16(0x2204), 0x3fef }, { CCI_REG16(0x2206), 0x4192 },
	{ CCI_REG16(0x2208), 0x0002 }, { CCI_REG16(0x220a), 0x06da },
	{ CCI_REG16(0x220c), 0x41a2 }, { CCI_REG16(0x220e), 0x06dc },
	{ CCI_REG16(0x2210), 0x3fe9 }, { CCI_REG16(0x2212), 0x4192 },
	{ CCI_REG16(0x2214), 0x0004 }, { CCI_REG16(0x2216), 0x06da },
	{ CCI_REG16(0x2218), 0x4192 }, { CCI_REG16(0x221a), 0x0006 },
	{ CCI_REG16(0x221c), 0x06dc }, { CCI_REG16(0x221e), 0x3fe2 },
	{ CCI_REG16(0x2220), 0x4192 }, { CCI_REG16(0x2222), 0x0006 },
	{ CCI_REG16(0x2224), 0x06d6 }, { CCI_REG16(0x2226), 0x4192 },
	{ CCI_REG16(0x2228), 0x0004 }, { CCI_REG16(0x222a), 0x06d8 },
	{ CCI_REG16(0x222c), 0x3fdb }, { CCI_REG16(0x222e), 0x1292 },
	{ CCI_REG16(0x2230), 0xd058 }, { CCI_REG16(0x2232), 0x5231 },
	{ CCI_REG16(0x2234), 0x4130 }, { CCI_REG16(0x2236), 0x93c2 },
	{ CCI_REG16(0x2238), 0x86c1 }, { CCI_REG16(0x223a), 0x2427 },
	{ CCI_REG16(0x223c), 0x430c }, { CCI_REG16(0x223e), 0x4c0f },
	{ CCI_REG16(0x2240), 0x5f0f }, { CCI_REG16(0x2242), 0x5f0f },
	{ CCI_REG16(0x2244), 0x5f0f }, { CCI_REG16(0x2246), 0x5f0f },
	{ CCI_REG16(0x2248), 0x5f0f }, { CCI_REG16(0x224a), 0x4f1d },
	{ CCI_REG16(0x224c), 0x84c4 }, { CCI_REG16(0x224e), 0x4f1e },
	{ CCI_REG16(0x2250), 0x84c6 }, { CCI_REG16(0x2252), 0x4f9f },
	{ CCI_REG16(0x2254), 0x84c0 }, { CCI_REG16(0x2256), 0x84c4 },
	{ CCI_REG16(0x2258), 0x4f9f }, { CCI_REG16(0x225a), 0x84c2 },
	{ CCI_REG16(0x225c), 0x84c6 }, { CCI_REG16(0x225e), 0x4d8f },
	{ CCI_REG16(0x2260), 0x84c0 }, { CCI_REG16(0x2262), 0x4e8f },
	{ CCI_REG16(0x2264), 0x84c2 }, { CCI_REG16(0x2266), 0x4f1d },
	{ CCI_REG16(0x2268), 0x84cc }, { CCI_REG16(0x226a), 0x4f1e },
	{ CCI_REG16(0x226c), 0x84ce }, { CCI_REG16(0x226e), 0x4f9f },
	{ CCI_REG16(0x2270), 0x84c8 }, { CCI_REG16(0x2272), 0x84cc },
	{ CCI_REG16(0x2274), 0x4f9f }, { CCI_REG16(0x2276), 0x84ca },
	{ CCI_REG16(0x2278), 0x84ce }, { CCI_REG16(0x227a), 0x4d8f },
	{ CCI_REG16(0x227c), 0x84c8 }, { CCI_REG16(0x227e), 0x4e8f },
	{ CCI_REG16(0x2280), 0x84ca }, { CCI_REG16(0x2282), 0x531c },
	{ CCI_REG16(0x2284), 0x903c }, { CCI_REG16(0x2286), 0x0005 },
	{ CCI_REG16(0x2288), 0x3bda }, { CCI_REG16(0x228a), 0x1292 },
	{ CCI_REG16(0x228c), 0xd056 }, { CCI_REG16(0x228e), 0x4130 },
	{ CCI_REG16(0x2290), 0x7400 }, { CCI_REG16(0x2292), 0x8058 },
	{ CCI_REG16(0x2294), 0x1807 }, { CCI_REG16(0x2296), 0x00e0 },
	{ CCI_REG16(0x2298), 0x7002 }, { CCI_REG16(0x229a), 0x17c7 },
	{ CCI_REG16(0x229c), 0x7000 }, { CCI_REG16(0x229e), 0x1305 },
	{ CCI_REG16(0x22a0), 0x0006 }, { CCI_REG16(0x22a2), 0x001f },
	{ CCI_REG16(0x22a4), 0x0055 }, { CCI_REG16(0x22a6), 0x00db },
	{ CCI_REG16(0x22a8), 0x0012 }, { CCI_REG16(0x22aa), 0x1754 },
	{ CCI_REG16(0x22ac), 0x206f }, { CCI_REG16(0x22ae), 0x009e },
	{ CCI_REG16(0x22b0), 0x00dd }, { CCI_REG16(0x22b2), 0x5023 },
	{ CCI_REG16(0x22b4), 0x00de }, { CCI_REG16(0x22b6), 0x005b },
	{ CCI_REG16(0x22b8), 0x0119 }, { CCI_REG16(0x22ba), 0x0390 },
	{ CCI_REG16(0x22bc), 0x00d1 }, { CCI_REG16(0x22be), 0x0055 },
	{ CCI_REG16(0x22c0), 0x0040 }, { CCI_REG16(0x22c2), 0x0553 },
	{ CCI_REG16(0x22c4), 0x0456 }, { CCI_REG16(0x22c6), 0x5041 },
	{ CCI_REG16(0x22c8), 0x700d }, { CCI_REG16(0x22ca), 0x2f99 },
	{ CCI_REG16(0x22cc), 0x2318 }, { CCI_REG16(0x22ce), 0x005c },
	{ CCI_REG16(0x22d0), 0x7000 }, { CCI_REG16(0x22d2), 0x1586 },
	{ CCI_REG16(0x22d4), 0x0001 }, { CCI_REG16(0x22d6), 0x2032 },
	{ CCI_REG16(0x22d8), 0x0012 }, { CCI_REG16(0x22da), 0x0008 },
	{ CCI_REG16(0x22dc), 0x0343 }, { CCI_REG16(0x22de), 0x0148 },
	{ CCI_REG16(0x22e0), 0x2123 }, { CCI_REG16(0x22e2), 0x0046 },
	{ CCI_REG16(0x22e4), 0x05dd }, { CCI_REG16(0x22e6), 0x00de },
	{ CCI_REG16(0x22e8), 0x00dd }, { CCI_REG16(0x22ea), 0x00dc },
	{ CCI_REG16(0x22ec), 0x00de }, { CCI_REG16(0x22ee), 0x07d6 },
	{ CCI_REG16(0x22f0), 0x5061 }, { CCI_REG16(0x22f2), 0x704f },
	{ CCI_REG16(0x22f4), 0x2f99 }, { CCI_REG16(0x22f6), 0x005c },
	{ CCI_REG16(0x22f8), 0x5080 }, { CCI_REG16(0x22fa), 0x4d90 },
	{ CCI_REG16(0x22fc), 0x50a1 }, { CCI_REG16(0x22fe), 0x2122 },
	{ CCI_REG16(0x2300), 0x7800 }, { CCI_REG16(0x2302), 0xc08c },
	{ CCI_REG16(0x2304), 0x0001 }, { CCI_REG16(0x2306), 0x9038 },
	{ CCI_REG16(0x2308), 0x59f7 }, { CCI_REG16(0x230a), 0x903b },
	{ CCI_REG16(0x230c), 0x121c }, { CCI_REG16(0x230e), 0x9034 },
	{ CCI_REG16(0x2310), 0x1218 }, { CCI_REG16(0x2312), 0x8c34 },
	{ CCI_REG16(0x2314), 0x0180 }, { CCI_REG16(0x2316), 0x8dc0 },
	{ CCI_REG16(0x2318), 0x01c0 }, { CCI_REG16(0x231a), 0x7400 },
	{ CCI_REG16(0x231c), 0x8058 }, { CCI_REG16(0x231e), 0x1807 },
	{ CCI_REG16(0x2320), 0x00e0 }, { CCI_REG16(0x2322), 0x00df },
	{ CCI_REG16(0x2324), 0x0047 }, { CCI_REG16(0x2326), 0x7000 },
	{ CCI_REG16(0x2328), 0x17c5 }, { CCI_REG16(0x232a), 0x0046 },
	{ CCI_REG16(0x232c), 0x0095 }, { CCI_REG16(0x232e), 0x7000 },
	{ CCI_REG16(0x2330), 0x148c }, { CCI_REG16(0x2332), 0x005b },
	{ CCI_REG16(0x2334), 0x0014 }, { CCI_REG16(0x2336), 0x001d },
	{ CCI_REG16(0x2338), 0x216f }, { CCI_REG16(0x233a), 0x005e },
	{ CCI_REG16(0x233c), 0x00dd }, { CCI_REG16(0x233e), 0x2244 },
	{ CCI_REG16(0x2340), 0x001c }, { CCI_REG16(0x2342), 0x00de },
	{ CCI_REG16(0x2344), 0x005b }, { CCI_REG16(0x2346), 0x0519 },
	{ CCI_REG16(0x2348), 0x0150 }, { CCI_REG16(0x234a), 0x0091 },
	{ CCI_REG16(0x234c), 0x00d5 }, { CCI_REG16(0x234e), 0x0040 },
	{ CCI_REG16(0x2350), 0x0393 }, { CCI_REG16(0x2352), 0x0356 },
	{ CCI_REG16(0x2354), 0x5021 }, { CCI_REG16(0x2356), 0x700d },
	{ CCI_REG16(0x2358), 0x2f99 }, { CCI_REG16(0x235a), 0x2318 },
	{ CCI_REG16(0x235c), 0x005c }, { CCI_REG16(0x235e), 0x0006 },
	{ CCI_REG16(0x2360), 0x0016 }, { CCI_REG16(0x2362), 0x425a },
	{ CCI_REG16(0x2364), 0x0012 }, { CCI_REG16(0x2366), 0x0008 },
	{ CCI_REG16(0x2368), 0x0403 }, { CCI_REG16(0x236a), 0x01c8 },
	{ CCI_REG16(0x236c), 0x2123 }, { CCI_REG16(0x236e), 0x0046 },
	{ CCI_REG16(0x2370), 0x095d }, { CCI_REG16(0x2372), 0x00de },
	{ CCI_REG16(0x2374), 0x00dd }, { CCI_REG16(0x2376), 0x00dc },
	{ CCI_REG16(0x2378), 0x00de }, { CCI_REG16(0x237a), 0x04d6 },
	{ CCI_REG16(0x237c), 0x5041 }, { CCI_REG16(0x237e), 0x704f },
	{ CCI_REG16(0x2380), 0x2f99 }, { CCI_REG16(0x2382), 0x7000 },
	{ CCI_REG16(0x2384), 0x1702 }, { CCI_REG16(0x2386), 0x202c },
	{ CCI_REG16(0x2388), 0x0016 }, { CCI_REG16(0x238a), 0x5060 },
	{ CCI_REG16(0x238c), 0x2122 }, { CCI_REG16(0x238e), 0x7800 },
	{ CCI_REG16(0x2390), 0xc08c }, { CCI_REG16(0x2392), 0x0001 },
	{ CCI_REG16(0x2394), 0x903b }, { CCI_REG16(0x2396), 0x121c },
	{ CCI_REG16(0x2398), 0x9034 }, { CCI_REG16(0x239a), 0x1218 },
	{ CCI_REG16(0x239c), 0x8dc0 }, { CCI_REG16(0x239e), 0x01c0 },
	{ CCI_REG16(0x23a0), 0x0000 }, { CCI_REG16(0x23a2), 0xb290 },
	{ CCI_REG16(0x23a4), 0x0000 }, { CCI_REG16(0x23a6), 0xb290 },
	{ CCI_REG16(0x23a8), 0xb302 }, { CCI_REG16(0x23aa), 0x0002 },
	{ CCI_REG16(0x23ac), 0x0000 }, { CCI_REG16(0x23ae), 0xb31a },
	{ CCI_REG16(0x23b0), 0x0000 }, { CCI_REG16(0x23b2), 0xb31a },
	{ CCI_REG16(0x23b4), 0xb390 }, { CCI_REG16(0x23b6), 0x0002 },
	{ CCI_REG16(0x23b8), 0xb3a0 }, { CCI_REG16(0x23ba), 0xb3ac },
	{ CCI_REG16(0x23bc), 0xfce0 }, { CCI_REG16(0x23be), 0x0040 },
	{ CCI_REG16(0x23c0), 0x0040 }, { CCI_REG16(0x23c2), 0x0040 },
	{ CCI_REG16(0x23c4), 0x0045 }, { CCI_REG16(0x23c6), 0x004c },
	{ CCI_REG16(0x23c8), 0x0050 }, { CCI_REG16(0x23ca), 0x005a },
	{ CCI_REG16(0x23cc), 0x005d }, { CCI_REG16(0x23ce), 0x0064 },
	{ CCI_REG16(0x23d0), 0x0066 }, { CCI_REG16(0x23d2), 0x0068 },
	{ CCI_REG16(0x23d4), 0x0071 }, { CCI_REG16(0x23d6), 0x0078 },
	{ CCI_REG16(0x23d8), 0x007d }, { CCI_REG16(0x23da), 0x0087 },
	{ CCI_REG16(0x23dc), 0x008c }, { CCI_REG16(0x23de), 0x0094 },
	{ CCI_REG16(0x23e0), 0x0098 }, { CCI_REG16(0x23e2), 0x00ad },
	{ CCI_REG16(0x23e4), 0x00b0 }, { CCI_REG16(0x23e6), 0x00c3 },
	{ CCI_REG16(0x23e8), 0x00c4 }, { CCI_REG16(0x23ea), 0x00d9 },
	{ CCI_REG16(0x23ec), 0x00de }, { CCI_REG16(0x23ee), 0x00f0 },
	{ CCI_REG16(0x23f0), 0x00ff }, { CCI_REG16(0x23f2), 0x0106 },
	{ CCI_REG16(0x23f4), 0x011a }, { CCI_REG16(0x23f6), 0x0117 },
	{ CCI_REG16(0x23f8), 0x0133 }, { CCI_REG16(0x23fa), 0x0126 },
	{ CCI_REG16(0x23fc), 0x0126 }, { CCI_REG16(0x23fe), 0x0040 },
	{ CCI_REG16(0x2400), 0x0040 }, { CCI_REG16(0x2402), 0x0040 },
	{ CCI_REG16(0x2404), 0x0045 }, { CCI_REG16(0x2406), 0x004c },
	{ CCI_REG16(0x2408), 0x0050 }, { CCI_REG16(0x240a), 0x005a },
	{ CCI_REG16(0x240c), 0x005d }, { CCI_REG16(0x240e), 0x0064 },
	{ CCI_REG16(0x2410), 0x0066 }, { CCI_REG16(0x2412), 0x006b },
	{ CCI_REG16(0x2414), 0x0071 }, { CCI_REG16(0x2416), 0x0078 },
	{ CCI_REG16(0x2418), 0x007d }, { CCI_REG16(0x241a), 0x0087 },
	{ CCI_REG16(0x241c), 0x008c }, { CCI_REG16(0x241e), 0x0094 },
	{ CCI_REG16(0x2420), 0x0098 }, { CCI_REG16(0x2422), 0x00ad },
	{ CCI_REG16(0x2424), 0x00b0 }, { CCI_REG16(0x2426), 0x00c3 },
	{ CCI_REG16(0x2428), 0x00c4 }, { CCI_REG16(0x242a), 0x00d9 },
	{ CCI_REG16(0x242c), 0x00de }, { CCI_REG16(0x242e), 0x00f0 },
	{ CCI_REG16(0x2430), 0x00ff }, { CCI_REG16(0x2432), 0x0106 },
	{ CCI_REG16(0x2434), 0x011a }, { CCI_REG16(0x2436), 0x0117 },
	{ CCI_REG16(0x2438), 0x0133 }, { CCI_REG16(0x243a), 0x0126 },
	{ CCI_REG16(0x243c), 0x0126 }, { CCI_REG16(0x243e), 0x0041 },
	{ CCI_REG16(0x2440), 0x0060 }, { CCI_REG16(0x2442), 0x0124 },
	{ CCI_REG16(0x2444), 0x023b }, { CCI_REG16(0x2446), 0x05fc },
	{ CCI_REG16(0x2448), 0x0041 }, { CCI_REG16(0x244a), 0x0060 },
	{ CCI_REG16(0x244c), 0x0124 }, { CCI_REG16(0x244e), 0x023b },
	{ CCI_REG16(0x2450), 0x05fc }, { CCI_REG16(0x2452), 0x0041 },
	{ CCI_REG16(0x2454), 0x004e }, { CCI_REG16(0x2456), 0x007d },
	{ CCI_REG16(0x2458), 0x01b8 }, { CCI_REG16(0x245a), 0x05fc },
	{ CCI_REG16(0x245c), 0x0041 }, { CCI_REG16(0x245e), 0x004b },
	{ CCI_REG16(0x2460), 0x0078 }, { CCI_REG16(0x2462), 0x019d },
	{ CCI_REG16(0x2464), 0x05fc }, { CCI_REG16(0x2466), 0x72d8 },
	{ CCI_REG16(0x2468), 0x278d }, { CCI_REG16(0x0262), 0x0600 },
	{ CCI_REG16(0x026a), 0xffff }, { CCI_REG16(0x026c), 0x00ff },
	{ CCI_REG16(0x026e), 0x0000 }, { CCI_REG16(0x0360), 0x0e8e },
	{ CCI_REG16(0x040c), 0x01eb }, { CCI_REG16(0x0600), 0x1132 },
	{ CCI_REG16(0x0604), 0x8008 }, { CCI_REG16(0x0644), 0x07fe },
	{ CCI_REG16(0x0676), 0x07ff }, { CCI_REG16(0x0678), 0x0002 },
	{ CCI_REG16(0x06a8), 0x0350 }, { CCI_REG16(0x06aa), 0x0160 },
	{ CCI_REG16(0x06ac), 0x0041 }, { CCI_REG16(0x06ae), 0x03fc },
	{ CCI_REG16(0x06b4), 0x3fff }, { CCI_REG16(0x06cc), 0x00ff },
	{ CCI_REG16(0x06e2), 0xff00 }, { CCI_REG16(0x052a), 0x0000 },
	{ CCI_REG16(0x052c), 0x0000 }, { CCI_REG16(0x0f00), 0x0000 },
	{ CCI_REG16(0x0b20), 0x0100 }, { CCI_REG16(0x1102), 0x0008 },
	{ CCI_REG16(0x1106), 0x0124 }, { CCI_REG16(0x11c2), 0x0400 },
	{ CCI_REG16(0x0902), 0x0003 }, { CCI_REG16(0x0904), 0x0003 },
	{ CCI_REG16(0x0912), 0x0303 }, { CCI_REG16(0x0914), 0x0300 },
	{ CCI_REG16(0x0a04), 0xb4c5 }, { CCI_REG16(0x0a06), 0xc400 },
	{ CCI_REG16(0x0a08), 0xa881 }, { CCI_REG16(0x0a0e), 0xfec0 },
	{ CCI_REG16(0x0a12), 0x0000 }, { CCI_REG16(0x0a18), 0x0010 },
	{ CCI_REG16(0x0a20), 0x0015 }, { CCI_REG16(0x070c), 0x0000 },
	{ CCI_REG16(0x0780), 0x010e }, { CCI_REG16(0x1202), 0x1e00 },
	{ CCI_REG16(0x1204), 0xd700 }, { CCI_REG16(0x1210), 0x8028 },
	{ CCI_REG16(0x1216), 0xa0a0 }, { CCI_REG16(0x1218), 0x00a0 },
	{ CCI_REG16(0x121a), 0x0000 }, { CCI_REG16(0x121c), 0x4128 },
	{ CCI_REG16(0x121e), 0x0000 }, { CCI_REG16(0x1220), 0x0000 },
	{ CCI_REG16(0x1222), 0x28fa }, { CCI_REG16(0x105c), 0x0f0b },
	{ CCI_REG16(0x1958), 0x0041 }, { CCI_REG16(0x195a), 0x0060 },
	{ CCI_REG16(0x195c), 0x0124 }, { CCI_REG16(0x195e), 0x023b },
	{ CCI_REG16(0x1960), 0x05fc }, { CCI_REG16(0x1962), 0x0041 },
	{ CCI_REG16(0x1964), 0x0060 }, { CCI_REG16(0x1966), 0x0124 },
	{ CCI_REG16(0x1968), 0x023b }, { CCI_REG16(0x196a), 0x05fc },
	{ CCI_REG16(0x196c), 0x0041 }, { CCI_REG16(0x196e), 0x004e },
	{ CCI_REG16(0x1970), 0x007d }, { CCI_REG16(0x1972), 0x01b8 },
	{ CCI_REG16(0x1974), 0x05fc }, { CCI_REG16(0x1976), 0x0041 },
	{ CCI_REG16(0x1978), 0x004b }, { CCI_REG16(0x197a), 0x0078 },
	{ CCI_REG16(0x197c), 0x019d }, { CCI_REG16(0x197e), 0x05fc },
	{ CCI_REG16(0x1980), 0x0082 }, { CCI_REG16(0x1982), 0x001f },
	{ CCI_REG16(0x1984), 0x2006 }, { CCI_REG16(0x1986), 0x0031 },
	{ CCI_REG16(0x1988), 0x0308 }, { CCI_REG16(0x198a), 0x0000 },
	{ CCI_REG16(0x198c), 0x0f86 }, { CCI_REG16(0x198e), 0x0000 },
	{ CCI_REG16(0x1990), 0x310d }, { CCI_REG16(0x1992), 0x0000 },
	{ CCI_REG16(0x1994), 0x3e88 }, { CCI_REG16(0x1996), 0x0002 },
	{ CCI_REG16(0x19c0), 0x0082 }, { CCI_REG16(0x19c2), 0x001f },
	{ CCI_REG16(0x19c4), 0x2006 }, { CCI_REG16(0x19c6), 0x0031 },
	{ CCI_REG16(0x19c8), 0x0308 }, { CCI_REG16(0x19ca), 0x0000 },
	{ CCI_REG16(0x19cc), 0x0f86 }, { CCI_REG16(0x19ce), 0x0000 },
	{ CCI_REG16(0x19d0), 0x310d }, { CCI_REG16(0x19d2), 0x0000 },
	{ CCI_REG16(0x19d4), 0x3e88 }, { CCI_REG16(0x19d6), 0x0002 },
	{ CCI_REG16(0x1a00), 0x0071 }, { CCI_REG16(0x1a02), 0x0053 },
	{ CCI_REG16(0x1a04), 0x0000 }, { CCI_REG16(0x1a06), 0x0016 },
	{ CCI_REG16(0x1a08), 0x01b7 }, { CCI_REG16(0x1a0a), 0x0000 },
	{ CCI_REG16(0x1a0c), 0x034b }, { CCI_REG16(0x1a0e), 0x0000 },
	{ CCI_REG16(0x1a10), 0x171e }, { CCI_REG16(0x1a12), 0x0000 },
	{ CCI_REG16(0x1a14), 0x0999 }, { CCI_REG16(0x1a16), 0x0002 },
	{ CCI_REG16(0x1a40), 0x008a }, { CCI_REG16(0x1a42), 0x005e },
	{ CCI_REG16(0x1a44), 0x0000 }, { CCI_REG16(0x1a46), 0x0012 },
	{ CCI_REG16(0x1a48), 0x01e5 }, { CCI_REG16(0x1a4a), 0x0000 },
	{ CCI_REG16(0x1a4c), 0x03ce }, { CCI_REG16(0x1a4e), 0x0000 },
	{ CCI_REG16(0x1a50), 0x1853 }, { CCI_REG16(0x1a52), 0x0000 },
	{ CCI_REG16(0x1a54), 0x0030 }, { CCI_REG16(0x1a56), 0x0000 },
	{ CCI_REG16(0x19bc), 0x2000 }, { CCI_REG16(0x19fc), 0x2000 },
	{ CCI_REG16(0x1a3c), 0x2000 }, { CCI_REG16(0x1a7c), 0x2000 },
	{ CCI_REG16(0x361c), 0x0000 }, { CCI_REG16(0x027e), 0x0100 },
};

/* 840 Mbps per lane */
static const struct cci_reg_sequence hi1634q_2320x1740_30fps[] = {
	{ CCI_REG16(0x0b00), 0x0000 }, { CCI_REG16(0x0204), 0x0408 },
	{ CCI_REG16(0x0206), 0x02c6 }, { CCI_REG16(0x020a), 0x0ea6 },
	{ CCI_REG16(0x020e), 0x0eaa }, { CCI_REG16(0x0224), 0x0038 },
	{ CCI_REG16(0x022a), 0x0016 }, { CCI_REG16(0x022c), 0x0e2a },
	{ CCI_REG16(0x022e), 0x0dd6 }, { CCI_REG16(0x0234), 0x2222 },
	{ CCI_REG16(0x0236), 0x2222 }, { CCI_REG16(0x0238), 0x2222 },
	{ CCI_REG16(0x023a), 0x2222 }, { CCI_REG16(0x0268), 0x0108 },
	{ CCI_REG16(0x0400), 0x0e10 }, { CCI_REG16(0x0404), 0x0008 },
	{ CCI_REG16(0x0406), 0x1244 }, { CCI_REG16(0x0408), 0x0001 },
	{ CCI_REG16(0x040e), 0x0200 }, { CCI_REG16(0x0440), 0x011b },
	{ CCI_REG16(0x0d00), 0x4000 }, { CCI_REG16(0x0d28), 0x0004 },
	{ CCI_REG16(0x0d2a), 0x0923 }, { CCI_REG16(0x0602), 0x3112 },
	{ CCI_REG16(0x0608), 0x0248 }, { CCI_REG16(0x067a), 0x0303 },
	{ CCI_REG16(0x067c), 0x0303 }, { CCI_REG16(0x06de), 0x0303 },
	{ CCI_REG16(0x06e0), 0x0303 }, { CCI_REG16(0x06e4), 0x8a00 },
	{ CCI_REG16(0x06e6), 0x8a00 }, { CCI_REG16(0x06e8), 0x8a00 },
	{ CCI_REG16(0x06ea), 0x8a00 }, { CCI_REG16(0x0524), 0x5858 },
	{ CCI_REG16(0x0526), 0x5858 }, { CCI_REG16(0x0f04), 0x0008 },
	{ CCI_REG16(0x0f06), 0x0002 }, { CCI_REG16(0x0f08), 0x0011 },
	{ CCI_REG16(0x0f0a), 0x2233 }, { CCI_REG16(0x0b04), 0x009c },
	{ CCI_REG16(0x0b12), 0x0910 }, { CCI_REG16(0x0b14), 0x06cc },
	{ CCI_REG16(0x0b30), 0x0000 }, { CCI_REG16(0x1100), 0x1100 },
	{ CCI_REG16(0x1108), 0x0002 }, { CCI_REG16(0x1116), 0x0000 },
	{ CCI_REG16(0x1118), 0x0008 }, { CCI_REG16(0x0a0a), 0x8388 },
	{ CCI_REG16(0x0a10), 0xb040 }, { CCI_REG16(0x0a1e), 0x0013 },
	{ CCI_REG16(0x0c00), 0x0021 }, { CCI_REG16(0x0c14), 0x0008 },
	{ CCI_REG16(0x0c16), 0x0002 }, { CCI_REG16(0x0c18), 0x0920 },
	{ CCI_REG16(0x0c1a), 0x0700 }, { CCI_REG16(0x0708), 0x6f81 },
	{ CCI_REG16(0x0736), 0x0050 }, { CCI_REG16(0x0738), 0x0002 },
	{ CCI_REG16(0x073c), 0x0700 }, { CCI_REG16(0x0746), 0x00d2 },
	{ CCI_REG16(0x0748), 0x0002 }, { CCI_REG16(0x074a), 0x0900 },
	{ CCI_REG16(0x074c), 0x0100 }, { CCI_REG16(0x074e), 0x0100 },
	{ CCI_REG16(0x1200), 0x4946 }, { CCI_REG16(0x1206), 0x1800 },
	{ CCI_REG16(0x122e), 0x0490 }, { CCI_REG16(0x1230), 0x0248 },
	{ CCI_REG16(0x1000), 0x0300 }, { CCI_REG16(0x1002), 0xc311 },
	{ CCI_REG16(0x1004), 0x2bb0 }, { CCI_REG16(0x1010), 0x06ba },
	{ CCI_REG16(0x1012), 0x008a }, { CCI_REG16(0x1020), 0xc107 },
	{ CCI_REG16(0x1022), 0x081f }, { CCI_REG16(0x1024), 0x0509 },
	{ CCI_REG16(0x1026), 0x0b0a }, { CCI_REG16(0x1028), 0x1409 },
	{ CCI_REG16(0x102a), 0x0c0a }, { CCI_REG16(0x102c), 0x1500 },
	{ CCI_REG16(0x1062), 0x3000 }, { CCI_REG16(0x1066), 0x06dd },
	{ CCI_REG16(0x1600), 0x0400 },
};

/* A line takes 710 periods of an 80 MHz clock: hts is that at the pixel rate */
static const struct hi1634q_mode hi1634q_modes[] = {
	{	/* 2x2 binning */
		.width = 2320,
		.height = 1740,
		.hts = 2982,
		.vts = 3754,
		.link_freq_index = 0,
		.isp = 0x009c,
		.regs = hi1634q_2320x1740_30fps,
		.num_regs = ARRAY_SIZE(hi1634q_2320x1740_30fps),
	},
};

static u64 hi1634q_pixel_rate(const struct hi1634q_mode *mode)
{
	return div_u64(hi1634q_link_freq_menu[mode->link_freq_index] * 2 *
		       HI1634Q_DATA_LANES, 10);
}

static int hi1634q_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct hi1634q *hi1634q = container_of(ctrl->handler, struct hi1634q,
					       ctrl_handler);
	const struct hi1634q_mode *mode = hi1634q->mode;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		/* The longest exposure follows the frame's length */
		ret = __v4l2_ctrl_modify_range(hi1634q->exposure,
					       hi1634q->exposure->minimum,
					       mode->height + ctrl->val -
					       HI1634Q_EXPOSURE_MARGIN,
					       hi1634q->exposure->step,
					       hi1634q->exposure->default_value);
		if (ret)
			return ret;
	}

	/* The controls are written when the sensor starts, if it is off now */
	if (!pm_runtime_get_if_active(hi1634q->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(hi1634q->regmap, HI1634Q_REG_AGAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(hi1634q->regmap, HI1634Q_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(hi1634q->regmap, HI1634Q_REG_VTS,
			  mode->height + ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(hi1634q->regmap, HI1634Q_REG_ISP,
			  mode->isp | (ctrl->val ? HI1634Q_ISP_TEST_PATTERN : 0),
			  &ret);
		cci_write(hi1634q->regmap, HI1634Q_REG_TEST_PATTERN,
			  ctrl->val << HI1634Q_TEST_PATTERN_SHIFT, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(hi1634q->dev);

	return ret;
}

static const struct v4l2_ctrl_ops hi1634q_ctrl_ops = {
	.s_ctrl = hi1634q_set_ctrl,
};

static int hi1634q_init_controls(struct hi1634q *hi1634q)
{
	struct v4l2_ctrl_handler *hdl = &hi1634q->ctrl_handler;
	const struct hi1634q_mode *mode = hi1634q->mode;
	struct v4l2_fwnode_device_properties props;
	s64 rate = hi1634q_pixel_rate(mode);
	u32 hblank = mode->hts - mode->width;
	u32 vblank = mode->vts - mode->height;
	int ret;

	v4l2_ctrl_handler_init(hdl, 9);

	hi1634q->link_freq =
		v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(hi1634q_link_freq_menu) - 1,
				       mode->link_freq_index,
				       hi1634q_link_freq_menu);
	if (hi1634q->link_freq)
		hi1634q->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	hi1634q->pixel_rate = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
						rate, rate, 1, rate);

	hi1634q->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
					    hblank, hblank, 1, hblank);
	if (hi1634q->hblank)
		hi1634q->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* Before the vblank, whose setup changes its range */
	hi1634q->exposure = v4l2_ctrl_new_std(hdl, &hi1634q_ctrl_ops,
					      V4L2_CID_EXPOSURE,
					      HI1634Q_EXPOSURE_MIN,
					      mode->vts - HI1634Q_EXPOSURE_MARGIN,
					      HI1634Q_EXPOSURE_STEP,
					      mode->vts - HI1634Q_EXPOSURE_MARGIN);

	hi1634q->vblank = v4l2_ctrl_new_std(hdl, &hi1634q_ctrl_ops,
					    V4L2_CID_VBLANK, vblank,
					    HI1634Q_VTS_MAX - mode->height, 1,
					    vblank);

	v4l2_ctrl_new_std(hdl, &hi1634q_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  HI1634Q_AGAIN_MIN, HI1634Q_AGAIN_MAX,
			  HI1634Q_AGAIN_STEP, HI1634Q_AGAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdl, &hi1634q_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(hi1634q_test_pattern_menu) - 1,
				     0, 0, hi1634q_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(hi1634q->dev, &props);
	if (ret)
		goto free_handler;

	/* Reports the handler's earlier errors too */
	ret = v4l2_ctrl_new_fwnode_properties(hdl, &hi1634q_ctrl_ops, &props);
	if (ret)
		goto free_handler;

	hi1634q->sd.ctrl_handler = hdl;

	return 0;

free_handler:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int hi1634q_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct hi1634q *hi1634q = to_hi1634q(sd);
	int ret;

	ret = pm_runtime_resume_and_get(hi1634q->dev);
	if (ret)
		return ret;

	cci_multi_reg_write(hi1634q->regmap, hi1634q_init_regs,
			    ARRAY_SIZE(hi1634q_init_regs), &ret);
	cci_multi_reg_write(hi1634q->regmap, hi1634q->mode->regs,
			    hi1634q->mode->num_regs, &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(hi1634q->sd.ctrl_handler);
	cci_write(hi1634q->regmap, HI1634Q_REG_MODE_SELECT,
		  HI1634Q_MODE_STREAMING, &ret);
	if (ret)
		goto error;

	return 0;

error:
	dev_err(hi1634q->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(hi1634q->dev);

	return ret;
}

static int hi1634q_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct hi1634q *hi1634q = to_hi1634q(sd);
	int ret;

	ret = cci_write(hi1634q->regmap, HI1634Q_REG_MODE_SELECT,
			HI1634Q_MODE_STANDBY, NULL);
	if (ret)
		dev_err(hi1634q->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(hi1634q->dev);

	return ret;
}

static void hi1634q_update_pad_format(const struct hi1634q_mode *mode,
				      struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int hi1634q_set_pad_format(struct v4l2_subdev *sd,
				  const struct v4l2_subdev_client_info *ci,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_format *fmt)
{
	struct hi1634q *hi1634q = to_hi1634q(sd);
	const struct hi1634q_mode *mode;
	u32 hblank, vblank;
	s64 rate;
	int ret;

	mode = v4l2_find_nearest_size(hi1634q_modes, ARRAY_SIZE(hi1634q_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && hi1634q->mode != mode &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	hi1634q_update_pad_format(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || hi1634q->mode == mode)
		return 0;

	hi1634q->mode = mode;

	ret = __v4l2_ctrl_s_ctrl(hi1634q->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	rate = hi1634q_pixel_rate(mode);
	ret = __v4l2_ctrl_modify_range(hi1634q->pixel_rate, rate, rate, 1, rate);
	if (ret)
		return ret;

	hblank = mode->hts - mode->width;
	ret = __v4l2_ctrl_modify_range(hi1634q->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		return ret;

	vblank = mode->vts - mode->height;
	ret = __v4l2_ctrl_modify_range(hi1634q->vblank, vblank,
				       HI1634Q_VTS_MAX - mode->height, 1,
				       vblank);
	if (ret)
		return ret;

	return __v4l2_ctrl_s_ctrl(hi1634q->vblank, vblank);
}

static int hi1634q_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;

	return 0;
}

static int hi1634q_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(hi1634q_modes) ||
	    fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = hi1634q_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = hi1634q_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int hi1634q_get_selection(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		/* The mode bins the whole array */
		sel->r = (struct v4l2_rect){ 0, 0, 4640, 3480 };
		return 0;
	default:
		return -EINVAL;
	}
}

static int hi1634q_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	hi1634q_update_pad_format(&hi1634q_modes[0],
				  v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops hi1634q_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops hi1634q_pad_ops = {
	.set_fmt = hi1634q_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = hi1634q_get_selection,
	.enum_mbus_code = hi1634q_enum_mbus_code,
	.enum_frame_size = hi1634q_enum_frame_size,
	.enable_streams = hi1634q_enable_streams,
	.disable_streams = hi1634q_disable_streams,
};

static const struct v4l2_subdev_ops hi1634q_subdev_ops = {
	.video = &hi1634q_video_ops,
	.pad = &hi1634q_pad_ops,
};

static const struct v4l2_subdev_internal_ops hi1634q_internal_ops = {
	.init_state = hi1634q_init_state,
};

static const struct media_entity_operations hi1634q_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int hi1634q_identify(struct hi1634q *hi1634q)
{
	u64 id;
	int ret;

	ret = cci_read(hi1634q->regmap, HI1634Q_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(hi1634q->dev, ret,
				     "failed to read the chip id\n");

	if (id != HI1634Q_CHIP_ID)
		return dev_err_probe(hi1634q->dev, -ENODEV,
				     "chip id is %#llx, not %#x\n", id,
				     HI1634Q_CHIP_ID);

	return 0;
}

static int hi1634q_check_hwcfg(struct hi1634q *hi1634q)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *ep;
	unsigned long freqs;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(hi1634q->dev), NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != HI1634Q_DATA_LANES) {
		ret = -EINVAL;
		goto free_endpoint;
	}

	ret = v4l2_link_freq_to_bitmap(hi1634q->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       hi1634q_link_freq_menu,
				       ARRAY_SIZE(hi1634q_link_freq_menu),
				       &freqs);
	if (!ret && freqs != GENMASK(ARRAY_SIZE(hi1634q_link_freq_menu) - 1, 0))
		ret = -EINVAL;

free_endpoint:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

/*
 * The vendor's order. Up: MCLK, reset held 2 ms, VIO, VDIG and VANA 1 ms
 * apart, reset released. Down: reset, MCLK, VANA, VDIG, VIO, 1 ms apart.
 */
static int hi1634q_power_on(struct device *dev)
{
	struct hi1634q *hi1634q = to_hi1634q(dev_get_drvdata(dev));
	int i, ret;

	gpiod_set_value_cansleep(hi1634q->reset_gpio, 1);

	ret = clk_prepare_enable(hi1634q->mclk);
	if (ret)
		return ret;
	fsleep(3 * USEC_PER_MSEC);

	for (i = 0; i < ARRAY_SIZE(hi1634q->supplies); i++) {
		ret = regulator_enable(hi1634q->supplies[i].consumer);
		if (ret)
			goto disable;
		fsleep(USEC_PER_MSEC);
	}

	gpiod_set_value_cansleep(hi1634q->reset_gpio, 0);
	/* The vendor waits 1 ms; the others of this family are given 5 to 10 */
	fsleep(10 * USEC_PER_MSEC);

	return 0;

disable:
	while (--i >= 0)
		regulator_disable(hi1634q->supplies[i].consumer);
	clk_disable_unprepare(hi1634q->mclk);

	return ret;
}

static int hi1634q_power_off(struct device *dev)
{
	struct hi1634q *hi1634q = to_hi1634q(dev_get_drvdata(dev));
	int i;

	gpiod_set_value_cansleep(hi1634q->reset_gpio, 1);
	fsleep(USEC_PER_MSEC);

	clk_disable_unprepare(hi1634q->mclk);
	fsleep(USEC_PER_MSEC);

	for (i = ARRAY_SIZE(hi1634q->supplies) - 1; i >= 0; i--) {
		regulator_disable(hi1634q->supplies[i].consumer);
		fsleep(USEC_PER_MSEC);
	}

	return 0;
}

static int hi1634q_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct hi1634q *hi1634q;
	unsigned long freq;
	unsigned int i;
	int ret;

	hi1634q = devm_kzalloc(dev, sizeof(*hi1634q), GFP_KERNEL);
	if (!hi1634q)
		return -ENOMEM;

	hi1634q->dev = dev;
	hi1634q->mode = &hi1634q_modes[0];
	v4l2_i2c_subdev_init(&hi1634q->sd, client, &hi1634q_subdev_ops);

	hi1634q->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(hi1634q->regmap))
		return dev_err_probe(dev, PTR_ERR(hi1634q->regmap),
				     "failed to init CCI\n");

	hi1634q->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(hi1634q->mclk))
		return dev_err_probe(dev, PTR_ERR(hi1634q->mclk),
				     "failed to get MCLK\n");

	freq = clk_get_rate(hi1634q->mclk);
	if (freq != HI1634Q_MCLK_FREQ)
		return dev_err_probe(dev, -EINVAL,
				     "MCLK rate %lu is not supported\n", freq);

	ret = hi1634q_check_hwcfg(hi1634q);
	if (ret)
		return dev_err_probe(dev, ret,
				     "invalid endpoint configuration\n");

	hi1634q->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						      GPIOD_OUT_HIGH);
	if (IS_ERR(hi1634q->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(hi1634q->reset_gpio),
				     "failed to get the reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(hi1634q_supply_names); i++)
		hi1634q->supplies[i].supply = hi1634q_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(hi1634q->supplies),
				      hi1634q->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the supplies\n");

	/* The chip id can only be read with the sensor on */
	ret = hi1634q_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = hi1634q_identify(hi1634q);
	if (ret)
		goto power_off;

	ret = hi1634q_init_controls(hi1634q);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto power_off;
	}

	hi1634q->sd.state_lock = hi1634q->ctrl_handler.lock;
	hi1634q->sd.internal_ops = &hi1634q_internal_ops;
	hi1634q->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	hi1634q->sd.entity.ops = &hi1634q_entity_ops;
	hi1634q->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	hi1634q->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&hi1634q->sd.entity, 1, &hi1634q->pad);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init the media pad\n");
		goto free_handler;
	}

	ret = v4l2_subdev_init_finalize(&hi1634q->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init the subdev\n");
		goto cleanup_entity;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&hi1634q->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the subdev\n");
		goto cleanup_subdev;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

cleanup_subdev:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&hi1634q->sd);
cleanup_entity:
	media_entity_cleanup(&hi1634q->sd.entity);
free_handler:
	v4l2_ctrl_handler_free(&hi1634q->ctrl_handler);
power_off:
	hi1634q_power_off(dev);

	return ret;
}

static void hi1634q_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct hi1634q *hi1634q = to_hi1634q(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&hi1634q->ctrl_handler);

	pm_runtime_disable(hi1634q->dev);
	if (!pm_runtime_status_suspended(hi1634q->dev)) {
		hi1634q_power_off(hi1634q->dev);
		pm_runtime_set_suspended(hi1634q->dev);
	}
}

static const struct dev_pm_ops hi1634q_pm_ops = {
	SET_RUNTIME_PM_OPS(hi1634q_power_off, hi1634q_power_on, NULL)
};

static const struct of_device_id hi1634q_of_match[] = {
	{ .compatible = "hynix,hi1634q" },
	{ }
};
MODULE_DEVICE_TABLE(of, hi1634q_of_match);

static struct i2c_driver hi1634q_i2c_driver = {
	.driver = {
		.name = "hi1634q",
		.pm = &hi1634q_pm_ops,
		.of_match_table = hi1634q_of_match,
	},
	.probe = hi1634q_probe,
	.remove = hi1634q_remove,
};
module_i2c_driver(hi1634q_i2c_driver);

MODULE_DESCRIPTION("Hynix Hi-1634Q image sensor driver");
MODULE_LICENSE("GPL");
