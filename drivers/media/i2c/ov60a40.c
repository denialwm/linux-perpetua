// SPDX-License-Identifier: GPL-2.0
/*
 * OmniVision OV60A40 image sensor driver
 *
 * Register tables are the Motorola Edge 40 Pro (rtwo) stock module settings
 * for its front camera. Driver structure follows ov50e40.c.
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
 * The MIPI PLL makes 1000 Msymbol/s per trio from the 24 MHz MCLK, a
 * 500 MHz C-PHY link frequency. Three trios carry 16 bits per 7 symbols
 * each: 686 Mpixel/s of 10 bits.
 */
#define OV60A40_LINK_FREQ_500MHZ	(500 * HZ_PER_MHZ)
#define OV60A40_PIXEL_RATE		(OV60A40_LINK_FREQ_500MHZ * 2 * \
					 OV60A40_TRIOS * 16 / 7 / 10)
#define OV60A40_MCLK_FREQ_24MHZ	(24 * HZ_PER_MHZ)
#define OV60A40_TRIOS			3

#define OV60A40_REG_CHIP_ID		CCI_REG16(0x300b)
#define OV60A40_CHIP_ID			0x6041

#define OV60A40_REG_SOFTWARE_RESET	CCI_REG8(0x0103)

#define OV60A40_REG_MODE_SELECT		CCI_REG8(0x0100)
#define OV60A40_MODE_STREAMING		BIT(0)

#define OV60A40_REG_EXPOSURE		CCI_REG24(0x3500)
#define OV60A40_EXPOSURE_MIN		4
#define OV60A40_EXPOSURE_STEP		1
#define OV60A40_EXPOSURE_MARGIN		16

/* Analogue gain, 1/256 steps from 0x0100 = 1x to 0x0ff0 = 15.94x. */
#define OV60A40_REG_AGAIN		CCI_REG16(0x3508)
#define OV60A40_AGAIN_MIN		0x0100
#define OV60A40_AGAIN_MAX		0x0ff0
#define OV60A40_AGAIN_STEP		1
#define OV60A40_AGAIN_DEFAULT		0x0100

#define OV60A40_REG_VTS			CCI_REG16(0x380e)
#define OV60A40_VTS_MAX			0x7fff

#define to_ov60a40(_sd)			container_of(_sd, struct ov60a40, sd)

static const s64 ov60a40_link_freq_menu[] = {
	OV60A40_LINK_FREQ_500MHZ,
};

struct ov60a40_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct ov60a40_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	u32 exposure;

	const struct ov60a40_reg_list reg_list;
};

/* Stock power-up order */
static const char * const ov60a40_supply_names[] = {
	"avdd",		/* Analog power */
	"dvdd",		/* Digital core power */
	"dovdd",	/* Digital I/O power */
};

#define OV60A40_NUM_SUPPLIES	ARRAY_SIZE(ov60a40_supply_names)

struct ov60a40 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[OV60A40_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct ov60a40_mode *mode;
};

/* Global init, after the software reset */
static const struct cci_reg_sequence ov60a40_init[] = {
	{ CCI_REG8(0x0102), 0x01 },
	{ CCI_REG8(0x0304), 0x00 },
	{ CCI_REG8(0x0305), 0xe1 },
	{ CCI_REG8(0x0316), 0x24 },
	{ CCI_REG8(0x0325), 0xe0 },
	{ CCI_REG8(0x0344), 0x02 },
	{ CCI_REG8(0x0345), 0x1c },
	{ CCI_REG8(0x034b), 0x04 },
	{ CCI_REG8(0x034f), 0xc4 },
	{ CCI_REG8(0x0361), 0x07 },
	{ CCI_REG8(0x8001), 0x05 },
	{ CCI_REG8(0x8003), 0x38 },
	{ CCI_REG8(0x8005), 0x3d },
	{ CCI_REG8(0x8007), 0x3f },
	{ CCI_REG8(0x8009), 0x43 },
	{ CCI_REG8(0x800b), 0x52 },
	{ CCI_REG8(0x800d), 0x7b },
	{ CCI_REG8(0x800f), 0x7d },
	{ CCI_REG8(0x8011), 0x7f },
	{ CCI_REG8(0x8013), 0x81 },
	{ CCI_REG8(0x8015), 0x85 },
	{ CCI_REG8(0x8017), 0x89 },
	{ CCI_REG8(0x8019), 0x8b },
	{ CCI_REG8(0x801b), 0xa5 },
	{ CCI_REG8(0x8031), 0x04 },
	{ CCI_REG8(0x8033), 0x31 },
	{ CCI_REG8(0x8035), 0x09 },
	{ CCI_REG8(0x8037), 0x05 },
	{ CCI_REG8(0x8039), 0x29 },
	{ CCI_REG8(0x803b), 0x1d },
	{ CCI_REG8(0x803d), 0x30 },
	{ CCI_REG8(0x803f), 0x02 },
	{ CCI_REG8(0x8041), 0x22 },
	{ CCI_REG8(0x8043), 0x02 },
	{ CCI_REG8(0x8045), 0x12 },
	{ CCI_REG8(0x8047), 0x12 },
	{ CCI_REG8(0x8049), 0x37 },
	{ CCI_REG8(0x804b), 0x50 },
	{ CCI_REG8(0x8064), 0xa8 },
	{ CCI_REG8(0x8066), 0x00 },
	{ CCI_REG8(0x8081), 0x84 },
	{ CCI_REG8(0x8085), 0x86 },
	{ CCI_REG8(0x8089), 0x2a },
	{ CCI_REG8(0x808d), 0x2c },
	{ CCI_REG8(0x8091), 0x20 },
	{ CCI_REG8(0x8095), 0x22 },
	{ CCI_REG8(0x8099), 0x21 },
	{ CCI_REG8(0x809d), 0x23 },
	{ CCI_REG8(0x80a1), 0x22 },
	{ CCI_REG8(0x80a5), 0x24 },
	{ CCI_REG8(0x80a9), 0x23 },
	{ CCI_REG8(0x80ad), 0x25 },
	{ CCI_REG8(0x80b1), 0x24 },
	{ CCI_REG8(0x80b5), 0x26 },
	{ CCI_REG8(0x80b9), 0xbc },
	{ CCI_REG8(0x80bd), 0xbe },
	{ CCI_REG8(0x80c1), 0xbc },
	{ CCI_REG8(0x80c5), 0xbe },
	{ CCI_REG8(0x80c9), 0xbd },
	{ CCI_REG8(0x80cd), 0xbf },
	{ CCI_REG8(0x80d1), 0xbd },
	{ CCI_REG8(0x80d5), 0xbf },
	{ CCI_REG8(0x80d9), 0xbe },
	{ CCI_REG8(0x80dd), 0xc0 },
	{ CCI_REG8(0x80e1), 0xbe },
	{ CCI_REG8(0x80e5), 0xc0 },
	{ CCI_REG8(0x80e9), 0xbf },
	{ CCI_REG8(0x80ed), 0xc1 },
	{ CCI_REG8(0x80f1), 0xbf },
	{ CCI_REG8(0x80f5), 0xc1 },
	{ CCI_REG8(0x80fd), 0x01 },
	{ CCI_REG8(0x8105), 0x01 },
	{ CCI_REG8(0x8109), 0x01 },
	{ CCI_REG8(0x8111), 0x01 },
	{ CCI_REG8(0x8115), 0x30 },
	{ CCI_REG8(0x8119), 0x7a },
	{ CCI_REG8(0x811b), 0xbc },
	{ CCI_REG8(0x811d), 0x0f },
	{ CCI_REG8(0x811f), 0x82 },
	{ CCI_REG8(0x8121), 0x11 },
	{ CCI_REG8(0x8123), 0x84 },
	{ CCI_REG8(0x8125), 0x6c },
	{ CCI_REG8(0x8127), 0xc0 },
	{ CCI_REG8(0x8129), 0x22 },
	{ CCI_REG8(0x812b), 0x86 },
	{ CCI_REG8(0x812d), 0x6c },
	{ CCI_REG8(0x812f), 0xc0 },
	{ CCI_REG8(0x8131), 0xbc },
	{ CCI_REG8(0x8135), 0x0d },
	{ CCI_REG8(0x8139), 0x7a },
	{ CCI_REG8(0x813d), 0x80 },
	{ CCI_REG8(0x8141), 0x7a },
	{ CCI_REG8(0x8143), 0xbc },
	{ CCI_REG8(0x8145), 0x0f },
	{ CCI_REG8(0x8147), 0x82 },
	{ CCI_REG8(0x8149), 0x00 },
	{ CCI_REG8(0x814d), 0x01 },
	{ CCI_REG8(0x8151), 0xbc },
	{ CCI_REG8(0x8155), 0x0d },
	{ CCI_REG8(0x8159), 0x7a },
	{ CCI_REG8(0x815b), 0x00 },
	{ CCI_REG8(0x815d), 0x7c },
	{ CCI_REG8(0x815f), 0x00 },
	{ CCI_REG8(0x8161), 0x69 },
	{ CCI_REG8(0x8165), 0xbe },
	{ CCI_REG8(0x8169), 0x10 },
	{ CCI_REG8(0x816d), 0x6c },
	{ CCI_REG8(0x8171), 0x69 },
	{ CCI_REG8(0x8173), 0xbe },
	{ CCI_REG8(0x8175), 0x24 },
	{ CCI_REG8(0x8177), 0x88 },
	{ CCI_REG8(0x8179), 0xbe },
	{ CCI_REG8(0x817d), 0x25 },
	{ CCI_REG8(0x8181), 0xc6 },
	{ CCI_REG8(0x8185), 0xc8 },
	{ CCI_REG8(0x8189), 0xc6 },
	{ CCI_REG8(0x818d), 0xc8 },
	{ CCI_REG8(0x8191), 0x79 },
	{ CCI_REG8(0x8195), 0xc6 },
	{ CCI_REG8(0x8199), 0x8a },
	{ CCI_REG8(0x81a1), 0x67 },
	{ CCI_REG8(0x81a9), 0xbc },
	{ CCI_REG8(0x81ad), 0x16 },
	{ CCI_REG8(0x81b1), 0x10 },
	{ CCI_REG8(0x81b5), 0xbc },
	{ CCI_REG8(0x81b9), 0xbc },
	{ CCI_REG8(0x81bd), 0x16 },
	{ CCI_REG8(0x81c1), 0x10 },
	{ CCI_REG8(0x81c5), 0xbc },
	{ CCI_REG8(0x81c9), 0x06 },
	{ CCI_REG8(0x81cd), 0x24 },
	{ CCI_REG8(0x81d1), 0x06 },
	{ CCI_REG8(0x81d5), 0x24 },
	{ CCI_REG8(0x81d9), 0x01 },
	{ CCI_REG8(0x81db), 0x00 },
	{ CCI_REG8(0x81e1), 0x00 },
	{ CCI_REG8(0x81e3), 0x00 },
	{ CCI_REG8(0x81e9), 0x24 },
	{ CCI_REG8(0x81ed), 0xbe },
	{ CCI_REG8(0x81f1), 0xbe },
	{ CCI_REG8(0x81f5), 0x16 },
	{ CCI_REG8(0x81f9), 0x10 },
	{ CCI_REG8(0x81fd), 0xbe },
	{ CCI_REG8(0x8201), 0xbe },
	{ CCI_REG8(0x8205), 0x16 },
	{ CCI_REG8(0x8209), 0x10 },
	{ CCI_REG8(0x820d), 0xbe },
	{ CCI_REG8(0x8211), 0xbe },
	{ CCI_REG8(0x8215), 0x16 },
	{ CCI_REG8(0x8219), 0x10 },
	{ CCI_REG8(0x821d), 0xbe },
	{ CCI_REG8(0x8221), 0xbe },
	{ CCI_REG8(0x8225), 0x16 },
	{ CCI_REG8(0x8229), 0x10 },
	{ CCI_REG8(0x822d), 0xbe },
	{ CCI_REG8(0x8231), 0x3e },
	{ CCI_REG8(0x8235), 0xbe },
	{ CCI_REG8(0x8239), 0x3b },
	{ CCI_REG8(0x823d), 0xbe },
	{ CCI_REG8(0x8241), 0x01 },
	{ CCI_REG8(0x8243), 0x00 },
	{ CCI_REG8(0x8249), 0x00 },
	{ CCI_REG8(0x824b), 0x00 },
	{ CCI_REG8(0x8251), 0xbe },
	{ CCI_REG8(0x8255), 0x2c },
	{ CCI_REG8(0x8259), 0x26 },
	{ CCI_REG8(0x825d), 0xbe },
	{ CCI_REG8(0x8261), 0xbe },
	{ CCI_REG8(0x8265), 0x40 },
	{ CCI_REG8(0x8269), 0x4d },
	{ CCI_REG8(0x826b), 0xa0 },
	{ CCI_REG8(0x8271), 0x6c },
	{ CCI_REG8(0x8273), 0xbe },
	{ CCI_REG8(0x8279), 0x4d },
	{ CCI_REG8(0x827b), 0xa0 },
	{ CCI_REG8(0x8281), 0x6c },
	{ CCI_REG8(0x8283), 0xbe },
	{ CCI_REG8(0x8289), 0x24 },
	{ CCI_REG8(0x828d), 0x40 },
	{ CCI_REG8(0x8291), 0x24 },
	{ CCI_REG8(0x8295), 0x40 },
	{ CCI_REG8(0x8299), 0x06 },
	{ CCI_REG8(0x829d), 0x40 },
	{ CCI_REG8(0x82a1), 0x06 },
	{ CCI_REG8(0x82a5), 0x40 },
	{ CCI_REG8(0x82a9), 0x06 },
	{ CCI_REG8(0x82ad), 0x40 },
	{ CCI_REG8(0x82b1), 0x06 },
	{ CCI_REG8(0x82b5), 0x40 },
	{ CCI_REG8(0x82b9), 0x41 },
	{ CCI_REG8(0x82bd), 0xbe },
	{ CCI_REG8(0x82c1), 0x24 },
	{ CCI_REG8(0x82c5), 0x42 },
	{ CCI_REG8(0x82c9), 0x47 },
	{ CCI_REG8(0x82cb), 0x6c },
	{ CCI_REG8(0x82cd), 0x90 },
	{ CCI_REG8(0x82d1), 0x4c },
	{ CCI_REG8(0x82d3), 0x71 },
	{ CCI_REG8(0x82d5), 0x95 },
	{ CCI_REG8(0x82d9), 0x47 },
	{ CCI_REG8(0x82dd), 0x4c },
	{ CCI_REG8(0x82e1), 0x51 },
	{ CCI_REG8(0x82e3), 0xa4 },
	{ CCI_REG8(0x82e9), 0x67 },
	{ CCI_REG8(0x82eb), 0xba },
	{ CCI_REG8(0x82f1), 0x51 },
	{ CCI_REG8(0x82f3), 0xa4 },
	{ CCI_REG8(0x82f9), 0x67 },
	{ CCI_REG8(0x82fb), 0xba },
	{ CCI_REG8(0x8301), 0x76 },
	{ CCI_REG8(0x8305), 0x67 },
	{ CCI_REG8(0x830d), 0xc0 },
	{ CCI_REG8(0x8311), 0x40 },
	{ CCI_REG8(0x8315), 0xc0 },
	{ CCI_REG8(0x8319), 0x40 },
	{ CCI_REG8(0x8321), 0xc0 },
	{ CCI_REG8(0x8329), 0x40 },
	{ CCI_REG8(0x832d), 0xc0 },
	{ CCI_REG8(0x8331), 0xc0 },
	{ CCI_REG8(0x8335), 0x2e },
	{ CCI_REG8(0x8339), 0xc0 },
	{ CCI_REG8(0x833d), 0x2e },
	{ CCI_REG8(0x8341), 0xc0 },
	{ CCI_REG8(0x8345), 0x2e },
	{ CCI_REG8(0x8349), 0xc0 },
	{ CCI_REG8(0x834d), 0x2e },
	{ CCI_REG8(0x8351), 0xc0 },
	{ CCI_REG8(0x8355), 0x2e },
	{ CCI_REG8(0x8359), 0xc0 },
	{ CCI_REG8(0x835d), 0x2e },
	{ CCI_REG8(0x8361), 0xc0 },
	{ CCI_REG8(0x8365), 0x2e },
	{ CCI_REG8(0x8369), 0xc0 },
	{ CCI_REG8(0x836d), 0x2e },
	{ CCI_REG8(0x8371), 0xc0 },
	{ CCI_REG8(0x8375), 0x2e },
	{ CCI_REG8(0x8379), 0xc0 },
	{ CCI_REG8(0x837d), 0x2e },
	{ CCI_REG8(0x8385), 0x01 },
	{ CCI_REG8(0x838d), 0x01 },
	{ CCI_REG8(0x8391), 0x3e },
	{ CCI_REG8(0x8393), 0x3e },
	{ CCI_REG8(0x8395), 0x3e },
	{ CCI_REG8(0x8397), 0x3e },
	{ CCI_REG8(0x8399), 0x3e },
	{ CCI_REG8(0x839b), 0x3e },
	{ CCI_REG8(0x839d), 0x3e },
	{ CCI_REG8(0x839f), 0x3e },
	{ CCI_REG8(0x83a1), 0x3b },
	{ CCI_REG8(0x83a3), 0x3b },
	{ CCI_REG8(0x83a5), 0x3b },
	{ CCI_REG8(0x83a7), 0x3b },
	{ CCI_REG8(0x83a9), 0x3b },
	{ CCI_REG8(0x83ab), 0x3b },
	{ CCI_REG8(0x83ad), 0x3b },
	{ CCI_REG8(0x83af), 0x3b },
	{ CCI_REG8(0x83b1), 0x6c },
	{ CCI_REG8(0x83b3), 0x6c },
	{ CCI_REG8(0x83b5), 0x6c },
	{ CCI_REG8(0x83b7), 0x6c },
	{ CCI_REG8(0x83b9), 0x6c },
	{ CCI_REG8(0x83bb), 0x6c },
	{ CCI_REG8(0x83bd), 0x6c },
	{ CCI_REG8(0x83bf), 0x6c },
	{ CCI_REG8(0x83c1), 0xbe },
	{ CCI_REG8(0x83c3), 0xbe },
	{ CCI_REG8(0x83c5), 0xbe },
	{ CCI_REG8(0x83c7), 0xbe },
	{ CCI_REG8(0x83c9), 0xbe },
	{ CCI_REG8(0x83cb), 0xbe },
	{ CCI_REG8(0x83cd), 0xbe },
	{ CCI_REG8(0x83cf), 0xbe },
	{ CCI_REG8(0x83d1), 0x6c },
	{ CCI_REG8(0x83d3), 0x6c },
	{ CCI_REG8(0x83d5), 0x6c },
	{ CCI_REG8(0x83d7), 0x6c },
	{ CCI_REG8(0x83d9), 0x6c },
	{ CCI_REG8(0x83db), 0x6c },
	{ CCI_REG8(0x83dd), 0x6c },
	{ CCI_REG8(0x83df), 0x6c },
	{ CCI_REG8(0x83e1), 0xbe },
	{ CCI_REG8(0x83e3), 0xbe },
	{ CCI_REG8(0x83e5), 0xbe },
	{ CCI_REG8(0x83e7), 0xbe },
	{ CCI_REG8(0x83e9), 0xbe },
	{ CCI_REG8(0x83eb), 0xbe },
	{ CCI_REG8(0x83ed), 0xbe },
	{ CCI_REG8(0x83ef), 0xbe },
	{ CCI_REG8(0x83f1), 0x67 },
	{ CCI_REG8(0x83f3), 0x67 },
	{ CCI_REG8(0x83f5), 0x67 },
	{ CCI_REG8(0x83f7), 0x67 },
	{ CCI_REG8(0x83f9), 0x67 },
	{ CCI_REG8(0x83fb), 0x67 },
	{ CCI_REG8(0x83fd), 0x67 },
	{ CCI_REG8(0x83ff), 0x67 },
	{ CCI_REG8(0x8401), 0xba },
	{ CCI_REG8(0x8403), 0xba },
	{ CCI_REG8(0x8405), 0xba },
	{ CCI_REG8(0x8407), 0xba },
	{ CCI_REG8(0x8409), 0xba },
	{ CCI_REG8(0x840b), 0xba },
	{ CCI_REG8(0x840d), 0xba },
	{ CCI_REG8(0x840f), 0xba },
	{ CCI_REG8(0x8411), 0x76 },
	{ CCI_REG8(0x3012), 0x31 },
	{ CCI_REG8(0x301a), 0xb0 },
	{ CCI_REG8(0x301e), 0x88 },
	{ CCI_REG8(0x3025), 0x88 },
	{ CCI_REG8(0x3407), 0x12 },
	{ CCI_REG8(0x340b), 0xbb },
	{ CCI_REG8(0x3423), 0x61 },
	{ CCI_REG8(0x3425), 0x06 },
	{ CCI_REG8(0x3426), 0x05 },
	{ CCI_REG8(0x3427), 0x51 },
	{ CCI_REG8(0x342a), 0x11 },
	{ CCI_REG8(0x342c), 0x66 },
	{ CCI_REG8(0x342d), 0x6f },
	{ CCI_REG8(0x342e), 0x50 },
	{ CCI_REG8(0x3432), 0x06 },
	{ CCI_REG8(0x3433), 0x6f },
	{ CCI_REG8(0x343b), 0x06 },
	{ CCI_REG8(0x3449), 0x6f },
	{ CCI_REG8(0x345a), 0x1f },
	{ CCI_REG8(0x345c), 0x1f },
	{ CCI_REG8(0x3502), 0x20 },
	{ CCI_REG8(0x3504), 0x0c },
	{ CCI_REG8(0x3542), 0x10 },
	{ CCI_REG8(0x3582), 0x08 },
	{ CCI_REG8(0x3604), 0x72 },
	{ CCI_REG8(0x3609), 0x24 },
	{ CCI_REG8(0x360a), 0xa8 },
	{ CCI_REG8(0x360f), 0x22 },
	{ CCI_REG8(0x3684), 0x89 },
	{ CCI_REG8(0x3688), 0x02 },
	{ CCI_REG8(0x3689), 0x88 },
	{ CCI_REG8(0x368a), 0x2e },
	{ CCI_REG8(0x368e), 0x78 },
	{ CCI_REG8(0x3694), 0x7f },
	{ CCI_REG8(0x3695), 0x10 },
	{ CCI_REG8(0x3696), 0xd1 },
	{ CCI_REG8(0x36a6), 0x00 },
	{ CCI_REG8(0x36a7), 0x00 },
	{ CCI_REG8(0x36a8), 0x00 },
	{ CCI_REG8(0x3700), 0x2c },
	{ CCI_REG8(0x3701), 0x20 },
	{ CCI_REG8(0x3702), 0x1b },
	{ CCI_REG8(0x3703), 0x20 },
	{ CCI_REG8(0x3706), 0x1a },
	{ CCI_REG8(0x3708), 0x1a },
	{ CCI_REG8(0x3709), 0x50 },
	{ CCI_REG8(0x370b), 0x82 },
	{ CCI_REG8(0x3711), 0x00 },
	{ CCI_REG8(0x3713), 0x00 },
	{ CCI_REG8(0x3714), 0x69 },
	{ CCI_REG8(0x3716), 0x40 },
	{ CCI_REG8(0x3720), 0x08 },
	{ CCI_REG8(0x373d), 0x08 },
	{ CCI_REG8(0x375f), 0x02 },
	{ CCI_REG8(0x3760), 0x08 },
	{ CCI_REG8(0x3761), 0x10 },
	{ CCI_REG8(0x3762), 0x08 },
	{ CCI_REG8(0x3763), 0x08 },
	{ CCI_REG8(0x3764), 0x08 },
	{ CCI_REG8(0x3765), 0x70 },
	{ CCI_REG8(0x3767), 0x70 },
	{ CCI_REG8(0x376b), 0x00 },
	{ CCI_REG8(0x376e), 0x07 },
	{ CCI_REG8(0x3770), 0x01 },
	{ CCI_REG8(0x3793), 0x3a },
	{ CCI_REG8(0x3795), 0x3a },
	{ CCI_REG8(0x3799), 0x82 },
	{ CCI_REG8(0x379b), 0x82 },
	{ CCI_REG8(0x3803), 0x1c },
	{ CCI_REG8(0x3804), 0x23 },
	{ CCI_REG8(0x3805), 0xff },
	{ CCI_REG8(0x3806), 0x19 },
	{ CCI_REG8(0x3807), 0xe3 },
	{ CCI_REG8(0x3808), 0x23 },
	{ CCI_REG8(0x3809), 0xc0 },
	{ CCI_REG8(0x380a), 0x19 },
	{ CCI_REG8(0x380b), 0xc0 },
	{ CCI_REG8(0x380d), 0x53 },
	{ CCI_REG8(0x380e), 0x34 },
	{ CCI_REG8(0x380f), 0x86 },
	{ CCI_REG8(0x3811), 0x20 },
	{ CCI_REG8(0x3813), 0x04 },
	{ CCI_REG8(0x3821), 0x04 },
	{ CCI_REG8(0x3828), 0x07 },
	{ CCI_REG8(0x382a), 0x80 },
	{ CCI_REG8(0x382e), 0x41 },
	{ CCI_REG8(0x3837), 0x19 },
	{ CCI_REG8(0x384d), 0x53 },
	{ CCI_REG8(0x3858), 0x40 },
	{ CCI_REG8(0x3859), 0x40 },
	{ CCI_REG8(0x3867), 0x09 },
	{ CCI_REG8(0x3889), 0x40 },
	{ CCI_REG8(0x388b), 0x24 },
	{ CCI_REG8(0x388c), 0x04 },
	{ CCI_REG8(0x388d), 0x70 },
	{ CCI_REG8(0x3902), 0xff },
	{ CCI_REG8(0x3903), 0xff },
	{ CCI_REG8(0x3918), 0x00 },
	{ CCI_REG8(0x394d), 0x04 },
	{ CCI_REG8(0x394e), 0x00 },
	{ CCI_REG8(0x3971), 0xdd },
	{ CCI_REG8(0x3972), 0xee },
	{ CCI_REG8(0x3973), 0xee },
	{ CCI_REG8(0x3974), 0xee },
	{ CCI_REG8(0x3980), 0xe0 },
	{ CCI_REG8(0x3981), 0xd5 },
	{ CCI_REG8(0x398c), 0x09 },
	{ CCI_REG8(0x398d), 0x05 },
	{ CCI_REG8(0x398e), 0x0c },
	{ CCI_REG8(0x3992), 0x08 },
	{ CCI_REG8(0x3993), 0x03 },
	{ CCI_REG8(0x399c), 0xbb },
	{ CCI_REG8(0x399d), 0xbb },
	{ CCI_REG8(0x39bb), 0x10 },
	{ CCI_REG8(0x39bc), 0x17 },
	{ CCI_REG8(0x39bd), 0x12 },
	{ CCI_REG8(0x39be), 0x14 },
	{ CCI_REG8(0x39bf), 0x1d },
	{ CCI_REG8(0x39c0), 0x1b },
	{ CCI_REG8(0x39c1), 0x1a },
	{ CCI_REG8(0x39c2), 0x10 },
	{ CCI_REG8(0x39c3), 0x09 },
	{ CCI_REG8(0x39c4), 0x10 },
	{ CCI_REG8(0x39c5), 0x20 },
	{ CCI_REG8(0x39c6), 0x3b },
	{ CCI_REG8(0x39c7), 0x09 },
	{ CCI_REG8(0x39c8), 0x11 },
	{ CCI_REG8(0x39c9), 0x20 },
	{ CCI_REG8(0x39ca), 0x43 },
	{ CCI_REG8(0x39d8), 0x07 },
	{ CCI_REG8(0x39dc), 0x09 },
	{ CCI_REG8(0x39dd), 0x0b },
	{ CCI_REG8(0x39de), 0x0c },
	{ CCI_REG8(0x39df), 0x0c },
	{ CCI_REG8(0x39e6), 0xff },
	{ CCI_REG8(0x39e8), 0xff },
	{ CCI_REG8(0x39e9), 0xff },
	{ CCI_REG8(0x39ea), 0xff },
	{ CCI_REG8(0x39eb), 0xff },
	{ CCI_REG8(0x39ee), 0x0f },
	{ CCI_REG8(0x39ef), 0x73 },
	{ CCI_REG8(0x39f2), 0x20 },
	{ CCI_REG8(0x39f4), 0x34 },
	{ CCI_REG8(0x39f5), 0x20 },
	{ CCI_REG8(0x39f6), 0x00 },
	{ CCI_REG8(0x3d8c), 0x77 },
	{ CCI_REG8(0x3d8d), 0xb0 },
	{ CCI_REG8(0x3f01), 0x13 },
	{ CCI_REG8(0x4009), 0x02 },
	{ CCI_REG8(0x400e), 0xc6 },
	{ CCI_REG8(0x400f), 0x00 },
	{ CCI_REG8(0x4010), 0xec },
	{ CCI_REG8(0x4012), 0x0c },
	{ CCI_REG8(0x4015), 0x00 },
	{ CCI_REG8(0x4016), 0x1f },
	{ CCI_REG8(0x4018), 0x0f },
	{ CCI_REG8(0x401e), 0x00 },
	{ CCI_REG8(0x401f), 0x80 },
	{ CCI_REG8(0x4021), 0x00 },
	{ CCI_REG8(0x4023), 0x00 },
	{ CCI_REG8(0x4024), 0x04 },
	{ CCI_REG8(0x4025), 0x00 },
	{ CCI_REG8(0x4026), 0x04 },
	{ CCI_REG8(0x4027), 0x00 },
	{ CCI_REG8(0x4028), 0x01 },
	{ CCI_REG8(0x4031), 0x00 },
	{ CCI_REG8(0x4033), 0x00 },
	{ CCI_REG8(0x4034), 0x00 },
	{ CCI_REG8(0x4035), 0x00 },
	{ CCI_REG8(0x4036), 0x00 },
	{ CCI_REG8(0x4037), 0x00 },
	{ CCI_REG8(0x4040), 0x00 },
	{ CCI_REG8(0x4041), 0x00 },
	{ CCI_REG8(0x4042), 0x00 },
	{ CCI_REG8(0x4043), 0x00 },
	{ CCI_REG8(0x4045), 0x00 },
	{ CCI_REG8(0x4047), 0x00 },
	{ CCI_REG8(0x4288), 0xa7 },
	{ CCI_REG8(0x4500), 0x07 },
	{ CCI_REG8(0x4504), 0x80 },
	{ CCI_REG8(0x4506), 0x01 },
	{ CCI_REG8(0x4509), 0x35 },
	{ CCI_REG8(0x450f), 0x40 },
	{ CCI_REG8(0x4510), 0x03 },
	{ CCI_REG8(0x4511), 0xa0 },
	{ CCI_REG8(0x4514), 0x55 },
	{ CCI_REG8(0x4515), 0x55 },
	{ CCI_REG8(0x4516), 0xaa },
	{ CCI_REG8(0x4517), 0xaa },
	{ CCI_REG8(0x4518), 0xff },
	{ CCI_REG8(0x4519), 0xff },
	{ CCI_REG8(0x451a), 0x11 },
	{ CCI_REG8(0x451b), 0xbb },
	{ CCI_REG8(0x451c), 0x11 },
	{ CCI_REG8(0x451d), 0xbb },
	{ CCI_REG8(0x451e), 0x11 },
	{ CCI_REG8(0x451f), 0xbb },
	{ CCI_REG8(0x4520), 0x11 },
	{ CCI_REG8(0x4521), 0xbb },
	{ CCI_REG8(0x4547), 0x10 },
	{ CCI_REG8(0x4580), 0x01 },
	{ CCI_REG8(0x45c0), 0x60 },
	{ CCI_REG8(0x45cb), 0x33 },
	{ CCI_REG8(0x4603), 0x15 },
	{ CCI_REG8(0x4609), 0x20 },
	{ CCI_REG8(0x4643), 0x04 },
	{ CCI_REG8(0x4645), 0xf3 },
	{ CCI_REG8(0x464c), 0x00 },
	{ CCI_REG8(0x464b), 0x30 },
	{ CCI_REG8(0x4800), 0x64 },
	{ CCI_REG8(0x4802), 0x02 },
	{ CCI_REG8(0x481b), 0x10 },
	{ CCI_REG8(0x4829), 0x90 },
	{ CCI_REG8(0x4837), 0x07 },
	{ CCI_REG8(0x4855), 0x10 },
	{ CCI_REG8(0x4853), 0x04 },
	{ CCI_REG8(0x4860), 0x01 },
	{ CCI_REG8(0x4861), 0xef },
	{ CCI_REG8(0x4862), 0x05 },
	{ CCI_REG8(0x4883), 0x24 },
	{ CCI_REG8(0x4885), 0x3f },
	{ CCI_REG8(0x4888), 0x80 },
	{ CCI_REG8(0x4889), 0x01 },
	{ CCI_REG8(0x488a), 0x04 },
	{ CCI_REG8(0x4909), 0x02 },
	{ CCI_REG8(0x490e), 0xc6 },
	{ CCI_REG8(0x490f), 0x00 },
	{ CCI_REG8(0x4910), 0xc8 },
	{ CCI_REG8(0x4912), 0x0c },
	{ CCI_REG8(0x4915), 0x00 },
	{ CCI_REG8(0x4916), 0x1f },
	{ CCI_REG8(0x4918), 0x0f },
	{ CCI_REG8(0x491e), 0x01 },
	{ CCI_REG8(0x491f), 0x80 },
	{ CCI_REG8(0x4921), 0x00 },
	{ CCI_REG8(0x4923), 0x00 },
	{ CCI_REG8(0x4924), 0x04 },
	{ CCI_REG8(0x4925), 0x00 },
	{ CCI_REG8(0x4926), 0x04 },
	{ CCI_REG8(0x4927), 0x00 },
	{ CCI_REG8(0x4931), 0x00 },
	{ CCI_REG8(0x4933), 0x00 },
	{ CCI_REG8(0x4934), 0x00 },
	{ CCI_REG8(0x4935), 0x00 },
	{ CCI_REG8(0x4936), 0x00 },
	{ CCI_REG8(0x4937), 0x00 },
	{ CCI_REG8(0x4940), 0x00 },
	{ CCI_REG8(0x4941), 0x00 },
	{ CCI_REG8(0x4942), 0x00 },
	{ CCI_REG8(0x4943), 0x00 },
	{ CCI_REG8(0x4945), 0x00 },
	{ CCI_REG8(0x4947), 0x00 },
	{ CCI_REG8(0x4a09), 0x02 },
	{ CCI_REG8(0x4a0e), 0xc6 },
	{ CCI_REG8(0x4a0f), 0x00 },
	{ CCI_REG8(0x4a10), 0x08 },
	{ CCI_REG8(0x4a12), 0x0c },
	{ CCI_REG8(0x4a15), 0x00 },
	{ CCI_REG8(0x4a16), 0x1f },
	{ CCI_REG8(0x4a18), 0x0f },
	{ CCI_REG8(0x4a1e), 0x01 },
	{ CCI_REG8(0x4a1f), 0x80 },
	{ CCI_REG8(0x4a21), 0x00 },
	{ CCI_REG8(0x4a23), 0x00 },
	{ CCI_REG8(0x4a24), 0x04 },
	{ CCI_REG8(0x4a25), 0x00 },
	{ CCI_REG8(0x4a26), 0x04 },
	{ CCI_REG8(0x4a27), 0x00 },
	{ CCI_REG8(0x4a31), 0x00 },
	{ CCI_REG8(0x4a33), 0x00 },
	{ CCI_REG8(0x4a34), 0x00 },
	{ CCI_REG8(0x4a35), 0x00 },
	{ CCI_REG8(0x4a36), 0x00 },
	{ CCI_REG8(0x4a37), 0x00 },
	{ CCI_REG8(0x4a40), 0x00 },
	{ CCI_REG8(0x4a41), 0x00 },
	{ CCI_REG8(0x4a42), 0x00 },
	{ CCI_REG8(0x4a43), 0x00 },
	{ CCI_REG8(0x4a45), 0x00 },
	{ CCI_REG8(0x4a47), 0x00 },
	{ CCI_REG8(0x4d00), 0x04 },
	{ CCI_REG8(0x4d01), 0xf3 },
	{ CCI_REG8(0x4d02), 0xb8 },
	{ CCI_REG8(0x4d03), 0xde },
	{ CCI_REG8(0x4d04), 0x04 },
	{ CCI_REG8(0x4d05), 0xcc },
	{ CCI_REG8(0x3889), 0x40 },
	{ CCI_REG8(0x388b), 0x24 },
	{ CCI_REG8(0x3858), 0x40 },
	{ CCI_REG8(0x3859), 0x40 },
	{ CCI_REG8(0x5000), 0x1d },
	{ CCI_REG8(0x5001), 0x00 },
	{ CCI_REG8(0x5005), 0x42 },
	{ CCI_REG8(0x5006), 0x04 },
	{ CCI_REG8(0x5061), 0x40 },
	{ CCI_REG8(0x5063), 0x40 },
	{ CCI_REG8(0x5064), 0x23 },
	{ CCI_REG8(0x5065), 0x80 },
	{ CCI_REG8(0x5066), 0x19 },
	{ CCI_REG8(0x5067), 0x80 },
	{ CCI_REG8(0x5068), 0x02 },
	{ CCI_REG8(0x5070), 0x04 },
	{ CCI_REG8(0x5071), 0x0c },
	{ CCI_REG8(0x5072), 0x0c },
	{ CCI_REG8(0x5077), 0x00 },
	{ CCI_REG8(0x5078), 0x1a },
	{ CCI_REG8(0x5079), 0x00 },
	{ CCI_REG8(0x5110), 0x70 },
	{ CCI_REG8(0x5111), 0x10 },
	{ CCI_REG8(0x5112), 0x77 },
	{ CCI_REG8(0x5113), 0xaf },
	{ CCI_REG8(0x5180), 0xc1 },
	{ CCI_REG8(0x518a), 0x04 },
	{ CCI_REG8(0x5480), 0xc1 },
	{ CCI_REG8(0x548a), 0x04 },
	{ CCI_REG8(0x5780), 0xc1 },
	{ CCI_REG8(0x578a), 0x04 },
	{ CCI_REG8(0x51b0), 0x30 },
	{ CCI_REG8(0x54b0), 0x30 },
	{ CCI_REG8(0x57b0), 0x30 },
	{ CCI_REG8(0x51d9), 0x04 },
	{ CCI_REG8(0x51de), 0x00 },
	{ CCI_REG8(0x51df), 0x00 },
	{ CCI_REG8(0x51e0), 0x02 },
	{ CCI_REG8(0x51e1), 0x02 },
	{ CCI_REG8(0x5201), 0x00 },
	{ CCI_REG8(0x5202), 0x06 },
	{ CCI_REG8(0x5203), 0x80 },
	{ CCI_REG8(0x5205), 0x20 },
	{ CCI_REG8(0x5208), 0x11 },
	{ CCI_REG8(0x5209), 0xc0 },
	{ CCI_REG8(0x520a), 0x06 },
	{ CCI_REG8(0x520b), 0x60 },
	{ CCI_REG8(0x54d2), 0xff },
	{ CCI_REG8(0x54d3), 0x1c },
	{ CCI_REG8(0x57d2), 0xff },
	{ CCI_REG8(0x57d3), 0x1c },
	{ CCI_REG8(0x5250), 0x06 },
	{ CCI_REG8(0x527b), 0x39 },
	{ CCI_REG8(0x527d), 0x4f },
	{ CCI_REG8(0x5284), 0x24 },
	{ CCI_REG8(0x5285), 0x00 },
	{ CCI_REG8(0x5286), 0x1a },
	{ CCI_REG8(0x5287), 0x00 },
	{ CCI_REG8(0x5311), 0x80 },
	{ CCI_REG8(0x5550), 0x06 },
	{ CCI_REG8(0x5850), 0x06 },
	{ CCI_REG8(0x5a02), 0x1f },
	{ CCI_REG8(0x5a0b), 0x00 },
	{ CCI_REG8(0x5a0c), 0x1a },
	{ CCI_REG8(0x5a0d), 0x00 },
	{ CCI_REG8(0x5b80), 0x1c },
	{ CCI_REG8(0x5b81), 0x04 },
	{ CCI_REG8(0x5b82), 0x09 },
	{ CCI_REG8(0x5b83), 0x27 },
	{ CCI_REG8(0x5b84), 0x72 },
	{ CCI_REG8(0x5b85), 0x9b },
	{ CCI_REG8(0x5b86), 0x05 },
	{ CCI_REG8(0x5b87), 0x11 },
	{ CCI_REG8(0x5b88), 0x3b },
	{ CCI_REG8(0x5b89), 0x57 },
	{ CCI_REG8(0x5b8a), 0xa8 },
	{ CCI_REG8(0x5b8b), 0xce },
	{ CCI_REG8(0x5b8c), 0x20 },
	{ CCI_REG8(0x5b8d), 0x31 },
	{ CCI_REG8(0x5b8e), 0x6f },
	{ CCI_REG8(0x5b8f), 0x8c },
	{ CCI_REG8(0x5b90), 0xc2 },
	{ CCI_REG8(0x5b91), 0xef },
	{ CCI_REG8(0x5b92), 0x50 },
	{ CCI_REG8(0x5b93), 0x64 },
	{ CCI_REG8(0x5b94), 0x89 },
	{ CCI_REG8(0x5b95), 0x90 },
	{ CCI_REG8(0x5b96), 0xc7 },
	{ CCI_REG8(0x5b97), 0xe1 },
	{ CCI_REG8(0x5b98), 0x7e },
	{ CCI_REG8(0x5b99), 0x88 },
	{ CCI_REG8(0x5b9a), 0x92 },
	{ CCI_REG8(0x5b9b), 0xa2 },
	{ CCI_REG8(0x5b9c), 0xc9 },
	{ CCI_REG8(0x5b9d), 0xd9 },
	{ CCI_REG8(0x5b9e), 0x73 },
	{ CCI_REG8(0x5b9f), 0x9f },
	{ CCI_REG8(0x5ba0), 0xb9 },
	{ CCI_REG8(0x5ba1), 0xb2 },
	{ CCI_REG8(0x5ba2), 0xc9 },
	{ CCI_REG8(0x5ba3), 0xc8 },
	{ CCI_REG8(0x5ba4), 0xff },
	{ CCI_REG8(0x5ba5), 0xf2 },
	{ CCI_REG8(0x5ba6), 0xf4 },
	{ CCI_REG8(0x5ba7), 0xd9 },
	{ CCI_REG8(0x5ba8), 0x87 },
	{ CCI_REG8(0x5ba9), 0x7c },
	{ CCI_REG8(0x5baa), 0xf5 },
	{ CCI_REG8(0x5bab), 0xf8 },
	{ CCI_REG8(0x5bac), 0xde },
	{ CCI_REG8(0x5bad), 0xad },
	{ CCI_REG8(0x5bae), 0x6c },
	{ CCI_REG8(0x5baf), 0x4c },
	{ CCI_REG8(0x5bb0), 0xd7 },
	{ CCI_REG8(0x5bb1), 0xc6 },
	{ CCI_REG8(0x5bb2), 0x90 },
	{ CCI_REG8(0x5bb3), 0x8b },
	{ CCI_REG8(0x5bb4), 0x49 },
	{ CCI_REG8(0x5bb5), 0x22 },
	{ CCI_REG8(0x5bb6), 0x95 },
	{ CCI_REG8(0x5bb7), 0x8c },
	{ CCI_REG8(0x5bb8), 0x7a },
	{ CCI_REG8(0x5bb9), 0x62 },
	{ CCI_REG8(0x5bba), 0x30 },
	{ CCI_REG8(0x5bbb), 0x16 },
	{ CCI_REG8(0x5bbc), 0x74 },
	{ CCI_REG8(0x5bbd), 0x61 },
	{ CCI_REG8(0x5bbe), 0x5c },
	{ CCI_REG8(0x5bbf), 0x59 },
	{ CCI_REG8(0x5bc0), 0x4b },
	{ CCI_REG8(0x5bc1), 0x27 },
	{ CCI_REG8(0x5bc2), 0x71 },
	{ CCI_REG8(0x5bc3), 0x57 },
	{ CCI_REG8(0x5bc4), 0x34 },
	{ CCI_REG8(0x5bc5), 0x35 },
	{ CCI_REG8(0x5bc6), 0x35 },
	{ CCI_REG8(0x5bc7), 0x35 },
	{ CCI_REG8(0x5bc8), 0x3f },
	{ CCI_REG8(0x5bc9), 0x4a },
	{ CCI_REG8(0x5bca), 0x46 },
	{ CCI_REG8(0x5bcb), 0x57 },
	{ CCI_REG8(0x5bcc), 0x78 },
	{ CCI_REG8(0x5bcd), 0x7e },
	{ CCI_REG8(0x5bce), 0x26 },
	{ CCI_REG8(0x5bcf), 0x37 },
	{ CCI_REG8(0x5bd0), 0x52 },
	{ CCI_REG8(0x5bd1), 0x63 },
	{ CCI_REG8(0x5bd2), 0x8a },
	{ CCI_REG8(0x5bd3), 0x82 },
	{ CCI_REG8(0x5bd4), 0x49 },
	{ CCI_REG8(0x5bd5), 0x58 },
	{ CCI_REG8(0x5bd6), 0x65 },
	{ CCI_REG8(0x5bd7), 0x7c },
	{ CCI_REG8(0x5bd8), 0x87 },
	{ CCI_REG8(0x5bd9), 0x99 },
	{ CCI_REG8(0x5bda), 0x65 },
	{ CCI_REG8(0x5bdb), 0x8a },
	{ CCI_REG8(0x5bdc), 0x87 },
	{ CCI_REG8(0x5bdd), 0x81 },
	{ CCI_REG8(0x5bde), 0x91 },
	{ CCI_REG8(0x5bdf), 0xae },
	{ CCI_REG8(0x5be0), 0x86 },
	{ CCI_REG8(0x5be1), 0x9e },
	{ CCI_REG8(0x5be2), 0x96 },
	{ CCI_REG8(0x5be3), 0x9d },
	{ CCI_REG8(0x5be4), 0x94 },
	{ CCI_REG8(0x5be5), 0xa2 },
	{ CCI_REG8(0x5be6), 0x9a },
	{ CCI_REG8(0x5be7), 0x92 },
	{ CCI_REG8(0x5be8), 0xac },
	{ CCI_REG8(0x5be9), 0xa9 },
	{ CCI_REG8(0x5bea), 0x95 },
	{ CCI_REG8(0x5beb), 0x94 },
	{ CCI_REG8(0x5bec), 0xae },
	{ CCI_REG8(0x5bed), 0x70 },
	{ CCI_REG8(0x5bee), 0x27 },
	{ CCI_REG8(0x5bef), 0x0e },
	{ CCI_REG8(0x5bf0), 0x18 },
	{ CCI_REG8(0x5bf1), 0x03 },
	{ CCI_REG8(0x5bf2), 0xcc },
	{ CCI_REG8(0x5bf3), 0xa8 },
	{ CCI_REG8(0x5bf4), 0x56 },
	{ CCI_REG8(0x5bf5), 0x3c },
	{ CCI_REG8(0x5bf6), 0x2a },
	{ CCI_REG8(0x5bf7), 0x1d },
	{ CCI_REG8(0x5bf8), 0xed },
	{ CCI_REG8(0x5bf9), 0xcd },
	{ CCI_REG8(0x5bfa), 0x8e },
	{ CCI_REG8(0x5bfb), 0x62 },
	{ CCI_REG8(0x5bfc), 0x34 },
	{ CCI_REG8(0x5bfd), 0x39 },
	{ CCI_REG8(0x5bfe), 0xef },
	{ CCI_REG8(0x5bff), 0xc3 },
	{ CCI_REG8(0x5c00), 0x9b },
	{ CCI_REG8(0x5c01), 0x8a },
	{ CCI_REG8(0x5c02), 0x67 },
	{ CCI_REG8(0x5c03), 0x55 },
	{ CCI_REG8(0x5c04), 0xdb },
	{ CCI_REG8(0x5c05), 0xcb },
	{ CCI_REG8(0x5c06), 0xad },
	{ CCI_REG8(0x5c07), 0x90 },
	{ CCI_REG8(0x5c08), 0x88 },
	{ CCI_REG8(0x5c09), 0x78 },
	{ CCI_REG8(0x5c0a), 0xcb },
	{ CCI_REG8(0x5c0b), 0xc8 },
	{ CCI_REG8(0x5c0c), 0xb6 },
	{ CCI_REG8(0x5c0d), 0xbd },
	{ CCI_REG8(0x5c0e), 0x9e },
	{ CCI_REG8(0x5c0f), 0x70 },
	{ CCI_REG8(0x5c10), 0x6f },
	{ CCI_REG8(0x5c11), 0x84 },
	{ CCI_REG8(0x5c12), 0xdd },
	{ CCI_REG8(0x5c13), 0xf5 },
	{ CCI_REG8(0x5c14), 0xf9 },
	{ CCI_REG8(0x5c15), 0xf5 },
	{ CCI_REG8(0x5c16), 0x4e },
	{ CCI_REG8(0x5c17), 0x6c },
	{ CCI_REG8(0x5c18), 0xa6 },
	{ CCI_REG8(0x5c19), 0xdb },
	{ CCI_REG8(0x5c1a), 0xe6 },
	{ CCI_REG8(0x5c1b), 0xf2 },
	{ CCI_REG8(0x5c1c), 0x2d },
	{ CCI_REG8(0x5c1d), 0x4f },
	{ CCI_REG8(0x5c1e), 0x8d },
	{ CCI_REG8(0x5c1f), 0x92 },
	{ CCI_REG8(0x5c20), 0xcd },
	{ CCI_REG8(0x5c21), 0xde },
	{ CCI_REG8(0x5c22), 0x2e },
	{ CCI_REG8(0x5c23), 0x35 },
	{ CCI_REG8(0x5c24), 0x7c },
	{ CCI_REG8(0x5c25), 0x7d },
	{ CCI_REG8(0x5c26), 0x82 },
	{ CCI_REG8(0x5c27), 0x91 },
	{ CCI_REG8(0x5c28), 0x3b },
	{ CCI_REG8(0x5c29), 0x4e },
	{ CCI_REG8(0x5c2a), 0x5d },
	{ CCI_REG8(0x5c2b), 0x5c },
	{ CCI_REG8(0x5c2c), 0x67 },
	{ CCI_REG8(0x5c2d), 0x88 },
	{ CCI_REG8(0x5c2e), 0x35 },
	{ CCI_REG8(0x5c2f), 0x35 },
	{ CCI_REG8(0x5c30), 0x36 },
	{ CCI_REG8(0x5c31), 0x33 },
	{ CCI_REG8(0x5c32), 0x54 },
	{ CCI_REG8(0x5c33), 0x70 },
	{ CCI_REG8(0x5c34), 0x77 },
	{ CCI_REG8(0x5c35), 0x64 },
	{ CCI_REG8(0x5c36), 0x5d },
	{ CCI_REG8(0x5c37), 0x42 },
	{ CCI_REG8(0x5c38), 0x48 },
	{ CCI_REG8(0x5c39), 0x38 },
	{ CCI_REG8(0x5c3a), 0x83 },
	{ CCI_REG8(0x5c3b), 0x77 },
	{ CCI_REG8(0x5c3c), 0x6e },
	{ CCI_REG8(0x5c3d), 0x52 },
	{ CCI_REG8(0x5c3e), 0x35 },
	{ CCI_REG8(0x5c3f), 0x3b },
	{ CCI_REG8(0x5c40), 0x9e },
	{ CCI_REG8(0x5c41), 0x81 },
	{ CCI_REG8(0x5c42), 0x7a },
	{ CCI_REG8(0x5c43), 0x64 },
	{ CCI_REG8(0x5c44), 0x59 },
	{ CCI_REG8(0x5c45), 0x42 },
	{ CCI_REG8(0x5c46), 0xab },
	{ CCI_REG8(0x5c47), 0x92 },
	{ CCI_REG8(0x5c48), 0x8a },
	{ CCI_REG8(0x5c49), 0x8c },
	{ CCI_REG8(0x5c4a), 0x77 },
	{ CCI_REG8(0x5c4b), 0x7b },
	{ CCI_REG8(0x5c4c), 0xad },
	{ CCI_REG8(0x5c4d), 0x96 },
	{ CCI_REG8(0x5c4e), 0x99 },
	{ CCI_REG8(0x5c4f), 0x90 },
	{ CCI_REG8(0x5c50), 0x9a },
	{ CCI_REG8(0x5c51), 0x83 },
	{ CCI_REG8(0x5c52), 0x94 },
	{ CCI_REG8(0x5c53), 0x94 },
	{ CCI_REG8(0x5c54), 0xae },
	{ CCI_REG8(0x5c55), 0xa2 },
	{ CCI_REG8(0x5c56), 0x9c },
	{ CCI_REG8(0x5c57), 0x9b },
	{ CCI_REG8(0x5c58), 0x7e },
	{ CCI_REG8(0x5c59), 0x9e },
	{ CCI_REG8(0x5c5a), 0xb2 },
	{ CCI_REG8(0x5c5b), 0xb7 },
	{ CCI_REG8(0x5c5c), 0xc8 },
	{ CCI_REG8(0x5c5d), 0xb7 },
	{ CCI_REG8(0x5c5e), 0x62 },
	{ CCI_REG8(0x5c5f), 0x77 },
	{ CCI_REG8(0x5c60), 0x9d },
	{ CCI_REG8(0x5c61), 0xae },
	{ CCI_REG8(0x5c62), 0xb3 },
	{ CCI_REG8(0x5c63), 0xcf },
	{ CCI_REG8(0x5c64), 0x52 },
	{ CCI_REG8(0x5c65), 0x61 },
	{ CCI_REG8(0x5c66), 0x8a },
	{ CCI_REG8(0x5c67), 0x9b },
	{ CCI_REG8(0x5c68), 0xb5 },
	{ CCI_REG8(0x5c69), 0xd6 },
	{ CCI_REG8(0x5c6a), 0x3e },
	{ CCI_REG8(0x5c6b), 0x49 },
	{ CCI_REG8(0x5c6c), 0x60 },
	{ CCI_REG8(0x5c6d), 0x8f },
	{ CCI_REG8(0x5c6e), 0xca },
	{ CCI_REG8(0x5c6f), 0xd1 },
	{ CCI_REG8(0x5c70), 0x13 },
	{ CCI_REG8(0x5c71), 0x2f },
	{ CCI_REG8(0x5c72), 0x34 },
	{ CCI_REG8(0x5c73), 0x6f },
	{ CCI_REG8(0x5c74), 0xa9 },
	{ CCI_REG8(0x5c75), 0xc8 },
	{ CCI_REG8(0x5c76), 0x17 },
	{ CCI_REG8(0x5c77), 0x10 },
	{ CCI_REG8(0x5c78), 0x1a },
	{ CCI_REG8(0x5c79), 0x37 },
	{ CCI_REG8(0x5c7a), 0x8e },
	{ CCI_REG8(0x5c7b), 0xad },
	{ CCI_REG8(0x5c7c), 0x71 },
	{ CCI_REG8(0x5c7d), 0x58 },
	{ CCI_REG8(0x5c7e), 0x27 },
	{ CCI_REG8(0x5c7f), 0x39 },
	{ CCI_REG8(0x5c80), 0x36 },
	{ CCI_REG8(0x5c81), 0x49 },
	{ CCI_REG8(0x5c82), 0x83 },
	{ CCI_REG8(0x5c83), 0x66 },
	{ CCI_REG8(0x5c84), 0x45 },
	{ CCI_REG8(0x5c85), 0x59 },
	{ CCI_REG8(0x5c86), 0x42 },
	{ CCI_REG8(0x5c87), 0x33 },
	{ CCI_REG8(0x5c88), 0xa8 },
	{ CCI_REG8(0x5c89), 0x83 },
	{ CCI_REG8(0x5c8a), 0x7b },
	{ CCI_REG8(0x5c8b), 0x7a },
	{ CCI_REG8(0x5c8c), 0x43 },
	{ CCI_REG8(0x5c8d), 0x27 },
	{ CCI_REG8(0x5c8e), 0xde },
	{ CCI_REG8(0x5c8f), 0xce },
	{ CCI_REG8(0x5c90), 0x9e },
	{ CCI_REG8(0x5c91), 0x88 },
	{ CCI_REG8(0x5c92), 0x44 },
	{ CCI_REG8(0x5c93), 0x3c },
	{ CCI_REG8(0x5c94), 0xfd },
	{ CCI_REG8(0x5c95), 0xed },
	{ CCI_REG8(0x5c96), 0xce },
	{ CCI_REG8(0x5c97), 0x95 },
	{ CCI_REG8(0x5c98), 0x6f },
	{ CCI_REG8(0x5c99), 0x43 },
	{ CCI_REG8(0x5c9a), 0xe5 },
	{ CCI_REG8(0x5c9b), 0xe1 },
	{ CCI_REG8(0x5c9c), 0xf8 },
	{ CCI_REG8(0x5c9d), 0xce },
	{ CCI_REG8(0x5c9e), 0x88 },
	{ CCI_REG8(0x5c9f), 0x69 },
	{ CCI_REG8(0x5ca0), 0x9a },
	{ CCI_REG8(0x5ca1), 0xab },
	{ CCI_REG8(0x5ca2), 0xbe },
	{ CCI_REG8(0x5ca3), 0xa5 },
	{ CCI_REG8(0x5ca4), 0xa0 },
	{ CCI_REG8(0x5ca5), 0xaf },
	{ CCI_REG8(0x5ca6), 0x8c },
	{ CCI_REG8(0x5ca7), 0x9c },
	{ CCI_REG8(0x5ca8), 0xae },
	{ CCI_REG8(0x5ca9), 0x96 },
	{ CCI_REG8(0x5caa), 0xaa },
	{ CCI_REG8(0x5cab), 0xad },
	{ CCI_REG8(0x5cac), 0x67 },
	{ CCI_REG8(0x5cad), 0x74 },
	{ CCI_REG8(0x5cae), 0x85 },
	{ CCI_REG8(0x5caf), 0x83 },
	{ CCI_REG8(0x5cb0), 0x9f },
	{ CCI_REG8(0x5cb1), 0x97 },
	{ CCI_REG8(0x5cb2), 0x4d },
	{ CCI_REG8(0x5cb3), 0x5f },
	{ CCI_REG8(0x5cb4), 0x78 },
	{ CCI_REG8(0x5cb5), 0x7f },
	{ CCI_REG8(0x5cb6), 0x8d },
	{ CCI_REG8(0x5cb7), 0x80 },
	{ CCI_REG8(0x5cb8), 0x25 },
	{ CCI_REG8(0x5cb9), 0x4b },
	{ CCI_REG8(0x5cba), 0x54 },
	{ CCI_REG8(0x5cbb), 0x66 },
	{ CCI_REG8(0x5cbc), 0x75 },
	{ CCI_REG8(0x5cbd), 0x8e },
	{ CCI_REG8(0x5cbe), 0x32 },
	{ CCI_REG8(0x5cbf), 0x4c },
	{ CCI_REG8(0x5cc0), 0x47 },
	{ CCI_REG8(0x5cc1), 0x55 },
	{ CCI_REG8(0x5cc2), 0x7f },
	{ CCI_REG8(0x5cc3), 0x71 },
	{ CCI_REG8(0x5cc4), 0xbc },
	{ CCI_REG8(0x5cc5), 0xc9 },
	{ CCI_REG8(0x5cc6), 0xce },
	{ CCI_REG8(0x5cc7), 0xb5 },
	{ CCI_REG8(0x5cc8), 0x9e },
	{ CCI_REG8(0x5cc9), 0x70 },
	{ CCI_REG8(0x5cca), 0xce },
	{ CCI_REG8(0x5ccb), 0xb3 },
	{ CCI_REG8(0x5ccc), 0xac },
	{ CCI_REG8(0x5ccd), 0x90 },
	{ CCI_REG8(0x5cce), 0x77 },
	{ CCI_REG8(0x5ccf), 0x6d },
	{ CCI_REG8(0x5cd0), 0xd0 },
	{ CCI_REG8(0x5cd1), 0xb6 },
	{ CCI_REG8(0x5cd2), 0x81 },
	{ CCI_REG8(0x5cd3), 0x74 },
	{ CCI_REG8(0x5cd4), 0x60 },
	{ CCI_REG8(0x5cd5), 0x52 },
	{ CCI_REG8(0x5cd6), 0xd7 },
	{ CCI_REG8(0x5cd7), 0xcb },
	{ CCI_REG8(0x5cd8), 0x8f },
	{ CCI_REG8(0x5cd9), 0x61 },
	{ CCI_REG8(0x5cda), 0x42 },
	{ CCI_REG8(0x5cdb), 0x32 },
	{ CCI_REG8(0x5cdc), 0xc9 },
	{ CCI_REG8(0x5cdd), 0xad },
	{ CCI_REG8(0x5cde), 0x6d },
	{ CCI_REG8(0x5cdf), 0x48 },
	{ CCI_REG8(0x5ce0), 0x27 },
	{ CCI_REG8(0x5ce1), 0x15 },
	{ CCI_REG8(0x5ce2), 0xa3 },
	{ CCI_REG8(0x5ce3), 0x8f },
	{ CCI_REG8(0x5ce4), 0x31 },
	{ CCI_REG8(0x5ce5), 0x19 },
	{ CCI_REG8(0x5ce6), 0x2b },
	{ CCI_REG8(0x5ce7), 0x28 },
	{ CCI_REG8(0x5ce8), 0x44 },
	{ CCI_REG8(0x5ce9), 0x36 },
	{ CCI_REG8(0x5cea), 0x24 },
	{ CCI_REG8(0x5ceb), 0x20 },
	{ CCI_REG8(0x5cec), 0x5c },
	{ CCI_REG8(0x5ced), 0x7d },
	{ CCI_REG8(0x5cee), 0x34 },
	{ CCI_REG8(0x5cef), 0x40 },
	{ CCI_REG8(0x5cf0), 0x5e },
	{ CCI_REG8(0x5cf1), 0x5b },
	{ CCI_REG8(0x5cf2), 0x64 },
	{ CCI_REG8(0x5cf3), 0x81 },
	{ CCI_REG8(0x5cf4), 0x3b },
	{ CCI_REG8(0x5cf5), 0x44 },
	{ CCI_REG8(0x5cf6), 0x76 },
	{ CCI_REG8(0x5cf7), 0x72 },
	{ CCI_REG8(0x5cf8), 0x87 },
	{ CCI_REG8(0x5cf9), 0xaf },
	{ CCI_REG8(0x5cfa), 0x3e },
	{ CCI_REG8(0x5cfb), 0x47 },
	{ CCI_REG8(0x5cfc), 0x8d },
	{ CCI_REG8(0x5cfd), 0x9d },
	{ CCI_REG8(0x5cfe), 0xb4 },
	{ CCI_REG8(0x5cff), 0xd8 },
	{ CCI_REG8(0x5d00), 0x41 },
	{ CCI_REG8(0x5d01), 0x6f },
	{ CCI_REG8(0x5d02), 0xa8 },
	{ CCI_REG8(0x5d03), 0xcf },
	{ CCI_REG8(0x5d04), 0xd5 },
	{ CCI_REG8(0x5d05), 0xf9 },
	{ CCI_REG8(0x5d06), 0x6a },
	{ CCI_REG8(0x5d07), 0x8c },
	{ CCI_REG8(0x5d08), 0xc7 },
	{ CCI_REG8(0x5d09), 0xfe },
	{ CCI_REG8(0x5d0a), 0xec },
	{ CCI_REG8(0x5d0b), 0xe4 },
	{ CCI_REG8(0x5d0c), 0x91 },
	{ CCI_REG8(0x5d0d), 0xad },
	{ CCI_REG8(0x5d0e), 0xa4 },
	{ CCI_REG8(0x5d0f), 0xba },
	{ CCI_REG8(0x5d10), 0x90 },
	{ CCI_REG8(0x5d11), 0x9a },
	{ CCI_REG8(0x5d12), 0xa8 },
	{ CCI_REG8(0x5d13), 0x96 },
	{ CCI_REG8(0x5d14), 0x9d },
	{ CCI_REG8(0x5d15), 0x94 },
	{ CCI_REG8(0x5d16), 0x85 },
	{ CCI_REG8(0x5d17), 0x8e },
	{ CCI_REG8(0x5d18), 0x90 },
	{ CCI_REG8(0x5d19), 0x9a },
	{ CCI_REG8(0x5d1a), 0x77 },
	{ CCI_REG8(0x5d1b), 0x8f },
	{ CCI_REG8(0x5d1c), 0x70 },
	{ CCI_REG8(0x5d1d), 0x61 },
	{ CCI_REG8(0x5d1e), 0x87 },
	{ CCI_REG8(0x5d1f), 0x8c },
	{ CCI_REG8(0x5d20), 0x7a },
	{ CCI_REG8(0x5d21), 0x67 },
	{ CCI_REG8(0x5d22), 0x5c },
	{ CCI_REG8(0x5d23), 0x4d },
	{ CCI_REG8(0x5d24), 0x89 },
	{ CCI_REG8(0x5d25), 0x71 },
	{ CCI_REG8(0x5d26), 0x6c },
	{ CCI_REG8(0x5d27), 0x50 },
	{ CCI_REG8(0x5d28), 0x49 },
	{ CCI_REG8(0x5d29), 0x3b },
	{ CCI_REG8(0x5d2a), 0x77 },
	{ CCI_REG8(0x5d2b), 0x67 },
	{ CCI_REG8(0x5d2c), 0x5f },
	{ CCI_REG8(0x5d2d), 0x4c },
	{ CCI_REG8(0x5d2e), 0x4e },
	{ CCI_REG8(0x5d2f), 0x32 },
	{ CCI_REG8(0x5d30), 0x28 },
	{ CCI_REG8(0x5d31), 0x2a },
	{ CCI_REG8(0x5d32), 0x30 },
	{ CCI_REG8(0x5d33), 0x64 },
	{ CCI_REG8(0x5d34), 0x84 },
	{ CCI_REG8(0x5d35), 0xa2 },
	{ CCI_REG8(0x5d36), 0x04 },
	{ CCI_REG8(0x5d37), 0x29 },
	{ CCI_REG8(0x5d38), 0x58 },
	{ CCI_REG8(0x5d39), 0x74 },
	{ CCI_REG8(0x5d3a), 0xa1 },
	{ CCI_REG8(0x5d3b), 0xda },
	{ CCI_REG8(0x5d3c), 0x0a },
	{ CCI_REG8(0x5d3d), 0x17 },
	{ CCI_REG8(0x5d3e), 0x67 },
	{ CCI_REG8(0x5d3f), 0x83 },
	{ CCI_REG8(0x5d40), 0xcb },
	{ CCI_REG8(0x5d41), 0xef },
	{ CCI_REG8(0x5d42), 0x06 },
	{ CCI_REG8(0x5d43), 0x3c },
	{ CCI_REG8(0x5d44), 0x71 },
	{ CCI_REG8(0x5d45), 0x9a },
	{ CCI_REG8(0x5d46), 0xb4 },
	{ CCI_REG8(0x5d47), 0xd5 },
	{ CCI_REG8(0x5d48), 0x43 },
	{ CCI_REG8(0x5d49), 0x64 },
	{ CCI_REG8(0x5d4a), 0xab },
	{ CCI_REG8(0x5d4b), 0xa3 },
	{ CCI_REG8(0x5d4c), 0xb4 },
	{ CCI_REG8(0x5d4d), 0xd8 },
	{ CCI_REG8(0x5d4e), 0x7f },
	{ CCI_REG8(0x5d4f), 0x9e },
	{ CCI_REG8(0x5d50), 0xcd },
	{ CCI_REG8(0x5d51), 0xce },
	{ CCI_REG8(0x5d52), 0xca },
	{ CCI_REG8(0x5d53), 0xc6 },
	{ CCI_REG8(0x5d54), 0xd4 },
	{ CCI_REG8(0x5d55), 0xe3 },
	{ CCI_REG8(0x5d56), 0xc7 },
	{ CCI_REG8(0x5d57), 0x82 },
	{ CCI_REG8(0x5d58), 0x69 },
	{ CCI_REG8(0x5d59), 0x49 },
	{ CCI_REG8(0x5d5a), 0xf2 },
	{ CCI_REG8(0x5d5b), 0xe2 },
	{ CCI_REG8(0x5d5c), 0xa5 },
	{ CCI_REG8(0x5d5d), 0x78 },
	{ CCI_REG8(0x5d5e), 0x4a },
	{ CCI_REG8(0x5d5f), 0x16 },
	{ CCI_REG8(0x5d60), 0xf5 },
	{ CCI_REG8(0x5d61), 0xe7 },
	{ CCI_REG8(0x5d62), 0x9b },
	{ CCI_REG8(0x5d63), 0x66 },
	{ CCI_REG8(0x5d64), 0x21 },
	{ CCI_REG8(0x5d65), 0x02 },
	{ CCI_REG8(0x5d66), 0xf3 },
	{ CCI_REG8(0x5d67), 0xd9 },
	{ CCI_REG8(0x5d68), 0x83 },
	{ CCI_REG8(0x5d69), 0x7b },
	{ CCI_REG8(0x5d6a), 0x3f },
	{ CCI_REG8(0x5d6b), 0x1a },
	{ CCI_REG8(0x5d6c), 0xb7 },
	{ CCI_REG8(0x5d6d), 0x93 },
	{ CCI_REG8(0x5d6e), 0x63 },
	{ CCI_REG8(0x5d6f), 0x6a },
	{ CCI_REG8(0x5d70), 0x4b },
	{ CCI_REG8(0x5d71), 0x2e },
	{ CCI_REG8(0x5d72), 0x84 },
	{ CCI_REG8(0x5d73), 0x7a },
	{ CCI_REG8(0x5d74), 0x35 },
	{ CCI_REG8(0x5d75), 0x4b },
	{ CCI_REG8(0x5d76), 0x48 },
	{ CCI_REG8(0x5d77), 0x3a },
	{ CCI_REG8(0x5d78), 0x41 },
	{ CCI_REG8(0x5d79), 0x37 },
	{ CCI_REG8(0x5d7a), 0x47 },
	{ CCI_REG8(0x5d7b), 0x76 },
	{ CCI_REG8(0x5d7c), 0x99 },
	{ CCI_REG8(0x5d7d), 0xaf },
	{ CCI_REG8(0x5d7e), 0x4e },
	{ CCI_REG8(0x5d7f), 0x4d },
	{ CCI_REG8(0x5d80), 0x6e },
	{ CCI_REG8(0x5d81), 0x87 },
	{ CCI_REG8(0x5d82), 0xaf },
	{ CCI_REG8(0x5d83), 0xbd },
	{ CCI_REG8(0x5d84), 0x35 },
	{ CCI_REG8(0x5d85), 0x46 },
	{ CCI_REG8(0x5d86), 0x7c },
	{ CCI_REG8(0x5d87), 0x9a },
	{ CCI_REG8(0x5d88), 0xa5 },
	{ CCI_REG8(0x5d89), 0xc9 },
	{ CCI_REG8(0x5d8a), 0x4d },
	{ CCI_REG8(0x5d8b), 0x58 },
	{ CCI_REG8(0x5d8c), 0x7b },
	{ CCI_REG8(0x5d8d), 0x8c },
	{ CCI_REG8(0x5d8e), 0xaf },
	{ CCI_REG8(0x5d8f), 0xb7 },
	{ CCI_REG8(0x5d90), 0x50 },
	{ CCI_REG8(0x5d91), 0x62 },
	{ CCI_REG8(0x5d92), 0x71 },
	{ CCI_REG8(0x5d93), 0x83 },
	{ CCI_REG8(0x5d94), 0x94 },
	{ CCI_REG8(0x5d95), 0xa5 },
	{ CCI_REG8(0x5d96), 0x66 },
	{ CCI_REG8(0x5d97), 0x73 },
	{ CCI_REG8(0x5d98), 0x9a },
	{ CCI_REG8(0x5d99), 0x90 },
	{ CCI_REG8(0x5d9a), 0xa8 },
	{ CCI_REG8(0x5d9b), 0xa2 },
	{ CCI_REG8(0x5d9c), 0xbb },
	{ CCI_REG8(0x5d9d), 0x98 },
	{ CCI_REG8(0x5d9e), 0x64 },
	{ CCI_REG8(0x5d9f), 0x36 },
	{ CCI_REG8(0x5da0), 0x28 },
	{ CCI_REG8(0x5da1), 0x2e },
	{ CCI_REG8(0x5da2), 0xc4 },
	{ CCI_REG8(0x5da3), 0xa1 },
	{ CCI_REG8(0x5da4), 0x8b },
	{ CCI_REG8(0x5da5), 0x5b },
	{ CCI_REG8(0x5da6), 0x28 },
	{ CCI_REG8(0x5da7), 0x01 },
	{ CCI_REG8(0x5da8), 0xe8 },
	{ CCI_REG8(0x5da9), 0xcb },
	{ CCI_REG8(0x5daa), 0x86 },
	{ CCI_REG8(0x5dab), 0x61 },
	{ CCI_REG8(0x5dac), 0x16 },
	{ CCI_REG8(0x5dad), 0x0a },
	{ CCI_REG8(0x5dae), 0xd7 },
	{ CCI_REG8(0x5daf), 0xb5 },
	{ CCI_REG8(0x5db0), 0x9b },
	{ CCI_REG8(0x5db1), 0x70 },
	{ CCI_REG8(0x5db2), 0x3c },
	{ CCI_REG8(0x5db3), 0x02 },
	{ CCI_REG8(0x5db4), 0xd8 },
	{ CCI_REG8(0x5db5), 0xc9 },
	{ CCI_REG8(0x5db6), 0xa5 },
	{ CCI_REG8(0x5db7), 0xae },
	{ CCI_REG8(0x5db8), 0x7a },
	{ CCI_REG8(0x5db9), 0x4d },
	{ CCI_REG8(0x5dba), 0xc4 },
	{ CCI_REG8(0x5dbb), 0xc2 },
	{ CCI_REG8(0x5dbc), 0xc6 },
	{ CCI_REG8(0x5dbd), 0xc3 },
	{ CCI_REG8(0x5dbe), 0x9d },
	{ CCI_REG8(0x5dbf), 0x7e },
	{ CCI_REG8(0x5dc0), 0x36 },
	{ CCI_REG8(0x5dc1), 0x51 },
	{ CCI_REG8(0x5dc2), 0x81 },
	{ CCI_REG8(0x5dc3), 0xc7 },
	{ CCI_REG8(0x5dc4), 0xee },
	{ CCI_REG8(0x5dc5), 0xd7 },
	{ CCI_REG8(0x5dc6), 0x17 },
	{ CCI_REG8(0x5dc7), 0x37 },
	{ CCI_REG8(0x5dc8), 0x7b },
	{ CCI_REG8(0x5dc9), 0xb8 },
	{ CCI_REG8(0x5dca), 0xef },
	{ CCI_REG8(0x5dcb), 0xf0 },
	{ CCI_REG8(0x5dcc), 0x03 },
	{ CCI_REG8(0x5dcd), 0x2d },
	{ CCI_REG8(0x5dce), 0x60 },
	{ CCI_REG8(0x5dcf), 0x9e },
	{ CCI_REG8(0x5dd0), 0xe0 },
	{ CCI_REG8(0x5dd1), 0xf5 },
	{ CCI_REG8(0x5dd2), 0x1a },
	{ CCI_REG8(0x5dd3), 0x3b },
	{ CCI_REG8(0x5dd4), 0x7a },
	{ CCI_REG8(0x5dd5), 0x86 },
	{ CCI_REG8(0x5dd6), 0xc5 },
	{ CCI_REG8(0x5dd7), 0xf0 },
	{ CCI_REG8(0x5dd8), 0x28 },
	{ CCI_REG8(0x5dd9), 0x32 },
	{ CCI_REG8(0x5dda), 0x53 },
	{ CCI_REG8(0x5ddb), 0x6d },
	{ CCI_REG8(0x5ddc), 0x9e },
	{ CCI_REG8(0x5ddd), 0xb7 },
	{ CCI_REG8(0x5dde), 0x27 },
	{ CCI_REG8(0x5ddf), 0x3c },
	{ CCI_REG8(0x5de0), 0x3c },
	{ CCI_REG8(0x5de1), 0x35 },
	{ CCI_REG8(0x5de2), 0x61 },
	{ CCI_REG8(0x5de3), 0x86 },
	{ CCI_REG8(0x5de4), 0xa7 },
	{ CCI_REG8(0x5de5), 0x93 },
	{ CCI_REG8(0x5de6), 0x72 },
	{ CCI_REG8(0x5de7), 0x47 },
	{ CCI_REG8(0x5de8), 0x49 },
	{ CCI_REG8(0x5de9), 0x45 },
	{ CCI_REG8(0x5dea), 0xb0 },
	{ CCI_REG8(0x5deb), 0xa2 },
	{ CCI_REG8(0x5dec), 0x81 },
	{ CCI_REG8(0x5ded), 0x68 },
	{ CCI_REG8(0x5dee), 0x46 },
	{ CCI_REG8(0x5def), 0x4d },
	{ CCI_REG8(0x5df0), 0xcc },
	{ CCI_REG8(0x5df1), 0xbe },
	{ CCI_REG8(0x5df2), 0x9b },
	{ CCI_REG8(0x5df3), 0x7e },
	{ CCI_REG8(0x5df4), 0x5b },
	{ CCI_REG8(0x5df5), 0x4b },
	{ CCI_REG8(0x5df6), 0xcb },
	{ CCI_REG8(0x5df7), 0xa0 },
	{ CCI_REG8(0x5df8), 0x8c },
	{ CCI_REG8(0x5df9), 0x7a },
	{ CCI_REG8(0x5dfa), 0x52 },
	{ CCI_REG8(0x5dfb), 0x40 },
	{ CCI_REG8(0x5dfc), 0xb9 },
	{ CCI_REG8(0x5dfd), 0xaf },
	{ CCI_REG8(0x5dfe), 0x87 },
	{ CCI_REG8(0x5dff), 0x76 },
	{ CCI_REG8(0x5e00), 0x65 },
	{ CCI_REG8(0x5e01), 0x55 },
	{ CCI_REG8(0x5e02), 0xa7 },
	{ CCI_REG8(0x5e03), 0xa0 },
	{ CCI_REG8(0x5e04), 0xab },
	{ CCI_REG8(0x5e05), 0x85 },
	{ CCI_REG8(0x5e06), 0x74 },
	{ CCI_REG8(0x5e07), 0x79 },
	{ CCI_REG8(0x5e08), 0x73 },
	{ CCI_REG8(0x5e09), 0x91 },
	{ CCI_REG8(0x5e0a), 0xde },
	{ CCI_REG8(0x5e0b), 0xc6 },
	{ CCI_REG8(0x5e0c), 0xc2 },
	{ CCI_REG8(0x5e0d), 0xc5 },
	{ CCI_REG8(0x5e0e), 0x44 },
	{ CCI_REG8(0x5e0f), 0x7c },
	{ CCI_REG8(0x5e10), 0xa3 },
	{ CCI_REG8(0x5e11), 0xa7 },
	{ CCI_REG8(0x5e12), 0xb4 },
	{ CCI_REG8(0x5e13), 0xda },
	{ CCI_REG8(0x5e14), 0x06 },
	{ CCI_REG8(0x5e15), 0x31 },
	{ CCI_REG8(0x5e16), 0x74 },
	{ CCI_REG8(0x5e17), 0x80 },
	{ CCI_REG8(0x5e18), 0xbe },
	{ CCI_REG8(0x5e19), 0xd9 },
	{ CCI_REG8(0x5e1a), 0x0a },
	{ CCI_REG8(0x5e1b), 0x1f },
	{ CCI_REG8(0x5e1c), 0x6c },
	{ CCI_REG8(0x5e1d), 0x8b },
	{ CCI_REG8(0x5e1e), 0xba },
	{ CCI_REG8(0x5e1f), 0xdb },
	{ CCI_REG8(0x5e20), 0x0a },
	{ CCI_REG8(0x5e21), 0x10 },
	{ CCI_REG8(0x5e22), 0x46 },
	{ CCI_REG8(0x5e23), 0x7f },
	{ CCI_REG8(0x5e24), 0x96 },
	{ CCI_REG8(0x5e25), 0xb6 },
	{ CCI_REG8(0x5e26), 0x1c },
	{ CCI_REG8(0x5e27), 0x17 },
	{ CCI_REG8(0x5e28), 0x36 },
	{ CCI_REG8(0x5e29), 0x67 },
	{ CCI_REG8(0x5e2a), 0x8d },
	{ CCI_REG8(0x5e2b), 0xaa },
	{ CCI_REG8(0x5e2c), 0x82 },
	{ CCI_REG8(0x5e2d), 0x62 },
	{ CCI_REG8(0x5e2e), 0x3c },
	{ CCI_REG8(0x5e2f), 0x36 },
	{ CCI_REG8(0x5e30), 0x36 },
	{ CCI_REG8(0x5e31), 0x3a },
	{ CCI_REG8(0x5e32), 0xbe },
	{ CCI_REG8(0x5e33), 0x87 },
	{ CCI_REG8(0x5e34), 0x55 },
	{ CCI_REG8(0x5e35), 0x50 },
	{ CCI_REG8(0x5e36), 0x35 },
	{ CCI_REG8(0x5e37), 0x29 },
	{ CCI_REG8(0x5e38), 0xfb },
	{ CCI_REG8(0x5e39), 0xcc },
	{ CCI_REG8(0x5e3a), 0x88 },
	{ CCI_REG8(0x5e3b), 0x79 },
	{ CCI_REG8(0x5e3c), 0x36 },
	{ CCI_REG8(0x5e3d), 0x1c },
	{ CCI_REG8(0x5e3e), 0xf5 },
	{ CCI_REG8(0x5e3f), 0xe7 },
	{ CCI_REG8(0x5e40), 0x9b },
	{ CCI_REG8(0x5e41), 0x67 },
	{ CCI_REG8(0x5e42), 0x3c },
	{ CCI_REG8(0x5e43), 0x1e },
	{ CCI_REG8(0x5e44), 0xf7 },
	{ CCI_REG8(0x5e45), 0xec },
	{ CCI_REG8(0x5e46), 0xa4 },
	{ CCI_REG8(0x5e47), 0x7c },
	{ CCI_REG8(0x5e48), 0x40 },
	{ CCI_REG8(0x5e49), 0x21 },
	{ CCI_REG8(0x5e4a), 0xe9 },
	{ CCI_REG8(0x5e4b), 0xe8 },
	{ CCI_REG8(0x5e4c), 0xcc },
	{ CCI_REG8(0x5e4d), 0x8e },
	{ CCI_REG8(0x5e4e), 0x6d },
	{ CCI_REG8(0x5e4f), 0x46 },
	{ CCI_REG8(0x5e50), 0x7c },
	{ CCI_REG8(0x5e51), 0x8b },
	{ CCI_REG8(0x5e52), 0x99 },
	{ CCI_REG8(0x5e53), 0x91 },
	{ CCI_REG8(0x5e54), 0xa3 },
	{ CCI_REG8(0x5e55), 0xa6 },
	{ CCI_REG8(0x5e56), 0x6c },
	{ CCI_REG8(0x5e57), 0x7e },
	{ CCI_REG8(0x5e58), 0x88 },
	{ CCI_REG8(0x5e59), 0x84 },
	{ CCI_REG8(0x5e5a), 0xae },
	{ CCI_REG8(0x5e5b), 0xbf },
	{ CCI_REG8(0x5e5c), 0x5b },
	{ CCI_REG8(0x5e5d), 0x6a },
	{ CCI_REG8(0x5e5e), 0x70 },
	{ CCI_REG8(0x5e5f), 0x80 },
	{ CCI_REG8(0x5e60), 0xa2 },
	{ CCI_REG8(0x5e61), 0xcb },
	{ CCI_REG8(0x5e62), 0x4d },
	{ CCI_REG8(0x5e63), 0x5f },
	{ CCI_REG8(0x5e64), 0x76 },
	{ CCI_REG8(0x5e65), 0x9d },
	{ CCI_REG8(0x5e66), 0xbb },
	{ CCI_REG8(0x5e67), 0xcc },
	{ CCI_REG8(0x5e68), 0x41 },
	{ CCI_REG8(0x5e69), 0x59 },
	{ CCI_REG8(0x5e6a), 0x61 },
	{ CCI_REG8(0x5e6b), 0x99 },
	{ CCI_REG8(0x5e6c), 0xa3 },
	{ CCI_REG8(0x5e6d), 0xb0 },
	{ CCI_REG8(0x5e6e), 0x5b },
	{ CCI_REG8(0x5e6f), 0x41 },
	{ CCI_REG8(0x5e70), 0x5f },
	{ CCI_REG8(0x5e71), 0x8d },
	{ CCI_REG8(0x5e72), 0x97 },
	{ CCI_REG8(0x5e73), 0xa1 },
	{ CCI_REG8(0x5e74), 0xc2 },
	{ CCI_REG8(0x5e75), 0xc1 },
	{ CCI_REG8(0x5e76), 0xda },
	{ CCI_REG8(0x5e77), 0xdc },
	{ CCI_REG8(0x5e78), 0xab },
	{ CCI_REG8(0x5e79), 0x86 },
	{ CCI_REG8(0x5e7a), 0xc4 },
	{ CCI_REG8(0x5e7b), 0xcb },
	{ CCI_REG8(0x5e7c), 0xb8 },
	{ CCI_REG8(0x5e7d), 0xa6 },
	{ CCI_REG8(0x5e7e), 0x7f },
	{ CCI_REG8(0x5e7f), 0x4f },
	{ CCI_REG8(0x5e80), 0xdb },
	{ CCI_REG8(0x5e81), 0xbc },
	{ CCI_REG8(0x5e82), 0x84 },
	{ CCI_REG8(0x5e83), 0x77 },
	{ CCI_REG8(0x5e84), 0x33 },
	{ CCI_REG8(0x5e85), 0x09 },
	{ CCI_REG8(0x5e86), 0xd8 },
	{ CCI_REG8(0x5e87), 0xb8 },
	{ CCI_REG8(0x5e88), 0x89 },
	{ CCI_REG8(0x5e89), 0x6e },
	{ CCI_REG8(0x5e8a), 0x18 },
	{ CCI_REG8(0x5e8b), 0x0a },
	{ CCI_REG8(0x5e8c), 0xb6 },
	{ CCI_REG8(0x5e8d), 0x94 },
	{ CCI_REG8(0x5e8e), 0x72 },
	{ CCI_REG8(0x5e8f), 0x47 },
	{ CCI_REG8(0x5e90), 0x12 },
	{ CCI_REG8(0x5e91), 0x0a },
	{ CCI_REG8(0x5e92), 0x95 },
	{ CCI_REG8(0x5e93), 0x83 },
	{ CCI_REG8(0x5e94), 0x65 },
	{ CCI_REG8(0x5e95), 0x35 },
	{ CCI_REG8(0x5e96), 0x15 },
	{ CCI_REG8(0x5e97), 0x19 },
	{ CCI_REG8(0x5e98), 0x3e },
	{ CCI_REG8(0x5e99), 0x3d },
	{ CCI_REG8(0x5e9a), 0x33 },
	{ CCI_REG8(0x5e9b), 0x3c },
	{ CCI_REG8(0x5e9c), 0x69 },
	{ CCI_REG8(0x5e9d), 0x73 },
	{ CCI_REG8(0x5e9e), 0x2e },
	{ CCI_REG8(0x5e9f), 0x33 },
	{ CCI_REG8(0x5ea0), 0x5c },
	{ CCI_REG8(0x5ea1), 0x54 },
	{ CCI_REG8(0x5ea2), 0x87 },
	{ CCI_REG8(0x5ea3), 0xb4 },
	{ CCI_REG8(0x5ea4), 0x12 },
	{ CCI_REG8(0x5ea5), 0x3c },
	{ CCI_REG8(0x5ea6), 0x64 },
	{ CCI_REG8(0x5ea7), 0x8e },
	{ CCI_REG8(0x5ea8), 0xc2 },
	{ CCI_REG8(0x5ea9), 0xf6 },
	{ CCI_REG8(0x5eaa), 0x1e },
	{ CCI_REG8(0x5eab), 0x3b },
	{ CCI_REG8(0x5eac), 0x66 },
	{ CCI_REG8(0x5ead), 0x9f },
	{ CCI_REG8(0x5eae), 0xe5 },
	{ CCI_REG8(0x5eaf), 0xf5 },
	{ CCI_REG8(0x5eb0), 0x21 },
	{ CCI_REG8(0x5eb1), 0x4c },
	{ CCI_REG8(0x5eb2), 0x7e },
	{ CCI_REG8(0x5eb3), 0xa5 },
	{ CCI_REG8(0x5eb4), 0xed },
	{ CCI_REG8(0x5eb5), 0xf5 },
	{ CCI_REG8(0x5eb6), 0x5a },
	{ CCI_REG8(0x5eb7), 0x69 },
	{ CCI_REG8(0x5eb8), 0x8e },
	{ CCI_REG8(0x5eb9), 0xce },
	{ CCI_REG8(0x5eba), 0xd5 },
	{ CCI_REG8(0x5ebb), 0xe2 },
	{ CCI_REG8(0x5ebc), 0xa4 },
	{ CCI_REG8(0x5ebd), 0xa6 },
	{ CCI_REG8(0x5ebe), 0x91 },
	{ CCI_REG8(0x5ebf), 0x9a },
	{ CCI_REG8(0x5ec0), 0x88 },
	{ CCI_REG8(0x5ec1), 0x77 },
	{ CCI_REG8(0x5ec2), 0xb2 },
	{ CCI_REG8(0x5ec3), 0xa3 },
	{ CCI_REG8(0x5ec4), 0x85 },
	{ CCI_REG8(0x5ec5), 0x8b },
	{ CCI_REG8(0x5ec6), 0x7e },
	{ CCI_REG8(0x5ec7), 0x68 },
	{ CCI_REG8(0x5ec8), 0xce },
	{ CCI_REG8(0x5ec9), 0xa6 },
	{ CCI_REG8(0x5eca), 0x86 },
	{ CCI_REG8(0x5ecb), 0x72 },
	{ CCI_REG8(0x5ecc), 0x6b },
	{ CCI_REG8(0x5ecd), 0x45 },
	{ CCI_REG8(0x5ece), 0xcc },
	{ CCI_REG8(0x5ecf), 0xbe },
	{ CCI_REG8(0x5ed0), 0x9c },
	{ CCI_REG8(0x5ed1), 0x72 },
	{ CCI_REG8(0x5ed2), 0x5f },
	{ CCI_REG8(0x5ed3), 0x4f },
	{ CCI_REG8(0x5ed4), 0xb1 },
	{ CCI_REG8(0x5ed5), 0xa6 },
	{ CCI_REG8(0x5ed6), 0x98 },
	{ CCI_REG8(0x5ed7), 0x63 },
	{ CCI_REG8(0x5ed8), 0x58 },
	{ CCI_REG8(0x5ed9), 0x40 },
	{ CCI_REG8(0x5eda), 0xa1 },
	{ CCI_REG8(0x5edb), 0xab },
	{ CCI_REG8(0x5edc), 0x8d },
	{ CCI_REG8(0x5edd), 0x52 },
	{ CCI_REG8(0x5ede), 0x47 },
	{ CCI_REG8(0x5edf), 0x5a },
};

/* 4576x3296, 30 fps */
static const struct cci_reg_sequence ov60a40_4576x3296_mode[] = {
	{ CCI_REG8(0x0305), 0xfa },
	{ CCI_REG8(0x0307), 0x01 },
	{ CCI_REG8(0x0316), 0x2c },
	{ CCI_REG8(0x4837), 0x0e },
	{ CCI_REG8(0x3451), 0x0e },
	{ CCI_REG8(0x3604), 0x74 },
	{ CCI_REG8(0x3714), 0x63 },
	{ CCI_REG8(0x373d), 0x00 },
	{ CCI_REG8(0x3760), 0x10 },
	{ CCI_REG8(0x3814), 0x11 },
	{ CCI_REG8(0x3815), 0x11 },
	{ CCI_REG8(0x3820), 0x02 },
	{ CCI_REG8(0x3821), 0x14 },
	{ CCI_REG8(0x3837), 0x07 },
	{ CCI_REG8(0x383f), 0x08 },
	{ CCI_REG8(0x384d), 0x39 },
	{ CCI_REG8(0x3858), 0x20 },
	{ CCI_REG8(0x3859), 0x20 },
	{ CCI_REG8(0x3889), 0x20 },
	{ CCI_REG8(0x388b), 0x14 },
	{ CCI_REG8(0x388c), 0x02 },
	{ CCI_REG8(0x388d), 0x38 },
	{ CCI_REG8(0x3918), 0xc0 },
	{ CCI_REG8(0x3971), 0x66 },
	{ CCI_REG8(0x3972), 0x66 },
	{ CCI_REG8(0x3973), 0x66 },
	{ CCI_REG8(0x3974), 0x7b },
	{ CCI_REG8(0x3975), 0x55 },
	{ CCI_REG8(0x3976), 0x55 },
	{ CCI_REG8(0x3977), 0x55 },
	{ CCI_REG8(0x3978), 0x57 },
	{ CCI_REG8(0x397e), 0x00 },
	{ CCI_REG8(0x3981), 0xeb },
	{ CCI_REG8(0x3982), 0x46 },
	{ CCI_REG8(0x398c), 0x07 },
	{ CCI_REG8(0x398d), 0x07 },
	{ CCI_REG8(0x398e), 0x07 },
	{ CCI_REG8(0x3992), 0x07 },
	{ CCI_REG8(0x3993), 0x07 },
	{ CCI_REG8(0x3994), 0x07 },
	{ CCI_REG8(0x3995), 0x12 },
	{ CCI_REG8(0x3996), 0x17 },
	{ CCI_REG8(0x3997), 0x0f },
	{ CCI_REG8(0x3998), 0x0e },
	{ CCI_REG8(0x3999), 0x07 },
	{ CCI_REG8(0x399a), 0x0d },
	{ CCI_REG8(0x399b), 0x05 },
	{ CCI_REG8(0x399c), 0x88 },
	{ CCI_REG8(0x399d), 0x88 },
	{ CCI_REG8(0x399e), 0xbb },
	{ CCI_REG8(0x399f), 0xbb },
	{ CCI_REG8(0x39d8), 0x0d },
	{ CCI_REG8(0x39dc), 0x08 },
	{ CCI_REG8(0x39dd), 0x08 },
	{ CCI_REG8(0x39de), 0x08 },
	{ CCI_REG8(0x39df), 0x08 },
	{ CCI_REG8(0x39e0), 0x03 },
	{ CCI_REG8(0x39e1), 0x0b },
	{ CCI_REG8(0x39e2), 0x0d },
	{ CCI_REG8(0x39e3), 0x0e },
	{ CCI_REG8(0x39e6), 0xcc },
	{ CCI_REG8(0x39e7), 0xcc },
	{ CCI_REG8(0x39ea), 0xcc },
	{ CCI_REG8(0x39eb), 0xcc },
	{ CCI_REG8(0x39f2), 0xff },
	{ CCI_REG8(0x39f3), 0xfc },
	{ CCI_REG8(0x39f4), 0x37 },
	{ CCI_REG8(0x39f5), 0xff },
	{ CCI_REG8(0x39f6), 0x01 },
	{ CCI_REG8(0x4016), 0x0f },
	{ CCI_REG8(0x4018), 0x0f },
	{ CCI_REG8(0x4510), 0x01 },
	{ CCI_REG8(0x4511), 0x00 },
	{ CCI_REG8(0x4514), 0x00 },
	{ CCI_REG8(0x4515), 0x00 },
	{ CCI_REG8(0x4516), 0x00 },
	{ CCI_REG8(0x4517), 0x00 },
	{ CCI_REG8(0x4518), 0x00 },
	{ CCI_REG8(0x4519), 0x00 },
	{ CCI_REG8(0x45cb), 0x10 },
	{ CCI_REG8(0x4910), 0xec },
	{ CCI_REG8(0x4916), 0x0f },
	{ CCI_REG8(0x4918), 0x0f },
	{ CCI_REG8(0x4a10), 0x2c },
	{ CCI_REG8(0x4a16), 0x0f },
	{ CCI_REG8(0x4a18), 0x0f },
	{ CCI_REG8(0x5000), 0x55 },
	{ CCI_REG8(0x5001), 0x00 },
	{ CCI_REG8(0x5053), 0x08 },
	{ CCI_REG8(0x506a), 0x20 },
	{ CCI_REG8(0x5070), 0x0c },
	{ CCI_REG8(0x5071), 0x14 },
	{ CCI_REG8(0x5072), 0x1c },
	{ CCI_REG8(0x5075), 0xbe },
	{ CCI_REG8(0x8033), 0x30 },
	{ CCI_REG8(0x8037), 0x09 },
	{ CCI_REG8(0x8039), 0x33 },
	{ CCI_REG8(0x803b), 0x06 },
	{ CCI_REG8(0x8041), 0x1e },
	{ CCI_REG8(0x8045), 0x08 },
	{ CCI_REG8(0x8047), 0x08 },
	{ CCI_REG8(0x8049), 0x56 },
	{ CCI_REG8(0x804b), 0x37 },
	{ CCI_REG8(0x8115), 0x7a },
	{ CCI_REG8(0x83a9), 0x3b },
	{ CCI_REG8(0x380c), 0x04 },
	{ CCI_REG8(0x380d), 0x97 },
	{ CCI_REG8(0x380e), 0x0d },
	{ CCI_REG8(0x380f), 0x4c },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x00 },
	{ CCI_REG8(0x3803), 0x18 },
	{ CCI_REG8(0x3804), 0x23 },
	{ CCI_REG8(0x3805), 0xff },
	{ CCI_REG8(0x3806), 0x19 },
	{ CCI_REG8(0x3807), 0xe7 },
	{ CCI_REG8(0x3808), 0x11 },
	{ CCI_REG8(0x3809), 0xe0 },
	{ CCI_REG8(0x380a), 0x0c },
	{ CCI_REG8(0x380b), 0xe0 },
	{ CCI_REG8(0x3810), 0x00 },
	{ CCI_REG8(0x3811), 0x0f },
	{ CCI_REG8(0x3812), 0x00 },
	{ CCI_REG8(0x3813), 0x04 },
	{ CCI_REG8(0x3f07), 0x0a },
	{ CCI_REG8(0x3f09), 0x70 },
	{ CCI_REG8(0x3500), 0x00 },
	{ CCI_REG8(0x3501), 0x03 },
	{ CCI_REG8(0x3502), 0x20 },
	{ CCI_REG8(0x3508), 0x08 },
	{ CCI_REG8(0x3509), 0x00 },
	{ CCI_REG8(0x3900), 0x00 },
	{ CCI_REG8(0x4202), 0x00 },
};

static const struct ov60a40_mode ov60a40_supported_modes[] = {
	{
		/*
		 * 2x2 binned full field of view, 30 fps: 3404 lines of
		 * 9.79 us, 6714 pixel periods
		 */
		.width = 4576,
		.height = 3296,
		.hts = 6714,
		.vts = 3404,
		.exposure = 3388,
		.reg_list = {
			.regs = ov60a40_4576x3296_mode,
			.num_regs = ARRAY_SIZE(ov60a40_4576x3296_mode),
		},
	},
};

static int ov60a40_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov60a40 *ov60a40 = container_of(ctrl->handler, struct ov60a40,
					       ctrl_handler);
	const struct ov60a40_mode *mode = ov60a40->mode;
	s64 exposure_max;
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = mode->height + ctrl->val - OV60A40_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(ov60a40->exposure,
					 ov60a40->exposure->minimum,
					 exposure_max,
					 ov60a40->exposure->step,
					 ov60a40->exposure->default_value);
	}

	if (!pm_runtime_get_if_active(ov60a40->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(ov60a40->regmap, OV60A40_REG_AGAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(ov60a40->regmap, OV60A40_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(ov60a40->regmap, OV60A40_REG_VTS,
				ctrl->val + mode->height, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(ov60a40->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov60a40_ctrl_ops = {
	.s_ctrl = ov60a40_set_ctrl,
};

static int ov60a40_init_controls(struct ov60a40 *ov60a40)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &ov60a40->ctrl_handler;
	const struct ov60a40_mode *mode = ov60a40->mode;
	s64 hblank, vblank, exposure_max;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 8);

	ov60a40->link_freq =
		v4l2_ctrl_new_int_menu(ctrl_hdlr, &ov60a40_ctrl_ops,
				       V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(ov60a40_link_freq_menu) - 1, 0,
				       ov60a40_link_freq_menu);
	if (ov60a40->link_freq)
		ov60a40->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov60a40->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &ov60a40_ctrl_ops,
						V4L2_CID_PIXEL_RATE,
						OV60A40_PIXEL_RATE,
						OV60A40_PIXEL_RATE, 1,
						OV60A40_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	ov60a40->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &ov60a40_ctrl_ops,
					    V4L2_CID_HBLANK, hblank,
					    hblank, 1, hblank);
	if (ov60a40->hblank)
		ov60a40->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	ov60a40->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &ov60a40_ctrl_ops,
					    V4L2_CID_VBLANK, vblank,
					    OV60A40_VTS_MAX - mode->height, 1,
					    vblank);

	v4l2_ctrl_new_std(ctrl_hdlr, &ov60a40_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OV60A40_AGAIN_MIN, OV60A40_AGAIN_MAX,
			  OV60A40_AGAIN_STEP, OV60A40_AGAIN_DEFAULT);

	exposure_max = mode->vts - OV60A40_EXPOSURE_MARGIN;
	ov60a40->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &ov60a40_ctrl_ops,
					      V4L2_CID_EXPOSURE,
					      OV60A40_EXPOSURE_MIN,
					      exposure_max,
					      OV60A40_EXPOSURE_STEP,
					      mode->exposure);

	ret = v4l2_fwnode_device_parse(ov60a40->dev, &props);
	if (ret)
		goto error_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &ov60a40_ctrl_ops,
					      &props);
	if (ret)
		goto error_free_hdlr;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error_free_hdlr;
	}

	ov60a40->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int ov60a40_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct ov60a40 *ov60a40 = to_ov60a40(sd);
	const struct ov60a40_reg_list *reg_list = &ov60a40->mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(ov60a40->dev);
	if (ret)
		return ret;

	ret = cci_write(ov60a40->regmap, OV60A40_REG_SOFTWARE_RESET, 0x01, NULL);
	if (ret)
		goto error;

	usleep_range(1000, 1500);

	cci_multi_reg_write(ov60a40->regmap, ov60a40_init,
			    ARRAY_SIZE(ov60a40_init), &ret);
	cci_multi_reg_write(ov60a40->regmap, reg_list->regs,
			    reg_list->num_regs, &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(ov60a40->sd.ctrl_handler);

	cci_write(ov60a40->regmap, OV60A40_REG_MODE_SELECT,
		  OV60A40_MODE_STREAMING, &ret);
	if (ret)
		goto error;

	return 0;

error:
	dev_err(ov60a40->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(ov60a40->dev);

	return ret;
}

static int ov60a40_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct ov60a40 *ov60a40 = to_ov60a40(sd);
	int ret;

	ret = cci_write(ov60a40->regmap, OV60A40_REG_MODE_SELECT, 0, NULL);
	if (ret)
		dev_err(ov60a40->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(ov60a40->dev);

	return ret;
}

static void ov60a40_update_pad_format(const struct ov60a40_mode *mode,
				      struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ov60a40_set_pad_format(struct v4l2_subdev *sd,
				  const struct v4l2_subdev_client_info *ci,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_format *fmt)
{
	struct ov60a40 *ov60a40 = to_ov60a40(sd);
	s64 hblank, vblank, exposure_max;
	const struct ov60a40_mode *mode;

	mode = v4l2_find_nearest_size(ov60a40_supported_modes,
				      ARRAY_SIZE(ov60a40_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	ov60a40_update_pad_format(mode, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || ov60a40->mode == mode)
		goto set_format;

	hblank = mode->hts - mode->width;
	__v4l2_ctrl_modify_range(ov60a40->hblank, hblank, hblank, 1, hblank);

	vblank = mode->vts - mode->height;
	__v4l2_ctrl_modify_range(ov60a40->vblank, vblank,
				 OV60A40_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(ov60a40->vblank, vblank);

	exposure_max = mode->vts - OV60A40_EXPOSURE_MARGIN;
	__v4l2_ctrl_modify_range(ov60a40->exposure, OV60A40_EXPOSURE_MIN,
				 exposure_max, OV60A40_EXPOSURE_STEP,
				 mode->exposure);
	__v4l2_ctrl_s_ctrl(ov60a40->exposure, mode->exposure);

	if (ov60a40->sd.ctrl_handler->error)
		return ov60a40->sd.ctrl_handler->error;

	ov60a40->mode = mode;

set_format:
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int ov60a40_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;

	return 0;
}

static int ov60a40_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(ov60a40_supported_modes))
		return -EINVAL;

	if (fse->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;

	fse->min_width = ov60a40_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = ov60a40_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int ov60a40_get_selection(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		/* The mode reads the full 9152x6592 array */
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = 9152;
		sel->r.height = 6592;
		return 0;
	default:
		return -EINVAL;
	}
}

static int ov60a40_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct ov60a40 *ov60a40 = to_ov60a40(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = ov60a40->mode->width,
			.height = ov60a40->mode->height,
		},
	};

	ov60a40_set_pad_format(sd, NULL, state, &fmt);

	return 0;
}

static const struct v4l2_subdev_video_ops ov60a40_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov60a40_pad_ops = {
	.set_fmt = ov60a40_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = ov60a40_get_selection,
	.enum_mbus_code = ov60a40_enum_mbus_code,
	.enum_frame_size = ov60a40_enum_frame_size,
	.enable_streams = ov60a40_enable_streams,
	.disable_streams = ov60a40_disable_streams,
};

static const struct v4l2_subdev_ops ov60a40_subdev_ops = {
	.video = &ov60a40_video_ops,
	.pad = &ov60a40_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov60a40_internal_ops = {
	.init_state = ov60a40_init_state,
};

static const struct media_entity_operations ov60a40_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int ov60a40_identify_sensor(struct ov60a40 *ov60a40)
{
	u64 val;
	int ret;

	ret = cci_read(ov60a40->regmap, OV60A40_REG_CHIP_ID, &val, NULL);
	if (ret) {
		dev_err(ov60a40->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	if (val != OV60A40_CHIP_ID) {
		dev_err(ov60a40->dev, "chip id mismatch: %x!=%llx\n",
			OV60A40_CHIP_ID, val);
		return -ENODEV;
	}

	return 0;
}

static int ov60a40_check_hwcfg(struct ov60a40 *ov60a40)
{
	struct fwnode_handle *fwnode = dev_fwnode(ov60a40->dev), *ep;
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

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != OV60A40_TRIOS) {
		dev_err(ov60a40->dev, "Invalid number of trios: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(ov60a40->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       ov60a40_link_freq_menu,
				       ARRAY_SIZE(ov60a40_link_freq_menu),
				       &freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

/* Stock order: MCLK, rails 1 ms later, reset release 1 ms after them, 5 ms */
static int ov60a40_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov60a40 *ov60a40 = to_ov60a40(sd);
	int ret;

	ret = clk_prepare_enable(ov60a40->mclk);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(ov60a40->reset_gpio, 1);
	usleep_range(1000, 1500);

	ret = regulator_bulk_enable(OV60A40_NUM_SUPPLIES, ov60a40->supplies);
	if (ret)
		goto disable_clock;

	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(ov60a40->reset_gpio, 0);
	usleep_range(5000, 5500);

	return 0;

disable_clock:
	clk_disable_unprepare(ov60a40->mclk);

	return ret;
}

/* Stock order: MCLK, reset, rails */
static int ov60a40_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov60a40 *ov60a40 = to_ov60a40(sd);

	clk_disable_unprepare(ov60a40->mclk);
	gpiod_set_value_cansleep(ov60a40->reset_gpio, 1);
	regulator_bulk_disable(OV60A40_NUM_SUPPLIES, ov60a40->supplies);
	usleep_range(1000, 1500);

	return 0;
}

static int ov60a40_probe(struct i2c_client *client)
{
	struct ov60a40 *ov60a40;
	unsigned long freq;
	unsigned int i;
	int ret;

	ov60a40 = devm_kzalloc_obj(&client->dev, *ov60a40);
	if (!ov60a40)
		return -ENOMEM;

	ov60a40->dev = &client->dev;
	v4l2_i2c_subdev_init(&ov60a40->sd, client, &ov60a40_subdev_ops);

	ov60a40->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ov60a40->regmap))
		return dev_err_probe(ov60a40->dev, PTR_ERR(ov60a40->regmap),
				     "failed to init CCI\n");

	ov60a40->mclk = devm_v4l2_sensor_clk_get(ov60a40->dev, NULL);
	if (IS_ERR(ov60a40->mclk))
		return dev_err_probe(ov60a40->dev, PTR_ERR(ov60a40->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(ov60a40->mclk);
	if (freq != OV60A40_MCLK_FREQ_24MHZ)
		return dev_err_probe(ov60a40->dev, -EINVAL,
				     "MCLK clock frequency %lu is not supported\n",
				     freq);

	ret = ov60a40_check_hwcfg(ov60a40);
	if (ret)
		return dev_err_probe(ov60a40->dev, ret,
				     "failed to check HW configuration\n");

	ov60a40->reset_gpio = devm_gpiod_get_optional(ov60a40->dev, "reset",
						      GPIOD_OUT_HIGH);
	if (IS_ERR(ov60a40->reset_gpio))
		return dev_err_probe(ov60a40->dev, PTR_ERR(ov60a40->reset_gpio),
				     "cannot get reset GPIO\n");

	for (i = 0; i < OV60A40_NUM_SUPPLIES; i++)
		ov60a40->supplies[i].supply = ov60a40_supply_names[i];

	ret = devm_regulator_bulk_get(ov60a40->dev, OV60A40_NUM_SUPPLIES,
				      ov60a40->supplies);
	if (ret)
		return dev_err_probe(ov60a40->dev, ret,
				     "failed to get supply regulators\n");

	ret = ov60a40_power_on(ov60a40->dev);
	if (ret)
		return ret;

	ret = ov60a40_identify_sensor(ov60a40);
	if (ret) {
		dev_err_probe(ov60a40->dev, ret, "failed to find sensor\n");
		goto power_off;
	}

	ov60a40->mode = &ov60a40_supported_modes[0];
	ret = ov60a40_init_controls(ov60a40);
	if (ret) {
		dev_err_probe(ov60a40->dev, ret, "failed to init controls\n");
		goto power_off;
	}

	ov60a40->sd.state_lock = ov60a40->ctrl_handler.lock;
	ov60a40->sd.internal_ops = &ov60a40_internal_ops;
	ov60a40->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ov60a40->sd.entity.ops = &ov60a40_subdev_entity_ops;
	ov60a40->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov60a40->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&ov60a40->sd.entity, 1, &ov60a40->pad);
	if (ret) {
		dev_err_probe(ov60a40->dev, ret,
			      "failed to init media entity pads\n");
		goto v4l2_ctrl_handler_free;
	}

	ret = v4l2_subdev_init_finalize(&ov60a40->sd);
	if (ret < 0) {
		dev_err_probe(ov60a40->dev, ret, "failed to init subdev\n");
		goto media_entity_cleanup;
	}

	pm_runtime_set_active(ov60a40->dev);
	pm_runtime_enable(ov60a40->dev);

	ret = v4l2_async_register_subdev_sensor(&ov60a40->sd);
	if (ret < 0) {
		dev_err_probe(ov60a40->dev, ret,
			      "failed to register V4L2 subdev\n");
		goto subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(ov60a40->dev, 1000);
	pm_runtime_use_autosuspend(ov60a40->dev);
	pm_runtime_idle(ov60a40->dev);

	return 0;

subdev_cleanup:
	v4l2_subdev_cleanup(&ov60a40->sd);
	pm_runtime_disable(ov60a40->dev);
	pm_runtime_set_suspended(ov60a40->dev);

media_entity_cleanup:
	media_entity_cleanup(&ov60a40->sd.entity);

v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(ov60a40->sd.ctrl_handler);

power_off:
	ov60a40_power_off(ov60a40->dev);

	return ret;
}

static void ov60a40_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov60a40 *ov60a40 = to_ov60a40(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(ov60a40->dev);

	if (!pm_runtime_status_suspended(ov60a40->dev)) {
		ov60a40_power_off(ov60a40->dev);
		pm_runtime_set_suspended(ov60a40->dev);
	}
}

static const struct dev_pm_ops ov60a40_pm_ops = {
	SET_RUNTIME_PM_OPS(ov60a40_power_off, ov60a40_power_on, NULL)
};

static const struct of_device_id ov60a40_of_match[] = {
	{ .compatible = "ovti,ov60a40" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ov60a40_of_match);

static struct i2c_driver ov60a40_i2c_driver = {
	.driver = {
		.name = "ov60a40",
		.pm = &ov60a40_pm_ops,
		.of_match_table = ov60a40_of_match,
	},
	.probe = ov60a40_probe,
	.remove = ov60a40_remove,
};

module_i2c_driver(ov60a40_i2c_driver);

MODULE_DESCRIPTION("OmniVision OV60A40 image sensor driver");
MODULE_LICENSE("GPL");
