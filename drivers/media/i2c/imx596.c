// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX596, AAC front module on Xiaomi liuqin.
 * Register tables: OS2.0.6.0.VMYCNXM sensor module, common init and modes 0-3.
 * V4L2 integration derived from the S5KJN1 driver, Copyright (c) 2025 Linaro Ltd.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/nvmem-provider.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define IMX596_MARGIN 24
#define IMX596_XCLK 19200000

static const s64 imx596_link_freqs[] = { 678400000 };
static const u32 imx596_codes[] = {
	MEDIA_BUS_FMT_SRGGB10_1X10, MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10, MEDIA_BUS_FMT_SBGGR10_1X10,
};

struct imx596_mode {
	u32 width, height;
	u32 hts, vts_def, vts_min;
	u64 pixel_rate;
	struct v4l2_rect crop;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct imx596 {
	struct i2c_client *eeprom;
	struct nvmem_device *nvmem;
	size_t eeprom_size;
	struct device *dev;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset;
	struct regulator *avdd, *dvdd, *iovdd;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure, *vblank, *hflip, *vflip;
	struct v4l2_ctrl *hblank, *pixel_rate;
	const struct imx596_mode *mode;
};

static inline struct imx596 *to_imx596(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx596, sd);
}

static const struct cci_reg_sequence imx596_init[] = {
	{ CCI_REG8(0x0136), 0x13 },
	{ CCI_REG8(0x0137), 0x33 },
	{ CCI_REG8(0x321c), 0x00 },
	{ CCI_REG8(0x33f0), 0x02 },
	{ CCI_REG8(0x33f1), 0x03 },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x32c8), 0x01 },
	{ CCI_REG8(0x40a2), 0x01 },
	{ CCI_REG8(0x441f), 0x01 },
	{ CCI_REG8(0x4b20), 0x07 },
	{ CCI_REG8(0x5abe), 0x3a },
	{ CCI_REG8(0x5ac8), 0x3a },
	{ CCI_REG8(0x5ad0), 0x3a },
	{ CCI_REG8(0x5ada), 0x3a },
	{ CCI_REG8(0x5c04), 0x00 },
	{ CCI_REG8(0x5c05), 0x00 },
	{ CCI_REG8(0x5c06), 0x00 },
	{ CCI_REG8(0x5c0b), 0x00 },
	{ CCI_REG8(0x5c0c), 0x00 },
	{ CCI_REG8(0x5c0d), 0x00 },
	{ CCI_REG8(0x5c0e), 0x00 },
	{ CCI_REG8(0x5d55), 0x00 },
	{ CCI_REG8(0x5d56), 0x00 },
	{ CCI_REG8(0x6104), 0x0a },
	{ CCI_REG8(0x6105), 0x0a },
	{ CCI_REG8(0x6107), 0x0a },
	{ CCI_REG8(0x610e), 0x07 },
	{ CCI_REG8(0x610f), 0x07 },
	{ CCI_REG8(0x6110), 0x07 },
	{ CCI_REG8(0x6111), 0x07 },
	{ CCI_REG8(0x6112), 0x07 },
	{ CCI_REG8(0x6113), 0x07 },
	{ CCI_REG8(0x6114), 0x07 },
	{ CCI_REG8(0x6115), 0x07 },
	{ CCI_REG8(0x611c), 0x0b },
	{ CCI_REG8(0x611d), 0x07 },
	{ CCI_REG8(0x611e), 0x09 },
	{ CCI_REG8(0x611f), 0x07 },
	{ CCI_REG8(0x6122), 0x09 },
	{ CCI_REG8(0x612b), 0x07 },
	{ CCI_REG8(0x612d), 0x07 },
	{ CCI_REG8(0x612e), 0x07 },
	{ CCI_REG8(0x612f), 0x07 },
	{ CCI_REG8(0x6131), 0x07 },
	{ CCI_REG8(0x6138), 0x0b },
	{ CCI_REG8(0x6139), 0x07 },
	{ CCI_REG8(0x613a), 0x0b },
	{ CCI_REG8(0x613f), 0x07 },
	{ CCI_REG8(0x6182), 0x01 },
	{ CCI_REG8(0x6183), 0x01 },
	{ CCI_REG8(0x6184), 0x01 },
	{ CCI_REG8(0x6185), 0x01 },
	{ CCI_REG8(0x6186), 0x01 },
	{ CCI_REG8(0x6187), 0x01 },
	{ CCI_REG8(0x6188), 0x01 },
	{ CCI_REG8(0x6189), 0x01 },
	{ CCI_REG8(0x618a), 0x01 },
	{ CCI_REG8(0x618b), 0x01 },
	{ CCI_REG8(0x618c), 0x01 },
	{ CCI_REG8(0x618d), 0x01 },
	{ CCI_REG8(0x618e), 0x01 },
	{ CCI_REG8(0x618f), 0x01 },
	{ CCI_REG8(0x6194), 0x01 },
	{ CCI_REG8(0x6195), 0x01 },
	{ CCI_REG8(0x6197), 0x01 },
	{ CCI_REG8(0x6199), 0x01 },
	{ CCI_REG8(0x619b), 0x01 },
	{ CCI_REG8(0x619d), 0x01 },
	{ CCI_REG8(0x61a2), 0x01 },
	{ CCI_REG8(0x61a3), 0x01 },
	{ CCI_REG8(0x61a5), 0x01 },
	{ CCI_REG8(0x6205), 0x29 },
	{ CCI_REG8(0x6207), 0x29 },
	{ CCI_REG8(0x6209), 0x29 },
	{ CCI_REG8(0x620b), 0x29 },
	{ CCI_REG8(0x620d), 0x29 },
	{ CCI_REG8(0x620f), 0x29 },
	{ CCI_REG8(0x6211), 0x29 },
	{ CCI_REG8(0x6213), 0x29 },
	{ CCI_REG8(0x6215), 0x29 },
	{ CCI_REG8(0x6217), 0x29 },
	{ CCI_REG8(0x6219), 0x29 },
	{ CCI_REG8(0x621b), 0x29 },
	{ CCI_REG8(0x621d), 0x29 },
	{ CCI_REG8(0x621f), 0x29 },
	{ CCI_REG8(0x6221), 0x0a },
	{ CCI_REG8(0x622b), 0x29 },
	{ CCI_REG8(0x622d), 0x29 },
	{ CCI_REG8(0x6231), 0x29 },
	{ CCI_REG8(0x6235), 0x29 },
	{ CCI_REG8(0x6239), 0x29 },
	{ CCI_REG8(0x623d), 0x29 },
	{ CCI_REG8(0x6249), 0x29 },
	{ CCI_REG8(0x624b), 0x29 },
	{ CCI_REG8(0x624f), 0x29 },
	{ CCI_REG8(0x628f), 0x90 },
	{ CCI_REG8(0x6291), 0x90 },
	{ CCI_REG8(0x6293), 0x90 },
	{ CCI_REG8(0x6295), 0x90 },
	{ CCI_REG8(0x6297), 0x90 },
	{ CCI_REG8(0x6299), 0x90 },
	{ CCI_REG8(0x629b), 0x90 },
	{ CCI_REG8(0x629d), 0x90 },
	{ CCI_REG8(0x629f), 0x90 },
	{ CCI_REG8(0x62a1), 0x90 },
	{ CCI_REG8(0x62a3), 0x90 },
	{ CCI_REG8(0x62a5), 0x90 },
	{ CCI_REG8(0x62a7), 0x90 },
	{ CCI_REG8(0x62a9), 0x90 },
	{ CCI_REG8(0x62ab), 0x24 },
	{ CCI_REG8(0x62b5), 0x90 },
	{ CCI_REG8(0x62b7), 0x90 },
	{ CCI_REG8(0x62bb), 0x90 },
	{ CCI_REG8(0x62bf), 0x90 },
	{ CCI_REG8(0x62c3), 0x90 },
	{ CCI_REG8(0x62c7), 0x90 },
	{ CCI_REG8(0x62d3), 0x90 },
	{ CCI_REG8(0x62d5), 0x90 },
	{ CCI_REG8(0x62d9), 0x90 },
	{ CCI_REG8(0x6319), 0x90 },
	{ CCI_REG8(0x631b), 0x90 },
	{ CCI_REG8(0x631f), 0x90 },
	{ CCI_REG8(0x6323), 0x90 },
	{ CCI_REG8(0x636d), 0x28 },
	{ CCI_REG8(0x636e), 0x2a },
	{ CCI_REG8(0x636f), 0x29 },
	{ CCI_REG8(0x6370), 0x29 },
	{ CCI_REG8(0x6371), 0x0e },
	{ CCI_REG8(0x6372), 0x0e },
	{ CCI_REG8(0x6373), 0x28 },
	{ CCI_REG8(0x6374), 0x0f },
	{ CCI_REG8(0x6375), 0x1e },
	{ CCI_REG8(0x6376), 0x0d },
	{ CCI_REG8(0x637d), 0x2a },
	{ CCI_REG8(0x637e), 0x2b },
	{ CCI_REG8(0x637f), 0x2a },
	{ CCI_REG8(0x6380), 0x2a },
	{ CCI_REG8(0x6381), 0x28 },
	{ CCI_REG8(0x6382), 0x29 },
	{ CCI_REG8(0x6383), 0x2a },
	{ CCI_REG8(0x6384), 0x27 },
	{ CCI_REG8(0x6385), 0x1e },
	{ CCI_REG8(0x6386), 0x1e },
	{ CCI_REG8(0x638d), 0x28 },
	{ CCI_REG8(0x638e), 0x32 },
	{ CCI_REG8(0x638f), 0x28 },
	{ CCI_REG8(0x6390), 0x32 },
	{ CCI_REG8(0x6391), 0x29 },
	{ CCI_REG8(0x6392), 0x2a },
	{ CCI_REG8(0x6393), 0x28 },
	{ CCI_REG8(0x6394), 0x29 },
	{ CCI_REG8(0x6395), 0x1d },
	{ CCI_REG8(0x6396), 0x1f },
	{ CCI_REG8(0x639d), 0x28 },
	{ CCI_REG8(0x639e), 0x32 },
	{ CCI_REG8(0x639f), 0x28 },
	{ CCI_REG8(0x63a0), 0x32 },
	{ CCI_REG8(0x63a1), 0x2a },
	{ CCI_REG8(0x63a2), 0x2b },
	{ CCI_REG8(0x63a3), 0x28 },
	{ CCI_REG8(0x63a4), 0x2a },
	{ CCI_REG8(0x63a5), 0x1e },
	{ CCI_REG8(0x63a6), 0x20 },
	{ CCI_REG8(0x63ad), 0x28 },
	{ CCI_REG8(0x63ae), 0x32 },
	{ CCI_REG8(0x63af), 0x28 },
	{ CCI_REG8(0x63b0), 0x1e },
	{ CCI_REG8(0x63b4), 0x28 },
	{ CCI_REG8(0x63b5), 0x32 },
	{ CCI_REG8(0x63b6), 0x28 },
	{ CCI_REG8(0x63b7), 0x1e },
	{ CCI_REG8(0x63c9), 0x01 },
	{ CCI_REG8(0x63da), 0x03 },
	{ CCI_REG8(0x63de), 0x03 },
	{ CCI_REG8(0x63ea), 0x05 },
	{ CCI_REG8(0x63ed), 0x01 },
	{ CCI_REG8(0x63ee), 0x04 },
	{ CCI_REG8(0x63f8), 0x03 },
	{ CCI_REG8(0x63fa), 0x03 },
	{ CCI_REG8(0x63ff), 0x05 },
	{ CCI_REG8(0x6401), 0x04 },
	{ CCI_REG8(0x6403), 0x04 },
	{ CCI_REG8(0x6404), 0x03 },
	{ CCI_REG8(0x6405), 0x04 },
	{ CCI_REG8(0x6406), 0x03 },
	{ CCI_REG8(0x6407), 0x1f },
	{ CCI_REG8(0x6408), 0x0e },
	{ CCI_REG8(0x6409), 0x02 },
	{ CCI_REG8(0x640a), 0x1f },
	{ CCI_REG8(0x640b), 0x0d },
	{ CCI_REG8(0x640c), 0x1f },
	{ CCI_REG8(0x6417), 0x04 },
	{ CCI_REG8(0x6418), 0x03 },
	{ CCI_REG8(0x641a), 0x02 },
	{ CCI_REG8(0x641b), 0x07 },
	{ CCI_REG8(0x641c), 0x0d },
	{ CCI_REG8(0x6427), 0x04 },
	{ CCI_REG8(0x6428), 0x03 },
	{ CCI_REG8(0x642a), 0x03 },
	{ CCI_REG8(0x642b), 0x08 },
	{ CCI_REG8(0x642c), 0x0c },
	{ CCI_REG8(0x6437), 0x01 },
	{ CCI_REG8(0x643a), 0x02 },
	{ CCI_REG8(0x643b), 0x05 },
	{ CCI_REG8(0x643c), 0x07 },
	{ CCI_REG8(0x6446), 0x04 },
	{ CCI_REG8(0x644d), 0x01 },
	{ CCI_REG8(0x6499), 0x01 },
	{ CCI_REG8(0x649a), 0x01 },
	{ CCI_REG8(0x649b), 0x01 },
	{ CCI_REG8(0x649c), 0x01 },
	{ CCI_REG8(0x649d), 0x01 },
	{ CCI_REG8(0x649e), 0x01 },
	{ CCI_REG8(0x649f), 0x01 },
	{ CCI_REG8(0x64a0), 0x01 },
	{ CCI_REG8(0x64a7), 0x01 },
	{ CCI_REG8(0x64a8), 0x01 },
	{ CCI_REG8(0x64a9), 0x01 },
	{ CCI_REG8(0x64aa), 0x01 },
	{ CCI_REG8(0x64ab), 0x01 },
	{ CCI_REG8(0x64ac), 0x01 },
	{ CCI_REG8(0x64ad), 0x01 },
	{ CCI_REG8(0x64ae), 0x01 },
	{ CCI_REG8(0x64b5), 0x01 },
	{ CCI_REG8(0x64b6), 0x01 },
	{ CCI_REG8(0x64b7), 0x01 },
	{ CCI_REG8(0x64b8), 0x01 },
	{ CCI_REG8(0x64b9), 0x01 },
	{ CCI_REG8(0x64ba), 0x01 },
	{ CCI_REG8(0x64bb), 0x01 },
	{ CCI_REG8(0x64bc), 0x01 },
	{ CCI_REG8(0x64c3), 0x01 },
	{ CCI_REG8(0x64c4), 0x01 },
	{ CCI_REG8(0x64c5), 0x01 },
	{ CCI_REG8(0x64c6), 0x01 },
	{ CCI_REG8(0x64c7), 0x01 },
	{ CCI_REG8(0x64c8), 0x01 },
	{ CCI_REG8(0x64c9), 0x01 },
	{ CCI_REG8(0x64ca), 0x01 },
	{ CCI_REG8(0x64d1), 0x01 },
	{ CCI_REG8(0x64d2), 0x01 },
	{ CCI_REG8(0x64d3), 0x01 },
	{ CCI_REG8(0x64d4), 0x01 },
	{ CCI_REG8(0x64d8), 0x01 },
	{ CCI_REG8(0x64d9), 0x01 },
	{ CCI_REG8(0x64da), 0x01 },
	{ CCI_REG8(0x64db), 0x01 },
	{ CCI_REG8(0x651f), 0x1e },
	{ CCI_REG8(0x6520), 0x1e },
	{ CCI_REG8(0x6523), 0x1e },
	{ CCI_REG8(0x6524), 0x1e },
	{ CCI_REG8(0x6526), 0x1e },
	{ CCI_REG8(0x6528), 0x1e },
	{ CCI_REG8(0x6533), 0x1e },
	{ CCI_REG8(0x6534), 0x1e },
	{ CCI_REG8(0x6536), 0x1e },
	{ CCI_REG8(0x6538), 0x1e },
	{ CCI_REG8(0x666f), 0x15 },
	{ CCI_REG8(0x6670), 0x15 },
	{ CCI_REG8(0x6671), 0x15 },
	{ CCI_REG8(0x6672), 0x15 },
	{ CCI_REG8(0x6673), 0x15 },
	{ CCI_REG8(0x6674), 0x15 },
	{ CCI_REG8(0x6675), 0x15 },
	{ CCI_REG8(0x6676), 0x15 },
	{ CCI_REG8(0x6677), 0x15 },
	{ CCI_REG8(0x6678), 0x15 },
	{ CCI_REG8(0x6679), 0x15 },
	{ CCI_REG8(0x667a), 0x15 },
	{ CCI_REG8(0x667b), 0x15 },
	{ CCI_REG8(0x667c), 0x15 },
	{ CCI_REG8(0x6681), 0x15 },
	{ CCI_REG8(0x6682), 0x15 },
	{ CCI_REG8(0x6684), 0x15 },
	{ CCI_REG8(0x6686), 0x15 },
	{ CCI_REG8(0x6688), 0x15 },
	{ CCI_REG8(0x668a), 0x15 },
	{ CCI_REG8(0x668f), 0x15 },
	{ CCI_REG8(0x6690), 0x15 },
	{ CCI_REG8(0x6692), 0x15 },
	{ CCI_REG8(0x66bd), 0x0a },
	{ CCI_REG8(0x66be), 0x0a },
	{ CCI_REG8(0x66ca), 0x0a },
	{ CCI_REG8(0x66cb), 0x0a },
	{ CCI_REG8(0x66d4), 0x0a },
	{ CCI_REG8(0x66d7), 0x0a },
	{ CCI_REG8(0x6a35), 0x36 },
	{ CCI_REG8(0x6a36), 0x0e },
	{ CCI_REG8(0x6a37), 0x36 },
	{ CCI_REG8(0x6a38), 0x36 },
	{ CCI_REG8(0x6a39), 0x36 },
	{ CCI_REG8(0x6a3a), 0x36 },
	{ CCI_REG8(0x6a3b), 0x36 },
	{ CCI_REG8(0x6a3c), 0x0e },
	{ CCI_REG8(0x6a3d), 0x36 },
	{ CCI_REG8(0x6a3e), 0x36 },
	{ CCI_REG8(0x6a3f), 0x36 },
	{ CCI_REG8(0x6a40), 0x36 },
	{ CCI_REG8(0x6a41), 0x36 },
	{ CCI_REG8(0x7910), 0x00 },
	{ CCI_REG8(0x8502), 0x01 },
	{ CCI_REG8(0x8505), 0x00 },
	{ CCI_REG8(0x8605), 0x01 },
	{ CCI_REG8(0x9003), 0x02 },
	{ CCI_REG8(0x9200), 0x86 },
	{ CCI_REG8(0x9201), 0x08 },
	{ CCI_REG8(0x9202), 0x86 },
	{ CCI_REG8(0x9203), 0x09 },
	{ CCI_REG8(0xbc77), 0x4c },
	{ CCI_REG8(0xbc79), 0x7c },
	{ CCI_REG8(0xbc7a), 0x06 },
	{ CCI_REG8(0xbc7b), 0xe8 },
	{ CCI_REG8(0xbc7c), 0x06 },
	{ CCI_REG8(0xbc7d), 0x08 },
	{ CCI_REG8(0xbc7e), 0x0f },
	{ CCI_REG8(0xbc7f), 0x20 },
	{ CCI_REG8(0xbc80), 0x06 },
	{ CCI_REG8(0xbc81), 0xe8 },
	{ CCI_REG8(0xbc82), 0x06 },
	{ CCI_REG8(0xbc83), 0xe8 },
	{ CCI_REG8(0xbc84), 0x06 },
	{ CCI_REG8(0xbc85), 0xe8 },
	{ CCI_REG8(0xbc86), 0x06 },
	{ CCI_REG8(0xbc87), 0xe8 },
	{ CCI_REG8(0xa015), 0x90 },
	{ CCI_REG8(0xa016), 0x90 },
	{ CCI_REG8(0xa017), 0x34 },
	{ CCI_REG8(0xa018), 0xe8 },
	{ CCI_REG8(0xa019), 0x50 },
	{ CCI_REG8(0xa01a), 0x06 },
	{ CCI_REG8(0xa165), 0x10 },
	{ CCI_REG8(0xa16b), 0x10 },
	{ CCI_REG8(0xa171), 0x10 },
	{ CCI_REG8(0xa189), 0xc4 },
	{ CCI_REG8(0xa18f), 0xc4 },
	{ CCI_REG8(0xa195), 0xc4 },
	{ CCI_REG8(0xa19b), 0x0b },
	{ CCI_REG8(0xa1a1), 0x0b },
	{ CCI_REG8(0xa1a7), 0x0b },
	{ CCI_REG8(0xa337), 0x80 },
	{ CCI_REG8(0xa339), 0x80 },
	{ CCI_REG8(0xa33b), 0x80 },
	{ CCI_REG8(0xa51d), 0x10 },
	{ CCI_REG8(0xa520), 0x00 },
	{ CCI_REG8(0xa905), 0x40 },
	{ CCI_REG8(0xa90b), 0x00 },
	{ CCI_REG8(0xaa08), 0xff },
	{ CCI_REG8(0xaa0e), 0xff },
	{ CCI_REG8(0xab11), 0x40 },
	{ CCI_REG8(0xab1d), 0x40 },
	{ CCI_REG8(0xad01), 0x70 },
	{ CCI_REG8(0xad0d), 0x0b },
	{ CCI_REG8(0xad0e), 0x00 },
	{ CCI_REG8(0xad0f), 0x59 },
	{ CCI_REG8(0xad10), 0x00 },
	{ CCI_REG8(0xad11), 0x76 },
	{ CCI_REG8(0xad13), 0x11 },
	{ CCI_REG8(0xad15), 0xaf },
	{ CCI_REG8(0xad17), 0xe7 },
	{ CCI_REG8(0xad19), 0x0f },
	{ CCI_REG8(0xad1a), 0x00 },
	{ CCI_REG8(0xad1b), 0x69 },
	{ CCI_REG8(0xad1c), 0x00 },
	{ CCI_REG8(0xad1d), 0x89 },
};

static const struct cci_reg_sequence imx596_2592x1952[] = {
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x12 },
	{ CCI_REG8(0x0343), 0x24 },
	{ CCI_REG8(0x0340), 0x18 },
	{ CCI_REG8(0x0341), 0x9e },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x14 },
	{ CCI_REG8(0x0349), 0x3f },
	{ CCI_REG8(0x034a), 0x0f },
	{ CCI_REG8(0x034b), 0x3f },
	{ CCI_REG8(0x0220), 0x62 },
	{ CCI_REG8(0x0221), 0x11 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x30d8), 0x00 },
	{ CCI_REG8(0x3200), 0x41 },
	{ CCI_REG8(0x3201), 0x41 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0a },
	{ CCI_REG8(0x040d), 0x20 },
	{ CCI_REG8(0x040e), 0x07 },
	{ CCI_REG8(0x040f), 0xa0 },
	{ CCI_REG8(0x034c), 0x0a },
	{ CCI_REG8(0x034d), 0x20 },
	{ CCI_REG8(0x034e), 0x07 },
	{ CCI_REG8(0x034f), 0xa0 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x57 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xd4 },
	{ CCI_REG8(0x32d3), 0x01 },
	{ CCI_REG8(0x32d5), 0x00 },
	{ CCI_REG8(0x32d6), 0x00 },
	{ CCI_REG8(0x4000), 0x06 },
	{ CCI_REG8(0x4001), 0x04 },
	{ CCI_REG8(0x40a0), 0x03 },
	{ CCI_REG8(0x40a1), 0xc6 },
	{ CCI_REG8(0x40a4), 0x03 },
	{ CCI_REG8(0x40a5), 0xc6 },
	{ CCI_REG8(0x40b8), 0x04 },
	{ CCI_REG8(0x40b9), 0x29 },
	{ CCI_REG8(0x41a4), 0x00 },
	{ CCI_REG8(0x0202), 0x18 },
	{ CCI_REG8(0x0203), 0x86 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x3116), 0x01 },
	{ CCI_REG8(0x3117), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x3118), 0x00 },
	{ CCI_REG8(0x3119), 0x00 },
	{ CCI_REG8(0x311a), 0x01 },
	{ CCI_REG8(0x311b), 0x00 },
	{ CCI_REG8(0x3220), 0x01 },
	{ CCI_REG8(0x0b06), 0x01 },
};

static const struct cci_reg_sequence imx596_5184x3904[] = {
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x1c },
	{ CCI_REG8(0x0343), 0x78 },
	{ CCI_REG8(0x0340), 0x26 },
	{ CCI_REG8(0x0341), 0xf7 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x14 },
	{ CCI_REG8(0x0349), 0x3f },
	{ CCI_REG8(0x034a), 0x0f },
	{ CCI_REG8(0x034b), 0x3f },
	{ CCI_REG8(0x0220), 0x62 },
	{ CCI_REG8(0x0221), 0x11 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x0902), 0x0a },
	{ CCI_REG8(0x30d8), 0x00 },
	{ CCI_REG8(0x3200), 0x01 },
	{ CCI_REG8(0x3201), 0x01 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x14 },
	{ CCI_REG8(0x040d), 0x40 },
	{ CCI_REG8(0x040e), 0x0f },
	{ CCI_REG8(0x040f), 0x40 },
	{ CCI_REG8(0x034c), 0x14 },
	{ CCI_REG8(0x034d), 0x40 },
	{ CCI_REG8(0x034e), 0x0f },
	{ CCI_REG8(0x034f), 0x40 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x1c },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xd4 },
	{ CCI_REG8(0x32d3), 0x01 },
	{ CCI_REG8(0x32d5), 0x01 },
	{ CCI_REG8(0x32d6), 0x01 },
	{ CCI_REG8(0x4000), 0x04 },
	{ CCI_REG8(0x4001), 0x04 },
	{ CCI_REG8(0x40a0), 0x01 },
	{ CCI_REG8(0x40a1), 0xf4 },
	{ CCI_REG8(0x40a4), 0x03 },
	{ CCI_REG8(0x40a5), 0x98 },
	{ CCI_REG8(0x40b8), 0x03 },
	{ CCI_REG8(0x40b9), 0x7a },
	{ CCI_REG8(0x41a4), 0x00 },
	{ CCI_REG8(0x0202), 0x26 },
	{ CCI_REG8(0x0203), 0xdf },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x3116), 0x01 },
	{ CCI_REG8(0x3117), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x3118), 0x00 },
	{ CCI_REG8(0x3119), 0x00 },
	{ CCI_REG8(0x311a), 0x01 },
	{ CCI_REG8(0x311b), 0x00 },
	{ CCI_REG8(0x3220), 0x01 },
	{ CCI_REG8(0x0b06), 0x01 },
};

static const struct cci_reg_sequence imx596_2592x1472[] = {
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x12 },
	{ CCI_REG8(0x0343), 0x24 },
	{ CCI_REG8(0x0340), 0x18 },
	{ CCI_REG8(0x0341), 0x9e },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x01 },
	{ CCI_REG8(0x0347), 0xe0 },
	{ CCI_REG8(0x0348), 0x14 },
	{ CCI_REG8(0x0349), 0x3f },
	{ CCI_REG8(0x034a), 0x0d },
	{ CCI_REG8(0x034b), 0x5f },
	{ CCI_REG8(0x0220), 0x62 },
	{ CCI_REG8(0x0221), 0x11 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x30d8), 0x00 },
	{ CCI_REG8(0x3200), 0x41 },
	{ CCI_REG8(0x3201), 0x41 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0a },
	{ CCI_REG8(0x040d), 0x20 },
	{ CCI_REG8(0x040e), 0x05 },
	{ CCI_REG8(0x040f), 0xc0 },
	{ CCI_REG8(0x034c), 0x0a },
	{ CCI_REG8(0x034d), 0x20 },
	{ CCI_REG8(0x034e), 0x05 },
	{ CCI_REG8(0x034f), 0xc0 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x57 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xd4 },
	{ CCI_REG8(0x32d3), 0x01 },
	{ CCI_REG8(0x32d5), 0x00 },
	{ CCI_REG8(0x32d6), 0x00 },
	{ CCI_REG8(0x4000), 0x06 },
	{ CCI_REG8(0x4001), 0x04 },
	{ CCI_REG8(0x40a0), 0x03 },
	{ CCI_REG8(0x40a1), 0x70 },
	{ CCI_REG8(0x40a4), 0x00 },
	{ CCI_REG8(0x40a5), 0x14 },
	{ CCI_REG8(0x40b8), 0x04 },
	{ CCI_REG8(0x40b9), 0x7e },
	{ CCI_REG8(0x41a4), 0x00 },
	{ CCI_REG8(0x0202), 0x18 },
	{ CCI_REG8(0x0203), 0x86 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x3116), 0x01 },
	{ CCI_REG8(0x3117), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x3118), 0x00 },
	{ CCI_REG8(0x3119), 0x00 },
	{ CCI_REG8(0x311a), 0x01 },
	{ CCI_REG8(0x311b), 0x00 },
	{ CCI_REG8(0x3220), 0x01 },
	{ CCI_REG8(0x0b06), 0x01 },
};

/* The 30/60 fps crop tables differ only in VTS and initial exposure. */
static const struct imx596_mode imx596_modes[] = {
	{
		.width = 2592, .height = 1952,
		.hts = 4644, .vts_def = 6302, .vts_min = 6302,
		.pixel_rate = 878080000,
		.crop = { .width = 5184, .height = 3904 },
		.regs = imx596_2592x1952,
		.num_regs = ARRAY_SIZE(imx596_2592x1952),
	}, {
		.width = 2592, .height = 1472,
		.hts = 4644, .vts_def = 6302, .vts_min = 3151,
		.pixel_rate = 878080000,
		.crop = { .top = 480, .width = 5184, .height = 2944 },
		.regs = imx596_2592x1472,
		.num_regs = ARRAY_SIZE(imx596_2592x1472),
	}, {
		.width = 5184, .height = 3904,
		.hts = 7288, .vts_def = 9975, .vts_min = 9975,
		.pixel_rate = 727040000,
		.crop = { .width = 5184, .height = 3904 },
		.regs = imx596_5184x3904,
		.num_regs = ARRAY_SIZE(imx596_5184x3904),
	},
};

static int imx596_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx596 *sensor = container_of(ctrl->handler, struct imx596, ctrls);
	int ret = 0, release;

	if (ctrl->id == V4L2_CID_VBLANK)
		__v4l2_ctrl_modify_range(sensor->exposure, 1,
			sensor->mode->height + ctrl->val - IMX596_MARGIN, 1, 1000);

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	cci_write(sensor->regmap, CCI_REG8(0x0104), 1, &ret);
	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, CCI_REG16(0x0202), ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, CCI_REG16(0x0204), ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, CCI_REG16(0x0340),
			  sensor->mode->height + ctrl->val, &ret);
		/* Lowering VTS may also clamp the cached exposure. */
		cci_write(sensor->regmap, CCI_REG16(0x0202),
			  sensor->exposure->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_write(sensor->regmap, CCI_REG8(0x0101),
			  sensor->hflip->val | (sensor->vflip->val << 1), &ret);
		break;
	default:
		ret = -EINVAL;
	}
	/* Always release group hold, including after a failed data write. */
	release = cci_write(sensor->regmap, CCI_REG8(0x0104), 0, NULL);
	pm_runtime_put(sensor->dev);
	return ret ?: release;
}

static const struct v4l2_ctrl_ops imx596_ctrl_ops = {
	.s_ctrl = imx596_set_ctrl,
};

static int imx596_init_controls(struct imx596 *sensor)
{
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	const struct imx596_mode *mode = sensor->mode;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);
	ctrl = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
				    0, 0, imx596_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->pixel_rate = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
			 mode->pixel_rate, mode->pixel_rate, 1, mode->pixel_rate);
	sensor->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
			 mode->hts - mode->width, mode->hts - mode->width, 1,
			 mode->hts - mode->width);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->vblank = v4l2_ctrl_new_std(hdl, &imx596_ctrl_ops, V4L2_CID_VBLANK,
		mode->vts_min - mode->height, 0xffff - mode->height, 1,
		mode->vts_def - mode->height);
	sensor->exposure = v4l2_ctrl_new_std(hdl, &imx596_ctrl_ops,
		V4L2_CID_EXPOSURE, 1, mode->vts_def - IMX596_MARGIN, 1, 1000);
	v4l2_ctrl_new_std(hdl, &imx596_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			 0, 1008, 1, 0);

	sensor->hflip = v4l2_ctrl_new_std(hdl, &imx596_ctrl_ops,
				       V4L2_CID_HFLIP, 0, 1, 1, 0);
	sensor->vflip = v4l2_ctrl_new_std(hdl, &imx596_ctrl_ops,
				       V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (hdl->error)
		return hdl->error;
	sensor->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;
	sensor->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;
	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;
	ret = v4l2_ctrl_new_fwnode_properties(hdl, &imx596_ctrl_ops, &props);
	sensor->sd.ctrl_handler = hdl;
	return ret;
}

static u32 imx596_code(struct imx596 *sensor)
{
	return imx596_codes[sensor->hflip->val | (sensor->vflip->val << 1)];
}

static int imx596_set_fmt(struct v4l2_subdev *sd,
			const struct v4l2_subdev_client_info *ci,
			struct v4l2_subdev_state *state,
			struct v4l2_subdev_format *fmt)
{
	struct imx596 *sensor = to_imx596(sd);
	const struct imx596_mode *mode;

	if (v4l2_subdev_is_streaming(sd) && fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EBUSY;
	mode = v4l2_find_nearest_size(imx596_modes, ARRAY_SIZE(imx596_modes),
				      width, height, fmt->format.width,
				      fmt->format.height);
	fmt->format = (struct v4l2_mbus_framefmt) {
		.width = mode->width,
		.height = mode->height,
		.code = imx596_code(to_imx596(sd)),
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
		.xfer_func = V4L2_XFER_FUNC_NONE,
	};
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		sensor->mode = mode;
		__v4l2_ctrl_modify_range(sensor->pixel_rate, mode->pixel_rate,
					mode->pixel_rate, 1, mode->pixel_rate);
		__v4l2_ctrl_modify_range(sensor->hblank, mode->hts - mode->width,
					mode->hts - mode->width, 1,
					mode->hts - mode->width);
		__v4l2_ctrl_modify_range(sensor->vblank, mode->vts_min - mode->height,
					0xffff - mode->height, 1,
					mode->vts_def - mode->height);
		__v4l2_ctrl_s_ctrl(sensor->vblank, mode->vts_def - mode->height);
		/* Refresh even if the VBLANK value did not change. */
		__v4l2_ctrl_modify_range(sensor->exposure, 1,
					mode->vts_def - IMX596_MARGIN, 1, 1000);
	}
	return 0;
}

static int imx596_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = { .width = 2592, .height = 1952 },
	};

	return imx596_set_fmt(sd, NULL, state, &fmt);
}

static int imx596_enum_code(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state,
			    struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = imx596_code(to_imx596(sd));
	return 0;
}

static int imx596_enum_size(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state,
			    struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(imx596_modes) ||
	    fse->code != imx596_code(to_imx596(sd)))
		return -EINVAL;
	fse->min_width = fse->max_width = imx596_modes[fse->index].width;
	fse->min_height = fse->max_height = imx596_modes[fse->index].height;
	return 0;
}

static int imx596_get_selection(struct v4l2_subdev *sd,
			       const struct v4l2_subdev_client_info *ci,
			       struct v4l2_subdev_state *state,
			       struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = (struct v4l2_rect) { .width = 5184, .height = 3904 };
		return 0;
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	default:
		return -EINVAL;
	}
}

static int imx596_enable_streams(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state, u32 pad, u64 mask)
{
	struct imx596 *sensor = to_imx596(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret)
		return ret;
	cci_multi_reg_write(sensor->regmap, imx596_init,
			    ARRAY_SIZE(imx596_init), &ret);
	cci_multi_reg_write(sensor->regmap, sensor->mode->regs,
			    sensor->mode->num_regs, &ret);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	cci_write(sensor->regmap, CCI_REG8(0x0100), 1, &ret);
	if (ret) {
		cci_write(sensor->regmap, CCI_REG8(0x0100), 0, NULL);
		pm_runtime_put_autosuspend(sensor->dev);
		return ret;
	}
	__v4l2_ctrl_grab(sensor->hflip, true);
	__v4l2_ctrl_grab(sensor->vflip, true);
	return 0;
}

static int imx596_disable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad, u64 mask)
{
	struct imx596 *sensor = to_imx596(sd);
	int ret;

	ret = cci_write(sensor->regmap, CCI_REG8(0x0100), 0, NULL);
	if (ret)
		dev_warn(sensor->dev, "stream stop failed: %d\n", ret);
	__v4l2_ctrl_grab(sensor->hflip, false);
	__v4l2_ctrl_grab(sensor->vflip, false);
	pm_runtime_put_autosuspend(sensor->dev);
	return 0;
}

static const struct v4l2_subdev_video_ops imx596_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};
static const struct v4l2_subdev_pad_ops imx596_pad_ops = {
	.set_fmt = imx596_set_fmt,
	.get_fmt = v4l2_subdev_get_fmt,
	.enum_mbus_code = imx596_enum_code,
	.enum_frame_size = imx596_enum_size,
	.get_selection = imx596_get_selection,
	.enable_streams = imx596_enable_streams,
	.disable_streams = imx596_disable_streams,
};
static const struct v4l2_subdev_ops imx596_ops = {
	.video = &imx596_video_ops,
	.pad = &imx596_pad_ops,
};
static const struct v4l2_subdev_internal_ops imx596_internal_ops = {
	.init_state = imx596_init_state,
};
static const struct media_entity_operations imx596_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int imx596_power_on(struct device *dev)
{
	struct imx596 *sensor = to_imx596(dev_get_drvdata(dev));
	int ret;

	ret = regulator_enable(sensor->dvdd);
	if (ret)
		return ret;
	ret = regulator_enable(sensor->iovdd);
	if (ret)
		goto disable_dvdd;
	ret = regulator_enable(sensor->avdd);
	if (ret)
		goto disable_iovdd;
	/* AAC module powerSetting: AVDD, wait 2 ms, reset, MCLK, wait 11 ms. */
	usleep_range(2000, 2500);
	gpiod_set_value_cansleep(sensor->reset, 0);
	ret = clk_prepare_enable(sensor->xclk);
	if (ret)
		goto assert_reset;
	usleep_range(11000, 12000);
	return 0;

assert_reset:
	gpiod_set_value_cansleep(sensor->reset, 1);
	regulator_disable(sensor->avdd);
disable_iovdd:
	regulator_disable(sensor->iovdd);
disable_dvdd:
	regulator_disable(sensor->dvdd);
	return ret;
}

static int imx596_power_off(struct device *dev)
{
	struct imx596 *sensor = to_imx596(dev_get_drvdata(dev));

	clk_disable_unprepare(sensor->xclk);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(sensor->reset, 1);
	usleep_range(1000, 1500);
	regulator_disable(sensor->dvdd);
	regulator_disable(sensor->iovdd);
	regulator_disable(sensor->avdd);
	return 0;
}

static int imx596_check_endpoint(struct device *dev)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *fwnode;
	unsigned long bitmap;
	int ret;

	fwnode = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!fwnode)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_alloc_parse(fwnode, &ep);
	fwnode_handle_put(fwnode);
	if (ret)
		return ret;
	if (ep.bus.mipi_csi2.num_data_lanes != 4)
		ret = -EINVAL;
	else
		ret = v4l2_link_freq_to_bitmap(dev, ep.link_frequencies,
			ep.nr_of_link_frequencies, imx596_link_freqs, 1, &bitmap);
	v4l2_fwnode_endpoint_free(&ep);
	return ret;
}

/*
 * The AAC EEPROM shares IOVDD with the sensor. Do not power it independently
 * during asynchronous probe: keep the module's complete rail sequence under
 * the sensor runtime-PM owner. Registration performs no bus transactions.
 */
static int imx596_eeprom_read(void *priv, unsigned int offset, void *val,
			      size_t bytes)
{
	struct imx596 *sensor = priv;
	u8 address[2];
	u8 *data = val;
	struct i2c_msg msgs[2] = {
		{ .len = 2, .buf = address },
		{ .flags = I2C_M_RD },
	};
	int ret;

	if (offset > sensor->eeprom_size || bytes > sensor->eeprom_size - offset)
		return -EINVAL;
	msgs[0].addr = sensor->eeprom->addr;
	msgs[1].addr = sensor->eeprom->addr;
	mutex_lock(sensor->ctrls.lock);
	if (v4l2_subdev_is_streaming(&sensor->sd)) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret < 0)
		goto unlock;
	while (bytes) {
		unsigned int count = min_t(size_t, bytes, 12);

		address[0] = offset >> 8;
		address[1] = offset;
		msgs[1].len = count;
		msgs[1].buf = data;
		ret = i2c_transfer(sensor->eeprom->adapter, msgs, 2);
		if (ret != 2) {
			ret = ret < 0 ? ret : -EIO;
			goto put_pm;
		}
		offset += count;
		data += count;
		bytes -= count;
	}
	ret = 0;
put_pm:
	pm_runtime_mark_last_busy(sensor->dev);
	pm_runtime_put_autosuspend(sensor->dev);
unlock:
	mutex_unlock(sensor->ctrls.lock);
	return ret;
}

static int imx596_register_eeprom(struct imx596 *sensor, struct i2c_client *client)
{
	struct nvmem_config config = {
		.dev = sensor->dev,
		.name = "imx596-aac-eeprom",
		.id = NVMEM_DEVID_AUTO,
		.type = NVMEM_TYPE_EEPROM,
		.owner = THIS_MODULE,
		.read_only = true,
		.root_only = true,
		.word_size = 1,
		.stride = 1,
		.reg_read = imx596_eeprom_read,
		.priv = sensor,
	};
	u32 size, addr;
	int ret;

	ret = device_property_read_u32(sensor->dev, "eeprom-size", &size);
	if (ret)
		return 0;
	ret = device_property_read_u32(sensor->dev, "eeprom-address", &addr);
	if (ret)
		return ret;
	if (!size || !addr || addr > 0x7f)
		return -EINVAL;

	sensor->eeprom_size = size;
	config.size = size;
	sensor->eeprom = devm_i2c_new_dummy_device(sensor->dev, client->adapter, addr);
	if (IS_ERR(sensor->eeprom))
		return PTR_ERR(sensor->eeprom);
	sensor->nvmem = nvmem_register(&config);
	return PTR_ERR_OR_ZERO(sensor->nvmem);
}

static int imx596_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx596 *sensor;
	u64 id;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->dev = dev;
	v4l2_i2c_subdev_init(&sensor->sd, client, &imx596_ops);
	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);
	sensor->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk), "no MCLK\n");
	if (clk_get_rate(sensor->xclk) != IMX596_XCLK)
		return dev_err_probe(dev, -EINVAL, "19.2 MHz MCLK required\n");
	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset), "no reset GPIO\n");
	sensor->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(sensor->avdd))
		return dev_err_probe(dev, PTR_ERR(sensor->avdd), "no AVDD\n");
	sensor->dvdd = devm_regulator_get(dev, "dvdd");
	if (IS_ERR(sensor->dvdd))
		return dev_err_probe(dev, PTR_ERR(sensor->dvdd), "no DVDD\n");
	sensor->iovdd = devm_regulator_get(dev, "iovdd");
	if (IS_ERR(sensor->iovdd))
		return dev_err_probe(dev, PTR_ERR(sensor->iovdd), "no IOVDD\n");
	ret = imx596_check_endpoint(dev);
	if (ret)
		return dev_err_probe(dev, ret, "invalid CSI-2 endpoint\n");
	ret = imx596_power_on(dev);
	if (ret)
		return ret;
	ret = cci_read(sensor->regmap, CCI_REG16(0x0016), &id, NULL);
	if (ret)
		goto power_off;
	if (id != 0x0596) {
		ret = dev_err_probe(dev, -ENODEV, "unexpected chip ID 0x%04llx\n", id);
		goto power_off;
	}
	sensor->mode = &imx596_modes[0];
	ret = imx596_init_controls(sensor);
	if (ret)
		goto free_controls;
	sensor->sd.state_lock = sensor->ctrls.lock;
	sensor->sd.internal_ops = &imx596_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.ops = &imx596_entity_ops;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto free_controls;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto clean_entity;
	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	ret = imx596_register_eeprom(sensor, client);
	if (ret)
		goto disable_pm;
	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret) {
		if (sensor->nvmem)
			nvmem_unregister(sensor->nvmem);
		goto disable_pm;
	}
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_put_autosuspend(dev);
	return 0;

disable_pm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&sensor->sd);
clean_entity:
	media_entity_cleanup(&sensor->sd.entity);
free_controls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
power_off:
	imx596_power_off(dev);
	return ret;
}

static void imx596_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx596 *sensor = to_imx596(sd);

	if (sensor->nvmem)
		nvmem_unregister(sensor->nvmem);
	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		imx596_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct dev_pm_ops imx596_pm_ops = {
	SET_RUNTIME_PM_OPS(imx596_power_off, imx596_power_on, NULL)
};
static const struct of_device_id imx596_of_match[] = {
	{ .compatible = "sony,imx596" },
	{ }
};
MODULE_DEVICE_TABLE(of, imx596_of_match);

static struct i2c_driver imx596_driver = {
	.driver = {
		.name = "imx596",
		.pm = &imx596_pm_ops,
		.of_match_table = imx596_of_match,
	},
	.probe = imx596_probe,
	.remove = imx596_remove,
};
module_i2c_driver(imx596_driver);

MODULE_DESCRIPTION("Sony IMX596 image sensor driver");
MODULE_LICENSE("GPL");
