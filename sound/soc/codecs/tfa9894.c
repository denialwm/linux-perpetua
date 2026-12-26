// SPDX-License-Identifier: GPL-2.0-only
/*
 * NXP/Goodix TFA9894 (TFA2 family) speaker amplifier
 *
 * The amplifier has a CoolFlux DSP that equalizes the sound and protects the
 * speaker from heat and excursion. The DSP's ROM code needs a patch, a model
 * of the speaker and a tuning profile. All of them, and the registers that go
 * with them, come from the phone's own container file, tfa98xx.cnt. Without
 * that file the amplifier stays off: it would drive the speaker unprotected.
 *
 * The DSP keeps its memory while the amplifier is powered down, so the
 * container is written once, at the first playback after a reset.
 *
 * Register fields, the optimal settings, the container format and the start
 * sequence from the NXP tfa98xx driver,
 * Copyright (C) 2014-2020 NXP Semiconductors, All Rights Reserved.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define TFA9894_SYS_CTRL0		0x00
#define TFA9894_SYS_CTRL0_PWDN		BIT(0)
#define TFA9894_SYS_CTRL0_I2CR		BIT(1)
#define TFA9894_SYS_CTRL0_AMPE		BIT(3)
#define TFA9894_SYS_CTRL0_SBSL		BIT(5)	/* DSP configured */

#define TFA9894_SYS_CTRL1		0x01
#define TFA9894_SYS_CTRL1_MANSCONF	BIT(2)	/* Registers configured */

#define TFA9894_REV			0x03
#define TFA9894_REV_N1A1		0x1a94

#define TFA9894_CLK_CTRL		0x04
#define TFA9894_CLK_CTRL_MANAOOSC	BIT(6)	/* Oscillator off in powerdown */

#define TFA9894_HIDE_KEY		0x0f
#define TFA9894_HIDE_KEY_VAL		0x5a6b
#define TFA9894_KEY1			0xa0
#define TFA9894_KEY1_UNLOCK		0x005a
#define TFA9894_KEY1_FUSE		0xfb

#define TFA9894_STATUS0			0x10
#define TFA9894_STATUS0_CLKS		BIT(6)	/* Clocks stable */
#define TFA9894_STATUS0_ACS		BIT(9)	/* DSP not set up since reset */

#define TFA9894_AUDIO_CTRL		0x51
#define TFA9894_AUDIO_CTRL_CFSM		BIT(3)	/* DSP soft mute */
#define TFA9894_AUDIO_CTRL_VOL		GENMASK(15, 8)
#define TFA9894_VOLUME_MAX		120

#define TFA9894_CF_CTRL			0x90
#define TFA9894_CF_CTRL_RST		BIT(0)
#define TFA9894_CF_CTRL_DMEM		GENMASK(2, 1)
#define TFA9894_CF_CTRL_AIF		BIT(3)	/* No address increment */
#define TFA9894_CF_CTRL_INT		BIT(4)
#define TFA9894_CF_CTRL_REQ		GENMASK(15, 8)
#define TFA9894_CF_CTRL_REQ_CMD		BIT(8)
#define TFA9894_CF_ADDR			0x91
#define TFA9894_CF_MEM			0x92
#define TFA9894_CF_STATUS		0x93
#define TFA9894_CF_STATUS_ACK_CMD	BIT(8)

#define TFA9894_DMEM_XMEM		1
#define TFA9894_DMEM_IOMEM		3

/* DSP memory: 24-bit big-endian words */
#define TFA9894_WORD			3
#define TFA9894_XMEM_STATUS		0
#define TFA9894_XMEM_MSG		1
#define TFA9894_XMEM_BOOT_COUNT		512
#define TFA9894_IOMEM_CF_CONTROL	0x8100
#define TFA9894_MSG_MAX			(507 * TFA9894_WORD)
#define TFA9894_CHUNK			(80 * TFA9894_WORD)

#define TFA9894_RPC_DONE		0
#define TFA9894_RPC_BUSY		1

/*
 * Container file: a header, then lists of 32-bit descriptors, each a 24-bit
 * offset in the file and a type. Numbers are little-endian unless noted.
 */
#define TFA9894_CNT_NAME		"tfa98xx.cnt"
#define TFA9894_CNT_SIZE		6
#define TFA9894_CNT_CRC			10
#define TFA9894_CNT_DATA		14	/* Covered by the CRC */
#define TFA9894_CNT_INDEX		46	/* First device's descriptor */

/* Device list: item count, bus, address, flags, id, name, items */
#define TFA9894_DEV_ADDR		2
#define TFA9894_DEV_ITEMS		12
/* Profile list: item count with the name included, group, id, name, items */
#define TFA9894_PROF_ITEMS		8

#define TFA9894_DSC_PROFILE		1
#define TFA9894_DSC_REGISTER		2
#define TFA9894_DSC_FILE		4
#define TFA9894_DSC_PATCH		5
#define TFA9894_DSC_BITFIELD		16
#define TFA9894_DSC_DEFAULT		17	/* What follows undoes the profile */
#define TFA9894_DSC_CMD			21

/* Files in the container: name, size, then a header with its own size */
#define TFA9894_FILE_LEN		4
#define TFA9894_FILE_DATA		8
#define TFA9894_HDR_SIZE		6
#define TFA9894_HDR_LEN			36
#define TFA9894_SPK_HDR_LEN		76
#define TFA9894_PATCH_HDR_LEN		6

struct tfa9894 {
	struct device *dev;
	struct i2c_client *i2c;
	struct regmap *regmap;
	struct work_struct start_work;
	struct mutex lock;	/* Serializes register sequences and volume */
	unsigned int rev;
	unsigned int attenuation;	/* 0.5 dB steps; lost at a cold start */
	u8 *buf;		/* TFA9894_CHUNK and the register address */
};

/* Optimal settings of the NXP tfa98xx driver for the N1A1 (version 17) */
static const struct reg_sequence tfa9894_n1a1_init[] = {
	{ 0x00, 0xa245 },
	{ 0x01, 0x15da },
	{ 0x02, 0x5288 },
	{ 0x52, 0xbe17 },
	{ 0x53, 0x0dbe },
	{ 0x56, 0x05c3 },
	{ 0x57, 0x0344 },
	{ 0x61, 0x0032 },
	{ 0x71, 0x00cf },
	{ 0x72, 0x34a9 },
	{ 0x73, 0x38c8 },
	{ 0x76, 0x0067 },
	{ 0x80, 0x0000 },
	{ 0x81, 0x5799 },
	{ 0x82, 0x0104 },
};

/* The part of the container at an offset, or NULL if it is not all there */
static const u8 *tfa9894_at(const struct firmware *cnt, size_t offset, size_t len)
{
	if (offset > cnt->size || len > cnt->size - offset)
		return NULL;

	return cnt->data + offset;
}

static int tfa9894_descriptor(const struct firmware *cnt, size_t offset, u32 *target)
{
	const u8 *p = tfa9894_at(cnt, offset, sizeof(u32));

	if (!p)
		return -EINVAL;

	*target = get_unaligned_le24(p);

	return p[3];
}

static int tfa9894_send(struct tfa9894 *tfa, const u8 *data, size_t len)
{
	int ret = i2c_master_send(tfa->i2c, data, len);

	if (ret < 0)
		return ret;

	return ret == len ? 0 : -EIO;
}

static int tfa9894_dsp_select(struct tfa9894 *tfa, unsigned int mem, unsigned int addr)
{
	int ret;

	ret = regmap_update_bits(tfa->regmap, TFA9894_CF_CTRL,
				 TFA9894_CF_CTRL_DMEM | TFA9894_CF_CTRL_AIF |
				 TFA9894_CF_CTRL_INT | TFA9894_CF_CTRL_REQ,
				 FIELD_PREP(TFA9894_CF_CTRL_DMEM, mem));
	if (ret)
		return ret;

	return regmap_write(tfa->regmap, TFA9894_CF_ADDR, addr);
}

static int tfa9894_dsp_write(struct tfa9894 *tfa, unsigned int mem, unsigned int addr,
			     const u8 *data, size_t len)
{
	int ret;

	ret = tfa9894_dsp_select(tfa, mem, addr);

	/* The DSP address advances from one transfer to the next */
	while (!ret && len) {
		size_t chunk = min_t(size_t, len, TFA9894_CHUNK);

		tfa->buf[0] = TFA9894_CF_MEM;
		memcpy(tfa->buf + 1, data, chunk);
		ret = tfa9894_send(tfa, tfa->buf, chunk + 1);
		data += chunk;
		len -= chunk;
	}

	return ret;
}

static int tfa9894_dsp_write_word(struct tfa9894 *tfa, unsigned int mem,
				  unsigned int addr, u32 value)
{
	u8 word[TFA9894_WORD];

	put_unaligned_be24(value, word);

	return tfa9894_dsp_write(tfa, mem, addr, word, sizeof(word));
}

static int tfa9894_dsp_status(struct tfa9894 *tfa)
{
	u8 word[TFA9894_WORD];
	int ret;

	ret = tfa9894_dsp_select(tfa, TFA9894_DMEM_XMEM, TFA9894_XMEM_STATUS);
	if (ret)
		return ret;

	ret = i2c_smbus_read_i2c_block_data(tfa->i2c, TFA9894_CF_MEM, sizeof(word), word);
	if (ret < 0)
		return ret;
	if (ret != sizeof(word))
		return -EIO;

	return get_unaligned_be24(word);
}

/* A command for the DSP: a word that names it, and its parameters */
static int tfa9894_dsp_msg(struct tfa9894 *tfa, const u8 *msg, size_t len)
{
	unsigned int val;
	int ret, status, tries = 20;

	if (!len || len % TFA9894_WORD || len > TFA9894_MSG_MAX)
		return -EINVAL;

	ret = tfa9894_dsp_write(tfa, TFA9894_DMEM_XMEM, TFA9894_XMEM_MSG, msg, len);
	if (ret)
		return ret;

	ret = regmap_update_bits(tfa->regmap, TFA9894_CF_CTRL,
				 TFA9894_CF_CTRL_REQ_CMD | TFA9894_CF_CTRL_INT,
				 TFA9894_CF_CTRL_REQ_CMD | TFA9894_CF_CTRL_INT);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(tfa->regmap, TFA9894_CF_STATUS, val,
				       val & TFA9894_CF_STATUS_ACK_CMD, 200, 100000);
	if (ret)
		return ret;

	do {
		status = tfa9894_dsp_status(tfa);
		if (status != TFA9894_RPC_BUSY)
			break;
		usleep_range(500, 1000);
	} while (--tries);

	if (status > 0) {
		dev_err(tfa->dev, "DSP command %*phN failed: %d\n", TFA9894_WORD, msg, status);
		return -EIO;
	}

	return status;
}

static int tfa9894_write_field(struct tfa9894 *tfa, u16 field, u16 value)
{
	unsigned int shift = (field >> 4) & 0xf;
	u16 mask = GENMASK(field & 0xf, 0) << shift;

	return regmap_update_bits(tfa->regmap, field >> 8, mask, value << shift);
}

/* The register items of a list, up to the first item of another purpose */
static int tfa9894_write_regs(struct tfa9894 *tfa, const struct firmware *cnt,
			      size_t list, unsigned int num)
{
	unsigned int i;
	const u8 *p;
	u32 target;
	int ret;

	for (i = 0; i < num; i++) {
		ret = tfa9894_descriptor(cnt, list + i * sizeof(u32), &target);
		if (ret < 0)
			return ret;

		switch (ret) {
		case TFA9894_DSC_BITFIELD:
			p = tfa9894_at(cnt, target, 4);
			if (!p)
				return -EINVAL;
			ret = tfa9894_write_field(tfa, get_unaligned_le16(p + 2),
						  get_unaligned_le16(p));
			break;
		case TFA9894_DSC_REGISTER:
			p = tfa9894_at(cnt, target, 5);
			if (!p)
				return -EINVAL;
			ret = regmap_update_bits(tfa->regmap, p[0],
						 get_unaligned_le16(p + 3),
						 get_unaligned_le16(p + 1));
			break;
		case TFA9894_DSC_DEFAULT:
		case TFA9894_DSC_PROFILE:
			return 0;
		default:
			ret = 0;
			break;
		}
		if (ret)
			return ret;
	}

	return 0;
}

static int tfa9894_write_patch(struct tfa9894 *tfa, const u8 *data, size_t len)
{
	int ret, tries = 10;
	unsigned int val;

	/* Chip, address and value of a ROM word; 0xffff: value is the revision */
	if (len < TFA9894_PATCH_HDR_LEN || get_unaligned_be16(data + 1) != 0xffff ||
	    (data[5] << 8 | data[0]) != tfa->rev) {
		dev_err(tfa->dev, "DSP patch is not for revision 0x%04x\n", tfa->rev);
		return -EINVAL;
	}
	data += TFA9894_PATCH_HDR_LEN;
	len -= TFA9894_PATCH_HDR_LEN;

	/* The DSP has to come out of reset as after power-on */
	for (;;) {
		ret = regmap_read(tfa->regmap, TFA9894_STATUS0, &val);
		if (ret)
			return ret;
		if (val & TFA9894_STATUS0_ACS)
			break;
		if (!tries--)
			return -ETIMEDOUT;
		ret = tfa9894_dsp_write_word(tfa, TFA9894_DMEM_IOMEM,
					     TFA9894_IOMEM_CF_CONTROL, 1);
		if (ret)
			return ret;
	}

	/* Register writes, each with its length in front */
	while (len) {
		size_t size;
		u8 *seg;

		if (len < 2)
			return -EINVAL;
		size = get_unaligned_le16(data);
		if (size < 2 || size > len - 2)
			return -EINVAL;

		seg = kmemdup(data + 2, size, GFP_KERNEL);
		if (!seg)
			return -ENOMEM;
		ret = tfa9894_send(tfa, seg, size);
		kfree(seg);
		if (ret)
			return ret;

		data += size + 2;
		len -= size + 2;
	}

	return 0;
}

/* The tuning for one volume step; files for this chip have only one */
static int tfa9894_write_vstep(struct tfa9894 *tfa, const u8 *data, size_t len)
{
	u8 *msg __free(kfree) = kmalloc(TFA9894_MSG_MAX, GFP_KERNEL);
	const u8 *end = data + len, *regs;
	unsigned int i, num_regs, num_msgs;
	int ret;

	if (!msg)
		return -ENOMEM;

	/* Version, number of steps, number of registers */
	if (len < 5 || !data[3])
		return -EINVAL;
	num_regs = data[4];
	regs = data + 5;
	if (end - regs < num_regs * 4 + 1)
		return -EINVAL;
	data = regs + num_regs * 4;
	num_msgs = *data++;

	for (i = 0; i < num_msgs; i++) {
		unsigned int type;
		size_t size;

		if (end - data < 4)
			return -EINVAL;
		type = data[0];
		size = get_unaligned_be24(data + 1);
		data += 4;
		/* Type 3 is a note of the tuning tool, its size in bytes */
		if (type != 3)
			size *= TFA9894_WORD;
		if (size > end - data)
			return -EINVAL;

		if (type != 3) {
			if (size < TFA9894_WORD || size > TFA9894_MSG_MAX)
				return -EINVAL;
			memcpy(msg, data, size);
			/* At a cold start, the variants that reset the algorithm */
			if (type == 0)
				msg[2] = 0x00;
			else if (type == 2)
				msg[2] = 0x07;
			ret = tfa9894_dsp_msg(tfa, msg, size);
			if (ret)
				return ret;
		}
		data += size;
	}

	/* Here the field and its value are big-endian */
	for (i = 0; i < num_regs; i++) {
		ret = tfa9894_write_field(tfa, get_unaligned_be16(regs + i * 4),
					  get_unaligned_be16(regs + i * 4 + 2));
		if (ret)
			return ret;
	}

	return 0;
}

static int tfa9894_write_file(struct tfa9894 *tfa, const struct firmware *cnt, u32 target)
{
	const u8 *p = tfa9894_at(cnt, target, TFA9894_FILE_DATA + TFA9894_HDR_LEN);
	size_t len, skip = TFA9894_HDR_LEN;

	if (!p)
		return -EINVAL;
	p += TFA9894_FILE_DATA;
	len = get_unaligned_le16(p + TFA9894_HDR_SIZE);
	if (!tfa9894_at(cnt, target + TFA9894_FILE_DATA, len))
		return -EINVAL;

	if (!memcmp(p, "SP", 2))
		skip = TFA9894_SPK_HDR_LEN;
	if (len < skip)
		return -EINVAL;

	if (!memcmp(p, "PA", 2))
		return tfa9894_write_patch(tfa, p + skip, len - skip);
	if (!memcmp(p, "VP", 2))
		return tfa9894_write_vstep(tfa, p + skip, len - skip);
	if (!memcmp(p, "SP", 2) || !memcmp(p, "MG", 2))
		return tfa9894_dsp_msg(tfa, p + skip, len - skip);

	dev_err(tfa->dev, "Unknown file type %*pE\n", 2, p);

	return -EINVAL;
}

/* The items of a list for the DSP: either its patch, or everything else */
static int tfa9894_write_dsp(struct tfa9894 *tfa, const struct firmware *cnt,
			     size_t list, unsigned int num, bool patch)
{
	unsigned int i;
	const u8 *p;
	u32 target;
	int ret;

	for (i = 0; i < num; i++) {
		ret = tfa9894_descriptor(cnt, list + i * sizeof(u32), &target);
		if (ret < 0)
			return ret;

		if (ret == TFA9894_DSC_PATCH && patch) {
			ret = tfa9894_write_file(tfa, cnt, target);
		} else if (ret == TFA9894_DSC_FILE && !patch) {
			ret = tfa9894_write_file(tfa, cnt, target);
		} else if (ret == TFA9894_DSC_CMD && !patch) {
			p = tfa9894_at(cnt, target, 2);
			if (!p)
				return -EINVAL;
			ret = tfa9894_at(cnt, target + 2, get_unaligned_le16(p)) ?
			      tfa9894_dsp_msg(tfa, p + 2, get_unaligned_le16(p)) : -EINVAL;
		} else {
			ret = 0;
		}
		if (ret)
			return ret;
	}

	return 0;
}

/* Find the amplifier by its address, and its first profile, which is for music */
static int tfa9894_find_lists(struct tfa9894 *tfa, const struct firmware *cnt,
			      size_t *dev_list, unsigned int *dev_num,
			      size_t *prof_list, unsigned int *prof_num)
{
	unsigned int i;
	const u8 *p;
	u32 target;
	int ret;

	ret = tfa9894_descriptor(cnt, TFA9894_CNT_INDEX, &target);
	if (ret < 0)
		return ret;
	p = tfa9894_at(cnt, target, TFA9894_DEV_ITEMS);
	if (!p || p[TFA9894_DEV_ADDR] != tfa->i2c->addr)
		return -EINVAL;
	*dev_num = p[0];
	*dev_list = target + TFA9894_DEV_ITEMS;

	for (i = 0; i < *dev_num; i++) {
		ret = tfa9894_descriptor(cnt, *dev_list + i * sizeof(u32), &target);
		if (ret < 0)
			return ret;
		if (ret != TFA9894_DSC_PROFILE)
			continue;

		p = tfa9894_at(cnt, target, TFA9894_PROF_ITEMS);
		if (!p || !p[0])
			return -EINVAL;
		*prof_num = p[0] - 1;
		*prof_list = target + TFA9894_PROF_ITEMS;
		return 0;
	}

	return -EINVAL;
}

static int tfa9894_check_container(const struct firmware *cnt)
{
	u32 size;

	if (cnt->size < TFA9894_CNT_INDEX || memcmp(cnt->data, "PM", 2))
		return -EINVAL;
	size = get_unaligned_le32(cnt->data + TFA9894_CNT_SIZE);
	if (size < TFA9894_CNT_INDEX || size > cnt->size)
		return -EINVAL;
	if (~crc32_le(~0, cnt->data + TFA9894_CNT_DATA, size - TFA9894_CNT_DATA) !=
	    get_unaligned_le32(cnt->data + TFA9894_CNT_CRC))
		return -EBADMSG;

	return 0;
}

static int tfa9894_reset_regs(struct tfa9894 *tfa)
{
	unsigned int fuse;
	int ret;

	ret = regmap_write(tfa->regmap, TFA9894_SYS_CTRL0, TFA9894_SYS_CTRL0_I2CR);
	if (ret)
		return ret;
	/* Held until the patch is in */
	ret = regmap_update_bits(tfa->regmap, TFA9894_CF_CTRL, TFA9894_CF_CTRL_RST,
				 TFA9894_CF_CTRL_RST);
	if (ret)
		return ret;

	/* Unlock the hidden registers that the optimal settings write */
	ret = regmap_write(tfa->regmap, TFA9894_HIDE_KEY, TFA9894_HIDE_KEY_VAL);
	if (ret)
		return ret;
	ret = regmap_read(tfa->regmap, TFA9894_KEY1_FUSE, &fuse);
	if (ret)
		return ret;
	ret = regmap_write(tfa->regmap, TFA9894_KEY1, fuse ^ TFA9894_KEY1_UNLOCK);
	if (ret)
		return ret;

	return regmap_multi_reg_write(tfa->regmap, tfa9894_n1a1_init,
				      ARRAY_SIZE(tfa9894_n1a1_init));
}

static int tfa9894_set_attenuation(struct tfa9894 *tfa)
{
	return regmap_update_bits(tfa->regmap, TFA9894_AUDIO_CTRL, TFA9894_AUDIO_CTRL_VOL,
				  FIELD_PREP(TFA9894_AUDIO_CTRL_VOL, tfa->attenuation));
}

static int tfa9894_cold_start(struct tfa9894 *tfa)
{
	const struct firmware *cnt __free(firmware) = NULL;
	unsigned int dev_num, prof_num, val;
	size_t dev_list, prof_list;
	int ret;

	ret = request_firmware(&cnt, TFA9894_CNT_NAME, tfa->dev);
	if (ret)
		return ret;
	ret = tfa9894_check_container(cnt);
	if (!ret)
		ret = tfa9894_find_lists(tfa, cnt, &dev_list, &dev_num, &prof_list, &prof_num);
	if (ret) {
		dev_err(tfa->dev, "%s is not valid: %d\n", TFA9894_CNT_NAME, ret);
		return ret;
	}

	ret = tfa9894_reset_regs(tfa);
	if (ret)
		return ret;
	ret = tfa9894_write_regs(tfa, cnt, dev_list, dev_num);
	if (ret)
		return ret;
	ret = tfa9894_write_regs(tfa, cnt, prof_list, prof_num);
	if (ret)
		return ret;

	/* Clocks on, the DSP accessible but not running its algorithm */
	ret = regmap_clear_bits(tfa->regmap, TFA9894_SYS_CTRL0, TFA9894_SYS_CTRL0_SBSL);
	if (ret)
		return ret;
	ret = regmap_set_bits(tfa->regmap, TFA9894_SYS_CTRL1, TFA9894_SYS_CTRL1_MANSCONF);
	if (ret)
		return ret;
	ret = regmap_clear_bits(tfa->regmap, TFA9894_SYS_CTRL0, TFA9894_SYS_CTRL0_PWDN);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(tfa->regmap, TFA9894_STATUS0, val,
				       val & TFA9894_STATUS0_CLKS, 500, 100000);
	if (ret)
		return ret;

	ret = tfa9894_write_dsp(tfa, cnt, dev_list, dev_num, true);
	if (ret)
		return ret;
	ret = tfa9894_dsp_write_word(tfa, TFA9894_DMEM_XMEM, TFA9894_XMEM_BOOT_COUNT, 0);
	if (ret)
		return ret;
	ret = regmap_clear_bits(tfa->regmap, TFA9894_CF_CTRL, TFA9894_CF_CTRL_RST);
	if (ret)
		return ret;

	ret = tfa9894_write_dsp(tfa, cnt, dev_list, dev_num, false);
	if (ret)
		return ret;
	ret = tfa9894_write_dsp(tfa, cnt, prof_list, prof_num, false);
	if (ret)
		return ret;

	return tfa9894_set_attenuation(tfa);
}

static void tfa9894_power_down(struct tfa9894 *tfa)
{
	regmap_set_bits(tfa->regmap, TFA9894_AUDIO_CTRL, TFA9894_AUDIO_CTRL_CFSM);
	regmap_clear_bits(tfa->regmap, TFA9894_SYS_CTRL0, TFA9894_SYS_CTRL0_AMPE);
	regmap_set_bits(tfa->regmap, TFA9894_CLK_CTRL, TFA9894_CLK_CTRL_MANAOOSC);
	regmap_set_bits(tfa->regmap, TFA9894_SYS_CTRL0, TFA9894_SYS_CTRL0_PWDN);
}

static int tfa9894_power_up(struct tfa9894 *tfa)
{
	unsigned int val;
	int ret;

	ret = regmap_read(tfa->regmap, TFA9894_STATUS0, &val);
	if (ret)
		return ret;
	if (val & TFA9894_STATUS0_ACS) {
		ret = tfa9894_cold_start(tfa);
		if (ret)
			return ret;
	}

	ret = regmap_clear_bits(tfa->regmap, TFA9894_CLK_CTRL, TFA9894_CLK_CTRL_MANAOOSC);
	if (ret)
		return ret;
	ret = regmap_clear_bits(tfa->regmap, TFA9894_SYS_CTRL0, TFA9894_SYS_CTRL0_PWDN);
	if (ret)
		return ret;
	ret = regmap_set_bits(tfa->regmap, TFA9894_SYS_CTRL1, TFA9894_SYS_CTRL1_MANSCONF);
	if (ret)
		return ret;
	ret = regmap_set_bits(tfa->regmap, TFA9894_SYS_CTRL0, TFA9894_SYS_CTRL0_SBSL);
	if (ret)
		return ret;

	ret = regmap_clear_bits(tfa->regmap, TFA9894_AUDIO_CTRL, TFA9894_AUDIO_CTRL_CFSM);
	if (ret)
		return ret;

	return regmap_set_bits(tfa->regmap, TFA9894_SYS_CTRL0, TFA9894_SYS_CTRL0_AMPE);
}

static void tfa9894_start_work(struct work_struct *work)
{
	struct tfa9894 *tfa = container_of(work, struct tfa9894, start_work);
	int ret;

	guard(mutex)(&tfa->lock);

	ret = tfa9894_power_up(tfa);
	if (ret) {
		dev_err(tfa->dev, "Failed to start: %d\n", ret);
		/* Set up from the beginning next time */
		regmap_write(tfa->regmap, TFA9894_SYS_CTRL0,
			     TFA9894_SYS_CTRL0_I2CR | TFA9894_SYS_CTRL0_PWDN);
	}
}

static int tfa9894_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct tfa9894 *tfa = snd_soc_component_get_drvdata(dai->component);

	if (!mute) {
		/* The first start writes a few kilobytes over I2C */
		schedule_work(&tfa->start_work);
		return 0;
	}

	cancel_work_sync(&tfa->start_work);
	guard(mutex)(&tfa->lock);
	tfa9894_power_down(tfa);

	return 0;
}

/*
 * The DSP's volume, ahead of the speaker protection. A voice call never
 * reaches the CPU, so this is where one on the loudspeaker is made quieter.
 */
static int tfa9894_volume_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa9894 *tfa = snd_soc_component_get_drvdata(component);

	guard(mutex)(&tfa->lock);
	ucontrol->value.integer.value[0] = TFA9894_VOLUME_MAX - tfa->attenuation;

	return 0;
}

static int tfa9894_volume_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa9894 *tfa = snd_soc_component_get_drvdata(component);
	long value = ucontrol->value.integer.value[0];
	int ret;

	if (value < 0 || value > TFA9894_VOLUME_MAX)
		return -EINVAL;

	guard(mutex)(&tfa->lock);
	if (tfa->attenuation == TFA9894_VOLUME_MAX - value)
		return 0;
	tfa->attenuation = TFA9894_VOLUME_MAX - value;
	ret = tfa9894_set_attenuation(tfa);

	return ret ?: 1;
}

static const DECLARE_TLV_DB_SCALE(tfa9894_volume_tlv, -6000, 50, 0);

static const struct snd_kcontrol_new tfa9894_controls[] = {
	SOC_SINGLE_EXT_TLV("Speaker Amp Volume", SND_SOC_NOPM, 0, TFA9894_VOLUME_MAX, 0,
			   tfa9894_volume_get, tfa9894_volume_put, tfa9894_volume_tlv),
};

static const struct snd_soc_dapm_widget tfa9894_dapm_widgets[] = {
	SND_SOC_DAPM_OUTPUT("Speaker"),
};

static const struct snd_soc_dapm_route tfa9894_dapm_routes[] = {
	{ "Speaker", NULL, "Speaker Playback" },
};

static const struct snd_soc_component_driver tfa9894_component = {
	.controls		= tfa9894_controls,
	.num_controls		= ARRAY_SIZE(tfa9894_controls),
	.dapm_widgets		= tfa9894_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(tfa9894_dapm_widgets),
	.dapm_routes		= tfa9894_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(tfa9894_dapm_routes),
	.endianness		= 1,
};

static const struct snd_soc_dai_ops tfa9894_dai_ops = {
	.mute_stream = tfa9894_mute_stream,
	.no_capture_mute = 1,
};

/* The frame is set by the container: 16-bit I2S at 48 kHz */
static struct snd_soc_dai_driver tfa9894_dai = {
	.name = "tfa9894-hifi",
	.playback = {
		.stream_name	= "Speaker Playback",
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
		.rates		= SNDRV_PCM_RATE_48000,
		.channels_min	= 1,
		.channels_max	= 2,
	},
	.ops = &tfa9894_dai_ops,
};

static const struct regmap_config tfa9894_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = 0xff,
};

static int tfa9894_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct gpio_desc *reset;
	struct tfa9894 *tfa;
	int ret;

	tfa = devm_kzalloc(dev, sizeof(*tfa), GFP_KERNEL);
	if (!tfa)
		return -ENOMEM;
	tfa->buf = devm_kmalloc(dev, TFA9894_CHUNK + 1, GFP_KERNEL);
	if (!tfa->buf)
		return -ENOMEM;
	tfa->dev = dev;
	tfa->i2c = i2c;
	i2c_set_clientdata(i2c, tfa);

	ret = devm_mutex_init(dev, &tfa->lock);
	if (ret)
		return ret;
	ret = devm_work_autocancel(dev, &tfa->start_work, tfa9894_start_work);
	if (ret)
		return ret;

	reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "Failed to get reset GPIO\n");
	if (reset) {
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(reset, 0);
		usleep_range(1000, 2000);
	}

	tfa->regmap = devm_regmap_init_i2c(i2c, &tfa9894_regmap_config);
	if (IS_ERR(tfa->regmap))
		return PTR_ERR(tfa->regmap);

	ret = regmap_read(tfa->regmap, TFA9894_REV, &tfa->rev);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read revision\n");
	if (tfa->rev != TFA9894_REV_N1A1)
		return dev_err_probe(dev, -ENODEV, "Unsupported revision 0x%04x\n", tfa->rev);

	return devm_snd_soc_register_component(dev, &tfa9894_component, &tfa9894_dai, 1);
}

static const struct of_device_id tfa9894_of_match[] = {
	{ .compatible = "nxp,tfa9894" },
	{ }
};
MODULE_DEVICE_TABLE(of, tfa9894_of_match);

static struct i2c_driver tfa9894_i2c_driver = {
	.driver = {
		.name = "tfa9894",
		.of_match_table = tfa9894_of_match,
	},
	.probe = tfa9894_probe,
};
module_i2c_driver(tfa9894_i2c_driver);

MODULE_FIRMWARE(TFA9894_CNT_NAME);
MODULE_DESCRIPTION("ASoC NXP TFA9894 amplifier driver");
MODULE_LICENSE("GPL");
