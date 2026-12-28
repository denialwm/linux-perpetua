// SPDX-License-Identifier: GPL-2.0-only
/*
 * ROHM BU24619 optical image stabilization (OIS) controller driver.
 *
 * The BU24619 runs volatile SRAM firmware uploaded over I2C on each power-up
 * and applies per-module factory calibration read from a read-only EEPROM.
 * On power-up it defaults to closed-loop optical centering with the OIS gyro
 * AUX-SPI bus held in passive Hi-Z. Active gyro OIS is enabled only when
 * V4L2_CID_IMAGE_STABILIZATION is set to 1, and every close, suspend, remove,
 * or shutdown performs an 80 ms soft-landing park ramp before power-off.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#define BU24619_REG_FW_VER		0x6010
#define BU24619_REG_DL_CLK		0x6017
#define BU24619_REG_DL_KEY1		0x6018
#define BU24619_REG_DL_KEY2		0x6019
#define BU24619_REG_MODE		0x6020
#define BU24619_REG_SERVO_CFG		0x6021
#define BU24619_REG_SPI_MODE		0x6023
#define BU24619_REG_STATUS		0x6024
#define BU24619_REG_GYRO_ADDR		0x6031
#define BU24619_REG_GYRO_DATA		0x6032
#define BU24619_REG_CAL_ENABLE		0x6121
#define BU24619_REG_DAMPING		0x616e
#define BU24619_REG_CENTER_GAIN		0x6170
#define BU24619_REG_OIS_GAIN		0x6174
#define BU24619_REG_POLARITY		0x617d
#define BU24619_REG_DRIVE_CFG		0x61f6
#define BU24619_REG_RESET		0x7010
#define BU24619_REG_DSP_START		0xf006
#define BU24619_REG_CHECKSUM		0xf008
#define BU24619_REG_DL_START		0xf010

#define BU24619_MODE_OFF		0x00
#define BU24619_MODE_CENTERING		0x01
#define BU24619_MODE_OIS		0x02

#define BU24619_SPI_MASTER		0x00
#define BU24619_SPI_CONFIG		0x02
#define BU24619_SPI_SLAVE_HIZ		0x40

#define BU24619_STATUS_READY		0x01
#define BU24619_STATUS_DL_READY		0x81

#define BU24619_CENTER_GAIN_FULL	0x07ff
#define BU24619_OIS_GAIN_ACTIVE		0x2000

/*
 * Qualcomm CCI limits I2C writes to 11 bytes (2-byte register address plus at
 * most 9 data bytes). Use 8-byte aligned chunks (10 bytes on the wire).
 */
#define BU24619_FW_CHUNK_SIZE		8

#define BU24619_SRAM_PROG_ADDR		0x0000
#define BU24619_SRAM_COEFF_ADDR		0x1880
#define BU24619_SRAM_MEM_ADDR		0x1368
#define BU24619_SRAM_PHER_ADDR		0x4000

#define BU24619_CAL_MAIN_ADDR		0x1aa0
#define BU24619_CAL_MAIN_WORDS		34
#define BU24619_CAL_EXT_ADDR		0x19ec
#define BU24619_CAL_EXT_WORDS		72

#define BU24619_EEPROM_VALID_FLAG	0x01
#define BU24619_VENDOR_SUNNY		0x01
#define BU24619_VENDOR_OFILM		0x07

#define BU24619_SUNNY_CAL_LEN		0xd4
#define BU24619_SUNNY_EXT_OFF		0x44
#define BU24619_SUNNY_EXT_FLAG_OFF	0x88

#define BU24619_OFILM_CAL_LEN		0xf6
#define BU24619_OFILM_MAIN1_WORDS	18
#define BU24619_OFILM_MAIN2_OFF		0x26
#define BU24619_OFILM_MAIN3_OFF		0x2a
#define BU24619_OFILM_MAIN3_WORDS	15
#define BU24619_OFILM_EXT_OFF		0x66

#define BU24619_POLL_INTERVAL_US	500
#define BU24619_PARK_STEP_US		10000

struct bu24619_fw_section {
	const char *ext;
	u16 base_addr;
};

static const struct bu24619_fw_section bu24619_fw_sections[] = {
	{ .ext = "prog",  .base_addr = BU24619_SRAM_PROG_ADDR },
	{ .ext = "coeff", .base_addr = BU24619_SRAM_COEFF_ADDR },
	{ .ext = "mem",   .base_addr = BU24619_SRAM_MEM_ADDR },
	{ .ext = "pher",  .base_addr = BU24619_SRAM_PHER_ADDR },
};

struct bu24619_vendor_info {
	u8 vendor_id;
	const char *name;
	u32 fw_checksum;
	u32 fw_version;
	u8 polarity_cfg;
	size_t cal_len;
};

static const struct bu24619_vendor_info bu24619_vendors[] = {
	{
		.vendor_id = BU24619_VENDOR_SUNNY,
		.name = "sunny",
		.fw_checksum = 0x00037510,
		.fw_version = 0x1fd10060,
		.polarity_cfg = 0x00,
		.cal_len = BU24619_SUNNY_CAL_LEN,
	},
	{
		.vendor_id = BU24619_VENDOR_OFILM,
		.name = "ofilm",
		.fw_checksum = 0x00037489,
		.fw_version = 0x1fd60030,
		.polarity_cfg = 0x01,
		.cal_len = BU24619_OFILM_CAL_LEN,
	},
};

/* 8-step soft-landing centering gain ramp (10 ms per step, 80 ms total). */
static const u16 bu24619_park_ramp[] = {
	0x0260, 0x0210, 0x0180, 0x0150, 0x0120, 0x0080, 0x0060, 0x0040,
};

struct bu24619_reg_val {
	u16 reg;
	u8 val;
};

/* STMicro LSM6DSV OIS AUX-SPI setup written via BU24619 gyro master bridge. */
static const struct bu24619_reg_val bu24619_gyro_spi_init[] = {
	{ BU24619_REG_GYRO_ADDR, 0x70 },
	{ BU24619_REG_GYRO_DATA, 0x07 },
	{ BU24619_REG_GYRO_ADDR, 0x71 },
	{ BU24619_REG_GYRO_DATA, 0x09 },
	{ BU24619_REG_GYRO_ADDR, 0x72 },
	{ BU24619_REG_GYRO_DATA, 0x18 },
	{ BU24619_REG_GYRO_ADDR, 0x6f },
	{ BU24619_REG_GYRO_DATA, 0x00 },
};

struct bu24619 {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *stabilization;
	struct device *dev;
	struct i2c_client *client;
	/* Serializes power, firmware, mode, and suspend transitions. */
	struct mutex lock;

	struct regulator *vdd;
	struct regulator *vddio;
	struct regulator *vddm;
	struct regulator *vdda;
	struct regulator *vddd;

	const char *fw_prefix;
	struct nvmem_cell *vendor_cell;
	struct nvmem_cell *cal_sunny_cell;
	struct nvmem_cell *cal_ofilm_cell;

	const struct bu24619_vendor_info *vendor;
	u16 cal_main[BU24619_CAL_MAIN_WORDS];
	u16 cal_ext[BU24619_CAL_EXT_WORDS];
	bool has_cal_ext;
	bool cal_loaded;

	bool powered;
	bool dsp_running;
	bool spi_claimed;
	bool ois_active;
};

static inline struct bu24619 *to_bu24619(struct v4l2_subdev *sd)
{
	return container_of(sd, struct bu24619, sd);
}

#define BU24619_I2C_RETRIES		3

static int bu24619_i2c_send(struct i2c_client *client, const u8 *buf, int len)
{
	unsigned int attempt;
	int ret;

	for (attempt = 0; attempt < BU24619_I2C_RETRIES; attempt++) {
		ret = i2c_master_send(client, buf, len);
		if (ret == len)
			return 0;
		if (ret >= 0)
			return -EIO;
		if (ret != -ENXIO || attempt + 1 == BU24619_I2C_RETRIES)
			return ret;
		usleep_range(500, 1000);
	}

	return -EIO;
}

static int bu24619_write_u8(struct i2c_client *client, u16 reg, u8 val)
{
	u8 buf[3] = { reg >> 8, reg & 0xff, val };

	return bu24619_i2c_send(client, buf, sizeof(buf));
}

static int bu24619_write_u16(struct i2c_client *client, u16 reg, u16 val)
{
	u8 buf[4] = { reg >> 8, reg & 0xff, val >> 8, val & 0xff };

	return bu24619_i2c_send(client, buf, sizeof(buf));
}

static int bu24619_read_reg(struct i2c_client *client, u16 reg,
			    u8 *buf, size_t len)
{
	u8 addr[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = sizeof(addr),
			.buf = addr,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;
	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static int bu24619_read_u8(struct i2c_client *client, u16 reg, u8 *val)
{
	return bu24619_read_reg(client, reg, val, sizeof(*val));
}

static int bu24619_read_u32(struct i2c_client *client, u16 reg, u32 *val)
{
	u8 buf[4];
	int ret;

	ret = bu24619_read_reg(client, reg, buf, sizeof(buf));
	if (ret)
		return ret;
	*val = get_unaligned_be32(buf);
	return 0;
}

/*
 * The BU24619 Cortex-M0+ briefly NACKs I2C (-ENXIO) while processing mode
 * transitions such as 0x6020 = 0x01; keep polling across transient -ENXIO
 * until the expected register value latches or the timeout expires.
 */
static int bu24619_poll_u8(struct i2c_client *client, u16 reg, u8 expected,
			   unsigned int timeout_ms)
{
	int ret, rret = 0;
	u8 val = 0;

	ret = read_poll_timeout(bu24619_read_u8, rret,
				(!rret && val == expected) ||
				(rret && rret != -ENXIO),
				BU24619_POLL_INTERVAL_US,
				timeout_ms * USEC_PER_MSEC, false,
				client, reg, &val);
	if (rret && rret != -ENXIO)
		return rret;
	if (ret) {
		dev_err(&client->dev,
			"poll reg 0x%04x == 0x%02x timed out (last=%d val=0x%02x)\n",
			reg, expected, rret, val);
		return rret ? rret : ret;
	}
	return 0;
}

static int bu24619_poll_u32(struct i2c_client *client, u16 reg, u32 expected,
			    unsigned int timeout_ms)
{
	int ret, rret = 0;
	u32 val = 0;

	ret = read_poll_timeout(bu24619_read_u32, rret,
				(!rret && val == expected) ||
				(rret && rret != -ENXIO),
				BU24619_POLL_INTERVAL_US,
				timeout_ms * USEC_PER_MSEC, false,
				client, reg, &val);
	if (rret && rret != -ENXIO)
		return rret;
	if (ret) {
		dev_err(&client->dev,
			"poll reg 0x%04x == 0x%08x timed out (last=%d val=0x%08x)\n",
			reg, expected, rret, val);
		return rret ? rret : ret;
	}
	return 0;
}

static int bu24619_write_sram(struct i2c_client *client, u16 base_addr,
			      const u8 *data, size_t size)
{
	u8 buf[2 + BU24619_FW_CHUNK_SIZE];
	size_t off;
	int ret;

	for (off = 0; off < size; off += BU24619_FW_CHUNK_SIZE) {
		size_t chunk = min_t(size_t, BU24619_FW_CHUNK_SIZE, size - off);
		u16 addr = base_addr + off;

		buf[0] = addr >> 8;
		buf[1] = addr & 0xff;
		memcpy(&buf[2], data + off, chunk);

		ret = i2c_master_send(client, buf, 2 + chunk);
		if (ret < 0)
			return ret;
		if (ret != 2 + chunk)
			return -EIO;
	}

	return 0;
}

static const struct bu24619_vendor_info *bu24619_find_vendor(u8 vendor_id)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(bu24619_vendors); i++) {
		if (bu24619_vendors[i].vendor_id == vendor_id)
			return &bu24619_vendors[i];
	}
	return NULL;
}

static void bu24619_parse_sunny_cal(struct bu24619 *ois, const u8 *cal)
{
	unsigned int i;

	for (i = 0; i < BU24619_CAL_MAIN_WORDS; i++)
		ois->cal_main[i] = get_unaligned_be16(cal + i * 2);

	ois->has_cal_ext =
		get_unaligned_be16(cal + BU24619_SUNNY_EXT_FLAG_OFF) == 0;
	if (ois->has_cal_ext) {
		for (i = 0; i < BU24619_CAL_EXT_WORDS; i++)
			ois->cal_ext[i] = get_unaligned_be16(cal +
							     BU24619_SUNNY_EXT_OFF +
							     i * 2);
	}
}

static void bu24619_parse_ofilm_cal(struct bu24619 *ois, const u8 *cal)
{
	unsigned int i, dst = 0;

	for (i = 0; i < BU24619_OFILM_MAIN1_WORDS; i++)
		ois->cal_main[dst++] = get_unaligned_be16(cal + i * 2);

	ois->cal_main[dst++] = get_unaligned_be16(cal + BU24619_OFILM_MAIN2_OFF);

	for (i = 0; i < BU24619_OFILM_MAIN3_WORDS; i++)
		ois->cal_main[dst++] = get_unaligned_be16(cal +
							  BU24619_OFILM_MAIN3_OFF +
							  i * 2);

	ois->has_cal_ext = memchr_inv(cal + BU24619_OFILM_EXT_OFF, 0xff,
				      BU24619_CAL_EXT_WORDS * 2) != NULL;
	if (ois->has_cal_ext) {
		for (i = 0; i < BU24619_CAL_EXT_WORDS; i++)
			ois->cal_ext[i] = get_unaligned_be16(cal +
							     BU24619_OFILM_EXT_OFF +
							     i * 2);
	}
}

static int bu24619_load_vendor_cal(struct bu24619 *ois)
{
	const struct bu24619_vendor_info *vendor;
	struct nvmem_cell *cal_cell;
	size_t len;
	u8 *buf;

	if (ois->cal_loaded)
		return 0;

	buf = nvmem_cell_read(ois->vendor_cell, &len);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	if (len < 2) {
		kfree(buf);
		dev_err(ois->dev, "vendor-id nvmem cell too short (%zu)\n", len);
		return -EINVAL;
	}

	if (buf[0] != BU24619_EEPROM_VALID_FLAG) {
		dev_err(ois->dev,
			"invalid EEPROM module header (0x%02x 0x%02x)\n",
			buf[0], buf[1]);
		kfree(buf);
		return -ENODEV;
	}

	vendor = bu24619_find_vendor(buf[1]);
	if (!vendor) {
		dev_err(ois->dev,
			"unsupported telephoto module vendor 0x%02x\n", buf[1]);
		kfree(buf);
		return -ENODEV;
	}
	kfree(buf);

	cal_cell = vendor->vendor_id == BU24619_VENDOR_SUNNY ?
		   ois->cal_sunny_cell : ois->cal_ofilm_cell;

	buf = nvmem_cell_read(cal_cell, &len);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	if (len != vendor->cal_len) {
		dev_err(ois->dev,
			"unexpected %s calibration cell size %zu (expected %zu)\n",
			vendor->name, len, vendor->cal_len);
		kfree(buf);
		return -EINVAL;
	}

	if (vendor->vendor_id == BU24619_VENDOR_SUNNY)
		bu24619_parse_sunny_cal(ois, buf);
	else
		bu24619_parse_ofilm_cal(ois, buf);

	kfree(buf);

	ois->vendor = vendor;
	ois->cal_loaded = true;
	dev_info(ois->dev, "detected %s module (ext cal %s)\n",
		 vendor->name, ois->has_cal_ext ? "present" : "absent");
	return 0;
}

static int bu24619_power_on(struct bu24619 *ois)
{
	int ret;

	ret = regulator_enable(ois->vdd);
	if (ret)
		return ret;
	fsleep(10000);

	ret = regulator_enable(ois->vddio);
	if (ret)
		goto err_vdd;
	fsleep(1000);

	ret = regulator_enable(ois->vddm);
	if (ret)
		goto err_vddio;
	fsleep(1000);

	if (ois->vdda) {
		ret = regulator_enable(ois->vdda);
		if (ret)
			goto err_vddm;
		fsleep(1000);
	}

	if (ois->vddd) {
		ret = regulator_enable(ois->vddd);
		if (ret)
			goto err_vdda;
		fsleep(2000);
	}

	ois->powered = true;
	return 0;

err_vdda:
	if (ois->vdda)
		regulator_disable(ois->vdda);
err_vddm:
	regulator_disable(ois->vddm);
err_vddio:
	regulator_disable(ois->vddio);
err_vdd:
	regulator_disable(ois->vdd);
	return ret;
}

static void bu24619_power_off(struct bu24619 *ois)
{
	if (!ois->powered)
		return;

	if (ois->vddd)
		regulator_disable(ois->vddd);
	if (ois->vdda)
		regulator_disable(ois->vdda);
	regulator_disable(ois->vddm);
	regulator_disable(ois->vddio);
	regulator_disable(ois->vdd);
	ois->powered = false;
	ois->dsp_running = false;
	ois->spi_claimed = false;
	ois->ois_active = false;
}

static int bu24619_apply_calibration(struct bu24619 *ois)
{
	struct i2c_client *client = ois->client;
	unsigned int i;
	int ret;

	for (i = 0; i < BU24619_CAL_MAIN_WORDS; i++) {
		ret = bu24619_write_u16(client, BU24619_CAL_MAIN_ADDR + i * 2,
					ois->cal_main[i]);
		if (ret)
			return ret;
	}

	if (ois->has_cal_ext) {
		for (i = 0; i < BU24619_CAL_EXT_WORDS; i++) {
			ret = bu24619_write_u16(client,
						BU24619_CAL_EXT_ADDR + i * 2,
						ois->cal_ext[i]);
			if (ret)
				return ret;
		}
	}

	return 0;
}

static int bu24619_request_fw_files(struct bu24619 *ois,
				    const struct firmware *fws[ARRAY_SIZE(bu24619_fw_sections)])
{
	const struct bu24619_vendor_info *vendor = ois->vendor;
	u32 sw_checksum = 0;
	unsigned int i;
	size_t j;
	int ret;

	for (i = 0; i < ARRAY_SIZE(bu24619_fw_sections); i++) {
		char *path;

		path = kasprintf(GFP_KERNEL, "%s-%s.%s", ois->fw_prefix,
				 vendor->name, bu24619_fw_sections[i].ext);
		if (!path) {
			ret = -ENOMEM;
			goto err_release;
		}

		ret = request_firmware(&fws[i], path, ois->dev);
		kfree(path);
		if (ret)
			goto err_release;

		if (!fws[i]->size ||
		    fws[i]->size > U16_MAX - bu24619_fw_sections[i].base_addr) {
			dev_err(ois->dev,
				"invalid firmware section %s size %zu\n",
				bu24619_fw_sections[i].ext, fws[i]->size);
			ret = -EINVAL;
			goto err_release;
		}

		for (j = 0; j < fws[i]->size; j++)
			sw_checksum += fws[i]->data[j];
	}

	if (sw_checksum != vendor->fw_checksum) {
		dev_err(ois->dev,
			"%s firmware checksum mismatch: 0x%08x != 0x%08x\n",
			vendor->name, sw_checksum, vendor->fw_checksum);
		ret = -EINVAL;
		goto err_release;
	}

	return 0;

err_release:
	for (i = 0; i < ARRAY_SIZE(bu24619_fw_sections); i++) {
		release_firmware(fws[i]);
		fws[i] = NULL;
	}
	return ret;
}

static int bu24619_upload_and_boot(struct bu24619 *ois,
				   const struct firmware *fws[ARRAY_SIZE(bu24619_fw_sections)])
{
	const struct bu24619_vendor_info *vendor = ois->vendor;
	struct i2c_client *client = ois->client;
	unsigned int i;
	int ret;

	/* Step 1: Pre-FW download unlock sequence */
	ret = bu24619_write_u8(client, BU24619_REG_RESET, 0x00);
	if (ret)
		return ret;
	usleep_range(100, 150);

	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_DL_READY, 100);
	if (ret)
		return ret;

	ret = bu24619_write_u8(client, BU24619_REG_DL_CLK, 0x04);
	if (ret)
		return ret;
	usleep_range(100, 150);

	ret = bu24619_write_u8(client, BU24619_REG_DL_KEY1, 0xaa);
	if (ret)
		return ret;
	usleep_range(100, 150);

	ret = bu24619_write_u8(client, BU24619_REG_DL_KEY2, 0x2a);
	if (ret)
		return ret;
	usleep_range(100, 150);

	ret = bu24619_write_u8(client, BU24619_REG_DL_START, 0x00);
	if (ret)
		return ret;
	usleep_range(200, 300);

	/* Step 2: Upload 4 volatile SRAM sections in 8-byte CCI chunks */
	for (i = 0; i < ARRAY_SIZE(bu24619_fw_sections); i++) {
		ret = bu24619_write_sram(client,
					 bu24619_fw_sections[i].base_addr,
					 fws[i]->data, fws[i]->size);
		if (ret)
			goto err_servo_off;
	}

	ret = bu24619_poll_u32(client, BU24619_REG_CHECKSUM,
			       vendor->fw_checksum, 10);
	if (ret) {
		dev_err(ois->dev, "SRAM checksum check failed, aborting\n");
		goto err_servo_off;
	}

	/* Step 3: Start DSP and verify running firmware version */
	ret = bu24619_write_u8(client, BU24619_REG_DSP_START, 0x00);
	if (ret)
		goto err_servo_off;
	usleep_range(1000, 1500);

	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		goto err_servo_off;

	ret = bu24619_poll_u32(client, BU24619_REG_FW_VER,
			       vendor->fw_version, 10);
	if (ret) {
		dev_err(ois->dev, "firmware version check failed, aborting\n");
		goto err_servo_off;
	}

	/* Post-FW DSP configuration */
	ret = bu24619_write_u8(client, BU24619_REG_MODE,
			       BU24619_MODE_CENTERING);
	if (ret)
		goto err_servo_off;
	ois->dsp_running = true;

	ret = bu24619_poll_u8(client, BU24619_REG_MODE,
			      BU24619_MODE_CENTERING, 100);
	if (ret)
		return ret;
	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		return ret;

	ret = bu24619_write_u8(client, BU24619_REG_POLARITY,
			       vendor->polarity_cfg);
	if (ret)
		return ret;
	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		return ret;

	ret = bu24619_write_u8(client, BU24619_REG_SERVO_CFG, 0x6b);
	if (ret)
		return ret;
	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		return ret;

	ret = bu24619_write_u8(client, BU24619_REG_DAMPING, 0x38);
	if (ret)
		return ret;
	usleep_range(100, 150);
	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		return ret;

	ret = bu24619_write_u8(client, BU24619_REG_DRIVE_CFG, 0x9f);
	if (ret)
		return ret;
	usleep_range(100, 150);
	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		return ret;

	ret = bu24619_write_u8(client, BU24619_REG_CAL_ENABLE, 0x01);
	if (ret)
		return ret;
	usleep_range(100, 150);
	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		return ret;

	/* Step 4: Apply read-only EEPROM factory calibration */
	ret = bu24619_apply_calibration(ois);
	if (ret)
		return ret;

	/* Default safe state: keep OIS gyro SPI in Hi-Z and hold CenteringOn */
	ret = bu24619_write_u8(client, BU24619_REG_SPI_MODE,
			       BU24619_SPI_SLAVE_HIZ);
	if (ret)
		return ret;
	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		return ret;

	ret = bu24619_write_u8(client, BU24619_REG_MODE,
			       BU24619_MODE_CENTERING);
	if (ret)
		return ret;
	ret = bu24619_poll_u8(client, BU24619_REG_MODE,
			      BU24619_MODE_CENTERING, 100);
	if (ret)
		return ret;

	ret = bu24619_write_u16(client, BU24619_REG_CENTER_GAIN,
				BU24619_CENTER_GAIN_FULL);
	if (ret)
		return ret;
	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		return ret;

	ois->ois_active = false;
	return 0;

err_servo_off:
	bu24619_write_u8(client, BU24619_REG_MODE, BU24619_MODE_OFF);
	return ret;
}

/*
 * Mandatory soft-landing park (stock releaseCenterOff): center the lens,
 * release the OIS gyro AUX-SPI bus to passive Hi-Z, ramp centering gain down
 * over 80 ms (8 steps of 10 ms), then de-energize the voice coils.
 */
static void bu24619_release_center_off(struct bu24619 *ois)
{
	struct i2c_client *client = ois->client;
	unsigned int i;
	int ret;

	if (!ois->dsp_running)
		return;

	ret = bu24619_write_u8(client, BU24619_REG_MODE,
			       BU24619_MODE_CENTERING);
	if (!ret)
		ret = bu24619_poll_u8(client, BU24619_REG_MODE,
				      BU24619_MODE_CENTERING, 10);
	if (ret)
		dev_warn(ois->dev, "soft-park centering step failed: %d\n", ret);

	if (ois->spi_claimed) {
		ret = bu24619_write_u8(client, BU24619_REG_SPI_MODE,
				       BU24619_SPI_CONFIG);
		if (!ret)
			ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
					      BU24619_STATUS_READY, 100);
		if (ret)
			dev_warn(ois->dev,
				 "soft-park SPI config step failed: %d\n", ret);
	}

	ret = bu24619_write_u8(client, BU24619_REG_SPI_MODE,
			       BU24619_SPI_SLAVE_HIZ);
	if (!ret)
		ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
				      BU24619_STATUS_READY, 100);
	if (ret)
		dev_warn(ois->dev, "soft-park SPI Hi-Z release failed: %d\n", ret);
	ois->spi_claimed = false;

	for (i = 0; i < ARRAY_SIZE(bu24619_park_ramp); i++) {
		ret = bu24619_write_u16(client, BU24619_REG_CENTER_GAIN,
					bu24619_park_ramp[i]);
		if (ret)
			dev_warn(ois->dev,
				 "soft-park ramp step %u failed: %d\n", i, ret);
		fsleep(BU24619_PARK_STEP_US);
	}

	ret = bu24619_write_u8(client, BU24619_REG_MODE, BU24619_MODE_OFF);
	if (!ret)
		ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
				      BU24619_STATUS_READY, 20);
	if (ret)
		dev_warn(ois->dev, "soft-park servo off failed: %d\n", ret);

	ois->ois_active = false;
	ois->dsp_running = false;
}

static int bu24619_disable_ois_locked(struct bu24619 *ois)
{
	struct i2c_client *client = ois->client;
	int ret;

	/* DisableOIS: return to CenteringOn */
	ret = bu24619_write_u8(client, BU24619_REG_MODE,
			       BU24619_MODE_CENTERING);
	if (ret)
		goto release_spi;
	ret = bu24619_poll_u8(client, BU24619_REG_MODE,
			      BU24619_MODE_CENTERING, 100);
	if (ret)
		goto release_spi;
	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		goto release_spi;

	/* masterToSlave: release OIS gyro AUX-SPI bus to passive Hi-Z */
	ret = bu24619_write_u8(client, BU24619_REG_SPI_MODE,
			       BU24619_SPI_SLAVE_HIZ);
	if (ret)
		return ret;
	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		return ret;

	ois->spi_claimed = false;
	ois->ois_active = false;
	return 0;

release_spi:
	bu24619_write_u8(client, BU24619_REG_SPI_MODE, BU24619_SPI_SLAVE_HIZ);
	ois->spi_claimed = false;
	ois->ois_active = false;
	return ret;
}

static int bu24619_enable_ois_locked(struct bu24619 *ois)
{
	struct i2c_client *client = ois->client;
	unsigned int i;
	int ret;

	if (ois->ois_active)
		return 0;

	/* gyroMaster: claim OIS gyro AUX-SPI and configure STMicro gyro */
	ois->spi_claimed = true;
	ret = bu24619_write_u8(client, BU24619_REG_SPI_MODE,
			       BU24619_SPI_CONFIG);
	if (ret)
		return ret;
	usleep_range(100, 150);

	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		goto err_release_spi;

	for (i = 0; i < ARRAY_SIZE(bu24619_gyro_spi_init); i++) {
		ret = bu24619_write_u8(client, bu24619_gyro_spi_init[i].reg,
				       bu24619_gyro_spi_init[i].val);
		if (ret)
			goto err_release_spi;
		usleep_range(100, 150);
	}

	ret = bu24619_write_u8(client, BU24619_REG_SPI_MODE,
			       BU24619_SPI_MASTER);
	if (ret)
		goto err_release_spi;
	usleep_range(100, 150);

	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		goto err_release_spi;

	/* EnableOIS: engage autonomous closed-loop hardware gyro OIS */
	ret = bu24619_write_u16(client, BU24619_REG_OIS_GAIN,
				BU24619_OIS_GAIN_ACTIVE);
	if (ret)
		goto err_release_spi;

	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		goto err_release_spi;

	ret = bu24619_write_u8(client, BU24619_REG_MODE, BU24619_MODE_OIS);
	if (ret)
		goto err_release_spi;

	ret = bu24619_poll_u8(client, BU24619_REG_STATUS,
			      BU24619_STATUS_READY, 100);
	if (ret)
		goto err_release_spi;

	ois->ois_active = true;
	return 0;

err_release_spi:
	bu24619_disable_ois_locked(ois);
	return ret;
}

static int bu24619_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct bu24619 *ois = to_bu24619(sd);
	const struct firmware *fws[ARRAY_SIZE(bu24619_fw_sections)] = { };
	unsigned int i;
	int ret;

	mutex_lock(&ois->lock);
	if (ois->powered) {
		mutex_unlock(&ois->lock);
		return 0;
	}

	/*
	 * Identify the physical module vendor from read-only EEPROM and verify
	 * all 4 volatile SRAM firmware files before energizing the 3.1 V coils.
	 */
	ret = bu24619_load_vendor_cal(ois);
	if (ret)
		goto out_unlock;

	ret = bu24619_request_fw_files(ois, fws);
	if (ret)
		goto out_unlock;

	ret = bu24619_power_on(ois);
	if (ret)
		goto out_release_fw;

	ret = bu24619_upload_and_boot(ois, fws);
	if (ret) {
		bu24619_release_center_off(ois);
		bu24619_power_off(ois);
	}

out_release_fw:
	for (i = 0; i < ARRAY_SIZE(fws); i++)
		release_firmware(fws[i]);
out_unlock:
	mutex_unlock(&ois->lock);
	return ret;
}

static int bu24619_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct bu24619 *ois = to_bu24619(sd);

	mutex_lock(&ois->lock);
	if (ois->powered) {
		bu24619_release_center_off(ois);
		bu24619_power_off(ois);
	}
	mutex_unlock(&ois->lock);
	return 0;
}

static int bu24619_get_volatile_ctrl(struct v4l2_ctrl *ctrl)
{
	struct bu24619 *ois = container_of(ctrl->handler, struct bu24619, ctrls);

	if (ctrl->id != V4L2_CID_IMAGE_STABILIZATION)
		return -EINVAL;

	mutex_lock(&ois->lock);
	ctrl->val = ois->ois_active ? 1 : 0;
	mutex_unlock(&ois->lock);
	return 0;
}

static int bu24619_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct bu24619 *ois = container_of(ctrl->handler, struct bu24619, ctrls);
	int ret;

	if (ctrl->id != V4L2_CID_IMAGE_STABILIZATION)
		return -EINVAL;

	ret = pm_runtime_get_if_in_use(ois->dev);
	if (ret <= 0)
		return ret < 0 ? ret : 0;

	mutex_lock(&ois->lock);
	if (!ois->dsp_running)
		ret = -EIO;
	else if (ctrl->val)
		ret = bu24619_enable_ois_locked(ois);
	else
		ret = bu24619_disable_ois_locked(ois);
	mutex_unlock(&ois->lock);

	pm_runtime_put(ois->dev);
	return ret;
}

static const struct v4l2_ctrl_ops bu24619_ctrl_ops = {
	.g_volatile_ctrl = bu24619_get_volatile_ctrl,
	.s_ctrl = bu24619_set_ctrl,
};

static int bu24619_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int bu24619_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	/*
	 * Suspend synchronously on last close so SPI Hi-Z release and the
	 * 80 ms soft-landing park finish before close() returns to userspace.
	 */
	pm_runtime_put_sync(sd->dev);
	return 0;
}

static const struct v4l2_subdev_internal_ops bu24619_internal_ops = {
	.open = bu24619_open,
	.close = bu24619_close,
};

static const struct v4l2_subdev_ops bu24619_subdev_ops = { };

static int bu24619_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct bu24619 *ois;
	int ret;

	ois = devm_kzalloc(dev, sizeof(*ois), GFP_KERNEL);
	if (!ois)
		return -ENOMEM;

	ois->dev = dev;
	ois->client = client;

	ret = devm_mutex_init(dev, &ois->lock);
	if (ret)
		return ret;

	ois->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ois->vdd))
		return dev_err_probe(dev, PTR_ERR(ois->vdd),
				     "failed to get vdd supply\n");

	ois->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ois->vddio))
		return dev_err_probe(dev, PTR_ERR(ois->vddio),
				     "failed to get vddio supply\n");

	ois->vddm = devm_regulator_get(dev, "vddm");
	if (IS_ERR(ois->vddm))
		return dev_err_probe(dev, PTR_ERR(ois->vddm),
				     "failed to get vddm supply\n");

	ois->vdda = devm_regulator_get_optional(dev, "vdda");
	if (IS_ERR(ois->vdda)) {
		if (PTR_ERR(ois->vdda) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(ois->vdda),
					     "failed to get vdda supply\n");
		ois->vdda = NULL;
	}

	ois->vddd = devm_regulator_get_optional(dev, "vddd");
	if (IS_ERR(ois->vddd)) {
		if (PTR_ERR(ois->vddd) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(ois->vddd),
					     "failed to get vddd supply\n");
		ois->vddd = NULL;
	}

	ret = device_property_read_string(dev, "firmware-name",
					  &ois->fw_prefix);
	if (ret)
		return dev_err_probe(dev, ret,
				     "missing firmware-name property\n");

	ois->vendor_cell = devm_nvmem_cell_get(dev, "vendor-id");
	if (IS_ERR(ois->vendor_cell))
		return dev_err_probe(dev, PTR_ERR(ois->vendor_cell),
				     "failed to get vendor-id nvmem cell\n");

	ois->cal_sunny_cell = devm_nvmem_cell_get(dev, "cal-sunny");
	if (IS_ERR(ois->cal_sunny_cell))
		return dev_err_probe(dev, PTR_ERR(ois->cal_sunny_cell),
				     "failed to get cal-sunny nvmem cell\n");

	ois->cal_ofilm_cell = devm_nvmem_cell_get(dev, "cal-ofilm");
	if (IS_ERR(ois->cal_ofilm_cell))
		return dev_err_probe(dev, PTR_ERR(ois->cal_ofilm_cell),
				     "failed to get cal-ofilm nvmem cell\n");

	v4l2_i2c_subdev_init(&ois->sd, client, &bu24619_subdev_ops);
	ois->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ois->sd.internal_ops = &bu24619_internal_ops;

	v4l2_ctrl_handler_init(&ois->ctrls, 1);
	ois->stabilization = v4l2_ctrl_new_std(&ois->ctrls, &bu24619_ctrl_ops,
					       V4L2_CID_IMAGE_STABILIZATION,
					       0, 1, 1, 0);
	if (ois->ctrls.error) {
		ret = ois->ctrls.error;
		goto err_free_ctrls;
	}
	ois->stabilization->flags |= V4L2_CTRL_FLAG_EXECUTE_ON_WRITE |
				     V4L2_CTRL_FLAG_VOLATILE;
	ois->sd.ctrl_handler = &ois->ctrls;

	ois->sd.entity.function = MEDIA_ENT_F_LENS;
	ret = media_entity_pads_init(&ois->sd.entity, 0, NULL);
	if (ret)
		goto err_free_ctrls;

	/* Stay powered off at probe until a consumer opens the subdev. */
	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&ois->sd);
	if (ret)
		goto err_pm_disable;

	return 0;

err_pm_disable:
	pm_runtime_disable(dev);
	media_entity_cleanup(&ois->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(&ois->ctrls);
	return ret;
}

static void bu24619_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct bu24619 *ois = to_bu24619(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		bu24619_runtime_suspend(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ois->ctrls);
}

static void bu24619_shutdown(struct i2c_client *client)
{
	if (!pm_runtime_status_suspended(&client->dev))
		bu24619_runtime_suspend(&client->dev);
}

static const struct of_device_id bu24619_of_match[] = {
	{ .compatible = "rohm,bu24619" },
	{ }
};
MODULE_DEVICE_TABLE(of, bu24619_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(bu24619_pm_ops, bu24619_runtime_suspend,
				 bu24619_runtime_resume, NULL);

static struct i2c_driver bu24619_driver = {
	.driver = {
		.name = "bu24619",
		.of_match_table = bu24619_of_match,
		.pm = pm_ptr(&bu24619_pm_ops),
	},
	.probe = bu24619_probe,
	.remove = bu24619_remove,
	.shutdown = bu24619_shutdown,
};
module_i2c_driver(bu24619_driver);

MODULE_DESCRIPTION("ROHM BU24619 optical image stabilization driver");
MODULE_LICENSE("GPL");
