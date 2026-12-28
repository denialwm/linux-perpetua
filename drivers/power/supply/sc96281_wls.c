// SPDX-License-Identifier: GPL-2.0-only
/*
 * Southchip SC96281 reverse wireless charger (TX) driver.
 *
 * Exposes /dev/sc96281_wls for runtime TX control and status inspection:
 * writing "1" requests reverse wireless charging (TX), writing "0" requests a
 * clean shutdown, and reading returns a one-line key=value snapshot.
 *
 * MTP and firmware download registers are permanently blocked in
 * sc96281_is_forbidden_write(); only the four safe TX command words may be
 * written to MODE_CMD (0x0100).
 */
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/power/sc8541.h>
#include <linux/power/xiaomi_mca_chg.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define WLS_REG_CHIP_ID			0x0000
#define WLS_REG_FW_VERSION		0x0004
#define WLS_REG_MODE_CMD		0x0100
#define WLS_REG_INT_STATUS		0x0108
#define WLS_REG_INT_CLEAR		0x010c
#define WLS_REG_VOUT			0x0160
#define WLS_REG_IOUT			0x0164
#define WLS_REG_VRECT			0x0168
#define WLS_REG_TDIE			0x0178
#define WLS_REG_ERR_CODE		0x0191
#define WLS_REG_SELF_CHECK		0x01cf

#define WLS_CMD_ENTER_TX		0x00080000U
#define WLS_CMD_EXIT_TX			0x00040000U
#define WLS_CMD_TX_FOD_EN		0x01000000U
#define WLS_CMD_TX_FOD_DIS		0x02000000U

#define WLS_INT_EPT_PKT			BIT(9)
#define WLS_INT_GET_RX			BIT(14)
#define WLS_INT_EPT			BIT(15)
#define WLS_INT_FOD			BIT(17)
#define WLS_INT_GET_TX			BIT(18)
#define WLS_INT_CEP_TIMEOUT		BIT(19)
#define WLS_INT_PING			BIT(21)
#define WLS_INT_ERR_CODE		BIT(25)

#define WLS_POLL_INTERVAL_MS		250U
#define WLS_SAFETY_POLL_TICKS		4U
#define WLS_TELEMETRY_LOG_TICKS		4U
#define WLS_PING_TIMEOUT_MS		20000U
#define WLS_TRANSFER_TIMEOUT_MS		25000U
#define WLS_MOVE_TIMEOUT_MS		5000U

#define WLS_SOC_MIN_PCT			20
#define WLS_CELL_TEMP_MIN		(-100)
#define WLS_CELL_TEMP_START_MAX		420
#define WLS_CELL_TEMP_RUN_MAX		450
#define WLS_TDIE_MAX_RAW		750U

#define WLS_BOOST_INIT_MV		5000U
#define WLS_BOOST_RAMP_START_MV		5500U
#define WLS_BOOST_STEP_MV		500U
#define WLS_BOOST_MAX_MV		9000U
#define WLS_BOOST_OFF_MV		5200U
#define WLS_BOOST_RAMP_STEP_MS		20U
#define WLS_BOOST_OFF_RETRIES		5U
#define WLS_BOOST_OFF_SETTLE_MS		50U
#define WLS_OVPGATE_SETTLE_MS		100U
#define WLS_SELF_CHECK_DELAY_MS		20U
#define WLS_SELF_CHECK_VALUE		0x55
#define WLS_SELF_CHECK_ATTEMPTS		3U
#define WLS_OVPGATE_ATTEMPTS		10U

enum sc96281_phase {
	SC96281_PHASE_OFF,
	SC96281_PHASE_WAIT_PING,
	SC96281_PHASE_TRANSFER,
};

struct sc96281_data {
	struct kref refcount;
	struct i2c_client *client;
	struct miscdevice miscdev;
	struct delayed_work work;
	/* Serializes TX state, work loop, and miscdev I/O. */
	struct mutex lock;

	struct i2c_client *ovpgate_client;
	bool suspended;
	bool stopped;
	bool started;
	bool req_enable;
	bool active;
	bool boost_fault_latched;
	enum sc96281_phase phase;
	u32 ticks;
	bool has_deadline;
	unsigned long deadline_jiffies;
	const char *deadline_reason;
	const char *last_reason;
	u8 err_code;
	u16 vout_mv;
	u16 vrect_mv;
	u16 iout_raw;
	u16 tdie_raw;
};

static void sc96281_data_release(struct kref *kref)
{
	struct sc96281_data *data = container_of(kref, struct sc96281_data,
						 refcount);

	if (data->ovpgate_client)
		put_device(&data->ovpgate_client->dev);
	kfree(data);
}

static const char *sc96281_phase_name(enum sc96281_phase phase)
{
	switch (phase) {
	case SC96281_PHASE_WAIT_PING:
		return "wait_ping";
	case SC96281_PHASE_TRANSFER:
		return "transfer";
	default:
		return "off";
	}
}

static int sc96281_i2c_write(struct i2c_client *client, u16 addr,
			     const u8 *payload, u16 len)
{
	struct i2c_msg msg = {
		.addr = addr,
		.flags = 0,
		.len = len,
		.buf = (u8 *)payload,
	};
	int ret;

	if (!client->adapter)
		return -ENODEV;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret == 1)
		return 0;
	return ret < 0 ? ret : -EIO;
}

static int sc96281_i2c_read_reg(struct i2c_client *client, u16 addr,
				u16 reg, u8 *out, u16 len)
{
	u8 regbuf[2] = { (u8)(reg >> 8), (u8)(reg & 0xff) };
	struct i2c_msg msgs[2] = {
		{
			.addr = addr,
			.flags = 0,
			.len = 2,
			.buf = regbuf,
		},
		{
			.addr = addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = out,
		},
	};
	int ret;

	if (!client->adapter)
		return -ENODEV;

	ret = i2c_transfer(client->adapter, msgs, 2);
	if (ret == 2)
		return 0;
	return ret < 0 ? ret : -EIO;
}

/* Reject any access touching MTP, firmware buffer, or unsafe MODE_CMD bits. */
static bool sc96281_is_forbidden_write(u16 reg, const u8 *data, size_t len)
{
	u32 cmd;

	if (reg >= 0xff00)
		return true;

	switch (reg) {
	case 0x7004:
	case 0x7008:
	case 0x03c0:
	case 0x0004:
	case 0x0008:
		return true;
	case WLS_REG_MODE_CMD:
		if (len != 4)
			return true;
		cmd = get_unaligned_le32(data);
		if (cmd & BIT(31))
			return true;
		return cmd != WLS_CMD_ENTER_TX && cmd != WLS_CMD_EXIT_TX &&
		       cmd != WLS_CMD_TX_FOD_EN && cmd != WLS_CMD_TX_FOD_DIS;
	default:
		return false;
	}
}

static int sc96281_write_reg(struct i2c_client *client, u16 reg,
			     const u8 *data, size_t len)
{
	u16 aligned = reg & ~3U;
	size_t off = reg & 3U;
	u8 word[4];
	u8 buf[6];
	int ret;

	if (!len || off + len > 4)
		return -EINVAL;

	if (sc96281_is_forbidden_write(reg, data, len) ||
	    (aligned != reg && sc96281_is_forbidden_write(aligned, data, len))) {
		dev_err(&client->dev,
			"SC96281: refusing write to protected MTP/firmware reg 0x%04x (len %zu)\n",
			reg, len);
		return -EPERM;
	}

	if (off == 0 && len == 4) {
		memcpy(word, data, 4);
	} else {
		ret = sc96281_i2c_read_reg(client, client->addr, aligned,
					   word, sizeof(word));
		if (ret)
			return ret;
		memcpy(word + off, data, len);
		if (sc96281_is_forbidden_write(aligned, word, sizeof(word)))
			return -EPERM;
	}

	buf[0] = (u8)(aligned >> 8);
	buf[1] = (u8)(aligned & 0xff);
	memcpy(buf + 2, word, 4);
	return sc96281_i2c_write(client, client->addr, buf, sizeof(buf));
}

static int sc96281_read_reg(struct i2c_client *client, u16 reg,
			    u8 *out, size_t len)
{
	u16 aligned = reg & ~3U;
	size_t off = reg & 3U;
	u8 word[4];
	int ret;

	if (!len || off + len > 4)
		return -EINVAL;

	ret = sc96281_i2c_read_reg(client, client->addr, aligned,
				   word, sizeof(word));
	if (ret)
		return ret;

	memcpy(out, word + off, len);
	return 0;
}

static int sc96281_read_u32(struct i2c_client *client, u16 reg, u32 *val)
{
	u8 buf[4];
	int ret;

	ret = sc96281_read_reg(client, reg, buf, sizeof(buf));
	if (ret)
		return ret;
	*val = get_unaligned_le32(buf);
	return 0;
}

static int sc96281_read_u16(struct i2c_client *client, u16 reg, u16 *val)
{
	u8 buf[2];
	int ret;

	ret = sc96281_read_reg(client, reg, buf, sizeof(buf));
	if (ret)
		return ret;
	*val = get_unaligned_le16(buf);
	return 0;
}

static int sc96281_read_u8(struct i2c_client *client, u16 reg, u8 *val)
{
	return sc96281_read_reg(client, reg, val, 1);
}

static int sc96281_write_u32(struct i2c_client *client, u16 reg, u32 val)
{
	u8 buf[4];

	put_unaligned_le32(val, buf);
	return sc96281_write_reg(client, reg, buf, sizeof(buf));
}

static int sc96281_write_u8(struct i2c_client *client, u16 reg, u8 val)
{
	return sc96281_write_reg(client, reg, &val, 1);
}

static int sc96281_set_ovpgate(struct sc96281_data *data, bool enable)
{
	struct device *dev = &data->client->dev;
	unsigned int attempt;
	int ret = -ENODEV;

	for (attempt = 1; attempt <= WLS_OVPGATE_ATTEMPTS; attempt++) {
		ret = sc8541_ext_set_ovpgate(data->ovpgate_client, enable);
		if (!ret) {
			dev_dbg(dev, "SC8541 at 0x%02x: OVP gate %s (attempt %u)\n",
				data->ovpgate_client->addr,
				enable ? "opened" : "closed", attempt);
			return 0;
		}
		if (ret == -EBUSY || ret == -ENODEV || ret == -ESHUTDOWN)
			break;
		usleep_range(10000, 12000);
	}

	dev_err(dev, "SC8541 at 0x%02x: OVP gate %s failed: %d\n",
		data->ovpgate_client->addr, enable ? "open" : "close", ret);
	return ret;
}

static int sc96281_full_shutdown(struct sc96281_data *data,
				 const char *reason)
{
	struct i2c_client *client = data->client;
	struct device *dev = &client->dev;
	bool boost_off_confirmed = false;
	unsigned int attempt;
	int ret;

	dev_dbg(dev, "SC96281: running TX shutdown sequence (%s)\n", reason);

	ret = sc96281_write_u32(client, WLS_REG_MODE_CMD, WLS_CMD_EXIT_TX);
	if (ret)
		dev_warn(dev, "SC96281: exit TX mode failed: %d\n", ret);
	else
		dev_dbg(dev, "SC96281: exit TX mode success\n");

	ret = xiaomi_mca_set_rev_boost_mv(WLS_BOOST_OFF_MV);
	if (ret)
		dev_warn(dev, "SC96281: reverse boost 5200 mV failed: %d\n",
			 ret);

	for (attempt = 1; attempt <= WLS_BOOST_OFF_RETRIES; attempt++) {
		bool boost_on = true;

		ret = xiaomi_mca_set_rev_boost_enable(false);
		if (ret)
			dev_warn(dev,
				 "SC96281: reverse boost disable failed (attempt %u/%u): %d\n",
				 attempt, WLS_BOOST_OFF_RETRIES, ret);
		msleep(WLS_BOOST_OFF_SETTLE_MS);
		ret = xiaomi_mca_get_rev_boost_enable(&boost_on);
		if (!ret && !boost_on) {
			boost_off_confirmed = true;
			break;
		}
		dev_warn(dev,
			 "SC96281: reverse boost off not confirmed (attempt %u/%u): ret=%d on=%d\n",
			 attempt, WLS_BOOST_OFF_RETRIES, ret, boost_on);
	}

	if (!boost_off_confirmed) {
		data->boost_fault_latched = true;
		dev_crit(dev,
			 "SC96281: FAILED to confirm 9V reverse boost off after %u retries; keeping SC8541 OVP gate isolated\n",
			 WLS_BOOST_OFF_RETRIES);
		return -EIO;
	}

	ret = sc96281_set_ovpgate(data, true);
	if (ret) {
		dev_warn(dev, "SC96281: SC8541 OVP gate restore failed: %d\n",
			 ret);
		return ret;
	}

	return 0;
}

static const char *sc96281_enable_hw(struct sc96281_data *data)
{
	struct i2c_client *client = data->client;
	struct device *dev = &client->dev;
	const char *reason;
	unsigned int attempt;
	bool ok = false;
	u32 mv;
	int ret;

	dev_dbg(dev,
		"SC96281: closing SC8541 OVP gate and starting reverse boost ramp\n");

	/* Stage 0: OVPGATE not yet touched; never touch boost on failure. */
	if (sc96281_set_ovpgate(data, false))
		return "SC8541 OVP gate close failed";
	msleep(WLS_OVPGATE_SETTLE_MS);

	/* Stage 1: OVPGATE isolated, boost not yet enabled; only restore OVPGATE. */
	if (xiaomi_mca_set_rev_boost_mv(WLS_BOOST_INIT_MV)) {
		reason = "reverse boost 5000 mV failed";
		goto out_restore_ovpgate;
	}

	/* Stage 2: boost enabled or ramping; full confirmed shutdown required. */
	if (xiaomi_mca_set_rev_boost_enable(true)) {
		reason = "reverse boost enable failed";
		goto out_full_shutdown;
	}

	for (mv = WLS_BOOST_RAMP_START_MV; mv <= WLS_BOOST_MAX_MV;
	     mv += WLS_BOOST_STEP_MV) {
		if (xiaomi_mca_set_rev_boost_mv(mv)) {
			reason = "reverse boost ramp failed";
			goto out_full_shutdown;
		}
		msleep(WLS_BOOST_RAMP_STEP_MS);
	}

	msleep(WLS_SELF_CHECK_DELAY_MS);
	for (attempt = 1; attempt <= WLS_SELF_CHECK_ATTEMPTS; attempt++) {
		u8 val = 0;

		ret = sc96281_write_u8(client, WLS_REG_SELF_CHECK,
				       WLS_SELF_CHECK_VALUE);
		if (ret) {
			dev_warn(dev,
				 "SC96281: i2c self-check write attempt %u failed: %d\n",
				 attempt, ret);
			msleep(WLS_SELF_CHECK_DELAY_MS);
			continue;
		}
		msleep(WLS_SELF_CHECK_DELAY_MS);
		ret = sc96281_read_u8(client, WLS_REG_SELF_CHECK, &val);
		if (!ret && val == WLS_SELF_CHECK_VALUE) {
			ok = true;
			break;
		}
		if (!ret)
			dev_warn(dev,
				 "SC96281: i2c self-check attempt %u read 0x%02x\n",
				 attempt, val);
		else
			dev_warn(dev,
				 "SC96281: i2c self-check attempt %u failed: %d\n",
				 attempt, ret);
	}
	if (!ok) {
		reason = "i2c self-check failed";
		goto out_full_shutdown;
	}

	if (sc96281_write_u32(client, WLS_REG_MODE_CMD, WLS_CMD_ENTER_TX)) {
		reason = "enter TX mode write failed";
		goto out_full_shutdown;
	}

	dev_dbg(dev, "SC96281: enter TX mode success\n");
	return NULL;

out_restore_ovpgate:
	dev_warn(dev, "SC96281: TX enable failed (%s); restoring OVP gate\n",
		 reason);
	sc96281_set_ovpgate(data, true);
	return reason;

out_full_shutdown:
	dev_warn(dev, "SC96281: TX enable failed (%s); shutting down boost\n",
		 reason);
	sc96281_full_shutdown(data, reason);
	return reason;
}

static void sc96281_set_deadline(struct sc96281_data *data, u32 timeout_ms,
				 const char *reason)
{
	data->has_deadline = true;
	data->deadline_jiffies = jiffies + msecs_to_jiffies(timeout_ms);
	data->deadline_reason = reason;
}

static const char *sc96281_start_tx(struct sc96281_data *data)
{
	struct device *dev = &data->client->dev;
	u32 vmin, vmax;
	int soc_max, t_min, t_max, usb_online;
	const char *reason;

	if (!data->req_enable)
		return "disabled";
	if (data->boost_fault_latched)
		return "reverse boost shutdown fault latched";
	usb_online = xiaomi_mca_is_usb_online();
	if (usb_online < 0)
		return "usb online status unavailable";
	if (usb_online > 0)
		return "usb online";
	if (xiamca_read_cells(&vmin, &vmax, &soc_max))
		return "battery SOC unavailable";
	if (soc_max < WLS_SOC_MIN_PCT)
		return "battery SOC < 20%";
	if (xiaomi_mca_read_cell_temp(&t_min, &t_max))
		return "battery temperature unavailable";
	if (t_min < WLS_CELL_TEMP_MIN)
		return "battery temperature < -10 C";
	if (t_max > WLS_CELL_TEMP_START_MAX)
		return "battery temperature > 42 C";

	dev_dbg(dev,
		"SC96281: enabling reverse wireless TX (soc=%d%%, temp=%d..%d 0.1C)\n",
		soc_max, t_min, t_max);

	reason = sc96281_enable_hw(data);
	if (reason)
		return data->boost_fault_latched ?
		       "reverse boost shutdown failed (OVPGATE isolated)" :
		       reason;

	data->active = true;
	data->phase = SC96281_PHASE_WAIT_PING;
	sc96281_set_deadline(data, WLS_PING_TIMEOUT_MS, "ping timeout");
	data->err_code = 0;
	data->vout_mv = 0;
	data->vrect_mv = 0;
	data->iout_raw = 0;
	data->tdie_raw = 0;
	data->last_reason = "";

	dev_dbg(dev,
		"SC96281: reverse wireless TX active (ping timeout %u ms)\n",
		WLS_PING_TIMEOUT_MS);
	return NULL;
}

static const char *sc96281_active_tick(struct sc96281_data *data)
{
	struct i2c_client *client = data->client;
	struct device *dev = &client->dev;
	u32 ints;
	u16 vout, iout, vrect, tdie;
	u8 err, prev_err;
	int usb_online;

	if (!data->req_enable)
		return "user disable";
	usb_online = xiaomi_mca_is_usb_online();
	if (usb_online < 0)
		return "usb online status unavailable";
	if (usb_online > 0)
		return "usb online";

	if (data->ticks % WLS_SAFETY_POLL_TICKS == 0) {
		u32 vmin, vmax;
		int soc_max, t_min, t_max;

		if (xiamca_read_cells(&vmin, &vmax, &soc_max))
			return "battery SOC unavailable";
		if (soc_max < WLS_SOC_MIN_PCT)
			return "battery SOC < 20%";
		if (xiaomi_mca_read_cell_temp(&t_min, &t_max))
			return "battery temperature unavailable";
		if (t_min < WLS_CELL_TEMP_MIN)
			return "battery temperature < -10 C";
		if (t_max > WLS_CELL_TEMP_RUN_MAX)
			return "battery temperature > 45 C";
	}

	if (sc96281_read_u32(client, WLS_REG_INT_STATUS, &ints))
		return "int status read failed";
	if (sc96281_write_u32(client, WLS_REG_INT_CLEAR, ints))
		return "int clear write failed";

	if (ints & WLS_INT_FOD) {
		dev_warn(dev, "SC96281: RTX_INT_FOD: foreign object detected\n");
		return "FOD";
	}
	if (ints & WLS_INT_GET_TX) {
		dev_dbg(dev, "SC96281: RTX_INT_GET_TX\n");
		return "GET_TX";
	}
	if ((ints & WLS_INT_GET_RX) && data->phase != SC96281_PHASE_TRANSFER) {
		data->phase = SC96281_PHASE_TRANSFER;
		data->has_deadline = false;
		data->deadline_reason = "";
		if (sc96281_write_u32(client, WLS_REG_MODE_CMD,
				      WLS_CMD_TX_FOD_EN))
			return "enable TX FOD failed";
		dev_dbg(dev,
			 "SC96281: RTX_INT_GET_RX: TX FOD enabled, power transfer started\n");
	}
	if ((ints & WLS_INT_PING) && !data->has_deadline &&
	    data->phase == SC96281_PHASE_WAIT_PING) {
		dev_dbg(dev, "SC96281: RTX_INT_PING\n");
		sc96281_set_deadline(data, WLS_TRANSFER_TIMEOUT_MS,
				     "transfer timeout");
	}
	if (ints & WLS_INT_CEP_TIMEOUT) {
		dev_dbg(dev, "SC96281: RTX_INT_CEP_TIMEOUT\n");
		data->phase = SC96281_PHASE_WAIT_PING;
		sc96281_set_deadline(data, WLS_MOVE_TIMEOUT_MS, "cep timeout");
	}
	if (ints & WLS_INT_EPT) {
		dev_dbg(dev, "SC96281: RTX_INT_EPT\n");
		data->phase = SC96281_PHASE_WAIT_PING;
		sc96281_set_deadline(data, WLS_MOVE_TIMEOUT_MS, "ept timeout");
	}
	if (ints & WLS_INT_EPT_PKT)
		dev_dbg(dev, "SC96281: RTX_INT_EPT_PKT\n");

	if (sc96281_read_u8(client, WLS_REG_ERR_CODE, &err))
		return "err code read failed";
	prev_err = data->err_code;
	data->err_code = err;

	/*
	 * Hardware/thermal/FOD protection faults are 0x01..0x0b; codes >= 0x0c
	 * are normal Qi ping/negotiation timeouts.
	 */
	if (err >= 0x01 && err <= 0x0b) {
		dev_warn(dev, "SC96281: TX hardware protection fault 0x%02x\n",
			 err);
		return "tx protection error";
	}
	if ((ints & WLS_INT_ERR_CODE) && err != 0 && err != prev_err)
		dev_dbg(dev,
			 "SC96281: TX protocol status code 0x%02x (continuing ping)\n",
			 err);

	if (sc96281_read_u16(client, WLS_REG_VOUT, &vout))
		return "vout read failed";
	if (sc96281_read_u16(client, WLS_REG_IOUT, &iout))
		return "iout read failed";
	if (sc96281_read_u16(client, WLS_REG_VRECT, &vrect))
		return "vrect read failed";
	if (sc96281_read_u16(client, WLS_REG_TDIE, &tdie))
		return "tdie read failed";

	data->vout_mv = vout;
	data->iout_raw = iout;
	data->vrect_mv = vrect;
	data->tdie_raw = tdie;

	if (tdie > WLS_TDIE_MAX_RAW) {
		dev_warn(dev, "SC96281: tdie %u (0.1 C) > 75 C\n", tdie);
		return "tdie > 75 C";
	}

	if (data->has_deadline && time_after_eq(jiffies, data->deadline_jiffies))
		return data->deadline_reason;

	if (data->ticks % WLS_TELEMETRY_LOG_TICKS == 0) {
		dev_dbg(dev,
			 "SC96281 TX: phase=%s ints=0x%08x vout=%u mV vrect=%u mV iout_raw=%u tdie=%u.%u C err=0x%02x\n",
			 sc96281_phase_name(data->phase), ints, vout, vrect,
			 iout, tdie / 10U, tdie % 10U, err);
	}

	return NULL;
}

static int sc96281_stop_tx(struct sc96281_data *data, const char *reason)
{
	int ret;

	dev_dbg(&data->client->dev,
		"SC96281: stopping reverse wireless TX: %s\n", reason);
	ret = sc96281_full_shutdown(data, reason);
	data->active = false;
	data->req_enable = false;
	data->phase = SC96281_PHASE_OFF;
	data->has_deadline = false;
	data->deadline_reason = "";
	data->last_reason = data->boost_fault_latched ?
		"reverse boost shutdown failed (OVPGATE isolated)" : reason;
	data->vout_mv = 0;
	data->vrect_mv = 0;
	data->iout_raw = 0;
	data->tdie_raw = 0;
	return ret;
}

static void sc96281_work(struct work_struct *work)
{
	struct sc96281_data *data = container_of(to_delayed_work(work),
						 struct sc96281_data, work);

	mutex_lock(&data->lock);
	if (READ_ONCE(data->stopped) || READ_ONCE(data->suspended))
		goto out_unlock;

	data->ticks++;

	if (data->active) {
		const char *reason = sc96281_active_tick(data);

		if (reason)
			sc96281_stop_tx(data, reason);
	} else {
		data->phase = SC96281_PHASE_OFF;
		if (data->req_enable) {
			const char *reason = sc96281_start_tx(data);

			if (reason) {
				dev_warn(&data->client->dev,
					 "SC96281: reverse wireless TX not started: %s\n",
					 reason);
				data->req_enable = false;
				data->last_reason = reason;
			}
		}
	}

	/* Only poll while TX is active or requested; stay completely idle otherwise. */
	if (!READ_ONCE(data->stopped) && !READ_ONCE(data->suspended) &&
	    (data->active || data->req_enable))
		queue_delayed_work(system_dfl_wq, &data->work,
				   msecs_to_jiffies(WLS_POLL_INTERVAL_MS));

out_unlock:
	mutex_unlock(&data->lock);
}

static int sc96281_parse_enable(const char *text, bool *enable)
{
	const char *val = text;

	if (!strncmp(val, "enable_tx=", 10))
		val = skip_spaces(val + 10);

	if (!strcmp(val, "1") || !strcmp(val, "on") ||
	    !strcmp(val, "enable") || !strcmp(val, "true") ||
	    !strcmp(val, "yes")) {
		*enable = true;
		return 0;
	}
	if (!strcmp(val, "0") || !strcmp(val, "off") ||
	    !strcmp(val, "disable") || !strcmp(val, "false") ||
	    !strcmp(val, "no")) {
		*enable = false;
		return 0;
	}

	return -EINVAL;
}

static int sc96281_misc_open(struct inode *inode, struct file *file)
{
	struct miscdevice *mdev = file->private_data;
	struct sc96281_data *data = container_of(mdev, struct sc96281_data,
						 miscdev);

	if (READ_ONCE(data->stopped))
		return -ENODEV;

	kref_get(&data->refcount);
	file->private_data = data;
	return 0;
}

static int sc96281_misc_release(struct inode *inode, struct file *file)
{
	struct sc96281_data *data = file->private_data;

	kref_put(&data->refcount, sc96281_data_release);
	return 0;
}

static ssize_t sc96281_misc_read(struct file *file, char __user *ubuf,
				 size_t count, loff_t *ppos)
{
	struct sc96281_data *data = file->private_data;
	const char *status, *reason;
	char buf[256];
	int len;

	mutex_lock(&data->lock);
	if (READ_ONCE(data->stopped)) {
		mutex_unlock(&data->lock);
		return -ENODEV;
	}
	if (data->active)
		status = data->phase == SC96281_PHASE_TRANSFER ?
			 "power_transfer" : "pinging";
	else
		status = "disabled";

	reason = (data->last_reason && data->last_reason[0]) ?
		 data->last_reason : "none";

	len = scnprintf(buf, sizeof(buf),
			"enable_tx=%u active=%u state=%s status=%s vout_mv=%u vrect_mv=%u iout_raw=%u tdie_c=%u err_code=0x%02x reason=%s\n",
			data->req_enable ? 1U : 0U,
			data->active ? 1U : 0U,
			sc96281_phase_name(data->phase), status,
			data->vout_mv, data->vrect_mv, data->iout_raw,
			data->tdie_raw / 10U, data->err_code, reason);
	mutex_unlock(&data->lock);

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static ssize_t sc96281_misc_write(struct file *file, const char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct sc96281_data *data = file->private_data;
	char buf[33];
	char *trimmed;
	bool enable;
	int ret;

	if (count == 0 || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';

	trimmed = strim(buf);
	ret = sc96281_parse_enable(trimmed, &enable);
	if (ret)
		return ret;

	mutex_lock(&data->lock);
	if (READ_ONCE(data->stopped)) {
		mutex_unlock(&data->lock);
		return -ENODEV;
	}
	if (enable && data->boost_fault_latched) {
		mutex_unlock(&data->lock);
		return -EIO;
	}
	data->req_enable = enable;
	data->last_reason = enable ? "" : "user disable";
	if (data->started && !READ_ONCE(data->suspended) &&
	    (data->active || data->req_enable))
		mod_delayed_work(system_dfl_wq, &data->work, 0);
	mutex_unlock(&data->lock);

	*ppos = 0;
	return count;
}

static const struct file_operations sc96281_misc_fops = {
	.owner = THIS_MODULE,
	.open = sc96281_misc_open,
	.release = sc96281_misc_release,
	.read = sc96281_misc_read,
	.write = sc96281_misc_write,
};

static void sc96281_teardown(struct i2c_client *client, const char *reason)
{
	struct sc96281_data *data = i2c_get_clientdata(client);
	bool started;

	mutex_lock(&data->lock);
	started = data->started;
	WRITE_ONCE(data->stopped, true);
	data->req_enable = false;
	mutex_unlock(&data->lock);

	if (started)
		cancel_delayed_work_sync(&data->work);

	mutex_lock(&data->lock);
	data->started = false;
	if (data->active)
		sc96281_stop_tx(data, reason);
	mutex_unlock(&data->lock);
}

static struct i2c_client *sc96281_resolve_ovpgate_client(struct device *dev)
{
	struct device_node *pump_np;
	struct i2c_client *pump;

	pump_np = of_parse_phandle(dev->of_node, "southchip,ovpgate-pump", 0);
	if (!pump_np)
		return ERR_PTR(-ENODEV);

	pump = of_find_i2c_device_by_node(pump_np);
	of_node_put(pump_np);
	if (!pump)
		return ERR_PTR(-EPROBE_DEFER);

	if (!device_is_bound(&pump->dev)) {
		put_device(&pump->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	return pump;
}

static int sc96281_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct device *mca_dev;
	struct i2c_client *ovpgate_client;
	struct sc96281_data *data;
	u32 chip_id = 0, fw = 0;
	int ret;

	/*
	 * Resolve companion MCA and SC8541 before touching I2C and link to
	 * both so DPM suspends SC96281 before SC8541 and xiaomi_mca_chg.
	 */
	mca_dev = xiaomi_mca_get_device();
	if (!mca_dev)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "waiting for xiaomi_mca_chg\n");
	if (!device_is_bound(mca_dev)) {
		put_device(mca_dev);
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "xiaomi_mca_chg not yet bound\n");
	}

	ovpgate_client = sc96281_resolve_ovpgate_client(dev);
	if (IS_ERR(ovpgate_client)) {
		put_device(mca_dev);
		return dev_err_probe(dev, PTR_ERR(ovpgate_client),
				     "failed to resolve southchip,ovpgate-pump\n");
	}

	if (!device_link_add(dev, mca_dev, DL_FLAG_AUTOREMOVE_CONSUMER) ||
	    !device_link_add(dev, &ovpgate_client->dev,
			     DL_FLAG_AUTOREMOVE_CONSUMER)) {
		put_device(mca_dev);
		put_device(&ovpgate_client->dev);
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "failed to link companion charger devices\n");
	}
	put_device(mca_dev);

	if (!sc96281_read_u32(client, WLS_REG_CHIP_ID, &chip_id)) {
		sc96281_read_u32(client, WLS_REG_FW_VERSION, &fw);
		dev_dbg(dev,
			"SC96281 at 0x%02x: chip_id=0x%08x fw boot=0x%02x rx=0x%02x tx=0x%02x\n",
			client->addr, chip_id,
			(fw >> 16) & 0xff, (fw >> 8) & 0xff, fw & 0xff);
	} else {
		/* Normal when unpowered while idle (no RX pad and TX boost off). */
		dev_dbg(dev,
			"SC96281 at 0x%02x: unpowered at probe (normal until TX boost enabled)\n",
			client->addr);
	}

	data = kzalloc(sizeof(*data), GFP_KERNEL);
	if (!data) {
		put_device(&ovpgate_client->dev);
		return -ENOMEM;
	}

	kref_init(&data->refcount);
	data->client = client;
	data->ovpgate_client = ovpgate_client;
	data->deadline_reason = "";
	data->last_reason = "";
	data->started = true;
	mutex_init(&data->lock);
	INIT_DELAYED_WORK(&data->work, sc96281_work);
	i2c_set_clientdata(client, data);

	data->miscdev.minor = MISC_DYNAMIC_MINOR;
	data->miscdev.name = "sc96281_wls";
	data->miscdev.mode = 0600;
	data->miscdev.fops = &sc96281_misc_fops;
	data->miscdev.parent = dev;
	ret = misc_register(&data->miscdev);
	if (ret) {
		kref_put(&data->refcount, sc96281_data_release);
		return ret;
	}

	dev_dbg(dev,
		"SC96281 at 0x%02x: reverse wireless TX driver ready (ovpgate=0x%02x, control /dev/sc96281_wls)\n",
		client->addr, data->ovpgate_client->addr);

	return 0;
}

static void sc96281_remove(struct i2c_client *client)
{
	struct sc96281_data *data = i2c_get_clientdata(client);

	misc_deregister(&data->miscdev);
	sc96281_teardown(client, "remove");
	kref_put(&data->refcount, sc96281_data_release);
}

static void sc96281_shutdown(struct i2c_client *client)
{
	sc96281_teardown(client, "shutdown");
}

static int sc96281_suspend(struct device *dev)
{
	struct sc96281_data *data = dev_get_drvdata(dev);
	int ret = 0;

	WRITE_ONCE(data->suspended, true);
	cancel_delayed_work_sync(&data->work);
	mutex_lock(&data->lock);
	if (data->active) {
		data->req_enable = false;
		if (sc96281_stop_tx(data, "system suspend"))
			ret = -EBUSY;
	} else if (data->req_enable) {
		data->req_enable = false;
		data->last_reason = "system suspend";
	}
	if (data->boost_fault_latched)
		ret = -EBUSY;
	if (ret) {
		WRITE_ONCE(data->suspended, false);
		if (data->started && !READ_ONCE(data->stopped) &&
		    (data->active || data->req_enable))
			queue_delayed_work(system_dfl_wq, &data->work,
					   msecs_to_jiffies(WLS_POLL_INTERVAL_MS));
	}
	mutex_unlock(&data->lock);
	return ret;
}

static int sc96281_resume(struct device *dev)
{
	struct sc96281_data *data = dev_get_drvdata(dev);

	WRITE_ONCE(data->suspended, false);
	mutex_lock(&data->lock);
	if (data->started && !READ_ONCE(data->stopped) &&
	    (data->active || data->req_enable))
		queue_delayed_work(system_dfl_wq, &data->work,
				   msecs_to_jiffies(WLS_POLL_INTERVAL_MS));
	mutex_unlock(&data->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sc96281_pm_ops, sc96281_suspend, sc96281_resume);

static const struct of_device_id sc96281_of_match[] = {
	{ .compatible = "southchip,sc96281" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc96281_of_match);

static const struct i2c_device_id sc96281_id_table[] = {
	{ "sc96281" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sc96281_id_table);

static struct i2c_driver sc96281_driver = {
	.driver = {
		.name = "sc96281-wls",
		.of_match_table = sc96281_of_match,
		.pm = pm_sleep_ptr(&sc96281_pm_ops),
	},
	.probe = sc96281_probe,
	.remove = sc96281_remove,
	.shutdown = sc96281_shutdown,
	.id_table = sc96281_id_table,
};
module_i2c_driver(sc96281_driver);

MODULE_DESCRIPTION("Southchip SC96281 reverse wireless charger (TX) driver");
MODULE_LICENSE("GPL");
