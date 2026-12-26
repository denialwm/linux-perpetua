// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S6SY79X SPI touchscreen driver.
 *
 * The Pixel 5 touch controller uses the SEC SPI framing: a request starts
 * with 0xAA, a length/count header, the command byte and a checksum, and
 * replies carry the same header plus a checksum before the payload.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>

#include <drm/drm_panel.h>

#define S6SY79X_SYNC_CODE		0xAA
#define S6SY79X_MAX_EVENTS		32
#define S6SY79X_MAX_FINGERS		10
#define S6SY79X_EVENT_SIZE		8

/* SPI READ payload offset: header (5) + register (1) + status (1). */
#define S6SY79X_READ_HEADER_SIZE	7
#define S6SY79X_READ_CHECKSUM_SIZE	1
#define S6SY79X_BUFFER_SIZE		(S6SY79X_MAX_EVENTS * S6SY79X_EVENT_SIZE + \
					 S6SY79X_READ_HEADER_SIZE + 4)

/* commands */
#define S6SY79X_CMD_SENSE_ON		0x10
#define S6SY79X_CMD_SW_RESET		0x12
#define S6SY79X_CMD_WAKEUP_GESTURE_MODE	0x39
#define S6SY79X_READ_FIRMWARE_INTEGRITY	0x21
#define S6SY79X_READ_DEVICE_ID		0x22
#define S6SY79X_CMD_SET_TOUCHFUNCTION	0x30
#define S6SY79X_READ_BOOT_STATUS	0x55
#define S6SY79X_READ_ONE_EVENT		0x60
#define S6SY79X_READ_ALL_EVENT		0x61
#define S6SY79X_CMD_CLEAR_EVENT_STACK	0x62
#define S6SY79X_CMD_STATE_MANAGE_ON	0x8E
#define S6SY79X_READ_TS_STATUS		0xAF
#define S6SY79X_CMD_CHANGE_SYSMODE	0xD7
#define S6SY79X_CMD_SET_POWER_MODE	0xE4

/* system modes and state manager values */
#define S6SY79X_SYSTEM_MODE_SLEEP	6
#define S6SY79X_STATE_MANAGE_OFF	0
#define S6SY79X_MODE_STATE_STOP		1

/* touch function bits */
#define S6SY79X_BIT_SETFUNC_TOUCH	BIT(0)
#define S6SY79X_BIT_SETFUNC_PALM	BIT(5)
#define S6SY79X_BIT_SETFUNC_WET		BIT(6)
#define S6SY79X_DEFAULT_SETFUNC		(S6SY79X_BIT_SETFUNC_TOUCH | \
					 S6SY79X_BIT_SETFUNC_PALM | \
					 S6SY79X_BIT_SETFUNC_WET)

#define S6SY79X_POWER_MODE_TOUCH	0
#define S6SY79X_POWER_MODE_LOWPOWER	1
#define S6SY79X_WAKEUP_GESTURE_MASK	0x22
#define S6SY79X_GESTURE_DOUBLE_TAP	0x01
/* Redfin firmware reports its AOD double tap with gesture_id 0x0e. */
#define S6SY79X_GESTURE_DOUBLE_TAP_AOD	0x0e

/* event types */
#define S6SY79X_EVENT_COORDINATE	0
#define S6SY79X_EVENT_STATUS		1
#define S6SY79X_EVENT_GESTURE		2

#define S6SY79X_STATUS_INFO		2
#define S6SY79X_TYPE_STATUS_VENDOR	7
#define S6SY79X_ACK_BOOT_COMPLETE	0x00

#define S6SY79X_ACTION_PRESS		1
#define S6SY79X_ACTION_MOVE		2
#define S6SY79X_ACTION_RELEASE		3

#define S6SY79X_TOUCHTYPE_NORMAL	0
#define S6SY79X_TOUCHTYPE_GLOVE		3
#define S6SY79X_TOUCHTYPE_PALM		5
#define S6SY79X_TOUCHTYPE_WET		6
#define S6SY79X_TOUCHTYPE_GRIP		10

#define S6SY79X_PRESSURE_MAX		0x3F
#define S6SY79X_WAIT_RETRIES		200

struct s6sy79x {
	struct spi_device *spi;
	struct input_dev *input;
	struct drm_panel_follower panel_follower;
	struct touchscreen_properties prop;
	struct regulator *avdd;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *mode_switch_gpio;
	struct mutex io_lock;
	u8 tx_buf[S6SY79X_BUFFER_SIZE];
	u8 rx_buf[S6SY79X_BUFFER_SIZE];
	bool slot_active[S6SY79X_MAX_FINGERS];
	int touch_count;
	bool gesture_mode;
	bool display_on;
	bool suspend_gesture;
	bool suspend_sleep;
	bool suspended;
};

static int s6sy79x_write(struct s6sy79x *ts, u8 cmd, const u8 *data,
			 size_t len);
static int s6sy79x_power_mode(struct s6sy79x *ts, u8 mode);
static int s6sy79x_enter_gesture_mode(struct s6sy79x *ts);
static void s6sy79x_exit_gesture_mode(struct s6sy79x *ts);

static int s6sy79x_spi_delay_us(u8 cmd)
{
	if (cmd == S6SY79X_READ_ALL_EVENT)
		return 500;
	if (cmd == S6SY79X_READ_FIRMWARE_INTEGRITY)
		return 20000;
	return 100;
}

static int s6sy79x_write(struct s6sy79x *ts, u8 cmd, const u8 *data, size_t len)
{
	struct spi_transfer xfer = { 0 };
	struct spi_message msg;
	u8 *buf = ts->tx_buf;
	unsigned int spi_len, i;
	u8 checksum = 0;
	int ret;

	if (len + 1 > U16_MAX ||
	    len + 10 > sizeof(ts->tx_buf))
		return -EINVAL;

	mutex_lock(&ts->io_lock);
	buf[0] = S6SY79X_SYNC_CODE;
	buf[1] = ((len + 1) >> 8) & 0xFF;
	buf[2] = (len + 1) & 0xFF;
	buf[3] = 0;
	buf[4] = 0;
	buf[5] = cmd;
	if (len)
		memcpy(buf + 6, data, len);

	spi_len = 6 + len;
	for (i = 0; i < spi_len; i++)
		checksum += buf[i];
	buf[spi_len++] = checksum;
	memset(buf + spi_len, 0, 3);
	spi_len = (spi_len + 3) & ~3;

	xfer.tx_buf = buf;
	xfer.len = spi_len;
	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);

	ret = spi_sync(ts->spi, &msg);
	mutex_unlock(&ts->io_lock);
	return ret;
}

static int s6sy79x_read(struct s6sy79x *ts, u8 cmd, u8 *data, size_t len)
{
	struct spi_transfer write_xfer = { 0 };
	struct spi_transfer read_xfer = { 0 };
	struct spi_message msg;
	unsigned int write_len, read_len, i;
	u8 write_checksum = 0, read_checksum = 0;
	u8 *buf = ts->tx_buf;
	u8 *rx = ts->rx_buf;
	int ret;

	if (len + S6SY79X_READ_HEADER_SIZE + S6SY79X_READ_CHECKSUM_SIZE + 3 >
	    sizeof(ts->rx_buf))
		return -EINVAL;

	mutex_lock(&ts->io_lock);
	buf[0] = S6SY79X_SYNC_CODE;
	buf[1] = 0;
	buf[2] = 1;
	buf[3] = (len >> 8) & 0xFF;
	buf[4] = len & 0xFF;
	buf[5] = cmd;
	for (i = 0; i < 6; i++)
		write_checksum += buf[i];
	buf[6] = write_checksum;
	memset(buf + 7, 0, 3);
	write_len = (7 + 3) & ~3;

	read_len = len + S6SY79X_READ_HEADER_SIZE +
		   S6SY79X_READ_CHECKSUM_SIZE;
	read_len = (read_len + 3) & ~3;

	write_xfer.tx_buf = buf;
	write_xfer.len = write_len;
	spi_message_init(&msg);
	spi_message_add_tail(&write_xfer, &msg);

	ret = spi_sync(ts->spi, &msg);
	if (ret)
		goto out;

	usleep_range(s6sy79x_spi_delay_us(cmd),
		     s6sy79x_spi_delay_us(cmd) + 10);

	memset(rx, 0, read_len);
	read_xfer.rx_buf = rx;
	read_xfer.len = read_len;
	spi_message_init(&msg);
	spi_message_add_tail(&read_xfer, &msg);
	ret = spi_sync(ts->spi, &msg);
	if (ret)
		goto out;

	for (i = 0, read_checksum = 0;
	     i < S6SY79X_READ_HEADER_SIZE + len;
	     i++)
		read_checksum += rx[i];

	if (rx[0] != S6SY79X_SYNC_CODE || rx[5] != cmd ||
	    rx[S6SY79X_READ_HEADER_SIZE + len] != read_checksum) {
		ret = -EIO;
		goto out;
	}

	memcpy(data, rx + S6SY79X_READ_HEADER_SIZE, len);
	ret = 0;

out:
	mutex_unlock(&ts->io_lock);
	return ret;
}

static int s6sy79x_wait_ready(struct s6sy79x *ts)
{
	u8 ev[S6SY79X_EVENT_SIZE] = { 0 };
	int ret, retry;

	for (retry = 0; retry < S6SY79X_WAIT_RETRIES; retry++) {
		ret = s6sy79x_read(ts, S6SY79X_READ_ONE_EVENT, ev, sizeof(ev));
		if (!ret) {
			u8 stype = (ev[0] >> 2) & 0xF;

			if ((stype == S6SY79X_STATUS_INFO ||
			     stype == S6SY79X_TYPE_STATUS_VENDOR) &&
			    ev[1] == S6SY79X_ACK_BOOT_COMPLETE) {
				dev_dbg(&ts->spi->dev,
					"boot complete event: %8ph\n", ev);
				return 0;
			}
		}
		usleep_range(20000, 20100);
	}

	dev_warn(&ts->spi->dev,
		 "boot complete event not seen after %d retries\n", retry);
	return -ETIMEDOUT;
}

static void s6sy79x_report_coordinate(struct s6sy79x *ts, const u8 *ev)
{
	u8 tid_field = (ev[0] >> 2) & 0xF;
	u8 action = ev[0] >> 6;
	u8 ttype = ((ev[6] >> 6) << 2) | (ev[7] >> 6);
	u16 x = ((u16)ev[1] << 4) | (ev[3] >> 4);
	u16 y = ((u16)ev[2] << 4) | (ev[3] & 0xF);
	u8 major = ev[4];
	u8 minor = ev[5];
	u8 z = ev[6] & S6SY79X_PRESSURE_MAX;
	int slot;

	if (!tid_field || tid_field > S6SY79X_MAX_FINGERS)
		return;
	slot = tid_field - 1;

	if (ttype != S6SY79X_TOUCHTYPE_NORMAL &&
	    ttype != S6SY79X_TOUCHTYPE_GLOVE &&
	    ttype != S6SY79X_TOUCHTYPE_PALM &&
	    ttype != S6SY79X_TOUCHTYPE_WET &&
	    ttype != S6SY79X_TOUCHTYPE_GRIP)
		return;

	switch (action) {
	case S6SY79X_ACTION_PRESS:
	case S6SY79X_ACTION_MOVE:
		if (action == S6SY79X_ACTION_PRESS &&
		    !ts->slot_active[slot]) {
			ts->slot_active[slot] = true;
			ts->touch_count++;
		}
		input_mt_slot(ts->input, slot);
		input_mt_report_slot_state(ts->input,
					   ttype == S6SY79X_TOUCHTYPE_PALM ||
					   ttype == S6SY79X_TOUCHTYPE_GRIP ?
					   MT_TOOL_PALM : MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, major);
		input_report_abs(ts->input, ABS_MT_TOUCH_MINOR, minor);
		input_report_abs(ts->input, ABS_MT_PRESSURE, z ?: 1);
		break;
	case S6SY79X_ACTION_RELEASE:
		if (ts->slot_active[slot]) {
			ts->slot_active[slot] = false;
			ts->touch_count--;
		}
		input_mt_slot(ts->input, slot);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
		input_report_abs(ts->input, ABS_MT_PRESSURE, 0);
		break;
	default:
		break;
	}
}

static void s6sy79x_handle_events(struct s6sy79x *ts, const u8 *events,
				  int count)
{
	int i;

	for (i = 0; i < count; i++) {
		const u8 *ev = events + i * S6SY79X_EVENT_SIZE;
		u8 eid = ev[0] & 0x3;

		if (!ev[0])
			continue;

		switch (eid) {
		case S6SY79X_EVENT_COORDINATE:
			if (!ts->gesture_mode)
				s6sy79x_report_coordinate(ts, ev);
			break;
		case S6SY79X_EVENT_STATUS:
			if (!ts->gesture_mode)
				dev_dbg(&ts->spi->dev, "status event: %8ph\n", ev);
			break;
		case S6SY79X_EVENT_GESTURE:
			if (ts->gesture_mode &&
			    ((ev[0] >> 2) & 0xF) == 0 &&
			    (ev[1] == S6SY79X_GESTURE_DOUBLE_TAP ||
			     ev[1] == S6SY79X_GESTURE_DOUBLE_TAP_AOD)) {
				input_report_key(ts->input, KEY_WAKEUP, 1);
				input_report_key(ts->input, KEY_WAKEUP, 0);
			}
			break;
		default:
			break;
		}
	}

	if (ts->touch_count > 0) {
		input_report_key(ts->input, BTN_TOUCH, 1);
		input_report_key(ts->input, BTN_TOOL_FINGER, 1);
	} else {
		input_report_key(ts->input, BTN_TOUCH, 0);
		input_report_key(ts->input, BTN_TOOL_FINGER, 0);
	}
	input_sync(ts->input);
}

static irqreturn_t s6sy79x_irq_thread(int irq, void *data)
{
	struct s6sy79x *ts = data;
	u8 events[S6SY79X_MAX_EVENTS][S6SY79X_EVENT_SIZE] = { { 0 } };
	u8 left;
	int ret;

	if (ts->suspended)
		return IRQ_HANDLED;

	ret = s6sy79x_read(ts, S6SY79X_READ_ONE_EVENT, events[0],
			   S6SY79X_EVENT_SIZE);
	if (ret)
		return IRQ_HANDLED;

	if (!events[0][0])
		return IRQ_HANDLED;

	left = events[0][7] & 0x3F;
	if (left > S6SY79X_MAX_EVENTS - 1) {
		dev_err(&ts->spi->dev, "event buffer overflow: %u\n", left);
		s6sy79x_write(ts, S6SY79X_CMD_CLEAR_EVENT_STACK, NULL, 0);
		return IRQ_HANDLED;
	}

	if (left) {
		ret = s6sy79x_read(ts, S6SY79X_READ_ALL_EVENT, events[1],
				   left * S6SY79X_EVENT_SIZE);
		if (ret)
			return IRQ_HANDLED;
	}

	s6sy79x_handle_events(ts, &events[0][0], left + 1);
	return IRQ_HANDLED;
}

static void s6sy79x_release_regulator(void *data)
{
	struct s6sy79x *ts = data;

	regulator_disable(ts->avdd);
}

static void s6sy79x_release_touches(struct s6sy79x *ts)
{
	int i;

	for (i = 0; i < S6SY79X_MAX_FINGERS; i++) {
		if (!ts->slot_active[i])
			continue;

		ts->slot_active[i] = false;
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
	}

	ts->touch_count = 0;
	input_report_key(ts->input, BTN_TOUCH, 0);
	input_report_key(ts->input, BTN_TOOL_FINGER, 0);
	input_sync(ts->input);
}

static void s6sy79x_hw_reset(struct s6sy79x *ts)
{
	/* Reset pulse: idle high, active low, back high. */
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(10);
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	msleep(10);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(70);

	s6sy79x_wait_ready(ts);
}

static int s6sy79x_enable_sensing(struct s6sy79x *ts)
{
	u8 funcs[2] = { S6SY79X_DEFAULT_SETFUNC & 0xFF,
			S6SY79X_DEFAULT_SETFUNC >> 8 };
	int ret;

	ret = s6sy79x_write(ts, S6SY79X_CMD_SET_TOUCHFUNCTION, funcs,
			    sizeof(funcs));
	if (ret)
		return ret;

	return s6sy79x_write(ts, S6SY79X_CMD_SENSE_ON, NULL, 0);
}

static int s6sy79x_power_mode(struct s6sy79x *ts, u8 mode)
{
	int ret;

	ret = s6sy79x_write(ts, S6SY79X_CMD_SET_POWER_MODE, &mode,
			    sizeof(mode));
	if (ret)
		return ret;

	msleep(50);
	s6sy79x_write(ts, S6SY79X_CMD_CLEAR_EVENT_STACK, NULL, 0);
	s6sy79x_release_touches(ts);
	return 0;
}

static int s6sy79x_enter_gesture_mode(struct s6sy79x *ts)
{
	u8 gesture = S6SY79X_WAKEUP_GESTURE_MASK;
	int ret;

	if (ts->gesture_mode)
		return 0;

	ret = s6sy79x_write(ts, S6SY79X_CMD_WAKEUP_GESTURE_MODE,
			    &gesture, sizeof(gesture));
	if (ret) {
		dev_warn(&ts->spi->dev, "failed to set gesture mask: %d\n", ret);
		return ret;
	}

	ret = s6sy79x_power_mode(ts, S6SY79X_POWER_MODE_LOWPOWER);
	if (ret) {
		dev_warn(&ts->spi->dev, "failed to enter gesture mode: %d\n",
			 ret);
		return ret;
	}

	ts->gesture_mode = true;
	dev_dbg(&ts->spi->dev, "entered low-power gesture mode\n");
	return 0;
}

static void s6sy79x_exit_gesture_mode(struct s6sy79x *ts)
{
	int ret;

	if (!ts->gesture_mode)
		return;

	ret = s6sy79x_power_mode(ts, S6SY79X_POWER_MODE_TOUCH);
	if (ret)
		dev_warn(&ts->spi->dev, "failed to exit gesture mode: %d\n",
			 ret);
	else
		dev_dbg(&ts->spi->dev, "exited low-power gesture mode\n");

	ts->gesture_mode = false;
}

static int s6sy79x_panel_enabled(struct drm_panel_follower *follower)
{
	struct s6sy79x *ts = container_of(follower, struct s6sy79x,
					 panel_follower);

	ts->display_on = true;
	if (!ts->suspend_gesture)
		s6sy79x_exit_gesture_mode(ts);

	return 0;
}

static int s6sy79x_panel_disabling(struct drm_panel_follower *follower)
{
	struct s6sy79x *ts = container_of(follower, struct s6sy79x,
					 panel_follower);

	ts->display_on = false;
	s6sy79x_enter_gesture_mode(ts);

	return 0;
}

static const struct drm_panel_follower_funcs s6sy79x_panel_follower_funcs = {
	.panel_enabled = s6sy79x_panel_enabled,
	.panel_disabling = s6sy79x_panel_disabling,
};

static int s6sy79x_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct s6sy79x *ts;
	u8 id[5];
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	mutex_init(&ts->io_lock);
	spi_set_drvdata(spi, ts);

	ts->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ts->avdd))
		return dev_err_probe(dev, PTR_ERR(ts->avdd),
				     "cannot get avdd supply\n");

	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "cannot get reset GPIO\n");

	ts->mode_switch_gpio = devm_gpiod_get_optional(dev, "mode-switch",
						       GPIOD_OUT_LOW);
	if (IS_ERR(ts->mode_switch_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->mode_switch_gpio),
				     "cannot get mode switch GPIO\n");

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	ts->input->name = "S6SY79X Touchscreen";
	ts->input->id.bustype = BUS_SPI;
	ts->input->dev.parent = dev;
	input_set_capability(ts->input, EV_KEY, BTN_TOUCH);
	input_set_capability(ts->input, EV_KEY, BTN_TOOL_FINGER);
	input_set_capability(ts->input, EV_KEY, KEY_WAKEUP);
	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, 1079, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, 2339, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0,
			     S6SY79X_PRESSURE_MAX, 0, 0);
	ret = input_mt_init_slots(ts->input, S6SY79X_MAX_FINGERS,
				  INPUT_MT_DIRECT);
	if (ret)
		return ret;
	touchscreen_parse_properties(ts->input, true, &ts->prop);

	if (ts->mode_switch_gpio)
		gpiod_set_value_cansleep(ts->mode_switch_gpio, 0);

	ret = regulator_enable(ts->avdd);
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable avdd\n");
	ret = devm_add_action_or_reset(dev, s6sy79x_release_regulator, ts);
	if (ret)
		return ret;
	msleep(10);

	s6sy79x_hw_reset(ts);

	ret = s6sy79x_read(ts, S6SY79X_READ_DEVICE_ID, id, sizeof(id));
	if (ret)
		return dev_err_probe(dev, ret, "cannot read device ID\n");
	dev_dbg(dev, "device ID: %5ph\n", id);

	ret = s6sy79x_enable_sensing(ts);
	if (ret)
		return dev_err_probe(dev, ret, "cannot initialize sensing\n");

	ret = input_register_device(ts->input);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register input device\n");

	if (spi->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "no interrupt\n");

	ret = devm_request_threaded_irq(dev, spi->irq, NULL,
					s6sy79x_irq_thread,
					IRQF_ONESHOT | IRQF_TRIGGER_LOW,
					dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request interrupt\n");

	ret = device_init_wakeup(dev, true);
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable wakeup\n");

	ts->display_on = !drm_is_panel_follower(dev);
	if (drm_is_panel_follower(dev)) {
		ts->panel_follower.funcs = &s6sy79x_panel_follower_funcs;
		ret = devm_drm_panel_add_follower(dev, &ts->panel_follower);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot add panel follower\n");
	}

	dev_dbg(dev, "probed\n");
	return 0;
}

static int s6sy79x_suspend(struct device *dev)
{
	struct s6sy79x *ts = dev_get_drvdata(dev);
	const u8 manage_off = S6SY79X_STATE_MANAGE_OFF;
	const u8 sysmode[2] = { S6SY79X_SYSTEM_MODE_SLEEP,
				S6SY79X_MODE_STATE_STOP };
	/*
	 * Keep the touch controller in low-power gesture mode and use its
	 * IRQ as a system wake source so double-tap also works after the
	 * panel and system suspend.
	 */
	bool was_gesture = ts->gesture_mode;
	int ret;

	ret = s6sy79x_enter_gesture_mode(ts);
	if (!ret) {
		if (!was_gesture) {
			/*
			 * The controller emits readiness status events for a few
			 * seconds after entering LPM. Let them arrive before the
			 * system suspends so they do not wake it immediately, and
			 * drain the event stack before arming the wake IRQ.
			 */
			msleep(4000);
			s6sy79x_write(ts, S6SY79X_CMD_CLEAR_EVENT_STACK, NULL, 0);
			s6sy79x_release_touches(ts);
		}
		ts->suspended = true;
		ret = enable_irq_wake(ts->spi->irq);
		if (!ret) {
			ts->suspend_gesture = true;
			ts->suspend_sleep = false;
			return 0;
		}
		dev_warn(dev, "cannot enable touch wake IRQ: %d\n", ret);
		ts->suspended = false;
		s6sy79x_exit_gesture_mode(ts);
	} else {
		dev_warn(dev, "gesture mode failed during suspend: %d\n", ret);
	}

	/* Fallback: sleep the controller and stop the interrupt thread. */
	ts->suspend_gesture = false;
	ts->suspend_sleep = true;

	/*
	 * Stop the interrupt thread and keep the SPI bus idle before the
	 * controller suspends; otherwise a late touch event attempts a SPI
	 * transfer while the controller is suspended.
	 */
	disable_irq(ts->spi->irq);

	ret = s6sy79x_write(ts, S6SY79X_CMD_STATE_MANAGE_ON,
			    &manage_off, sizeof(manage_off));
	if (ret)
		dev_warn(dev, "failed to take over state management: %d\n",
			 ret);
	msleep(20);

	ret = s6sy79x_write(ts, S6SY79X_CMD_CHANGE_SYSMODE,
			    sysmode, sizeof(sysmode));
	if (ret)
		dev_warn(dev, "failed to enter sleep mode: %d\n", ret);
	msleep(20);

	s6sy79x_write(ts, S6SY79X_CMD_CLEAR_EVENT_STACK, NULL, 0);
	s6sy79x_release_touches(ts);
	ts->gesture_mode = false;

	return 0;
}

static int s6sy79x_resume(struct device *dev)
{
	struct s6sy79x *ts = dev_get_drvdata(dev);
	int ret;

	if (ts->suspend_gesture) {
		ts->suspend_gesture = false;
		ts->suspended = false;
		disable_irq_wake(ts->spi->irq);
		if (ts->display_on)
			s6sy79x_exit_gesture_mode(ts);
		return 0;
	}

	if (!ts->suspend_sleep)
		return 0;
	ts->suspend_sleep = false;

	ret = s6sy79x_write(ts, S6SY79X_CMD_SW_RESET, NULL, 0);
	if (!ret) {
		msleep(70);
		ret = s6sy79x_wait_ready(ts);
	}
	if (ret) {
		dev_warn(dev, "software reset failed: %d, hardware reset\n",
			 ret);
		s6sy79x_hw_reset(ts);
	}

	ret = s6sy79x_enable_sensing(ts);
	if (ret)
		dev_err(dev, "failed to resume sensing: %d\n", ret);
	else
		s6sy79x_write(ts, S6SY79X_CMD_CLEAR_EVENT_STACK, NULL, 0);

	ts->gesture_mode = false;
	enable_irq(ts->spi->irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(s6sy79x_pm_ops, s6sy79x_suspend,
				s6sy79x_resume);

static const struct of_device_id s6sy79x_of_match[] = {
	{ .compatible = "samsung,s6sy79x" },
	{ }
};
MODULE_DEVICE_TABLE(of, s6sy79x_of_match);

static struct spi_driver s6sy79x_driver = {
	.driver = {
		.name = "s6sy79x",
		.of_match_table = s6sy79x_of_match,
		.pm = pm_sleep_ptr(&s6sy79x_pm_ops),
	},
	.probe = s6sy79x_probe,
};
module_spi_driver(s6sy79x_driver);

MODULE_DESCRIPTION("Samsung S6SY79X SPI touchscreen driver");
MODULE_LICENSE("GPL");
