// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */
#include <linux/auxiliary_bus.h>
#include <linux/build_bug.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/pm_wakeup.h>
#include <linux/rtc.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/soc/qcom/pmic_glink.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#define RTC_GLINK_GIO_READ		0x90
#define RTC_GLINK_GIO_WRITE		0x91
#define RTC_GLINK_GIO_BUF_SIZE		0x400

/* ACPI TAD real time buffer (_GRT/_SRT) in the SoCCP GIO address space */
#define RTC_GLINK_TIME_ADDR		0x30200

#define RTC_GLINK_TZ_UNSPECIFIED	0x07ff
#define RTC_GLINK_TZ_MAX		(24 * 60)

/*
 * ACPI Time and Alarm Device wake timers, served on the RTC owner. Requests
 * carry the timer id and a value, replies carry a value or a status.
 */
#define RTC_GLINK_TAD_GWS		0x60
#define RTC_GLINK_TAD_CWS		0x61
#define RTC_GLINK_TAD_STV		0x63
#define RTC_GLINK_TAD_TIV		0x65
#define RTC_GLINK_TAD_EXPIRED		0x6a

/* The AC timer; the firmware also has a DC timer (1) */
#define RTC_GLINK_TAD_AC		0
#define RTC_GLINK_TAD_DISABLED		U32_MAX

/* How far the read back may be off from the time just written, in seconds */
#define RTC_GLINK_SET_SLACK		2

struct qcom_rtc_glink_time {
	__le16	year;
	u8	month;
	u8	day;
	u8	hour;
	u8	minute;
	u8	second;
	u8	valid;
	__le16	msec;
	__le16	timezone;
	u8	daylight;
	u8	pad[3];
} __packed;

static_assert(sizeof(struct qcom_rtc_glink_time) == 16);

struct qcom_rtc_glink_gio_req {
	struct pmic_glink_hdr	hdr;
	__le32			reserved;
	__le32			addr;
	__le32			len;
};

struct qcom_rtc_glink_gio_write_req {
	struct qcom_rtc_glink_gio_req	req;
	u8				data[RTC_GLINK_GIO_BUF_SIZE];
};

struct qcom_rtc_glink_gio_read_resp {
	struct pmic_glink_hdr	hdr;
	u8			data[RTC_GLINK_GIO_BUF_SIZE];
	__le32			status;
};

struct qcom_rtc_glink_gio_write_resp {
	struct pmic_glink_hdr	hdr;
	__le32			status;
};

struct qcom_rtc_glink_tad_req {
	struct pmic_glink_hdr	hdr;
	__le32			timer;
	__le32			value;
};

struct qcom_rtc_glink_tad_resp {
	struct pmic_glink_hdr	hdr;
	__le32			value;
};

struct qcom_rtc_glink {
	struct device		*dev;
	struct pmic_glink_client *client;
	struct pmic_glink_client *tad_client;
	struct rtc_device	*rtc;

	/* Serializes requests: only one may be in flight at a time */
	struct mutex		lock;
	struct completion	ack;

	/* Protects service_up, request_pending and the response fields */
	spinlock_t		state_lock;
	bool			service_up;
	bool			request_pending;

	u32			owner;
	u32			opcode;
	int			error;
	struct qcom_rtc_glink_time resp_time;
	u32			resp_value;

	/* The alarm last set, to arm again on alarm_irq_enable() */
	time64_t		alarm;
	struct work_struct	alarm_work;

	struct qcom_rtc_glink_gio_write_req write_req;
};

static int qcom_rtc_glink_request(struct qcom_rtc_glink *rtc_glink,
				  struct pmic_glink_client *client,
				  void *data, size_t len)
{
	struct pmic_glink_hdr *hdr = data;
	unsigned long flags;
	unsigned long left;
	int ret;

	/*
	 * Reinit the completion before request_pending becomes visible to
	 * qcom_rtc_glink_pdr_notify(), so a concurrent SSR down-transition
	 * can't complete() a stale completion that gets wiped out by
	 * reinit_completion() right after.
	 */
	reinit_completion(&rtc_glink->ack);

	spin_lock_irqsave(&rtc_glink->state_lock, flags);
	if (!rtc_glink->service_up) {
		spin_unlock_irqrestore(&rtc_glink->state_lock, flags);
		return -ECONNRESET;
	}
	rtc_glink->owner = le32_to_cpu(hdr->owner);
	rtc_glink->opcode = le32_to_cpu(hdr->opcode);
	rtc_glink->error = -EIO;
	rtc_glink->request_pending = true;
	spin_unlock_irqrestore(&rtc_glink->state_lock, flags);

	ret = pmic_glink_send(client, data, len);
	if (ret < 0) {
		spin_lock_irqsave(&rtc_glink->state_lock, flags);
		rtc_glink->request_pending = false;
		spin_unlock_irqrestore(&rtc_glink->state_lock, flags);
		return ret;
	}

	left = wait_for_completion_timeout(&rtc_glink->ack, HZ);
	spin_lock_irqsave(&rtc_glink->state_lock, flags);
	rtc_glink->request_pending = false;
	spin_unlock_irqrestore(&rtc_glink->state_lock, flags);
	if (!left)
		return -ETIMEDOUT;

	return rtc_glink->error;
}

static int qcom_rtc_glink_get(struct qcom_rtc_glink *rtc_glink,
			      struct qcom_rtc_glink_time *t)
{
	struct qcom_rtc_glink_gio_req req = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_GIO),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(RTC_GLINK_GIO_READ),
		.addr = cpu_to_le32(RTC_GLINK_TIME_ADDR),
		.len = cpu_to_le32(sizeof(*t)),
	};
	int ret;

	mutex_lock(&rtc_glink->lock);
	ret = qcom_rtc_glink_request(rtc_glink, rtc_glink->client, &req,
				     sizeof(req));
	if (!ret)
		*t = rtc_glink->resp_time;
	mutex_unlock(&rtc_glink->lock);

	return ret;
}

static int qcom_rtc_glink_put(struct qcom_rtc_glink *rtc_glink,
			      const struct qcom_rtc_glink_time *t)
{
	struct qcom_rtc_glink_gio_write_req *req = &rtc_glink->write_req;
	int ret;

	mutex_lock(&rtc_glink->lock);
	memset(req, 0, sizeof(*req));
	req->req.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_GIO);
	req->req.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP);
	req->req.hdr.opcode = cpu_to_le32(RTC_GLINK_GIO_WRITE);
	req->req.addr = cpu_to_le32(RTC_GLINK_TIME_ADDR);
	req->req.len = cpu_to_le32(sizeof(*t));
	memcpy(req->data, t, sizeof(*t));
	ret = qcom_rtc_glink_request(rtc_glink, rtc_glink->client, req,
				     sizeof(*req));
	mutex_unlock(&rtc_glink->lock);

	return ret;
}

/*
 * Send a TAD request for the AC timer. GWS and TIV return a value, the
 * others a status (0 on success).
 */
static int qcom_rtc_glink_tad(struct qcom_rtc_glink *rtc_glink, u32 opcode,
			      u32 value, u32 *resp)
{
	struct qcom_rtc_glink_tad_req req = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_RTC),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(opcode),
		.timer = cpu_to_le32(RTC_GLINK_TAD_AC),
		.value = cpu_to_le32(value),
	};
	u32 v;
	int ret;

	mutex_lock(&rtc_glink->lock);
	ret = qcom_rtc_glink_request(rtc_glink, rtc_glink->tad_client, &req,
				     sizeof(req));
	v = rtc_glink->resp_value;
	mutex_unlock(&rtc_glink->lock);
	if (ret)
		return ret;

	dev_dbg(rtc_glink->dev, "tad 0x%x(%u) -> 0x%x\n", opcode, value, v);

	if (resp) {
		*resp = v;
		return 0;
	}

	return v ? -EIO : 0;
}

static void qcom_rtc_glink_callback(const void *data, size_t len, void *priv)
{
	struct qcom_rtc_glink *rtc_glink = priv;
	const struct pmic_glink_hdr *hdr = data;
	unsigned long flags;
	u32 owner, opcode;
	int err;

	if (len < sizeof(*hdr))
		return;

	owner = le32_to_cpu(hdr->owner);
	opcode = le32_to_cpu(hdr->opcode);

	if (owner == PMIC_GLINK_OWNER_RTC &&
	    le32_to_cpu(hdr->type) == PMIC_GLINK_NOTIFY) {
		if (opcode == RTC_GLINK_TAD_EXPIRED) {
			dev_dbg(rtc_glink->dev, "alarm expired %*ph\n",
				(int)len, data);
			pm_wakeup_dev_event(rtc_glink->dev, 0, true);
			schedule_work(&rtc_glink->alarm_work);
		}
		return;
	}

	/*
	 * Drop anything that is not the reply to the request in flight,
	 * including replies to requests that already timed out.
	 */
	spin_lock_irqsave(&rtc_glink->state_lock, flags);
	if (!rtc_glink->request_pending || owner != rtc_glink->owner ||
	    opcode != rtc_glink->opcode) {
		spin_unlock_irqrestore(&rtc_glink->state_lock, flags);
		dev_dbg(rtc_glink->dev, "dropping message opcode=0x%x len=%zu\n",
			opcode, len);
		return;
	}

	if (owner == PMIC_GLINK_OWNER_RTC) {
		const struct qcom_rtc_glink_tad_resp *resp = data;

		if (len < sizeof(*resp)) {
			err = -EBADMSG;
		} else {
			rtc_glink->resp_value = le32_to_cpu(resp->value);
			err = 0;
		}
	} else if (opcode == RTC_GLINK_GIO_READ) {
		const struct qcom_rtc_glink_gio_read_resp *resp = data;

		if (len < sizeof(*resp)) {
			err = -EBADMSG;
		} else if (le32_to_cpu(resp->status)) {
			err = -EIO;
		} else {
			memcpy(&rtc_glink->resp_time, resp->data,
			       sizeof(rtc_glink->resp_time));
			err = 0;
		}
	} else {
		const struct qcom_rtc_glink_gio_write_resp *resp = data;

		/* The status is unreliable, set_time() reads the time back */
		if (len < sizeof(*resp)) {
			err = -EBADMSG;
		} else {
			dev_dbg(rtc_glink->dev, "write status 0x%x\n",
				le32_to_cpu(resp->status));
			err = 0;
		}
	}
	rtc_glink->error = err;
	spin_unlock_irqrestore(&rtc_glink->state_lock, flags);

	if (err)
		dev_dbg(rtc_glink->dev, "opcode 0x%x failed: %d\n", opcode, err);

	complete(&rtc_glink->ack);
}

static void qcom_rtc_glink_pdr_notify(void *priv, int state)
{
	struct qcom_rtc_glink *rtc_glink = priv;
	unsigned long flags;
	bool up = (state == SERVREG_SERVICE_STATE_UP);

	spin_lock_irqsave(&rtc_glink->state_lock, flags);
	rtc_glink->service_up = up;
	if (!up && rtc_glink->request_pending) {
		rtc_glink->error = -ECONNRESET;
		complete(&rtc_glink->ack);
	}
	spin_unlock_irqrestore(&rtc_glink->state_lock, flags);
}

/*
 * The buffer holds local time, and TimeZone is the offset to UTC in minutes
 * (UTC = local time + TimeZone, Daylight already included), or
 * RTC_GLINK_TZ_UNSPECIFIED. The Valid byte is not maintained: the firmware
 * and UEFI SetTime() leave it 0 with a good time.
 */
static int qcom_rtc_glink_to_time64(struct device *dev,
				    const struct qcom_rtc_glink_time *t,
				    time64_t *secs)
{
	u16 year = le16_to_cpu(t->year);
	u16 tz = le16_to_cpu(t->timezone);
	struct rtc_time tm = {
		.tm_year = year - 1900,
		.tm_mon = t->month - 1,
		.tm_mday = t->day,
		.tm_hour = t->hour,
		.tm_min = t->minute,
		.tm_sec = t->second,
	};
	s16 offset = tz;

	/*
	 * When the RTC loses its time, UEFI turns the reset value into
	 * 2025-01-06 without a time zone. Treat that as not set.
	 */
	if (year < 2000 ||
	    (year == 2025 && t->month == 1 && t->day == 6 &&
	     (tz == 0 || tz == RTC_GLINK_TZ_UNSPECIFIED))) {
		dev_warn_once(dev, "RTC not set: %*ph\n", (int)sizeof(*t), t);
		return -EINVAL;
	}

	if (rtc_valid_tm(&tm))
		return -EINVAL;

	*secs = rtc_tm_to_time64(&tm);
	if (tz == RTC_GLINK_TZ_UNSPECIFIED)
		return 0;

	if (offset < -RTC_GLINK_TZ_MAX || offset > RTC_GLINK_TZ_MAX)
		return -EINVAL;

	*secs += offset * 60;

	return 0;
}

static int qcom_rtc_glink_read_time(struct device *dev, struct rtc_time *tm)
{
	struct qcom_rtc_glink *rtc_glink = dev_get_drvdata(dev);
	struct qcom_rtc_glink_time t;
	time64_t secs;
	int ret;

	ret = qcom_rtc_glink_get(rtc_glink, &t);
	if (ret)
		return ret;

	dev_dbg(dev, "read %*ph\n", (int)sizeof(t), &t);

	ret = qcom_rtc_glink_to_time64(dev, &t, &secs);
	if (ret)
		return ret;

	rtc_time64_to_tm(secs, tm);

	return 0;
}

/* Store UTC with TimeZone 0, so that reading it back gives UTC as well */
static int qcom_rtc_glink_set_time(struct device *dev, struct rtc_time *tm)
{
	struct qcom_rtc_glink *rtc_glink = dev_get_drvdata(dev);
	struct qcom_rtc_glink_time t = {
		.year = cpu_to_le16(tm->tm_year + 1900),
		.month = tm->tm_mon + 1,
		.day = tm->tm_mday,
		.hour = tm->tm_hour,
		.minute = tm->tm_min,
		.second = tm->tm_sec,
	};
	time64_t secs = rtc_tm_to_time64(tm);
	time64_t now;
	int ret;

	dev_dbg(dev, "write %*ph\n", (int)sizeof(t), &t);

	ret = qcom_rtc_glink_put(rtc_glink, &t);
	if (ret)
		return ret;

	/*
	 * The firmware's write status is not reliable (it reports failure for
	 * writes that took), so read the time back instead.
	 */
	ret = qcom_rtc_glink_get(rtc_glink, &t);
	if (ret)
		return ret;

	dev_dbg(dev, "read back %*ph\n", (int)sizeof(t), &t);

	ret = qcom_rtc_glink_to_time64(dev, &t, &now);
	if (ret || abs(now - secs) > RTC_GLINK_SET_SLACK) {
		dev_err_ratelimited(dev, "time write did not take: %*ph\n",
				    (int)sizeof(t), &t);
		return -EIO;
	}

	return 0;
}

static int qcom_rtc_glink_now(struct device *dev, time64_t *now)
{
	struct qcom_rtc_glink *rtc_glink = dev_get_drvdata(dev);
	struct qcom_rtc_glink_time t;
	int ret;

	ret = qcom_rtc_glink_get(rtc_glink, &t);
	if (ret)
		return ret;

	return qcom_rtc_glink_to_time64(dev, &t, now);
}

/*
 * The TAD timer counts seconds from when it is set, on the firmware's own
 * RTC counter. Arm it for the time left until rtc_glink->alarm. A value of
 * 0 does not expire the timer (the firmware turns on a "retention mode"
 * instead), so an alarm that is due fires after a second.
 */
static int qcom_rtc_glink_arm(struct device *dev)
{
	struct qcom_rtc_glink *rtc_glink = dev_get_drvdata(dev);
	time64_t now, left;
	int ret;

	ret = qcom_rtc_glink_now(dev, &now);
	if (ret)
		return ret;

	left = clamp_t(time64_t, rtc_glink->alarm - now, 1,
		       RTC_GLINK_TAD_DISABLED - 1);

	return qcom_rtc_glink_tad(rtc_glink, RTC_GLINK_TAD_STV, left, NULL);
}

/* Stop the timer and clear its expired/wake status */
static int qcom_rtc_glink_disarm(struct device *dev)
{
	struct qcom_rtc_glink *rtc_glink = dev_get_drvdata(dev);

	return qcom_rtc_glink_tad(rtc_glink, RTC_GLINK_TAD_CWS, 0, NULL);
}

static int qcom_rtc_glink_read_alarm(struct device *dev,
				     struct rtc_wkalrm *alrm)
{
	struct qcom_rtc_glink *rtc_glink = dev_get_drvdata(dev);
	u32 left, status;
	time64_t now;
	int ret;

	ret = qcom_rtc_glink_tad(rtc_glink, RTC_GLINK_TAD_TIV, 0, &left);
	if (ret)
		return ret;

	ret = qcom_rtc_glink_tad(rtc_glink, RTC_GLINK_TAD_GWS, 0, &status);
	if (ret)
		return ret;

	alrm->enabled = left != RTC_GLINK_TAD_DISABLED;
	alrm->pending = status & BIT(0);
	if (alrm->enabled) {
		ret = qcom_rtc_glink_now(dev, &now);
		if (ret)
			return ret;
		rtc_glink->alarm = now + left;
	}
	rtc_time64_to_tm(rtc_glink->alarm, &alrm->time);

	return 0;
}

static int qcom_rtc_glink_set_alarm(struct device *dev,
				    struct rtc_wkalrm *alrm)
{
	struct qcom_rtc_glink *rtc_glink = dev_get_drvdata(dev);
	int ret;

	ret = qcom_rtc_glink_disarm(dev);
	if (ret)
		return ret;

	rtc_glink->alarm = rtc_tm_to_time64(&alrm->time);
	if (!alrm->enabled)
		return 0;

	return qcom_rtc_glink_arm(dev);
}

static int qcom_rtc_glink_alarm_irq_enable(struct device *dev,
					   unsigned int enabled)
{
	if (enabled)
		return qcom_rtc_glink_arm(dev);

	return qcom_rtc_glink_disarm(dev);
}

static void qcom_rtc_glink_alarm_work(struct work_struct *work)
{
	struct qcom_rtc_glink *rtc_glink =
		container_of(work, struct qcom_rtc_glink, alarm_work);
	int ret;

	/* The firmware already stopped the timer; clear its status bits */
	rtc_lock(rtc_glink->rtc);
	ret = qcom_rtc_glink_disarm(rtc_glink->dev);
	rtc_unlock(rtc_glink->rtc);
	if (ret)
		dev_dbg(rtc_glink->dev, "clearing the alarm failed: %d\n", ret);

	rtc_update_irq(rtc_glink->rtc, 1, RTC_IRQF | RTC_AF);
}

static const struct rtc_class_ops qcom_rtc_glink_ro_ops = {
	.read_time = qcom_rtc_glink_read_time,
	.read_alarm = qcom_rtc_glink_read_alarm,
	.set_alarm = qcom_rtc_glink_set_alarm,
	.alarm_irq_enable = qcom_rtc_glink_alarm_irq_enable,
};

static const struct rtc_class_ops qcom_rtc_glink_rw_ops = {
	.read_time = qcom_rtc_glink_read_time,
	.set_time = qcom_rtc_glink_set_time,
	.read_alarm = qcom_rtc_glink_read_alarm,
	.set_alarm = qcom_rtc_glink_set_alarm,
	.alarm_irq_enable = qcom_rtc_glink_alarm_irq_enable,
};

static const struct of_device_id qcom_rtc_glink_of_variants[] = {
	{ .compatible = "qcom,glymur-pmic-glink" },
	{}
};

static int qcom_rtc_glink_probe(struct auxiliary_device *adev,
				const struct auxiliary_device_id *id)
{
	struct device *dev = &adev->dev;
	struct qcom_rtc_glink *rtc_glink;
	int ret;

	if (!of_match_device(qcom_rtc_glink_of_variants, dev->parent))
		return -ENXIO;

	rtc_glink = devm_kzalloc(dev, sizeof(*rtc_glink), GFP_KERNEL);
	if (!rtc_glink)
		return -ENOMEM;

	rtc_glink->dev = dev;

	mutex_init(&rtc_glink->lock);
	spin_lock_init(&rtc_glink->state_lock);
	init_completion(&rtc_glink->ack);
	dev_set_drvdata(dev, rtc_glink);

	rtc_glink->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(rtc_glink->rtc))
		return dev_err_probe(dev, PTR_ERR(rtc_glink->rtc),
				     "failed to allocate RTC device\n");

	/* Before the clients, so that it is cancelled after they are gone */
	ret = devm_work_autocancel(dev, &rtc_glink->alarm_work,
				   qcom_rtc_glink_alarm_work);
	if (ret)
		return ret;

	rtc_glink->client = devm_pmic_glink_client_alloc(dev,
							 PMIC_GLINK_OWNER_GIO,
							 qcom_rtc_glink_callback,
							 qcom_rtc_glink_pdr_notify,
							 rtc_glink);
	if (IS_ERR(rtc_glink->client))
		return dev_err_probe(dev, PTR_ERR(rtc_glink->client),
				     "failed to allocate glink client\n");

	rtc_glink->tad_client = devm_pmic_glink_client_alloc(dev,
							     PMIC_GLINK_OWNER_RTC,
							     qcom_rtc_glink_callback,
							     qcom_rtc_glink_pdr_notify,
							     rtc_glink);
	if (IS_ERR(rtc_glink->tad_client))
		return dev_err_probe(dev, PTR_ERR(rtc_glink->tad_client),
				     "failed to allocate glink client\n");

	pmic_glink_client_register(rtc_glink->client);
	pmic_glink_client_register(rtc_glink->tad_client);

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	/*
	 * As with rtc-pm8xxx, the time may only be set when the DT allows it.
	 * Without .set_time the NTP sync (RTC_SYSTOHC) leaves the RTC alone.
	 */
	if (of_property_read_bool(dev->parent->of_node, "allow-set-time"))
		rtc_glink->rtc->ops = &qcom_rtc_glink_rw_ops;
	else
		rtc_glink->rtc->ops = &qcom_rtc_glink_ro_ops;

	rtc_glink->rtc->range_min = RTC_TIMESTAMP_BEGIN_2000;
	rtc_glink->rtc->range_max = RTC_TIMESTAMP_END_2099;
	clear_bit(RTC_FEATURE_UPDATE_INTERRUPT, rtc_glink->rtc->features);

	return devm_rtc_register_device(rtc_glink->rtc);
}

static const struct auxiliary_device_id qcom_rtc_glink_id_table[] = {
	{ .name = "pmic_glink.rtc-glink" },
	{}
};

MODULE_DEVICE_TABLE(auxiliary, qcom_rtc_glink_id_table);

static struct auxiliary_driver qcom_rtc_glink_driver = {
	.name = "qcom_pmic_rtc_glink",
	.id_table = qcom_rtc_glink_id_table,
	.probe = qcom_rtc_glink_probe,
};

module_auxiliary_driver(qcom_rtc_glink_driver);
MODULE_DESCRIPTION("Qualcomm PMIC GLINK RTC driver");
MODULE_LICENSE("GPL");
