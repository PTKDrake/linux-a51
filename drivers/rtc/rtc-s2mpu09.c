// SPDX-License-Identifier: GPL-2.0-only
/*
 * Real time clock of the Samsung S2MPU09 PMIC, over the Exynos ACPM firmware
 *
 * Based on drivers/rtc/rtc-s2mpu09.c and drivers/mfd/s2mpu09-irq.c from
 * map220v/kernel_samsung_a51-linux at 9941c7a0f25c:
 * Copyright (c) 2016 Samsung Electronics Co., Ltd
 *
 * The clock runs from the PMIC's own supply, so it keeps the time while the
 * phone is off, and its alarm wakes the SoC through the PMIC's interrupt line.
 * The alarm is the only PMIC interrupt in use: this driver owns the line and
 * keeps every other source masked, as the vendor's interrupt controller does
 * by default.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/rtc.h>

#define S2MPU09_CHAN			2

/* Register banks: the ACPM "type" is the PMIC's speedy address */
#define S2MPU09_TOP			0
#define S2MPU09_PMIC			1
#define S2MPU09_RTC			2

/* TOP bank */
#define TOP_INTSRC_MASK			0x02
#define TOP_INTSRC_PMIC			BIT(0)

/* PMIC bank; reading INT1 to INT5 clears them */
#define PMIC_INT1			0x00
#define PMIC_INT2			0x01
#define PMIC_INT1M			0x05
#define PMIC_INT2M			0x06
#define PMIC_NUM_INT			5
#define PMIC_INT2_RTCA0			BIT(2)

/* RTC bank */
#define RTC_CTRL			0x00
#define RTC_CTRL_24H			BIT(1)
#define RTC_UPDATE			0x02
#define RTC_UPDATE_READ			BIT(0)
#define RTC_UPDATE_WRITE_TIME		BIT(1)
#define RTC_UPDATE_FREEZE		BIT(2)
#define RTC_UPDATE_WRITE_ALARM		BIT(4)
#define RTC_CAPSEL			0x03
#define RTC_CAPSEL_INIT			GENMASK(7, 4)
#define RTC_TIME			0x05
#define RTC_ALARM0			0x0c

#define RTC_HOUR_PM			BIT(6)
#define RTC_ALARM_EN			BIT(7)

enum { SEC, MIN, HOUR, WDAY, MDAY, MON, YEAR, NUM_FIELDS };

#define S2MPU09_XFER_RETRIES		5

struct s2mpu09_rtc {
	struct device *dev;
	struct acpm_handle *acpm;
	struct rtc_device *rtc;
	int irq;
	u8 update;	/* RTC_UPDATE without the self-clearing request bits */
};

static int s2mpu09_rtc_read(struct s2mpu09_rtc *info, u8 bank, u8 reg, u8 *buf,
			    u8 count)
{
	const struct acpm_pmic_ops *ops = &info->acpm->ops->pmic;
	int ret, i;

	for (i = 0; i < S2MPU09_XFER_RETRIES; i++) {
		ret = ops->bulk_read(info->acpm, S2MPU09_CHAN, bank, reg, 0,
				     count, buf);
		if (ret != -EAGAIN)
			break;
		usleep_range(1000, 2000);
	}

	return ret;
}

static int s2mpu09_rtc_write(struct s2mpu09_rtc *info, u8 bank, u8 reg,
			     const u8 *buf, u8 count)
{
	const struct acpm_pmic_ops *ops = &info->acpm->ops->pmic;
	int ret, i;

	for (i = 0; i < S2MPU09_XFER_RETRIES; i++) {
		ret = ops->bulk_write(info->acpm, S2MPU09_CHAN, bank, reg, 0,
				      count, buf);
		if (ret != -EAGAIN)
			break;
		usleep_range(1000, 2000);
	}

	return ret;
}

static int s2mpu09_rtc_write_reg(struct s2mpu09_rtc *info, u8 bank, u8 reg,
				 u8 val)
{
	return s2mpu09_rtc_write(info, bank, reg, &val, 1);
}

/* Moves the counters to the read buffer, or a write buffer to the counters */
static int s2mpu09_rtc_update(struct s2mpu09_rtc *info, u8 request)
{
	int ret;

	ret = s2mpu09_rtc_write_reg(info, S2MPU09_RTC, RTC_UPDATE,
				    info->update | request);
	/* The PMIC takes up to two periods of its 32 kHz clock; as the vendor */
	usleep_range(1000, 1500);

	return ret;
}

static void s2mpu09_rtc_to_tm(const u8 *data, struct rtc_time *tm)
{
	tm->tm_sec = data[SEC] & 0x7f;
	tm->tm_min = data[MIN] & 0x7f;
	tm->tm_hour = data[HOUR] & 0x1f;
	tm->tm_mday = data[MDAY] & 0x1f;
	tm->tm_mon = (data[MON] & 0x0f) - 1;
	tm->tm_year = (data[YEAR] & 0x7f) + 100;
}

static void s2mpu09_rtc_from_tm(const struct rtc_time *tm, u8 *data)
{
	data[SEC] = tm->tm_sec;
	data[MIN] = tm->tm_min;
	data[HOUR] = tm->tm_hour | (tm->tm_hour >= 12 ? RTC_HOUR_PM : 0);
	data[WDAY] = BIT(tm->tm_wday);
	data[MDAY] = tm->tm_mday;
	data[MON] = tm->tm_mon + 1;
	data[YEAR] = tm->tm_year - 100;
}

static int s2mpu09_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct s2mpu09_rtc *info = dev_get_drvdata(dev);
	u8 data[NUM_FIELDS];
	int ret;

	ret = s2mpu09_rtc_update(info, RTC_UPDATE_READ);
	if (ret)
		return ret;

	ret = s2mpu09_rtc_read(info, S2MPU09_RTC, RTC_TIME, data, NUM_FIELDS);
	if (ret)
		return ret;

	s2mpu09_rtc_to_tm(data, tm);

	return 0;
}

static int s2mpu09_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct s2mpu09_rtc *info = dev_get_drvdata(dev);
	u8 data[NUM_FIELDS];
	int ret;

	s2mpu09_rtc_from_tm(tm, data);

	ret = s2mpu09_rtc_write(info, S2MPU09_RTC, RTC_TIME, data, NUM_FIELDS);
	if (ret)
		return ret;

	return s2mpu09_rtc_update(info, RTC_UPDATE_WRITE_TIME);
}

static int s2mpu09_rtc_write_alarm(struct s2mpu09_rtc *info, u8 *data,
				   bool enable)
{
	int ret, i;

	for (i = 0; i < NUM_FIELDS; i++) {
		/* The date says it all, the weekday stays out of the match */
		if (enable && i != WDAY)
			data[i] |= RTC_ALARM_EN;
		else
			data[i] &= ~RTC_ALARM_EN;
	}

	ret = s2mpu09_rtc_write(info, S2MPU09_RTC, RTC_ALARM0, data, NUM_FIELDS);
	if (ret)
		return ret;

	return s2mpu09_rtc_update(info, RTC_UPDATE_WRITE_ALARM);
}

static int s2mpu09_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct s2mpu09_rtc *info = dev_get_drvdata(dev);
	u8 data[NUM_FIELDS];
	int ret;

	ret = s2mpu09_rtc_read(info, S2MPU09_RTC, RTC_ALARM0, data, NUM_FIELDS);
	if (ret)
		return ret;

	s2mpu09_rtc_to_tm(data, &alrm->time);
	alrm->enabled = !!(data[SEC] & RTC_ALARM_EN);

	return 0;
}

static int s2mpu09_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct s2mpu09_rtc *info = dev_get_drvdata(dev);
	u8 data[NUM_FIELDS];
	int ret;

	s2mpu09_rtc_from_tm(&alrm->time, data);

	/* Off while the fields change, or a mix of old and new could match */
	ret = s2mpu09_rtc_write_alarm(info, data, false);
	if (ret || !alrm->enabled)
		return ret;

	return s2mpu09_rtc_write_alarm(info, data, true);
}

static int s2mpu09_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct s2mpu09_rtc *info = dev_get_drvdata(dev);
	u8 data[NUM_FIELDS];
	int ret;

	ret = s2mpu09_rtc_read(info, S2MPU09_RTC, RTC_ALARM0, data, NUM_FIELDS);
	if (ret)
		return ret;

	return s2mpu09_rtc_write_alarm(info, data, enabled);
}

static const struct rtc_class_ops s2mpu09_rtc_ops = {
	.read_time = s2mpu09_rtc_read_time,
	.set_time = s2mpu09_rtc_set_time,
	.read_alarm = s2mpu09_rtc_read_alarm,
	.set_alarm = s2mpu09_rtc_set_alarm,
	.alarm_irq_enable = s2mpu09_rtc_alarm_irq_enable,
};

static irqreturn_t s2mpu09_rtc_irq(int irq, void *data)
{
	struct s2mpu09_rtc *info = data;
	u8 pending[PMIC_NUM_INT];
	int ret;

	ret = s2mpu09_rtc_read(info, S2MPU09_PMIC, PMIC_INT1, pending,
			       PMIC_NUM_INT);
	if (ret) {
		dev_err_ratelimited(info->dev,
				    "failed to read the interrupts: %d\n", ret);
		return IRQ_NONE;
	}

	if (!(pending[PMIC_INT2 - PMIC_INT1] & PMIC_INT2_RTCA0))
		return IRQ_NONE;

	rtc_update_irq(info->rtc, 1, RTC_AF | RTC_IRQF);

	return IRQ_HANDLED;
}

static int s2mpu09_rtc_init_clock(struct s2mpu09_rtc *info)
{
	u8 ctrl, capsel;
	int ret;

	ret = s2mpu09_rtc_read(info, S2MPU09_RTC, RTC_UPDATE, &info->update, 1);
	if (ret)
		return ret;

	info->update &= ~(RTC_UPDATE_READ | RTC_UPDATE_WRITE_TIME |
			  RTC_UPDATE_FREEZE | RTC_UPDATE_WRITE_ALARM);

	ret = s2mpu09_rtc_read(info, S2MPU09_RTC, RTC_CTRL, &ctrl, 1);
	if (ret)
		return ret;

	ret = s2mpu09_rtc_read(info, S2MPU09_RTC, RTC_CAPSEL, &capsel, 1);
	if (ret)
		return ret;

	if ((ctrl & RTC_CTRL_24H) &&
	    (capsel & RTC_CAPSEL_INIT) == RTC_CAPSEL_INIT)
		return 0;

	/* The PMIC lost its supply: binary values, 24 hours a day */
	dev_warn(info->dev, "the clock was reset, its time is wrong\n");

	ret = s2mpu09_rtc_write_reg(info, S2MPU09_RTC, RTC_CTRL, RTC_CTRL_24H);
	if (ret)
		return ret;

	ret = s2mpu09_rtc_update(info, RTC_UPDATE_WRITE_ALARM);
	if (ret)
		return ret;

	return s2mpu09_rtc_write_reg(info, S2MPU09_RTC, RTC_CAPSEL,
				     capsel | RTC_CAPSEL_INIT);
}

static int s2mpu09_rtc_init_irq(struct s2mpu09_rtc *info)
{
	u8 mask[PMIC_NUM_INT] = { 0xff, 0xff, 0xff, 0xff, 0xff };
	u8 pending[PMIC_NUM_INT];
	int ret;

	mask[PMIC_INT2M - PMIC_INT1M] &= ~PMIC_INT2_RTCA0;

	ret = s2mpu09_rtc_write(info, S2MPU09_PMIC, PMIC_INT1M, mask,
				PMIC_NUM_INT);
	if (ret)
		return ret;

	/* What came up before is stale, and it would hold the line */
	ret = s2mpu09_rtc_read(info, S2MPU09_PMIC, PMIC_INT1, pending,
			       PMIC_NUM_INT);
	if (ret)
		return ret;

	return s2mpu09_rtc_write_reg(info, S2MPU09_TOP, TOP_INTSRC_MASK,
				     (u8)~TOP_INTSRC_PMIC);
}

static int s2mpu09_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct s2mpu09_rtc *info;
	int ret;

	info = devm_kzalloc(dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	info->dev = dev;
	platform_set_drvdata(pdev, info);

	info->acpm = devm_acpm_get_by_node(dev, dev->parent->of_node);
	if (IS_ERR(info->acpm))
		return dev_err_probe(dev, PTR_ERR(info->acpm),
				     "failed to get the ACPM handle\n");

	info->irq = platform_get_irq(pdev, 0);
	if (info->irq < 0)
		return info->irq;

	ret = s2mpu09_rtc_init_clock(info);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up the clock\n");

	info->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(info->rtc))
		return PTR_ERR(info->rtc);

	info->rtc->ops = &s2mpu09_rtc_ops;
	info->rtc->range_min = RTC_TIMESTAMP_BEGIN_2000;
	info->rtc->range_max = RTC_TIMESTAMP_END_2099;
	/* An alarm every second would cost two updates each, let users poll */
	clear_bit(RTC_FEATURE_UPDATE_INTERRUPT, info->rtc->features);

	ret = s2mpu09_rtc_init_irq(info);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to set up the interrupt\n");

	ret = devm_request_threaded_irq(dev, info->irq, NULL, s2mpu09_rtc_irq,
					IRQF_ONESHOT, "s2mpu09-rtc", info);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the interrupt\n");

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	ret = devm_pm_set_wake_irq(dev, info->irq);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set the wake interrupt\n");

	return devm_rtc_register_device(info->rtc);
}

static const struct of_device_id s2mpu09_rtc_of_match[] = {
	{ .compatible = "samsung,s2mpu09-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpu09_rtc_of_match);

static struct platform_driver s2mpu09_rtc_driver = {
	.probe = s2mpu09_rtc_probe,
	.driver = {
		.name = "s2mpu09-rtc",
		.of_match_table = s2mpu09_rtc_of_match,
	},
};
module_platform_driver(s2mpu09_rtc_driver);

MODULE_DESCRIPTION("Samsung S2MPU09 real time clock over Exynos ACPM");
MODULE_LICENSE("GPL");
