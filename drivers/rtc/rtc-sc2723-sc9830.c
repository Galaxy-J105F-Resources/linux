// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC2723 PMIC RTC driver for SC9830 / SCX35L
 * The RTC block is at 0x40038080, behind the SC9830 ADI bus.
 */

#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/mfd/sc2723-adi.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/rtc.h>

#define ANA_REG_GLB_ARM_MODULE_EN	0x40038800
#define BIT_ANA_RTC_EN			BIT(1)
#define ANA_REG_GLB_RTC_CLK_EN		0x40038808
#define BIT_RTC_RTC_EN			BIT(1)

#define ANA_RTC_BASE			0x40038080
#define ANA_RTC_SEC_CNT_VALUE		(ANA_RTC_BASE + 0x00)
#define ANA_RTC_MIN_CNT_VALUE		(ANA_RTC_BASE + 0x04)
#define ANA_RTC_HOUR_CNT_VALUE		(ANA_RTC_BASE + 0x08)
#define ANA_RTC_DAY_CNT_VALUE		(ANA_RTC_BASE + 0x0c)

#define ANA_RTC_SEC_CNT_UPD		(ANA_RTC_BASE + 0x10)
#define ANA_RTC_MIN_CNT_UPD		(ANA_RTC_BASE + 0x14)
#define ANA_RTC_HOUR_CNT_UPD		(ANA_RTC_BASE + 0x18)
#define ANA_RTC_DAY_CNT_UPD		(ANA_RTC_BASE + 0x1c)

#define ANA_RTC_INT_RAW_STS		(ANA_RTC_BASE + 0x34)
#define ANA_RTC_INT_CLR			(ANA_RTC_BASE + 0x38)

#define RTC_UPD_TIME_MASK		(BIT(8) | BIT(9) | BIT(10) | BIT(11))
#define RTC_SEC_MASK			0x3f
#define RTC_MIN_MASK			0x3f
#define RTC_HOUR_MASK			0x1f
#define RTC_DAY_MASK			0xffff

struct sc2723_rtc {
	struct mutex lock;
	struct rtc_device *rtc;
};

static int sc2723_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct sc2723_rtc *r = dev_get_drvdata(dev);
	u16 sec = 0, sec2 = 0, min = 0, hour = 0, day = 0;
	time64_t secs;
	int tries = 5, ret;

	mutex_lock(&r->lock);
	do {
		ret = sc2723_adi_read(ANA_RTC_SEC_CNT_VALUE, &sec);
		if (!ret) ret = sc2723_adi_read(ANA_RTC_MIN_CNT_VALUE, &min);
		if (!ret) ret = sc2723_adi_read(ANA_RTC_HOUR_CNT_VALUE, &hour);
		if (!ret) ret = sc2723_adi_read(ANA_RTC_DAY_CNT_VALUE, &day);
		if (!ret) ret = sc2723_adi_read(ANA_RTC_SEC_CNT_VALUE, &sec2);
		if (ret) {
			mutex_unlock(&r->lock);
			return ret;
		}
	} while ((sec & RTC_SEC_MASK) != (sec2 & RTC_SEC_MASK) && --tries > 0);
	mutex_unlock(&r->lock);

	secs = ((time64_t)(day & RTC_DAY_MASK) * 86400LL) +
	       ((time64_t)(hour & RTC_HOUR_MASK) * 3600LL) +
	       ((time64_t)(min & RTC_MIN_MASK) * 60LL) +
	       (time64_t)(sec & RTC_SEC_MASK);
	rtc_time64_to_tm(secs, tm);
	return 0;
}

static int sc2723_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct sc2723_rtc *r = dev_get_drvdata(dev);
	u64 secs;
	u32 rem;
	u16 sec, min, hour, day, rsts = 0;
	int cnt = 0, ret = 0;
	time64_t t = rtc_tm_to_time64(tm);

	if (t < 0)
		return -EINVAL;

	secs = (u64)t;
	secs = div_u64_rem(secs, 60, &rem);
	sec = rem;
	secs = div_u64_rem(secs, 60, &rem);
	min = rem;
	secs = div_u64_rem(secs, 24, &rem);
	hour = rem;
	day = (u16)secs;

	mutex_lock(&r->lock);
	sc2723_adi_write(ANA_RTC_INT_CLR, RTC_UPD_TIME_MASK);
	sc2723_adi_write(ANA_RTC_SEC_CNT_UPD, sec);
	sc2723_adi_write(ANA_RTC_MIN_CNT_UPD, min);
	sc2723_adi_write(ANA_RTC_HOUR_CNT_UPD, hour);
	sc2723_adi_write(ANA_RTC_DAY_CNT_UPD, day);

	do {
		if (!sc2723_adi_read(ANA_RTC_INT_RAW_STS, &rsts) &&
		    (rsts & RTC_UPD_TIME_MASK) == RTC_UPD_TIME_MASK)
			break;
		msleep(10);
	} while (++cnt < 100);

	if (cnt >= 100)
		ret = -ETIMEDOUT;

	sc2723_adi_write(ANA_RTC_INT_CLR, RTC_UPD_TIME_MASK);
	mutex_unlock(&r->lock);
	return ret;
}

static const struct rtc_class_ops sc2723_rtc_ops = {
	.read_time = sc2723_rtc_read_time,
	.set_time  = sc2723_rtc_set_time,
};

static int sc2723_rtc_probe(struct platform_device *pdev)
{
	struct sc2723_rtc *r;

	r = devm_kzalloc(&pdev->dev, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;

	mutex_init(&r->lock);

	sc2723_adi_update(ANA_REG_GLB_ARM_MODULE_EN, BIT_ANA_RTC_EN, BIT_ANA_RTC_EN);
	sc2723_adi_update(ANA_REG_GLB_RTC_CLK_EN, BIT_RTC_RTC_EN, BIT_RTC_RTC_EN);

	platform_set_drvdata(pdev, r);

	r->rtc = devm_rtc_allocate_device(&pdev->dev);
	if (IS_ERR(r->rtc))
		return PTR_ERR(r->rtc);

	r->rtc->ops = &sc2723_rtc_ops;
	r->rtc->range_min = 0;
	r->rtc->range_max = (time64_t)RTC_DAY_MASK * 86400LL + 86399LL;

	return devm_rtc_register_device(r->rtc);
}

static const struct of_device_id sc2723_rtc_of_match[] = {
	{ .compatible = "sprd,sc2723-rtc-sc9830" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc2723_rtc_of_match);

static struct platform_driver sc2723_rtc_driver = {
	.probe = sc2723_rtc_probe,
	.driver = {
		.name = "sc2723-rtc-sc9830",
		.of_match_table = sc2723_rtc_of_match,
	},
};
module_platform_driver(sc2723_rtc_driver);

MODULE_DESCRIPTION("Spreadtrum SC2723 PMIC RTC driver for SC9830");
MODULE_LICENSE("GPL");
