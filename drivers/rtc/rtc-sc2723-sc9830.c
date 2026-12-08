// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC2723 PMIC RTC driver for SC9830 / SCX35L
 * Talks directly to the SC2723 RTC block (0x40038080) over SC9830 ADI.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/rtc.h>

#define SC9830_ADI_PHYS			0x40030000
#define SC9830_ADI_SIZE			0x10000
#define REG_ADI_RD_CMD			0x24
#define REG_ADI_RD_DATA			0x28
#define REG_ADI_FIFO_STS		0x2c
#define BIT_ADI_RD_BUSY			BIT(31)
#define BIT_ADI_FIFO_EMPTY		BIT(10)
#define BIT_ADI_FIFO_FULL		BIT(11)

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
	void __iomem *adi_base;
	struct mutex lock;
	struct rtc_device *rtc;
};

static int sc9830_adi_read(struct sc2723_rtc *r, u32 paddr, u16 *val)
{
	int timeout = 2000;
	u32 rd;

	writel_relaxed(paddr & 0xffff, r->adi_base + REG_ADI_RD_CMD);
	do {
		rd = readl_relaxed(r->adi_base + REG_ADI_RD_DATA);
		if (!(rd & BIT_ADI_RD_BUSY)) {
			*val = rd & 0xffff;
			return 0;
		}
		udelay(1);
	} while (--timeout > 0);
	return -ETIMEDOUT;
}

static int sc9830_adi_write(struct sc2723_rtc *r, u32 paddr, u16 val)
{
	int timeout = 2000;

	while (readl_relaxed(r->adi_base + REG_ADI_FIFO_STS) & BIT_ADI_FIFO_FULL) {
		if (--timeout <= 0)
			return -ETIMEDOUT;
		udelay(1);
	}
	writel_relaxed(val, r->adi_base + (paddr - SC9830_ADI_PHYS));
	timeout = 2000;
	while (!(readl_relaxed(r->adi_base + REG_ADI_FIFO_STS) & BIT_ADI_FIFO_EMPTY)) {
		if (--timeout <= 0)
			break;
		udelay(1);
	}
	return 0;
}

static int sc2723_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct sc2723_rtc *r = dev_get_drvdata(dev);
	u16 sec = 0, sec2 = 0, min = 0, hour = 0, day = 0;
	time64_t secs;
	int tries = 5, ret;

	mutex_lock(&r->lock);
	do {
		ret = sc9830_adi_read(r, ANA_RTC_SEC_CNT_VALUE, &sec);
		if (!ret) ret = sc9830_adi_read(r, ANA_RTC_MIN_CNT_VALUE, &min);
		if (!ret) ret = sc9830_adi_read(r, ANA_RTC_HOUR_CNT_VALUE, &hour);
		if (!ret) ret = sc9830_adi_read(r, ANA_RTC_DAY_CNT_VALUE, &day);
		if (!ret) ret = sc9830_adi_read(r, ANA_RTC_SEC_CNT_VALUE, &sec2);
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
	sc9830_adi_write(r, ANA_RTC_INT_CLR, RTC_UPD_TIME_MASK);
	sc9830_adi_write(r, ANA_RTC_SEC_CNT_UPD, sec);
	sc9830_adi_write(r, ANA_RTC_MIN_CNT_UPD, min);
	sc9830_adi_write(r, ANA_RTC_HOUR_CNT_UPD, hour);
	sc9830_adi_write(r, ANA_RTC_DAY_CNT_UPD, day);

	do {
		if (!sc9830_adi_read(r, ANA_RTC_INT_RAW_STS, &rsts) &&
		    (rsts & RTC_UPD_TIME_MASK) == RTC_UPD_TIME_MASK)
			break;
		msleep(10);
	} while (++cnt < 100);

	if (cnt >= 100)
		ret = -ETIMEDOUT;

	sc9830_adi_write(r, ANA_RTC_INT_CLR, RTC_UPD_TIME_MASK);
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
	u16 reg = 0;

	r = devm_kzalloc(&pdev->dev, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;

	mutex_init(&r->lock);
	r->adi_base = devm_ioremap(&pdev->dev, SC9830_ADI_PHYS, SC9830_ADI_SIZE);
	if (!r->adi_base)
		return -ENOMEM;

	if (!sc9830_adi_read(r, ANA_REG_GLB_ARM_MODULE_EN, &reg))
		sc9830_adi_write(r, ANA_REG_GLB_ARM_MODULE_EN, reg | BIT_ANA_RTC_EN);
	if (!sc9830_adi_read(r, ANA_REG_GLB_RTC_CLK_EN, &reg))
		sc9830_adi_write(r, ANA_REG_GLB_RTC_CLK_EN, reg | BIT_RTC_RTC_EN);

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
