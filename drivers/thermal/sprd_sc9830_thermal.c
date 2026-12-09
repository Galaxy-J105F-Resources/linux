// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC9830 / SCX35L SoC thermal sensor driver
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/thermal.h>

#define REG_AON_APB_EB1		0x0004
#define BIT_THM_EB		BIT(1)
#define REG_AON_APB_RST1	0x000c
#define BIT_THM_SOFT_RST	BIT(1)
#define REG_AON_APB_RTC_EB	0x0010
/* The sensors' 32 kHz clocks; without them nothing is ever sampled. */
#define BITS_THM_RTC_EB		GENMASK(14, 10)

#define THM_CTRL		0x0000
#define THM_INT_CTRL		0x0004
#define SENSOR_CTRL		0x0020
#define SENSOR_DET_PERI		0x0024
#define SENSOR_INT_CTRL		0x0028
#define SENSOR_MON_PERI		0x0058
#define SENSOR_MON_CTL		0x005c
#define SENSOR_TEMPER0_READ	0x0060
#define SENSOR2_CTRL		0x0120
#define RAW_READ_RANGE_MSK	0x7fff

#define TEMP_LOW		(-40000)
#define TEMP_HIGH		120000
#define RAW_DATA_LOW		623
#define RAW_DATA_HIGH		1030
#define RAW_ADC_LOW		550
#define RAW_ADC_HIGH		1200
#define TEMP_CRITICAL		105000
/* Several of the sensor's own sampling periods. */
#define TEMP_CONFIRM_MS		2000

struct sc9830_thm {
	void __iomem *base;
	struct thermal_zone_device *tzd;
	unsigned long hot_since;	/* 0 while below critical */
};

static int sc9830_thm_get_temp(struct thermal_zone_device *tzd, int *temp)
{
	struct sc9830_thm *thm = thermal_zone_device_priv(tzd);
	u32 raw = readl_relaxed(thm->base + SENSOR_TEMPER0_READ) & RAW_READ_RANGE_MSK;
	int value;

	/* No sample yet, or nonsense: better no value than a made up one. */
	if (raw < RAW_ADC_LOW || raw > RAW_ADC_HIGH)
		return -EAGAIN;

	value = TEMP_LOW + ((int)raw - RAW_DATA_LOW) * (TEMP_HIGH - TEMP_LOW) /
		(RAW_DATA_HIGH - RAW_DATA_LOW);

	/*
	 * Critical powers the machine off, and this sensor is not calibrated:
	 * one odd sample must not do that. Believe it once it has lasted; until
	 * then there is no value, and the core asks again shortly.
	 */
	if (value < TEMP_CRITICAL) {
		thm->hot_since = 0;
	} else {
		if (!thm->hot_since)
			thm->hot_since = jiffies | 1;
		if (time_before(jiffies, thm->hot_since +
					 msecs_to_jiffies(TEMP_CONFIRM_MS)))
			return -EAGAIN;
	}

	*temp = value;
	return 0;
}

static void sc9830_thm_rmw(void __iomem *reg, u32 clear, u32 set)
{
	writel_relaxed((readl_relaxed(reg) & ~clear) | set, reg);
}

/* The order and values follow the vendor's sprd_ddie_thm.c. */
static int sc9830_thm_start(struct sc9830_thm *thm, struct regmap *aon_apb)
{
	void __iomem *base = thm->base;
	int ret;

	ret = regmap_set_bits(aon_apb, REG_AON_APB_EB1, BIT_THM_EB);
	if (ret)
		return ret;
	regmap_set_bits(aon_apb, REG_AON_APB_RTC_EB, BITS_THM_RTC_EB);
	regmap_set_bits(aon_apb, REG_AON_APB_RST1, BIT_THM_SOFT_RST);
	udelay(100);
	regmap_clear_bits(aon_apb, REG_AON_APB_RST1, BIT_THM_SOFT_RST);

	sc9830_thm_rmw(base + THM_CTRL, 0, 0x3);
	sc9830_thm_rmw(base + THM_INT_CTRL, 0, 0x1);
	writel_relaxed(0, base + SENSOR_INT_CTRL);
	sc9830_thm_rmw(base + SENSOR_DET_PERI, 0, 0x4000);
	sc9830_thm_rmw(base + SENSOR_MON_CTL, 0, 0x21);
	sc9830_thm_rmw(base + SENSOR_MON_PERI, 0x100, 0x400);
	sc9830_thm_rmw(base + SENSOR2_CTRL, 0, 0x30);
	sc9830_thm_rmw(base + SENSOR_CTRL, 0x30, 0x39);	/* 0x08 loads them */
	udelay(100);
	sc9830_thm_rmw(base + SENSOR_CTRL, 0, 0x31);
	return 0;
}

static const struct thermal_zone_device_ops sc9830_thm_ops = {
	.get_temp = sc9830_thm_get_temp,
};

static const struct thermal_trip sc9830_thm_trips[] = {
	{ .temperature = 85000, .hysteresis = 5000, .type = THERMAL_TRIP_HOT },
	{ .temperature = TEMP_CRITICAL, .hysteresis = 5000, .type = THERMAL_TRIP_CRITICAL },
};

static int sc9830_thm_probe(struct platform_device *pdev)
{
	struct sc9830_thm *thm;
	struct regmap *aon_apb;
	int ret;

	thm = devm_kzalloc(&pdev->dev, sizeof(*thm), GFP_KERNEL);
	if (!thm)
		return -ENOMEM;

	thm->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(thm->base))
		return PTR_ERR(thm->base);

	aon_apb = syscon_regmap_lookup_by_phandle(pdev->dev.of_node, "sprd,aon-apb");
	if (IS_ERR(aon_apb))
		return PTR_ERR(aon_apb);
	ret = sc9830_thm_start(thm, aon_apb);
	if (ret)
		return ret;

	thm->tzd = thermal_zone_device_register_with_trips("sc9830-soc",
							   sc9830_thm_trips,
							   ARRAY_SIZE(sc9830_thm_trips),
							   thm, &sc9830_thm_ops,
							   NULL, 0, 5000);
	if (IS_ERR(thm->tzd))
		return PTR_ERR(thm->tzd);

	thermal_zone_device_enable(thm->tzd);
	platform_set_drvdata(pdev, thm);
	dev_info(&pdev->dev, "SC9830 SoC thermal sensor registered\n");
	return 0;
}

static void sc9830_thm_remove(struct platform_device *pdev)
{
	struct sc9830_thm *thm = platform_get_drvdata(pdev);

	thermal_zone_device_unregister(thm->tzd);
}

static const struct of_device_id sc9830_thm_of_match[] = {
	{ .compatible = "sprd,sc9830-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc9830_thm_of_match);

static struct platform_driver sc9830_thm_driver = {
	.probe = sc9830_thm_probe,
	.remove = sc9830_thm_remove,
	.driver = {
		.name = "sprd-sc9830-thermal",
		.of_match_table = sc9830_thm_of_match,
	},
};
module_platform_driver(sc9830_thm_driver);

MODULE_DESCRIPTION("Spreadtrum SC9830 SoC thermal sensor driver");
MODULE_LICENSE("GPL");
