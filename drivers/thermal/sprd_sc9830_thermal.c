// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC9830 / SCX35L SoC thermal sensor driver
 */

#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/thermal.h>

#define REG_AON_APB_EB1		0x0004
#define BIT_THM_EB		BIT(1)

#define THM_CTRL		0x0000
#define SENSOR_CTRL		0x0020
#define SENSOR_MON_CTL		0x005c
#define SENSOR_TEMPER0_READ	0x0060
#define RAW_READ_RANGE_MSK	0x7fff

#define TEMP_LOW		(-40000)
#define TEMP_HIGH		120000
#define RAW_DATA_LOW		623
#define RAW_DATA_HIGH		1030
#define RAW_ADC_LOW		550
#define RAW_ADC_HIGH		1200

struct sc9830_thm {
	void __iomem *base;
	struct thermal_zone_device *tzd;
};

static int sc9830_thm_get_temp(struct thermal_zone_device *tzd, int *temp)
{
	struct sc9830_thm *thm = thermal_zone_device_priv(tzd);
	u32 raw = readl_relaxed(thm->base + SENSOR_TEMPER0_READ) & RAW_READ_RANGE_MSK;

	if (raw < RAW_ADC_LOW || raw > RAW_ADC_HIGH) {
		*temp = 35000;
		return 0;
	}

	*temp = TEMP_LOW + ((int)raw - RAW_DATA_LOW) * (TEMP_HIGH - TEMP_LOW) /
		(RAW_DATA_HIGH - RAW_DATA_LOW);
	return 0;
}

static const struct thermal_zone_device_ops sc9830_thm_ops = {
	.get_temp = sc9830_thm_get_temp,
};

static const struct thermal_trip sc9830_thm_trips[] = {
	{ .temperature = 85000, .hysteresis = 5000, .type = THERMAL_TRIP_HOT },
	{ .temperature = 105000, .hysteresis = 5000, .type = THERMAL_TRIP_CRITICAL },
};

static int sc9830_thm_probe(struct platform_device *pdev)
{
	struct sc9830_thm *thm;
	struct regmap *aon_apb;

	thm = devm_kzalloc(&pdev->dev, sizeof(*thm), GFP_KERNEL);
	if (!thm)
		return -ENOMEM;

	thm->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(thm->base))
		return PTR_ERR(thm->base);

	aon_apb = syscon_regmap_lookup_by_phandle(pdev->dev.of_node, "sprd,aon-apb");
	if (!IS_ERR(aon_apb))
		regmap_update_bits(aon_apb, REG_AON_APB_EB1, BIT_THM_EB, BIT_THM_EB);

	writel_relaxed(0x3, thm->base + THM_CTRL);
	writel_relaxed(0x1, thm->base + SENSOR_CTRL);
	writel_relaxed(0x1, thm->base + SENSOR_MON_CTL);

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
