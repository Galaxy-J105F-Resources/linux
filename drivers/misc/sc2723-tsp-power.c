// SPDX-License-Identifier: GPL-2.0
/*
 * Touch panel supply of the Samsung SM-J105F: the SC2723 PMIC's VDDSIM2
 * rail at 3.3 V, reached over the SC9830 ADI bus. There is no regulator
 * driver for this PMIC; this switches just that one rail, through the
 * shared locked ADI access.
 */
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/mfd/sc2723-adi.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define LDO_PD_CTRL		0x40038814	/* power-down bits */
#define VDDSIM2_PD		BIT(3)
#define LDO_SIM_VOL		0x4003882c	/* VDDSIM2 in the high byte */
#define VDDSIM2_VOL		GENMASK(15, 8)
/* 1.2 V + value * 10 mV */
#define VDDSIM2_3V3		210

static void sc2723_tsp_power_off(void *unused)
{
	sc2723_adi_update(LDO_PD_CTRL, VDDSIM2_PD, VDDSIM2_PD);
}

static int sc2723_tsp_power_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret;

	/* Voltage first, while the rail may still be off. */
	ret = sc2723_adi_update(LDO_SIM_VOL, VDDSIM2_VOL,
				FIELD_PREP(VDDSIM2_VOL, VDDSIM2_3V3));
	if (ret)
		return dev_err_probe(dev, ret, "cannot set the voltage\n");
	ret = sc2723_adi_update(LDO_PD_CTRL, VDDSIM2_PD, 0);
	if (ret) {
		sc2723_tsp_power_off(NULL);
		return dev_err_probe(dev, ret, "cannot switch the rail on\n");
	}
	ret = devm_add_action_or_reset(dev, sc2723_tsp_power_off, NULL);
	if (ret)
		return ret;
	msleep(200);		/* the touch controller boots */
	dev_info(dev, "touch panel supply on\n");
	return 0;
}

static const struct of_device_id sc2723_tsp_power_of_match[] = {
	{ .compatible = "sprd,sc2723-tsp-power" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc2723_tsp_power_of_match);

static struct platform_driver sc2723_tsp_power_driver = {
	.probe = sc2723_tsp_power_probe,
	.driver = {
		.name = "sc2723-tsp-power",
		.of_match_table = sc2723_tsp_power_of_match,
	},
};
module_platform_driver(sc2723_tsp_power_driver);

MODULE_DESCRIPTION("SM-J105F touch panel supply (SC2723 VDDSIM2)");
MODULE_LICENSE("GPL");
