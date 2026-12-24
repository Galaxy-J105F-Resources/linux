// SPDX-License-Identifier: GPL-2.0
/*
 * SD card LDO regulators (VDDSDCORE, VDDSDIO) of the Spreadtrum SC2723 PMIC
 * reached over the SC9830 ADI bus.
 */
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/mfd/sc2723-adi.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define LDO_PD_CTRL		0x40038814
#define LDO_SDCORE_PD		BIT(10)
#define LDO_SDIO_PD		BIT(0)

#define LDO_SDIO_VOL_REG	0x40038828	/* low byte */
#define LDO_SDIO_VOL_MASK	GENMASK(7, 0)
#define LDO_SDCORE_VOL_REG	0x40038830	/* high byte */
#define LDO_SDCORE_VOL_MASK	GENMASK(15, 8)

struct sc2723_sd_reg_info {
	u32 pd_reg;
	u16 pd_mask;
	u32 vol_reg;
	u16 vol_mask;
};

static int sc2723_sd_enable(struct regulator_dev *rdev)
{
	const struct sc2723_sd_reg_info *info = rdev_get_drvdata(rdev);

	return sc2723_adi_update(info->pd_reg, info->pd_mask, 0);
}

static int sc2723_sd_disable(struct regulator_dev *rdev)
{
	const struct sc2723_sd_reg_info *info = rdev_get_drvdata(rdev);

	return sc2723_adi_update(info->pd_reg, info->pd_mask, info->pd_mask);
}

static int sc2723_sd_is_enabled(struct regulator_dev *rdev)
{
	const struct sc2723_sd_reg_info *info = rdev_get_drvdata(rdev);
	u16 val;
	int ret;

	ret = sc2723_adi_read(info->pd_reg, &val);
	if (ret)
		return ret;
	return !(val & info->pd_mask);
}

static int sc2723_sd_set_voltage_sel(struct regulator_dev *rdev, unsigned int sel)
{
	const struct sc2723_sd_reg_info *info = rdev_get_drvdata(rdev);
	unsigned int shift = __ffs(info->vol_mask);

	return sc2723_adi_update(info->vol_reg, info->vol_mask,
				 (sel << shift) & info->vol_mask);
}

static int sc2723_sd_get_voltage_sel(struct regulator_dev *rdev)
{
	const struct sc2723_sd_reg_info *info = rdev_get_drvdata(rdev);
	unsigned int shift = __ffs(info->vol_mask);
	u16 val;
	int ret;

	ret = sc2723_adi_read(info->vol_reg, &val);
	if (ret)
		return ret;
	return (val & info->vol_mask) >> shift;
}

static const struct regulator_ops sc2723_sd_ops = {
	.enable = sc2723_sd_enable,
	.disable = sc2723_sd_disable,
	.is_enabled = sc2723_sd_is_enabled,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.set_voltage_sel = sc2723_sd_set_voltage_sel,
	.get_voltage_sel = sc2723_sd_get_voltage_sel,
};

enum {
	SC2723_SD_REG_SDCORE,
	SC2723_SD_REG_SDIO,
	SC2723_SD_REG_COUNT,
};

static const struct sc2723_sd_reg_info sc2723_sd_info[SC2723_SD_REG_COUNT] = {
	[SC2723_SD_REG_SDCORE] = {
		.pd_reg = LDO_PD_CTRL,
		.pd_mask = LDO_SDCORE_PD,
		.vol_reg = LDO_SDCORE_VOL_REG,
		.vol_mask = LDO_SDCORE_VOL_MASK,
	},
	[SC2723_SD_REG_SDIO] = {
		.pd_reg = LDO_PD_CTRL,
		.pd_mask = LDO_SDIO_PD,
		.vol_reg = LDO_SDIO_VOL_REG,
		.vol_mask = LDO_SDIO_VOL_MASK,
	},
};

static const struct regulator_desc sc2723_sd_desc[SC2723_SD_REG_COUNT] = {
	[SC2723_SD_REG_SDCORE] = {
		.name = "vddsdcore",
		.of_match = "vddsdcore",
		.id = SC2723_SD_REG_SDCORE,
		.ops = &sc2723_sd_ops,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.n_voltages = 256,
		.min_uV = 1200000,
		.uV_step = 10000,
		.enable_time = 1000,
	},
	[SC2723_SD_REG_SDIO] = {
		.name = "vddsdio",
		.of_match = "vddsdio",
		.id = SC2723_SD_REG_SDIO,
		.ops = &sc2723_sd_ops,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.n_voltages = 256,
		.min_uV = 1200000,
		.uV_step = 10000,
		.enable_time = 1000,
	},
};

static int sc2723_sd_regulator_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config cfg = {
		.dev = dev,
	};
	struct regulator_dev *rdev;
	int i;

	for (i = 0; i < SC2723_SD_REG_COUNT; i++) {
		cfg.driver_data = (void *)&sc2723_sd_info[i];
		rdev = devm_regulator_register(dev, &sc2723_sd_desc[i], &cfg);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     sc2723_sd_desc[i].name);
	}

	return 0;
}

static const struct of_device_id sc2723_sd_regulator_of_match[] = {
	{ .compatible = "sprd,sc2723-sd-regulators" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc2723_sd_regulator_of_match);

static struct platform_driver sc2723_sd_regulator_driver = {
	.probe = sc2723_sd_regulator_probe,
	.driver = {
		.name = "sc2723-sd-regulator",
		.of_match_table = sc2723_sd_regulator_of_match,
	},
};
module_platform_driver(sc2723_sd_regulator_driver);

MODULE_DESCRIPTION("SC2723 PMIC SD card regulators (VDDSDCORE, VDDSDIO)");
MODULE_LICENSE("GPL");
