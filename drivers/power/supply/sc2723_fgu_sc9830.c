// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC2723 PMIC Fuel Gauge Unit (FGU) driver for SC9830/SCX35L
 * Exposes /sys/class/power_supply/battery (capacity, voltage_now, current_now, status).
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>

#define SC9830_ADI_PHYS			0x40030000
#define SC9830_ADI_SIZE			0x10000
#define REG_ADI_RD_CMD			0x24
#define REG_ADI_RD_DATA			0x28
#define REG_ADI_FIFO_STS		0x2c
#define BIT_ADI_RD_BUSY			BIT(31)
#define BIT_ADI_FIFO_EMPTY		BIT(10)
#define BIT_ADI_FIFO_FULL		BIT(11)

#define ANA_REG_GLB_ARM_MODULE_EN	0x40038800
#define BIT_ANA_FGU_EN			BIT(8)
#define ANA_REG_GLB_RTC_CLK_EN		0x40038808
#define BIT_RTC_FGU_EN			BIT(7)
#define BIT_RTC_FGUA_EN			BIT(6)

#define REG_FGU_VOLT_VAL		0x40038520
#define REG_FGU_CURT_VAL		0x4003852c

#define FGU_VOL_1000MV_ADC		678
#define FGU_CUR_1000MA_ADC		2872
#define FGU_CUR_0MA_ADC			0x2000
#define FGU_RINT_MOHM			400

struct ocv_point {
	int ocv_mv;
	int soc;
};

/* Samsung SM-J105F (j1minilte) calibrated OCV table from stock DTS */
static const struct ocv_point j1minilte_ocv_table[] = {
	{ 4285, 100 }, { 4237, 95 }, { 4183, 90 }, { 4131, 85 },
	{ 4082,  80 }, { 4036, 75 }, { 3982, 70 }, { 3954, 65 },
	{ 3905,  60 }, { 3863, 55 }, { 3835, 50 }, { 3814, 45 },
	{ 3797,  40 }, { 3784, 35 }, { 3774, 30 }, { 3764, 25 },
	{ 3743,  20 }, { 3705, 15 }, { 3688, 10 }, { 3658,  5 },
	{ 3400,   0 },
};

struct sc2723_fgu {
	struct device *dev;
	void __iomem *adi_base;
	struct mutex lock;
	struct power_supply *psy;
};

static int sc9830_adi_read(struct sc2723_fgu *fgu, u32 paddr, u16 *val)
{
	int timeout = 2000;
	u32 rd;

	mutex_lock(&fgu->lock);
	writel_relaxed(paddr & 0xffff, fgu->adi_base + REG_ADI_RD_CMD);
	do {
		rd = readl_relaxed(fgu->adi_base + REG_ADI_RD_DATA);
		if (!(rd & BIT_ADI_RD_BUSY)) {
			*val = rd & 0xffff;
			mutex_unlock(&fgu->lock);
			return 0;
		}
		udelay(1);
	} while (--timeout > 0);
	mutex_unlock(&fgu->lock);
	return -ETIMEDOUT;
}

static int sc9830_adi_write(struct sc2723_fgu *fgu, u32 paddr, u16 val)
{
	int timeout = 2000;

	mutex_lock(&fgu->lock);
	while (readl_relaxed(fgu->adi_base + REG_ADI_FIFO_STS) & BIT_ADI_FIFO_FULL) {
		if (--timeout <= 0) {
			mutex_unlock(&fgu->lock);
			return -ETIMEDOUT;
		}
		udelay(1);
	}
	writel_relaxed(val, fgu->adi_base + (paddr - SC9830_ADI_PHYS));
	timeout = 2000;
	while (!(readl_relaxed(fgu->adi_base + REG_ADI_FIFO_STS) & BIT_ADI_FIFO_EMPTY)) {
		if (--timeout <= 0)
			break;
		udelay(1);
	}
	mutex_unlock(&fgu->lock);
	return 0;
}

static int sc2723_fgu_read_vbat_mv(struct sc2723_fgu *fgu, int *mv)
{
	u16 raw = 0;
	int ret = sc9830_adi_read(fgu, REG_FGU_VOLT_VAL, &raw);

	if (ret)
		return ret;
	*mv = ((int)(raw & 0x1fff) * 1000) / FGU_VOL_1000MV_ADC;
	return 0;
}

static int sc2723_fgu_read_cur_ma(struct sc2723_fgu *fgu, int *ma)
{
	u16 raw = 0;
	int ret = sc9830_adi_read(fgu, REG_FGU_CURT_VAL, &raw);

	if (ret)
		return ret;
	*ma = (((int)(raw & 0x3fff) - FGU_CUR_0MA_ADC) * 1000) / FGU_CUR_1000MA_ADC;
	return 0;
}

static int ocv_to_soc(int ocv_mv)
{
	int i, n = ARRAY_SIZE(j1minilte_ocv_table);

	if (ocv_mv >= j1minilte_ocv_table[0].ocv_mv)
		return 100;
	if (ocv_mv <= j1minilte_ocv_table[n - 1].ocv_mv)
		return 0;

	for (i = 0; i < n - 1; i++) {
		int v_hi = j1minilte_ocv_table[i].ocv_mv;
		int v_lo = j1minilte_ocv_table[i + 1].ocv_mv;
		int s_hi = j1minilte_ocv_table[i].soc;
		int s_lo = j1minilte_ocv_table[i + 1].soc;

		if (ocv_mv >= v_lo)
			return s_lo + ((ocv_mv - v_lo) * (s_hi - s_lo)) / (v_hi - v_lo);
	}
	return 0;
}

static int sc2723_fgu_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct sc2723_fgu *fgu = power_supply_get_drvdata(psy);
	int mv = 0, ma = 0, ocv, soc, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = POWER_SUPPLY_HEALTH_GOOD;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = sc2723_fgu_read_vbat_mv(fgu, &mv);
		if (ret)
			return ret;
		val->intval = mv * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = sc2723_fgu_read_cur_ma(fgu, &ma);
		if (ret)
			return ret;
		val->intval = ma * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = sc2723_fgu_read_vbat_mv(fgu, &mv);
		if (ret)
			return ret;
		if (sc2723_fgu_read_cur_ma(fgu, &ma))
			ma = 0;
		ocv = mv - (ma * FGU_RINT_MOHM) / 1000;
		val->intval = ocv_to_soc(ocv);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		ret = sc2723_fgu_read_vbat_mv(fgu, &mv);
		if (ret)
			return ret;
		if (sc2723_fgu_read_cur_ma(fgu, &ma))
			ma = 0;
		ocv = mv - (ma * FGU_RINT_MOHM) / 1000;
		soc = ocv_to_soc(ocv);
		if (soc >= 100 && ma >= -20)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (ma > 20)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if (ma < -20)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	default:
		return -EINVAL;
	}
}

static enum power_supply_property sc2723_fgu_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_HEALTH,
};

static const struct power_supply_desc sc2723_fgu_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sc2723_fgu_props,
	.num_properties = ARRAY_SIZE(sc2723_fgu_props),
	.get_property = sc2723_fgu_get_property,
};

static int sc2723_fgu_probe(struct platform_device *pdev)
{
	struct sc2723_fgu *fgu;
	struct power_supply_config psy_cfg = {};
	u16 reg = 0;
	int mv = 0, ma = 0;

	fgu = devm_kzalloc(&pdev->dev, sizeof(*fgu), GFP_KERNEL);
	if (!fgu)
		return -ENOMEM;

	fgu->dev = &pdev->dev;
	mutex_init(&fgu->lock);
	fgu->adi_base = devm_ioremap(&pdev->dev, SC9830_ADI_PHYS, SC9830_ADI_SIZE);
	if (!fgu->adi_base)
		return -ENOMEM;

	/* Ensure SC2723 FGU block & RTC clocks are enabled */
	if (!sc9830_adi_read(fgu, ANA_REG_GLB_ARM_MODULE_EN, &reg))
		sc9830_adi_write(fgu, ANA_REG_GLB_ARM_MODULE_EN, reg | BIT_ANA_FGU_EN);
	if (!sc9830_adi_read(fgu, ANA_REG_GLB_RTC_CLK_EN, &reg))
		sc9830_adi_write(fgu, ANA_REG_GLB_RTC_CLK_EN,
				 reg | BIT_RTC_FGU_EN | BIT_RTC_FGUA_EN);

	psy_cfg.drv_data = fgu;
	psy_cfg.fwnode = dev_fwnode(&pdev->dev);
	fgu->psy = devm_power_supply_register(&pdev->dev, &sc2723_fgu_desc, &psy_cfg);
	if (IS_ERR(fgu->psy))
		return PTR_ERR(fgu->psy);

	sc2723_fgu_read_vbat_mv(fgu, &mv);
	sc2723_fgu_read_cur_ma(fgu, &ma);
	dev_info(&pdev->dev, "SC2723 FGU battery ready: %d mV, %d mA (%d%%)\n",
		 mv, ma, ocv_to_soc(mv - (ma * FGU_RINT_MOHM) / 1000));
	return 0;
}

static const struct of_device_id sc2723_fgu_of_match[] = {
	{ .compatible = "sprd,sc2723-fgu-sc9830" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc2723_fgu_of_match);

static struct platform_driver sc2723_fgu_driver = {
	.probe = sc2723_fgu_probe,
	.driver = {
		.name = "sc2723-fgu-sc9830",
		.of_match_table = sc2723_fgu_of_match,
	},
};
module_platform_driver(sc2723_fgu_driver);

MODULE_DESCRIPTION("Spreadtrum SC2723 Fuel Gauge Unit driver for SC9830");
MODULE_LICENSE("GPL");
