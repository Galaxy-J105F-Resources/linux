// SPDX-License-Identifier: GPL-2.0
/*
 * Touch panel supply of the Samsung SM-J105F: the SC2723 PMIC's VDDSIM2
 * rail at 3.3 V, reached over the SC9830 ADI bus. There is no regulator
 * driver for this PMIC; this switches just that one rail.
 */
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define ADI_PHYS		0x40030000
#define ADI_RD_CMD		0x24
#define ADI_RD_DATA		0x28
#define ADI_FIFO_STS		0x2c
#define ADI_RD_BUSY		BIT(31)
#define ADI_RD_ADDR		GENMASK(30, 16)
#define ADI_FIFO_EMPTY		BIT(10)
#define ADI_FIFO_FULL		BIT(11)

#define LDO_PD_CTRL		0x40038814	/* power-down bits */
#define VDDSIM2_PD		BIT(3)
#define LDO_SIM_VOL		0x4003882c	/* VDDSIM2 in the high byte */
#define VDDSIM2_VOL		GENMASK(15, 8)
/* 1.2 V + value * 10 mV */
#define VDDSIM2_3V3		210

/*
 * Other drivers share the ADI read port without a common lock, so a read
 * can come back with someone else's register: check the address.
 */
static int adi_read(void __iomem *adi, u32 reg, u16 *val)
{
	int tries;

	for (tries = 0; tries < 5; tries++) {
		u32 rd;

		writel(reg & 0xffff, adi + ADI_RD_CMD);
		if (readl_poll_timeout_atomic(adi + ADI_RD_DATA, rd,
					      !(rd & ADI_RD_BUSY), 1, 2000))
			continue;
		if (FIELD_GET(ADI_RD_ADDR, rd) != (reg & 0x7fff))
			continue;
		*val = rd;
		return 0;
	}
	return -EIO;
}

/* Change the bits in @mask and make sure the register ended up as meant. */
static int adi_update(void __iomem *adi, u32 reg, u16 mask, u16 bits)
{
	u16 old, want, now;
	u32 sts;
	int ret;

	ret = adi_read(adi, reg, &old);
	if (ret)
		return ret;
	want = (old & ~mask) | bits;
	if (want == old)
		return 0;
	ret = readl_poll_timeout_atomic(adi + ADI_FIFO_STS, sts,
					!(sts & ADI_FIFO_FULL), 1, 2000);
	if (ret)
		return ret;
	writel(want, adi + (reg - ADI_PHYS));
	ret = readl_poll_timeout_atomic(adi + ADI_FIFO_STS, sts,
					sts & ADI_FIFO_EMPTY, 1, 2000);
	if (ret)
		return ret;
	ret = adi_read(adi, reg, &now);
	if (ret)
		return ret;
	return now == want ? 0 : -EIO;
}

static void sc2723_tsp_power_off(void *adi)
{
	adi_update((void __iomem *)adi, LDO_PD_CTRL, VDDSIM2_PD, VDDSIM2_PD);
}

static int sc2723_tsp_power_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *adi;
	int ret;

	adi = devm_ioremap(dev, ADI_PHYS, 0x10000);
	if (!adi)
		return -ENOMEM;

	/* Voltage first, while the rail may still be off. */
	ret = adi_update(adi, LDO_SIM_VOL, VDDSIM2_VOL,
			 FIELD_PREP(VDDSIM2_VOL, VDDSIM2_3V3));
	if (ret)
		return dev_err_probe(dev, ret, "cannot set the voltage\n");
	ret = adi_update(adi, LDO_PD_CTRL, VDDSIM2_PD, 0);
	if (ret) {
		sc2723_tsp_power_off((void __force *)adi);
		return dev_err_probe(dev, ret, "cannot switch the rail on\n");
	}
	ret = devm_add_action_or_reset(dev, sc2723_tsp_power_off,
				       (void __force *)adi);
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
