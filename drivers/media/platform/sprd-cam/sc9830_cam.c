// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC9830 Camera driver (Stage 1: MM power, LDOs, MCLK, SR030PC50 I2C0 probe)
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define SC9830_ADI_PHYS			0x40030000
#define SC9830_ADI_SIZE			0x10000
#define REG_ADI_RD_CMD			0x24
#define REG_ADI_RD_DATA			0x28
#define REG_ADI_FIFO_STS		0x2c
#define BIT_ADI_RD_BUSY			BIT(31)
#define BIT_ADI_FIFO_EMPTY		BIT(10)
#define BIT_ADI_FIFO_FULL		BIT(11)

#define ANA_LDO_PD_CTRL_PHYS		0x40038814
#define BIT_VDDCAMA_PD			BIT(4)	/* 0x10 */
#define BIT_VDDCAMMOT_PD		BIT(7)	/* 0x80 */
#define ANA_LDO_VDDCAMA_VOL_PHYS	0x40038830
#define ANA_LDO_VDDCAMMOT_VOL_PHYS	0x40038834

#define PMU_APB_PHYS			0x402b0000
#define REG_PMU_PD_MM_TOP_CFG		0x1c
#define BIT_PD_MM_TOP_FORCE_SHUTDOWN	BIT(25)
#define REG_PMU_PWR_STATUS0_DBG		0xbc

#define AON_APB_PHYS			0x402e0000
#define REG_AON_APB_EB0			0x00
#define BIT_AON_MM_EB			BIT(25)

#define MM_AHB_PHYS			0x60d00000
#define REG_MM_AHB_EB			0x00
#define BIT_MM_DCAM_EB			BIT(0)
#define BIT_MM_CSI_EB			BIT(4)
#define BIT_MM_CKG_EB			BIT(6)
#define REG_MM_AHB_CKG_EB		0x08
#define BIT_MM_CKG_DCAM_MIPI_EB		BIT(0)
#define BIT_MM_CKG_SENSOR_EB		BIT(2)
#define BIT_MM_CKG_DCAM_EB		BIT(3)

#define MM_CLK_PHYS			0x60e00000
#define REG_MM_CLK_SENSOR		0x24
#define REG_MM_CLK_DCAM			0x2c

#define SR030PC50_I2C_ADDR		0x30 /* 7-bit? Note: stock DTS 0x21 (7-bit) or 0x30 */

struct sc9830_cam {
	struct device *dev;
	void __iomem *dcam_base;
	void __iomem *csi2_base;
	void __iomem *adi_base;
	void __iomem *pmu_base;
	void __iomem *aon_base;
	void __iomem *mm_ahb;
	void __iomem *mm_clk;
	struct gpio_desc *main_rst;
	struct gpio_desc *main_pwdn;
	struct gpio_desc *sub_rst;
	struct gpio_desc *sub_pwdn;
	struct i2c_adapter *i2c0;
};

static int sc9830_adi_read(struct sc9830_cam *cam, u32 paddr, u16 *val)
{
	int timeout = 2000;
	u32 rd;

	writel_relaxed(paddr & 0xffff, cam->adi_base + REG_ADI_RD_CMD);
	do {
		rd = readl_relaxed(cam->adi_base + REG_ADI_RD_DATA);
		if (!(rd & BIT_ADI_RD_BUSY)) {
			*val = rd & 0xffff;
			return 0;
		}
		udelay(1);
	} while (--timeout > 0);
	return -ETIMEDOUT;
}

static int sc9830_adi_write(struct sc9830_cam *cam, u32 paddr, u16 val)
{
	int timeout = 2000;

	while (readl_relaxed(cam->adi_base + REG_ADI_FIFO_STS) & BIT_ADI_FIFO_FULL) {
		if (--timeout <= 0)
			return -ETIMEDOUT;
		udelay(1);
	}
	writel_relaxed(val, cam->adi_base + (paddr - SC9830_ADI_PHYS));
	timeout = 2000;
	while (!(readl_relaxed(cam->adi_base + REG_ADI_FIFO_STS) & BIT_ADI_FIFO_EMPTY)) {
		if (--timeout <= 0)
			break;
		udelay(1);
	}
	return 0;
}

static int sr030_i2c_write8(struct i2c_adapter *adap, u8 addr, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = { .addr = addr, .flags = 0, .len = 2, .buf = buf };

	return i2c_transfer(adap, &msg, 1) == 1 ? 0 : -EIO;
}

static int sr030_i2c_read8(struct i2c_adapter *adap, u8 addr, u8 reg, u8 *val)
{
	struct i2c_msg msgs[2] = {
		{ .addr = addr, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = addr, .flags = I2C_M_RD, .len = 1, .buf = val },
	};

	return i2c_transfer(adap, msgs, 2) == 2 ? 0 : -EIO;
}

static int sc9830_mm_power_on(struct sc9830_cam *cam)
{
	int tries = 1000;
	u32 val;

	val = readl_relaxed(cam->pmu_base + REG_PMU_PD_MM_TOP_CFG);
	val &= ~BIT_PD_MM_TOP_FORCE_SHUTDOWN;
	writel_relaxed(val, cam->pmu_base + REG_PMU_PD_MM_TOP_CFG);

	while ((readl_relaxed(cam->pmu_base + REG_PMU_PWR_STATUS0_DBG) & 0xf0000000) && --tries)
		udelay(10);
	if (!tries) {
		dev_err(cam->dev, "MM_TOP power-on timeout (sts=0x%08x)\n",
			readl_relaxed(cam->pmu_base + REG_PMU_PWR_STATUS0_DBG));
		return -ETIMEDOUT;
	}

	val = readl_relaxed(cam->aon_base + REG_AON_APB_EB0);
	writel_relaxed(val | BIT_AON_MM_EB, cam->aon_base + REG_AON_APB_EB0);
	udelay(10);

	val = readl_relaxed(cam->mm_ahb + REG_MM_AHB_EB);
	writel_relaxed(val | BIT_MM_CKG_EB | BIT_MM_DCAM_EB | BIT_MM_CSI_EB,
		       cam->mm_ahb + REG_MM_AHB_EB);
	udelay(10);
	return 0;
}

static void sc9830_sr030_power_on(struct sc9830_cam *cam)
{
	u16 reg = 0;

	/* Hold both sensors in reset / power-down */
	gpiod_set_value_cansleep(cam->main_pwdn, 0);
	gpiod_set_value_cansleep(cam->main_rst, 0);
	gpiod_set_value_cansleep(cam->sub_pwdn, 0);
	gpiod_set_value_cansleep(cam->sub_rst, 0);
	msleep(1);

	/* VT_IOVDD18 / VT_CORE18 = vddcammot (1.8 V -> trim = (1800-1200)/10 = 60) */
	if (!sc9830_adi_read(cam, ANA_LDO_VDDCAMMOT_VOL_PHYS, &reg))
		sc9830_adi_write(cam, ANA_LDO_VDDCAMMOT_VOL_PHYS, (reg & ~0xff) | 60);
	if (!sc9830_adi_read(cam, ANA_LDO_PD_CTRL_PHYS, &reg))
		sc9830_adi_write(cam, ANA_LDO_PD_CTRL_PHYS, reg & ~BIT_VDDCAMMOT_PD);
	msleep(2);

	/* VT_AVDD28 = vddcama (2.8 V -> trim = (2800-1200)/10 = 160) */
	if (!sc9830_adi_read(cam, ANA_LDO_VDDCAMA_VOL_PHYS, &reg))
		sc9830_adi_write(cam, ANA_LDO_VDDCAMA_VOL_PHYS, (reg & ~0xff) | 160);
	if (!sc9830_adi_read(cam, ANA_LDO_PD_CTRL_PHYS, &reg))
		sc9830_adi_write(cam, ANA_LDO_PD_CTRL_PHYS, reg & ~BIT_VDDCAMA_PD);
	msleep(3);

	/* Enable 24 MHz MCLK (48 MHz / 2) */
	writel_relaxed(0x00000101, cam->mm_clk + REG_MM_CLK_SENSOR);
	writel_relaxed(readl_relaxed(cam->mm_ahb + REG_MM_AHB_CKG_EB) | BIT_MM_CKG_SENSOR_EB,
		       cam->mm_ahb + REG_MM_AHB_CKG_EB);
	msleep(3);

	/* Release sub PWDN, wait >30ms, release sub RESET */
	gpiod_set_value_cansleep(cam->sub_pwdn, 1);
	msleep(35);
	gpiod_set_value_cansleep(cam->sub_rst, 1);
	msleep(2);
}

static void sc9830_sr030_power_off(struct sc9830_cam *cam)
{
	u16 reg = 0;

	gpiod_set_value_cansleep(cam->sub_rst, 0);
	msleep(1);
	writel_relaxed(readl_relaxed(cam->mm_ahb + REG_MM_AHB_CKG_EB) & ~BIT_MM_CKG_SENSOR_EB,
		       cam->mm_ahb + REG_MM_AHB_CKG_EB);
	gpiod_set_value_cansleep(cam->sub_pwdn, 0);
	msleep(2);
	if (!sc9830_adi_read(cam, ANA_LDO_PD_CTRL_PHYS, &reg))
		sc9830_adi_write(cam, ANA_LDO_PD_CTRL_PHYS,
				 reg | BIT_VDDCAMA_PD | BIT_VDDCAMMOT_PD);
}

static int sc9830_cam_probe(struct platform_device *pdev)
{
	struct sc9830_cam *cam;
	u8 chip_id = 0;
	int ret, addr;

	cam = devm_kzalloc(&pdev->dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;

	cam->dev = &pdev->dev;
	platform_set_drvdata(pdev, cam);

	cam->dcam_base = devm_platform_ioremap_resource_byname(pdev, "dcam");
	if (IS_ERR(cam->dcam_base))
		return PTR_ERR(cam->dcam_base);
	cam->csi2_base = devm_platform_ioremap_resource_byname(pdev, "csi2");
	if (IS_ERR(cam->csi2_base))
		return PTR_ERR(cam->csi2_base);

	cam->adi_base = devm_ioremap(&pdev->dev, SC9830_ADI_PHYS, SC9830_ADI_SIZE);
	cam->pmu_base = devm_ioremap(&pdev->dev, PMU_APB_PHYS, 0x200);
	cam->aon_base = devm_ioremap(&pdev->dev, AON_APB_PHYS, 0x100);
	cam->mm_ahb   = devm_ioremap(&pdev->dev, MM_AHB_PHYS, 0x100);
	cam->mm_clk   = devm_ioremap(&pdev->dev, MM_CLK_PHYS, 0x100);
	if (!cam->adi_base || !cam->pmu_base || !cam->aon_base ||
	    !cam->mm_ahb || !cam->mm_clk)
		return -ENOMEM;

	cam->main_rst  = devm_gpiod_get(&pdev->dev, "main-reset", GPIOD_OUT_LOW);
	cam->main_pwdn = devm_gpiod_get(&pdev->dev, "main-pwdn", GPIOD_OUT_LOW);
	cam->sub_rst   = devm_gpiod_get(&pdev->dev, "sub-reset", GPIOD_OUT_LOW);
	cam->sub_pwdn  = devm_gpiod_get(&pdev->dev, "sub-pwdn", GPIOD_OUT_LOW);
	if (IS_ERR(cam->main_rst) || IS_ERR(cam->main_pwdn) ||
	    IS_ERR(cam->sub_rst) || IS_ERR(cam->sub_pwdn))
		return -EPROBE_DEFER;

	cam->i2c0 = i2c_get_adapter(0);
	if (!cam->i2c0) {
		dev_err(&pdev->dev, "failed to get i2c0 adapter\n");
		return -EPROBE_DEFER;
	}

	ret = sc9830_mm_power_on(cam);
	if (ret) {
		i2c_put_adapter(cam->i2c0);
		return ret;
	}

	sc9830_sr030_power_on(cam);

	/* Probe SR030PC50 at 7-bit 0x30 (8-bit 0x60) and 0x21 (DTS) */
	for (addr = 0x21; addr <= 0x30; addr += 0x0f) {
		if (!sr030_i2c_write8(cam->i2c0, addr, 0x03, 0x00) &&
		    !sr030_i2c_read8(cam->i2c0, addr, 0x04, &chip_id)) {
			dev_info(&pdev->dev,
				 "SR030PC50 FOUND on i2c0 @ 0x%02x! chip_id=0x%02x\n",
				 addr, chip_id);
			break;
		}
	}
	if (!chip_id)
		dev_warn(&pdev->dev, "SR030PC50 did not respond on 0x21/0x30\n");

	return 0;
}

static void sc9830_cam_remove(struct platform_device *pdev)
{
	struct sc9830_cam *cam = platform_get_drvdata(pdev);

	sc9830_sr030_power_off(cam);
	if (cam->i2c0)
		i2c_put_adapter(cam->i2c0);
}

static const struct of_device_id sc9830_cam_of_match[] = {
	{ .compatible = "sprd,sc9830-cam" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc9830_cam_of_match);

static struct platform_driver sc9830_cam_driver = {
	.probe = sc9830_cam_probe,
	.remove = sc9830_cam_remove,
	.driver = {
		.name = "sc9830-cam",
		.of_match_table = sc9830_cam_of_match,
	},
};
module_platform_driver(sc9830_cam_driver);

MODULE_DESCRIPTION("Spreadtrum SC9830 Camera driver");
MODULE_LICENSE("GPL");
