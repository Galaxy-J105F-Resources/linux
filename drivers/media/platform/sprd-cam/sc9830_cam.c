// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC9830 / SCX35L MIPI CSI-2 + DCAM Path0 V4L2 camera driver
 *
 * Dual-camera support for Samsung Galaxy J1 Mini LTE (SM-J105F):
 *  - /dev/video0: Rear 5MP RAW10 sensor (HI544 @ i2c0 0x28, CSI2 D-PHY A, 2-lane,
 *                 hardware-cropped 1280x960 loose 16-bit SGBRG10)
 *  - /dev/video1: Front VGA YUV422 sensor (SR030PC50 @ i2c0 0x30, CSI2 D-PHY B, 1-lane)
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "sr030pc50_regs.h"
#include "hi544_regs.h"

static unsigned int hi544_dphy44 = 0x72;
module_param(hi544_dphy44, uint, 0644);
static unsigned int hi544_dphy75 = 0xa6;
module_param(hi544_dphy75, uint, 0644);

#define SR030_ADDR			0x30
#define SR030_WIDTH			640
#define SR030_HEIGHT			480
#define SR030_BYTESPERLINE		(SR030_WIDTH * 2)
#define SR030_SIZEIMAGE			(SR030_BYTESPERLINE * SR030_HEIGHT)

#define HI544_ADDR			0x28
#define HI544_SENSOR_W			2592
#define HI544_SENSOR_H			1944
#define HI544_WIDTH			1280
#define HI544_HEIGHT			960
#define HI544_CROP_X			656 /* even offset preserves GBRG Bayer phase */
#define HI544_CROP_Y			492
#define HI544_BYTESPERLINE		(HI544_WIDTH * 2)
#define HI544_SIZEIMAGE			(HI544_BYTESPERLINE * HI544_HEIGHT)

#define SC9830_ADI_PHYS			0x40030000
#define SC9830_ADI_SIZE			0x10000
#define REG_ADI_RD_CMD			0x24
#define REG_ADI_RD_DATA			0x28
#define REG_ADI_FIFO_STS		0x2c
#define BIT_ADI_RD_BUSY			BIT(31)
#define BIT_ADI_FIFO_EMPTY		BIT(10)
#define BIT_ADI_FIFO_FULL		BIT(11)

#define ANA_LDO_PD_CTRL_PHYS		0x40038814
#define BIT_VDDCAMA_PD			BIT(4)
#define BIT_VDDCAMD_PD			BIT(5)
#define BIT_VDDCAMIO_PD			BIT(6)
#define BIT_VDDCAMMOT_PD		BIT(7)
#define ANA_LDO_VDDCAMD_IO_VOL_PHYS	0x4003881c
#define ANA_LDO_VDDCAMA_VOL_PHYS	0x40038830
#define ANA_LDO_VDDCAMMOT_VOL_PHYS	0x40038834

#define PMU_APB_PHYS			0x402b0000
#define REG_PMU_PD_MM_TOP_CFG		0x1c
#define BIT_PD_MM_TOP_FORCE_SHUTDOWN	BIT(25)
#define REG_PMU_PWR_STATUS0_DBG		0xbc

#define AON_APB_PHYS			0x402e0000
#define REG_AON_APB_EB0			0x00
#define BIT_AON_MM_EB			BIT(25)
#define REG_AON_APB_PWR_CTRL		0x24

#define MM_AHB_PHYS			0x60d00000
#define REG_MM_AHB_EB			0x00
#define BIT_MM_DCAM_EB			BIT(0)
#define BIT_MM_CSI_EB			BIT(4)
#define BIT_MM_CKG_EB			BIT(6)
#define REG_MM_AHB_RST			0x04
#define BIT_MM_DCAM_RST			BIT(0)
#define BIT_MM_CSI_RST			BIT(4)
#define REG_MM_AHB_CKG_EB		0x08
#define BIT_MM_CKG_DCAM_MIPI_EB		BIT(0)
#define BIT_MM_CKG_SENSOR_EB		BIT(2)
#define BIT_MM_CKG_DCAM_EB		BIT(3)
#define REG_MM_AHB_CSI_PHY_SEL		0x0c

#define MM_CLK_PHYS			0x60e00000
#define REG_MM_CLK_DCAM			0x20
#define REG_MM_CLK_SENSOR		0x24

/* Synopsys MIPI CSI-2 Host registers (base 0x60c00000) */
#define CSI2_VERSION			0x00
#define CSI2_N_LANES			0x04
#define CSI2_PHY_SHUTDOWNZ		0x08
#define CSI2_DPHY_RSTZ			0x0c
#define CSI2_RESETN			0x10
#define CSI2_PHY_STATE			0x14
#define CSI2_ERR1			0x20
#define CSI2_ERR2			0x24
#define CSI2_MSK1			0x28
#define CSI2_MSK2			0x2c
#define CSI2_PHY_TST_CTRL0		0x30
#define CSI2_PHY_TST_CTRL1		0x34

/* SC9830 DCAM registers (base 0x60800000) */
#define DCAM_CFG			0x00
#define DCAM_CONTROL			0x04
#define DCAM_PATH0_CFG			0x08
#define DCAM_PATH0_SRC_SIZE		0x0c
#define DCAM_INT_STS			0x3c
#define DCAM_INT_MASK			0x40
#define DCAM_INT_CLR			0x44
#define DCAM_INT_RAW			0x48
#define DCAM_FRM_ADDR0			0x4c
#define DCAM_ENDIAN_SEL			0x6c
#define DCAM_PATH0_TRIM_START		0x9c
#define DCAM_PATH0_TRIM_SIZE		0xa0
#define DCAM_AHBM_STS			0xc0
#define CAP_MIPI_CTRL			0x128
#define CAP_MIPI_FRM_CTRL		0x12c
#define CAP_MIPI_START			0x130
#define CAP_MIPI_END			0x134
#define CAP_MIPI_IMG_DECI		0x138

#define DCAM_IRQ_CAP_SOF		BIT(0)
#define DCAM_IRQ_CAP_EOF		BIT(1)
#define DCAM_IRQ_PATH0_DONE		BIT(4)
#define DCAM_IRQ_PATH0_OV		BIT(10)
#define DCAM_IRQ_MIPI_OV		BIT(18)

/*
 * The rear camera's DCAM writes about 107 KB past the end of every 1280x960 frame
 * (measured with a guard region: roughly 42 extra lines). Buffers that are exactly
 * one frame long let that spill into the next allocation, which was cached file
 * pages or another buffer. Every buffer therefore carries room for the overrun.
 */
#define SC9830_DMA_SLACK		(512 * 1024)

enum sc9830_sensor_id {
	SENSOR_FRONT_SR030 = 0,
	SENSOR_REAR_HI544  = 1,
};

struct sc9830_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct sc9830_cam_hw;

struct sc9830_cam_dev {
	struct sc9830_cam_hw *hw;
	enum sc9830_sensor_id id;
	bool present;
	u32 width;
	u32 height;
	u32 pixfmt;
	u32 bytesperline;
	u32 sizeimage;
	const char *card_name;
	const char *dev_name;

	struct video_device vdev;
	struct vb2_queue queue;
	struct v4l2_ctrl_handler ctrl_handler;
	struct mutex lock;

	struct list_head buf_list;
	struct sc9830_buf *cur_buf;
	void *dummy_vaddr;
	dma_addr_t dummy_dma;
	u32 sequence;
	u32 irq_count;
};

struct sc9830_cam_hw {
	struct device *dev;
	void __iomem *dcam_base;
	void __iomem *csi2_base;
	void __iomem *adi_base;
	void __iomem *pmu_base;
	void __iomem *aon_base;
	void __iomem *mm_ahb;
	void __iomem *mm_clk;
	int irq;

	struct gpio_desc *main_rst;
	struct gpio_desc *main_pwdn;
	struct gpio_desc *sub_rst;
	struct gpio_desc *sub_pwdn;
	struct i2c_adapter *i2c0;

	struct v4l2_device v4l2_dev;
	struct mutex stream_lock;
	spinlock_t irqlock;
	struct sc9830_cam_dev *active;

	struct sc9830_cam_dev front;
	struct sc9830_cam_dev rear;
};

/* ---- ADI PMIC helpers ---- */

static int sc9830_adi_read(struct sc9830_cam_hw *hw, u32 paddr, u16 *val)
{
	int timeout = 2000;
	u32 rd;

	writel_relaxed(paddr, hw->adi_base + REG_ADI_RD_CMD);
	do {
		rd = readl_relaxed(hw->adi_base + REG_ADI_RD_DATA);
		if (!(rd & BIT_ADI_RD_BUSY)) {
			*val = rd & 0xffff;
			return 0;
		}
		udelay(1);
	} while (--timeout > 0);
	return -ETIMEDOUT;
}

static int sc9830_adi_write(struct sc9830_cam_hw *hw, u32 paddr, u16 val)
{
	int timeout = 2000;

	while (readl_relaxed(hw->adi_base + REG_ADI_FIFO_STS) & BIT_ADI_FIFO_FULL) {
		if (--timeout <= 0)
			return -ETIMEDOUT;
		udelay(1);
	}
	writel_relaxed(val, hw->adi_base + (paddr - SC9830_ADI_PHYS));
	timeout = 2000;
	while (!(readl_relaxed(hw->adi_base + REG_ADI_FIFO_STS) & BIT_ADI_FIFO_EMPTY)) {
		if (--timeout <= 0)
			break;
		udelay(1);
	}
	return 0;
}

/* ---- I2C sensor helpers ---- */

static int sr030_write8(struct sc9830_cam_hw *hw, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = { .addr = SR030_ADDR, .flags = 0, .len = 2, .buf = buf };
	int ret = -EIO, tries;

	for (tries = 0; tries < 5; tries++) {
		ret = i2c_transfer(hw->i2c0, &msg, 1);
		if (ret == 1)
			return 0;
		usleep_range(1000, 2000);
	}
	return ret < 0 ? ret : -EIO;
}

static int sr030_read8(struct sc9830_cam_hw *hw, u8 reg, u8 *val)
{
	struct i2c_msg msgs[2] = {
		{ .addr = SR030_ADDR, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = SR030_ADDR, .flags = I2C_M_RD, .len = 1, .buf = val },
	};

	return i2c_transfer(hw->i2c0, msgs, 2) == 2 ? 0 : -EIO;
}

static int hi544_write16(struct sc9830_cam_hw *hw, u16 reg, u16 val)
{
	u8 buf[4] = { reg >> 8, reg & 0xff, val >> 8, val & 0xff };
	struct i2c_msg msg = { .addr = HI544_ADDR, .flags = 0, .len = 4, .buf = buf };
	int ret = -EIO, tries;

	for (tries = 0; tries < 5; tries++) {
		ret = i2c_transfer(hw->i2c0, &msg, 1);
		if (ret == 1)
			return 0;
		usleep_range(1000, 2000);
	}
	return ret < 0 ? ret : -EIO;
}

static int hi544_read16(struct sc9830_cam_hw *hw, u16 reg, u16 *val)
{
	u8 rbuf[2] = { reg >> 8, reg & 0xff };
	u8 vbuf[2] = { 0, 0 };
	struct i2c_msg msgs[2] = {
		{ .addr = HI544_ADDR, .flags = 0, .len = 2, .buf = rbuf },
		{ .addr = HI544_ADDR, .flags = I2C_M_RD, .len = 2, .buf = vbuf },
	};

	if (i2c_transfer(hw->i2c0, msgs, 2) != 2)
		return -EIO;
	*val = ((u16)vbuf[0] << 8) | vbuf[1];
	return 0;
}

/* ---- MM power & CSI-2 D-PHY ---- */

static int sc9830_mm_power_on(struct sc9830_cam_hw *hw)
{
	int tries = 1000;
	u32 val;

	val = readl_relaxed(hw->pmu_base + REG_PMU_PD_MM_TOP_CFG);
	writel_relaxed(val & ~BIT_PD_MM_TOP_FORCE_SHUTDOWN,
		       hw->pmu_base + REG_PMU_PD_MM_TOP_CFG);
	while ((readl_relaxed(hw->pmu_base + REG_PMU_PWR_STATUS0_DBG) & 0xf0000000) && --tries)
		udelay(10);
	if (!tries)
		return -ETIMEDOUT;

	writel_relaxed(readl_relaxed(hw->aon_base + REG_AON_APB_EB0) | BIT_AON_MM_EB,
		       hw->aon_base + REG_AON_APB_EB0);
	udelay(10);
	writel_relaxed(readl_relaxed(hw->mm_ahb + REG_MM_AHB_EB) |
		       BIT_MM_CKG_EB | BIT_MM_DCAM_EB | BIT_MM_CSI_EB,
		       hw->mm_ahb + REG_MM_AHB_EB);
	udelay(10);
	return 0;
}

static void sc9830_dphy_write(struct sc9830_cam_hw *hw, u8 code, u8 data)
{
	writel_relaxed(0, hw->csi2_base + CSI2_PHY_TST_CTRL1);
	udelay(1);
	writel_relaxed(BIT(1), hw->csi2_base + CSI2_PHY_TST_CTRL0);
	udelay(1);
	writel_relaxed(code | BIT(16), hw->csi2_base + CSI2_PHY_TST_CTRL1);
	udelay(1);
	writel_relaxed(0, hw->csi2_base + CSI2_PHY_TST_CTRL0);
	udelay(1);
	writel_relaxed(data, hw->csi2_base + CSI2_PHY_TST_CTRL1);
	udelay(1);
	writel_relaxed(BIT(1), hw->csi2_base + CSI2_PHY_TST_CTRL0);
	udelay(1);
}

static void sc9830_csi2_start(struct sc9830_cam_hw *hw, enum sc9830_sensor_id id)
{
	u32 val;

	if (id == SENSOR_FRONT_SR030) {
		/* Power up CSI-2 D-PHY B (sub/front camera): bits 11, 10 */
		val = readl_relaxed(hw->aon_base + REG_AON_APB_PWR_CTRL);
		writel_relaxed(val & ~BIT(11), hw->aon_base + REG_AON_APB_PWR_CTRL);
		udelay(500);
		writel_relaxed(val & ~(BIT(11) | BIT(10)), hw->aon_base + REG_AON_APB_PWR_CTRL);
	} else {
		/* Power up CSI-2 D-PHY A (main/rear camera): bits 13, 12 */
		val = readl_relaxed(hw->aon_base + REG_AON_APB_PWR_CTRL);
		writel_relaxed(val & ~BIT(13), hw->aon_base + REG_AON_APB_PWR_CTRL);
		udelay(500);
		writel_relaxed(val & ~(BIT(13) | BIT(12)), hw->aon_base + REG_AON_APB_PWR_CTRL);
	}

	/* Enable CSI clocks & pulse CSI reset */
	writel_relaxed(readl_relaxed(hw->mm_ahb + REG_MM_AHB_CKG_EB) | BIT_MM_CKG_DCAM_MIPI_EB,
		       hw->mm_ahb + REG_MM_AHB_CKG_EB);
	writel_relaxed(readl_relaxed(hw->mm_ahb + REG_MM_AHB_RST) | BIT_MM_CSI_RST,
		       hw->mm_ahb + REG_MM_AHB_RST);
	udelay(5);
	writel_relaxed(readl_relaxed(hw->mm_ahb + REG_MM_AHB_RST) & ~BIT_MM_CSI_RST,
		       hw->mm_ahb + REG_MM_AHB_RST);

	/* Select D-PHY A (bit 0 = 0) or D-PHY B (bit 0 = 1) */
	val = readl_relaxed(hw->mm_ahb + REG_MM_AHB_CSI_PHY_SEL);
	if (id == SENSOR_FRONT_SR030)
		writel_relaxed(val | 0x01, hw->mm_ahb + REG_MM_AHB_CSI_PHY_SEL);
	else
		writel_relaxed(val & ~0x01, hw->mm_ahb + REG_MM_AHB_CSI_PHY_SEL);

	/* Reset and configure Synopsys D-PHY */
	writel_relaxed(0, hw->csi2_base + CSI2_PHY_SHUTDOWNZ);
	writel_relaxed(0, hw->csi2_base + CSI2_DPHY_RSTZ);
	writel_relaxed(BIT(0), hw->csi2_base + CSI2_PHY_TST_CTRL0);
	udelay(1);
	writel_relaxed(0, hw->csi2_base + CSI2_PHY_TST_CTRL0);
	udelay(1);

	sc9830_dphy_write(hw, 0x34, 0x14);
	if (id == SENSOR_FRONT_SR030) {
		sc9830_dphy_write(hw, 0x44, 0x06); /* ~200 Mbps/lane */
		sc9830_dphy_write(hw, 0x75, 0x8e); /* thssettle */
	} else {
		sc9830_dphy_write(hw, 0x44, hi544_dphy44 & 0xff);
		if (hi544_dphy75)
			sc9830_dphy_write(hw, 0x75, hi544_dphy75 & 0xff);
	}
	sc9830_dphy_write(hw, 0x54, 0x14);
	sc9830_dphy_write(hw, 0x64, 0x14);
	sc9830_dphy_write(hw, 0x74, 0x14);

	writel_relaxed(0, hw->csi2_base + CSI2_PHY_TST_CTRL1);
	writel_relaxed(BIT(1), hw->csi2_base + CSI2_PHY_TST_CTRL0);
	writel_relaxed(BIT(16), hw->csi2_base + CSI2_PHY_TST_CTRL1);
	writel_relaxed(0, hw->csi2_base + CSI2_PHY_TST_CTRL0);

	/* N_LANES: 0 = 1 lane (front), 1 = 2 lanes (rear) */
	writel_relaxed(id == SENSOR_FRONT_SR030 ? 0 : 1, hw->csi2_base + CSI2_N_LANES);
	writel_relaxed(1, hw->csi2_base + CSI2_PHY_SHUTDOWNZ);
	writel_relaxed(0, hw->csi2_base + CSI2_DPHY_RSTZ);
	udelay(2);
	writel_relaxed(1, hw->csi2_base + CSI2_DPHY_RSTZ);
	writel_relaxed(0, hw->csi2_base + CSI2_RESETN);
	udelay(2);
	writel_relaxed(1, hw->csi2_base + CSI2_RESETN);
	writel_relaxed(0xffffffff, hw->csi2_base + CSI2_MSK1);
	writel_relaxed(0xffffffff, hw->csi2_base + CSI2_MSK2);
}

static void sc9830_csi2_stop(struct sc9830_cam_hw *hw, enum sc9830_sensor_id id)
{
	u32 val;

	writel_relaxed(0, hw->csi2_base + CSI2_RESETN);
	writel_relaxed(0, hw->csi2_base + CSI2_PHY_SHUTDOWNZ);
	val = readl_relaxed(hw->aon_base + REG_AON_APB_PWR_CTRL);
	if (id == SENSOR_FRONT_SR030)
		writel_relaxed(val | BIT(11) | BIT(10), hw->aon_base + REG_AON_APB_PWR_CTRL);
	else
		writel_relaxed(val | BIT(13) | BIT(12), hw->aon_base + REG_AON_APB_PWR_CTRL);
}

/* ---- Sensor power & register init ---- */

static void sc9830_sr030_power_on(struct sc9830_cam_hw *hw)
{
	u16 reg = 0;

	gpiod_set_value_cansleep(hw->main_pwdn, 0);
	gpiod_set_value_cansleep(hw->main_rst, 0);
	gpiod_set_value_cansleep(hw->sub_pwdn, 0);
	gpiod_set_value_cansleep(hw->sub_rst, 0);
	msleep(1);

	if (!sc9830_adi_read(hw, ANA_LDO_VDDCAMMOT_VOL_PHYS, &reg))
		sc9830_adi_write(hw, ANA_LDO_VDDCAMMOT_VOL_PHYS, (reg & ~0xff) | 60);
	if (!sc9830_adi_read(hw, ANA_LDO_PD_CTRL_PHYS, &reg))
		sc9830_adi_write(hw, ANA_LDO_PD_CTRL_PHYS, reg & ~BIT_VDDCAMMOT_PD);
	msleep(2);

	if (!sc9830_adi_read(hw, ANA_LDO_VDDCAMA_VOL_PHYS, &reg))
		sc9830_adi_write(hw, ANA_LDO_VDDCAMA_VOL_PHYS, (reg & ~0xff) | 160);
	if (!sc9830_adi_read(hw, ANA_LDO_PD_CTRL_PHYS, &reg))
		sc9830_adi_write(hw, ANA_LDO_PD_CTRL_PHYS, reg & ~BIT_VDDCAMA_PD);
	msleep(3);

	writel_relaxed(0x00000101, hw->mm_clk + REG_MM_CLK_SENSOR);
	writel_relaxed(readl_relaxed(hw->mm_ahb + REG_MM_AHB_CKG_EB) | BIT_MM_CKG_SENSOR_EB,
		       hw->mm_ahb + REG_MM_AHB_CKG_EB);
	msleep(3);

	gpiod_set_value_cansleep(hw->sub_pwdn, 1);
	msleep(35);
	gpiod_set_value_cansleep(hw->sub_rst, 1);
	msleep(2);
}

static void sc9830_sr030_power_off(struct sc9830_cam_hw *hw)
{
	u16 reg = 0;

	gpiod_set_value_cansleep(hw->sub_rst, 0);
	msleep(1);
	writel_relaxed(readl_relaxed(hw->mm_ahb + REG_MM_AHB_CKG_EB) & ~BIT_MM_CKG_SENSOR_EB,
		       hw->mm_ahb + REG_MM_AHB_CKG_EB);
	gpiod_set_value_cansleep(hw->sub_pwdn, 0);
	msleep(2);
	if (!sc9830_adi_read(hw, ANA_LDO_PD_CTRL_PHYS, &reg))
		sc9830_adi_write(hw, ANA_LDO_PD_CTRL_PHYS,
				 reg | BIT_VDDCAMA_PD | BIT_VDDCAMMOT_PD);
}

static int sc9830_sr030_init_regs(struct sc9830_cam_hw *hw)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(sr030pc50_init_regs); i++) {
		u8 reg = sr030pc50_init_regs[i].reg;
		u8 val = sr030pc50_init_regs[i].val;

		if (reg == 0xff) {
			msleep(val);
			continue;
		}
		ret = sr030_write8(hw, reg, val);
		if (ret) {
			dev_err(hw->dev, "SR030 reg[%d] 0x%02x=0x%02x failed (%d)\n",
				i, reg, val, ret);
			return ret;
		}
		if (reg == 0x01 && val == 0x73)
			msleep(10);
		else
			udelay(250);
	}
	return 0;
}

static void sc9830_hi544_power_on(struct sc9830_cam_hw *hw)
{
	u16 reg = 0;

	gpiod_set_value_cansleep(hw->main_pwdn, 0);
	gpiod_set_value_cansleep(hw->main_rst, 0);
	gpiod_set_value_cansleep(hw->sub_pwdn, 0);
	gpiod_set_value_cansleep(hw->sub_rst, 0);
	msleep(2);

	/* VDDCAMMOT 1.8V (IOVDD), VDDCAMA 2.8V (AVDD), VDDCAMD 1.2V (DVDD) */
	if (!sc9830_adi_read(hw, ANA_LDO_VDDCAMMOT_VOL_PHYS, &reg))
		sc9830_adi_write(hw, ANA_LDO_VDDCAMMOT_VOL_PHYS, (reg & ~0xff) | 60);
	if (!sc9830_adi_read(hw, ANA_LDO_VDDCAMA_VOL_PHYS, &reg))
		sc9830_adi_write(hw, ANA_LDO_VDDCAMA_VOL_PHYS, (reg & ~0xff) | 160);
	if (!sc9830_adi_read(hw, ANA_LDO_VDDCAMD_IO_VOL_PHYS, &reg))
		sc9830_adi_write(hw, ANA_LDO_VDDCAMD_IO_VOL_PHYS, (reg & ~0x7f) | 8);
	if (!sc9830_adi_read(hw, ANA_LDO_PD_CTRL_PHYS, &reg))
		sc9830_adi_write(hw, ANA_LDO_PD_CTRL_PHYS,
				 reg & ~(BIT_VDDCAMMOT_PD | BIT_VDDCAMA_PD | BIT_VDDCAMD_PD));
	msleep(5);

	writel_relaxed(0x00000101, hw->mm_clk + REG_MM_CLK_SENSOR);
	writel_relaxed(readl_relaxed(hw->mm_ahb + REG_MM_AHB_CKG_EB) | BIT_MM_CKG_SENSOR_EB,
		       hw->mm_ahb + REG_MM_AHB_CKG_EB);
	msleep(5);

	gpiod_set_value_cansleep(hw->main_pwdn, 1);
	msleep(10);
	gpiod_set_value_cansleep(hw->main_rst, 1);
	msleep(10);
}

static void sc9830_hi544_power_off(struct sc9830_cam_hw *hw)
{
	u16 reg = 0;

	hi544_write16(hw, 0x0118, 0x0000);
	msleep(10);
	gpiod_set_value_cansleep(hw->main_rst, 0);
	msleep(2);
	writel_relaxed(readl_relaxed(hw->mm_ahb + REG_MM_AHB_CKG_EB) & ~BIT_MM_CKG_SENSOR_EB,
		       hw->mm_ahb + REG_MM_AHB_CKG_EB);
	gpiod_set_value_cansleep(hw->main_pwdn, 0);
	msleep(2);
	if (!sc9830_adi_read(hw, ANA_LDO_PD_CTRL_PHYS, &reg))
		sc9830_adi_write(hw, ANA_LDO_PD_CTRL_PHYS,
				 reg | BIT_VDDCAMA_PD | BIT_VDDCAMD_PD | BIT_VDDCAMMOT_PD);
}

static int sc9830_hi544_init_regs(struct sc9830_cam_hw *hw)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(hi544_init_regs); i++) {
		u16 reg = hi544_init_regs[i].reg;
		u16 val = hi544_init_regs[i].val;

		ret = hi544_write16(hw, reg, val);
		if (ret) {
			dev_err(hw->dev, "HI544 reg[%d] 0x%04x=0x%04x failed (%d)\n",
				i, reg, val, ret);
			return ret;
		}
		udelay(150);
	}
	return 0;
}

/* ---- DCAM Path0 ---- */

static void sc9830_dcam_set_next_buf(struct sc9830_cam_dev *cam)
{
	dma_addr_t dma = cam->dummy_dma;

	if (!list_empty(&cam->buf_list)) {
		cam->cur_buf = list_first_entry(&cam->buf_list, struct sc9830_buf, list);
		list_del(&cam->cur_buf->list);
		dma = vb2_dma_contig_plane_dma_addr(&cam->cur_buf->vb.vb2_buf, 0);
	} else {
		cam->cur_buf = NULL;
	}
	writel_relaxed((u32)dma, cam->hw->dcam_base + DCAM_FRM_ADDR0);
}

static irqreturn_t sc9830_dcam_isr(int irq, void *priv)
{
	struct sc9830_cam_hw *hw = priv;
	struct sc9830_cam_dev *cam;
	u32 sts;
	unsigned long flags;

	sts = readl_relaxed(hw->dcam_base + DCAM_INT_STS);
	if (!sts)
		return IRQ_NONE;
	writel_relaxed(sts, hw->dcam_base + DCAM_INT_CLR);

	spin_lock_irqsave(&hw->irqlock, flags);
	cam = hw->active;
	if (cam) {
		cam->irq_count++;
		if (sts & DCAM_IRQ_PATH0_DONE) {
			if (cam->cur_buf) {
				cam->cur_buf->vb.vb2_buf.timestamp = ktime_get_ns();
				cam->cur_buf->vb.sequence = cam->sequence++;
				cam->cur_buf->vb.field = V4L2_FIELD_NONE;
				vb2_set_plane_payload(&cam->cur_buf->vb.vb2_buf, 0, cam->sizeimage);
				vb2_buffer_done(&cam->cur_buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
			}
			sc9830_dcam_set_next_buf(cam);
			writel_relaxed(readl_relaxed(hw->dcam_base + DCAM_CONTROL) | BIT(9),
				       hw->dcam_base + DCAM_CONTROL);
		}
	}
	spin_unlock_irqrestore(&hw->irqlock, flags);
	return IRQ_HANDLED;
}

static void sc9830_dcam_reset(struct sc9830_cam_hw *hw)
{
	u32 rst = readl_relaxed(hw->mm_ahb + REG_MM_AHB_RST);

	writel_relaxed(rst | BIT_MM_DCAM_RST, hw->mm_ahb + REG_MM_AHB_RST);
	udelay(5);
	writel_relaxed(rst & ~BIT_MM_DCAM_RST, hw->mm_ahb + REG_MM_AHB_RST);
}

static void sc9830_dcam_start(struct sc9830_cam_dev *cam)
{
	struct sc9830_cam_hw *hw = cam->hw;
	unsigned long flags;

	/* Enable 256 MHz DCAM clock & reset DCAM */
	writel_relaxed(2, hw->mm_clk + REG_MM_CLK_DCAM);
	writel_relaxed(readl_relaxed(hw->mm_ahb + REG_MM_AHB_CKG_EB) | BIT_MM_CKG_DCAM_EB,
		       hw->mm_ahb + REG_MM_AHB_CKG_EB);
	writel_relaxed(readl_relaxed(hw->mm_ahb + REG_MM_AHB_RST) | BIT_MM_DCAM_RST,
		       hw->mm_ahb + REG_MM_AHB_RST);
	udelay(5);
	writel_relaxed(readl_relaxed(hw->mm_ahb + REG_MM_AHB_RST) & ~BIT_MM_DCAM_RST,
		       hw->mm_ahb + REG_MM_AHB_RST);

	writel_relaxed(0xffffffff, hw->dcam_base + DCAM_INT_CLR);
	writel_relaxed(0, hw->dcam_base + DCAM_INT_MASK);
	writel_relaxed(readl_relaxed(hw->dcam_base + DCAM_AHBM_STS) | BIT(8),
		       hw->dcam_base + DCAM_AHBM_STS);

	writel_relaxed(BIT(9), hw->dcam_base + DCAM_CFG);
	writel_relaxed(0, hw->dcam_base + CAP_MIPI_FRM_CTRL);
	writel_relaxed(0, hw->dcam_base + CAP_MIPI_IMG_DECI);

	if (cam->id == SENSOR_FRONT_SR030) {
		/* YUV422 continuous multi-frame (BIT 6) + YUYV order (BIT 7) */
		writel_relaxed(BIT(6) | BIT(7), hw->dcam_base + CAP_MIPI_CTRL);
		writel_relaxed(0, hw->dcam_base + CAP_MIPI_START);
		writel_relaxed((SR030_WIDTH - 1) | ((SR030_HEIGHT - 1) << 16),
			       hw->dcam_base + CAP_MIPI_END);
		writel_relaxed(2 << 2, hw->dcam_base + DCAM_PATH0_CFG);
		writel_relaxed(SR030_WIDTH | (SR030_HEIGHT << 16),
			       hw->dcam_base + DCAM_PATH0_SRC_SIZE);
		writel_relaxed(0, hw->dcam_base + DCAM_PATH0_TRIM_START);
		writel_relaxed(SR030_WIDTH | (SR030_HEIGHT << 16),
			       hw->dcam_base + DCAM_PATH0_TRIM_SIZE);
	} else {
		/* RAW10 loose 16-bit (BIT 0) + RAWRGB (3<<1) + 10-bit (1<<3) + multi-frame (BIT 6) */
		writel_relaxed(BIT(6) | (1 << 3) | (3 << 1) | BIT(0),
			       hw->dcam_base + CAP_MIPI_CTRL);
		writel_relaxed(HI544_CROP_X | (HI544_CROP_Y << 16),
			       hw->dcam_base + CAP_MIPI_START);
		writel_relaxed((HI544_CROP_X + HI544_WIDTH - 1) |
			       ((HI544_CROP_Y + HI544_HEIGHT - 1) << 16),
			       hw->dcam_base + CAP_MIPI_END);
		/* Path0: DCAM_OUTPUT_WORD (0) for loose 16-bit RAW10 */
		writel_relaxed(0, hw->dcam_base + DCAM_PATH0_CFG);
		writel_relaxed(HI544_WIDTH | (HI544_HEIGHT << 16),
			       hw->dcam_base + DCAM_PATH0_SRC_SIZE);
		writel_relaxed(0, hw->dcam_base + DCAM_PATH0_TRIM_START);
		writel_relaxed(HI544_WIDTH | (HI544_HEIGHT << 16),
			       hw->dcam_base + DCAM_PATH0_TRIM_SIZE);
	}

	/* Path0 little-endian + AXI write/read little-endian */
	writel_relaxed((1 << 4) | BIT(18) | BIT(19), hw->dcam_base + DCAM_ENDIAN_SEL);

	spin_lock_irqsave(&hw->irqlock, flags);
	cam->sequence = 0;
	cam->irq_count = 0;
	hw->active = cam;
	sc9830_dcam_set_next_buf(cam);
	spin_unlock_irqrestore(&hw->irqlock, flags);

	/* Force copy, enable Path0, enable IRQs, start capture */
	writel_relaxed(BIT(0), hw->dcam_base + DCAM_CONTROL);
	writel_relaxed(BIT(9) | BIT(0), hw->dcam_base + DCAM_CFG);
	writel_relaxed(DCAM_IRQ_PATH0_DONE | DCAM_IRQ_CAP_SOF | DCAM_IRQ_CAP_EOF |
		       DCAM_IRQ_PATH0_OV | DCAM_IRQ_MIPI_OV,
		       hw->dcam_base + DCAM_INT_MASK);
	writel_relaxed(BIT(2) | BIT(9), hw->dcam_base + DCAM_CONTROL);
}

static void sc9830_dcam_stop(struct sc9830_cam_hw *hw)
{
	unsigned long flags;

	/* The interrupt handler must not hand out buffers any more. */
	spin_lock_irqsave(&hw->irqlock, flags);
	hw->active = NULL;
	spin_unlock_irqrestore(&hw->irqlock, flags);

	writel_relaxed(0, hw->dcam_base + DCAM_INT_MASK);
	writel_relaxed(0, hw->dcam_base + DCAM_CONTROL);
	writel_relaxed(0, hw->dcam_base + DCAM_CFG);
	synchronize_irq(hw->irq);

	/*
	 * The registers above are only the shadow copy; the running configuration,
	 * with the address of the last buffer, stays active until the next frame
	 * boundary or a reset. The buffers are freed right after this returns, so
	 * reset the block now: after this nothing can write to memory.
	 */
	sc9830_dcam_reset(hw);
	writel_relaxed(0xffffffff, hw->dcam_base + DCAM_INT_CLR);
}

/* ---- vb2 queue ops ---- */

static void sc9830_return_buffers(struct sc9830_cam_dev *cam, enum vb2_buffer_state state)
{
	struct sc9830_buf *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&cam->hw->irqlock, flags);
	if (cam->cur_buf) {
		vb2_buffer_done(&cam->cur_buf->vb.vb2_buf, state);
		cam->cur_buf = NULL;
	}
	list_for_each_entry_safe(buf, tmp, &cam->buf_list, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&cam->hw->irqlock, flags);
}

static int sc9830_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			      unsigned int *nplanes, unsigned int sizes[],
			      struct device *alloc_devs[])
{
	struct sc9830_cam_dev *cam = vb2_get_drv_priv(vq);

	if (*nplanes)
		return sizes[0] < cam->sizeimage + SC9830_DMA_SLACK ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = cam->sizeimage + SC9830_DMA_SLACK;
	return 0;
}

static void sc9830_buf_queue(struct vb2_buffer *vb)
{
	struct sc9830_cam_dev *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct sc9830_buf *buf = container_of(to_vb2_v4l2_buffer(vb), struct sc9830_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(&cam->hw->irqlock, flags);
	list_add_tail(&buf->list, &cam->buf_list);
	spin_unlock_irqrestore(&cam->hw->irqlock, flags);
}

static int sc9830_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct sc9830_cam_dev *cam = vb2_get_drv_priv(vq);
	struct sc9830_cam_hw *hw = cam->hw;
	int ret;

	mutex_lock(&hw->stream_lock);
	if (hw->active) {
		mutex_unlock(&hw->stream_lock);
		sc9830_return_buffers(cam, VB2_BUF_STATE_QUEUED);
		return -EBUSY;
	}

	cam->dummy_vaddr = dma_alloc_coherent(hw->dev, cam->sizeimage + SC9830_DMA_SLACK,
					      &cam->dummy_dma, GFP_KERNEL);
	if (!cam->dummy_vaddr) {
		mutex_unlock(&hw->stream_lock);
		sc9830_return_buffers(cam, VB2_BUF_STATE_QUEUED);
		return -ENOMEM;
	}

	ret = sc9830_mm_power_on(hw);
	if (ret)
		goto err_free_dummy;
	/* Whatever the last user left in the DCAM must not run when frames arrive. */
	sc9830_dcam_reset(hw);
	writel_relaxed(0, hw->dcam_base + DCAM_CONTROL);
	writel_relaxed(0, hw->dcam_base + DCAM_CFG);
	writel_relaxed(0xffffffff, hw->dcam_base + DCAM_INT_CLR);

	if (cam->id == SENSOR_FRONT_SR030)
		sc9830_sr030_power_on(hw);
	else
		sc9830_hi544_power_on(hw);

	sc9830_csi2_start(hw, cam->id);
	sc9830_dcam_start(cam);

	if (cam->id == SENSOR_FRONT_SR030)
		ret = sc9830_sr030_init_regs(hw);
	else {
		ret = sc9830_hi544_init_regs(hw);
		if (!ret)
			v4l2_ctrl_handler_setup(&cam->ctrl_handler);
	}

	if (ret) {
		sc9830_dcam_stop(hw);
		sc9830_csi2_stop(hw, cam->id);
		if (cam->id == SENSOR_FRONT_SR030)
			sc9830_sr030_power_off(hw);
		else
			sc9830_hi544_power_off(hw);
		goto err_free_dummy;
	}

	msleep(60);
	dev_info(hw->dev, "%s streaming: csi2_ver=0x%08x phy_state=0x%08x err1=0x%08x err2=0x%08x dcam_raw=0x%08x irqs=%u\n",
		 cam->dev_name,
		 readl_relaxed(hw->csi2_base + CSI2_VERSION),
		 readl_relaxed(hw->csi2_base + CSI2_PHY_STATE),
		 readl_relaxed(hw->csi2_base + CSI2_ERR1),
		 readl_relaxed(hw->csi2_base + CSI2_ERR2),
		 readl_relaxed(hw->dcam_base + DCAM_INT_RAW),
		 cam->irq_count);
	mutex_unlock(&hw->stream_lock);
	return 0;

err_free_dummy:
	dma_free_coherent(hw->dev, cam->sizeimage + SC9830_DMA_SLACK, cam->dummy_vaddr, cam->dummy_dma);
	cam->dummy_vaddr = NULL;
	mutex_unlock(&hw->stream_lock);
	sc9830_return_buffers(cam, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void sc9830_stop_streaming(struct vb2_queue *vq)
{
	struct sc9830_cam_dev *cam = vb2_get_drv_priv(vq);
	struct sc9830_cam_hw *hw = cam->hw;

	mutex_lock(&hw->stream_lock);
	dev_info(hw->dev, "%s stopping: seq=%u irqs=%u phy_state=0x%08x dcam_raw=0x%08x\n",
		 cam->dev_name, cam->sequence, cam->irq_count,
		 readl_relaxed(hw->csi2_base + CSI2_PHY_STATE),
		 readl_relaxed(hw->dcam_base + DCAM_INT_RAW));

	sc9830_dcam_stop(hw);
	sc9830_csi2_stop(hw, cam->id);
	if (cam->id == SENSOR_FRONT_SR030)
		sc9830_sr030_power_off(hw);
	else
		sc9830_hi544_power_off(hw);

	if (cam->dummy_vaddr) {
		dma_free_coherent(hw->dev, cam->sizeimage + SC9830_DMA_SLACK, cam->dummy_vaddr, cam->dummy_dma);
		cam->dummy_vaddr = NULL;
	}
	mutex_unlock(&hw->stream_lock);

	sc9830_return_buffers(cam, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops sc9830_vb2_ops = {
	.queue_setup     = sc9830_queue_setup,
	.buf_queue       = sc9830_buf_queue,
	.start_streaming = sc9830_start_streaming,
	.stop_streaming  = sc9830_stop_streaming,
};

/* ---- V4L2 controls (HI544 exposure & analog gain) ---- */

static int sc9830_hi544_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc9830_cam_dev *cam = container_of(ctrl->handler, struct sc9830_cam_dev, ctrl_handler);
	struct sc9830_cam_hw *hw = cam->hw;
	u16 vts, reg_gain;
	int ret = 0;

	/* Only write to sensor over I2C when rear camera is powered & active */
	if (hw->active != cam)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		vts = max_t(u16, 1984, (ctrl->val + 4) & ~1);
		hi544_write16(hw, 0x0046, 0x0100);
		ret = hi544_write16(hw, 0x0006, vts);
		if (!ret)
			ret = hi544_write16(hw, 0x0004, (u16)ctrl->val);
		hi544_write16(hw, 0x0046, 0x0000);
		return ret;
	case V4L2_CID_GAIN:
		reg_gain = ((u16)(ctrl->val - 16) << 8) & 0xff00;
		hi544_write16(hw, 0x0046, 0x0100);
		ret = hi544_write16(hw, 0x003a, reg_gain);
		hi544_write16(hw, 0x0046, 0x0000);
		return ret;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops sc9830_hi544_ctrl_ops = {
	.s_ctrl = sc9830_hi544_s_ctrl,
};

/* ---- V4L2 ioctls ---- */

static int sc9830_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	struct sc9830_cam_dev *cam = video_drvdata(file);

	strscpy(cap->driver, "sc9830-cam", sizeof(cap->driver));
	strscpy(cap->card, cam->card_name, sizeof(cap->card));
	strscpy(cap->bus_info, "platform:sc9830-cam", sizeof(cap->bus_info));
	return 0;
}

static int sc9830_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct sc9830_cam_dev *cam = video_drvdata(file);

	if (f->index > 0)
		return -EINVAL;
	f->pixelformat = cam->pixfmt;
	return 0;
}

static int sc9830_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct sc9830_cam_dev *cam = video_drvdata(file);

	f->fmt.pix.width        = cam->width;
	f->fmt.pix.height       = cam->height;
	f->fmt.pix.pixelformat  = cam->pixfmt;
	f->fmt.pix.field        = V4L2_FIELD_NONE;
	f->fmt.pix.bytesperline = cam->bytesperline;
	f->fmt.pix.sizeimage    = cam->sizeimage;
	f->fmt.pix.colorspace   = cam->id == SENSOR_FRONT_SR030 ?
				  V4L2_COLORSPACE_SRGB : V4L2_COLORSPACE_RAW;
	return 0;
}

static int sc9830_enum_framesizes(struct file *file, void *fh, struct v4l2_frmsizeenum *fsize)
{
	struct sc9830_cam_dev *cam = video_drvdata(file);

	if (fsize->index > 0 || fsize->pixel_format != cam->pixfmt)
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->discrete.width  = cam->width;
	fsize->discrete.height = cam->height;
	return 0;
}

static int sc9830_enum_input(struct file *file, void *fh, struct v4l2_input *inp)
{
	struct sc9830_cam_dev *cam = video_drvdata(file);

	if (inp->index > 0)
		return -EINVAL;
	inp->type = V4L2_INPUT_TYPE_CAMERA;
	strscpy(inp->name, cam->dev_name, sizeof(inp->name));
	return 0;
}

static int sc9830_g_input(struct file *file, void *fh, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int sc9830_s_input(struct file *file, void *fh, unsigned int i)
{
	return i == 0 ? 0 : -EINVAL;
}

static const struct v4l2_ioctl_ops sc9830_ioctl_ops = {
	.vidioc_querycap         = sc9830_querycap,
	.vidioc_enum_fmt_vid_cap = sc9830_enum_fmt,
	.vidioc_g_fmt_vid_cap    = sc9830_g_fmt,
	.vidioc_s_fmt_vid_cap    = sc9830_g_fmt,
	.vidioc_try_fmt_vid_cap  = sc9830_g_fmt,
	.vidioc_enum_framesizes  = sc9830_enum_framesizes,
	.vidioc_enum_input       = sc9830_enum_input,
	.vidioc_g_input          = sc9830_g_input,
	.vidioc_s_input          = sc9830_s_input,
	.vidioc_reqbufs          = vb2_ioctl_reqbufs,
	.vidioc_create_bufs      = vb2_ioctl_create_bufs,
	.vidioc_querybuf         = vb2_ioctl_querybuf,
	.vidioc_qbuf             = vb2_ioctl_qbuf,
	.vidioc_dqbuf            = vb2_ioctl_dqbuf,
	.vidioc_streamon         = vb2_ioctl_streamon,
	.vidioc_streamoff        = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations sc9830_fops = {
	.owner          = THIS_MODULE,
	.open           = v4l2_fh_open,
	.release        = vb2_fop_release,
	.read           = vb2_fop_read,
	.poll           = vb2_fop_poll,
	.mmap           = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static int sc9830_register_cam_dev(struct sc9830_cam_hw *hw, struct sc9830_cam_dev *cam)
{
	int ret;

	cam->hw = hw;
	mutex_init(&cam->lock);
	INIT_LIST_HEAD(&cam->buf_list);

	cam->queue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	cam->queue.io_modes = VB2_MMAP | VB2_READ;
	cam->queue.drv_priv = cam;
	cam->queue.buf_struct_size = sizeof(struct sc9830_buf);
	cam->queue.ops = &sc9830_vb2_ops;
	cam->queue.mem_ops = &vb2_dma_contig_memops;
	cam->queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	cam->queue.dev = hw->dev;
	cam->queue.lock = &cam->lock;
	ret = vb2_queue_init(&cam->queue);
	if (ret)
		return ret;

	strscpy(cam->vdev.name, cam->dev_name, sizeof(cam->vdev.name));
	cam->vdev.v4l2_dev = &hw->v4l2_dev;
	cam->vdev.fops = &sc9830_fops;
	cam->vdev.ioctl_ops = &sc9830_ioctl_ops;
	cam->vdev.queue = &cam->queue;
	cam->vdev.release = video_device_release_empty;
	cam->vdev.lock = &cam->lock;
	cam->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING | V4L2_CAP_READWRITE;
	if (cam->id == SENSOR_REAR_HI544) {
		v4l2_ctrl_handler_init(&cam->ctrl_handler, 2);
		v4l2_ctrl_new_std(&cam->ctrl_handler, &sc9830_hi544_ctrl_ops,
				  V4L2_CID_EXPOSURE, 4, 4000, 1, 1833);
		v4l2_ctrl_new_std(&cam->ctrl_handler, &sc9830_hi544_ctrl_ops,
				  V4L2_CID_GAIN, 16, 256, 1, 16);
		if (cam->ctrl_handler.error) {
			ret = cam->ctrl_handler.error;
			v4l2_ctrl_handler_free(&cam->ctrl_handler);
			return ret;
		}
		cam->vdev.ctrl_handler = &cam->ctrl_handler;
	}
	video_set_drvdata(&cam->vdev, cam);

	ret = video_register_device(&cam->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		return ret;

	dev_info(hw->dev, "%s registered as /dev/%s (%ux%u)\n",
		 cam->card_name, video_device_node_name(&cam->vdev),
		 cam->width, cam->height);
	return 0;
}

/* ---- Platform probe/remove ---- */

static int sc9830_cam_probe(struct platform_device *pdev)
{
	struct sc9830_cam_hw *hw;
	u8 sr_id = 0;
	u16 hi_id = 0;
	int ret;

	hw = devm_kzalloc(&pdev->dev, sizeof(*hw), GFP_KERNEL);
	if (!hw)
		return -ENOMEM;

	hw->dev = &pdev->dev;
	mutex_init(&hw->stream_lock);
	spin_lock_init(&hw->irqlock);
	platform_set_drvdata(pdev, hw);

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	hw->dcam_base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(hw->dcam_base))
		return PTR_ERR(hw->dcam_base);
	hw->csi2_base = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(hw->csi2_base))
		return PTR_ERR(hw->csi2_base);

	hw->irq = platform_get_irq(pdev, 0);
	if (hw->irq < 0)
		return hw->irq;

	hw->adi_base = devm_ioremap(&pdev->dev, SC9830_ADI_PHYS, SC9830_ADI_SIZE);
	hw->pmu_base = devm_ioremap(&pdev->dev, PMU_APB_PHYS, 0x200);
	hw->aon_base = devm_ioremap(&pdev->dev, AON_APB_PHYS, 0x100);
	hw->mm_ahb   = devm_ioremap(&pdev->dev, MM_AHB_PHYS, 0x100);
	hw->mm_clk   = devm_ioremap(&pdev->dev, MM_CLK_PHYS, 0x100);
	if (!hw->adi_base || !hw->pmu_base || !hw->aon_base ||
	    !hw->mm_ahb || !hw->mm_clk)
		return -ENOMEM;

	hw->main_rst  = devm_gpiod_get(&pdev->dev, "main-reset", GPIOD_OUT_LOW);
	hw->main_pwdn = devm_gpiod_get(&pdev->dev, "main-pwdn", GPIOD_OUT_LOW);
	hw->sub_rst   = devm_gpiod_get(&pdev->dev, "sub-reset", GPIOD_OUT_LOW);
	hw->sub_pwdn  = devm_gpiod_get(&pdev->dev, "sub-pwdn", GPIOD_OUT_LOW);
	if (IS_ERR(hw->main_rst) || IS_ERR(hw->main_pwdn) ||
	    IS_ERR(hw->sub_rst) || IS_ERR(hw->sub_pwdn))
		return -EPROBE_DEFER;

	hw->i2c0 = i2c_get_adapter(0);
	if (!hw->i2c0)
		return -EPROBE_DEFER;

	ret = sc9830_mm_power_on(hw);
	if (ret)
		goto err_i2c;

	/* Probe front SR030PC50 */
	sc9830_sr030_power_on(hw);
	sr030_write8(hw, 0x03, 0x00);
	if (!sr030_read8(hw, 0x04, &sr_id) && sr_id == 0xb8)
		hw->front.present = true;
	sc9830_sr030_power_off(hw);

	/* Probe rear HI544 */
	sc9830_hi544_power_on(hw);
	if (!hi544_read16(hw, 0x0f16, &hi_id) && hi_id == 0x4405)
		hw->rear.present = true;
	sc9830_hi544_power_off(hw);

	if (!hw->front.present && !hw->rear.present) {
		dev_err(&pdev->dev, "No camera sensors detected on i2c0\n");
		ret = -ENODEV;
		goto err_i2c;
	}

	ret = devm_request_irq(&pdev->dev, hw->irq, sc9830_dcam_isr, 0, "sc9830-dcam", hw);
	if (ret)
		goto err_i2c;

	ret = v4l2_device_register(&pdev->dev, &hw->v4l2_dev);
	if (ret)
		goto err_i2c;

	if (hw->rear.present) {
		hw->rear.id           = SENSOR_REAR_HI544;
		hw->rear.width        = HI544_WIDTH;
		hw->rear.height       = HI544_HEIGHT;
		hw->rear.pixfmt       = V4L2_PIX_FMT_SGBRG10;
		hw->rear.bytesperline = HI544_BYTESPERLINE;
		hw->rear.sizeimage    = HI544_SIZEIMAGE;
		hw->rear.card_name    = "SC9830 Rear HI544 RAW10";
		hw->rear.dev_name     = "sc9830-hi544";
		ret = sc9830_register_cam_dev(hw, &hw->rear);
		if (ret)
			goto err_v4l2;
	}

	if (hw->front.present) {
		hw->front.id           = SENSOR_FRONT_SR030;
		hw->front.width        = SR030_WIDTH;
		hw->front.height       = SR030_HEIGHT;
		hw->front.pixfmt       = V4L2_PIX_FMT_YUYV;
		hw->front.bytesperline = SR030_BYTESPERLINE;
		hw->front.sizeimage    = SR030_SIZEIMAGE;
		hw->front.card_name    = "SC9830 Front SR030PC50 VGA";
		hw->front.dev_name     = "sc9830-sr030pc50";
		ret = sc9830_register_cam_dev(hw, &hw->front);
		if (ret)
			goto err_unreg_rear;
	}

	return 0;

err_unreg_rear:
	if (hw->rear.present) {
		video_unregister_device(&hw->rear.vdev);
		v4l2_ctrl_handler_free(&hw->rear.ctrl_handler);
	}
err_v4l2:
	v4l2_device_unregister(&hw->v4l2_dev);
err_i2c:
	i2c_put_adapter(hw->i2c0);
	return ret;
}

static void sc9830_cam_remove(struct platform_device *pdev)
{
	struct sc9830_cam_hw *hw = platform_get_drvdata(pdev);

	if (hw->rear.present) {
		video_unregister_device(&hw->rear.vdev);
		v4l2_ctrl_handler_free(&hw->rear.ctrl_handler);
	}
	if (hw->front.present)
		video_unregister_device(&hw->front.vdev);
	v4l2_device_unregister(&hw->v4l2_dev);
	if (hw->i2c0)
		i2c_put_adapter(hw->i2c0);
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

MODULE_DESCRIPTION("Spreadtrum SC9830 MIPI-CSI2/DCAM dual-camera V4L2 driver");
MODULE_LICENSE("GPL");
