// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC9830 MIPI-CSI2 + DCAM V4L2 camera driver (SR030PC50 640x480 YUV422)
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
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "sr030pc50_regs.h"

#define CAM_WIDTH			640
#define CAM_HEIGHT			480
#define CAM_BYTESPERLINE		(CAM_WIDTH * 2)
#define CAM_SIZEIMAGE			(CAM_BYTESPERLINE * CAM_HEIGHT)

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
#define BIT_VDDCAMMOT_PD		BIT(7)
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
#define REG_MM_CLK_SENSOR		0x24
#define REG_MM_CLK_DCAM			0x2c

/* Synopsys CSI-2 Host Controller (0x60c00000) */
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

/* SC9830 DCAM registers (0x60800000) */
#define DCAM_CFG			0x000
#define DCAM_CONTROL			0x004
#define DCAM_PATH0_CFG			0x008
#define DCAM_PATH0_SRC_SIZE		0x00c
#define DCAM_INT_STS			0x03c
#define DCAM_INT_MASK			0x040
#define DCAM_INT_CLR			0x044
#define DCAM_INT_RAW			0x048
#define DCAM_FRM_ADDR0			0x04c
#define DCAM_ENDIAN_SEL			0x06c
#define DCAM_AHBM_STS			0x070
#define DCAM_PATH0_TRIM_START		0x0b8
#define DCAM_PATH0_TRIM_SIZE		0x0bc
#define CAP_MIPI_CTRL			0x128
#define CAP_MIPI_FRM_CTRL		0x12c
#define CAP_MIPI_START			0x130
#define CAP_MIPI_END			0x134
#define CAP_MIPI_IMG_DECI		0x138
#define CAP_MIPI_FRM_SIZE		0x140

#define DCAM_IRQ_CAP_SOF		BIT(2)
#define DCAM_IRQ_CAP_EOF		BIT(3)
#define DCAM_IRQ_PATH0_DONE		BIT(4)
#define DCAM_IRQ_PATH0_OV		BIT(5)
#define DCAM_IRQ_MIPI_OV		BIT(14)

#define SR030PC50_ADDR			0x30

struct sc9830_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct sc9830_cam {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;
	spinlock_t irqlock;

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

	struct list_head buf_list;
	struct sc9830_buf *cur_buf;
	void *dummy_vaddr;
	dma_addr_t dummy_dma;
	u32 sequence;
	u32 irq_count;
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

static int sr030_write8(struct sc9830_cam *cam, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = { .addr = SR030PC50_ADDR, .flags = 0, .len = 2, .buf = buf };
	int ret = -EIO, tries;

	for (tries = 0; tries < 5; tries++) {
		ret = i2c_transfer(cam->i2c0, &msg, 1);
		if (ret == 1)
			return 0;
		usleep_range(1000, 2000);
	}
	return ret < 0 ? ret : -EIO;
}

static int sr030_read8(struct sc9830_cam *cam, u8 reg, u8 *val)
{
	struct i2c_msg msgs[2] = {
		{ .addr = SR030PC50_ADDR, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = SR030PC50_ADDR, .flags = I2C_M_RD, .len = 1, .buf = val },
	};

	return i2c_transfer(cam->i2c0, msgs, 2) == 2 ? 0 : -EIO;
}

static int sc9830_mm_power_on(struct sc9830_cam *cam)
{
	int tries = 1000;
	u32 val;

	val = readl_relaxed(cam->pmu_base + REG_PMU_PD_MM_TOP_CFG);
	writel_relaxed(val & ~BIT_PD_MM_TOP_FORCE_SHUTDOWN,
		       cam->pmu_base + REG_PMU_PD_MM_TOP_CFG);
	while ((readl_relaxed(cam->pmu_base + REG_PMU_PWR_STATUS0_DBG) & 0xf0000000) && --tries)
		udelay(10);
	if (!tries)
		return -ETIMEDOUT;

	writel_relaxed(readl_relaxed(cam->aon_base + REG_AON_APB_EB0) | BIT_AON_MM_EB,
		       cam->aon_base + REG_AON_APB_EB0);
	udelay(10);
	writel_relaxed(readl_relaxed(cam->mm_ahb + REG_MM_AHB_EB) |
		       BIT_MM_CKG_EB | BIT_MM_DCAM_EB | BIT_MM_CSI_EB,
		       cam->mm_ahb + REG_MM_AHB_EB);
	udelay(10);
	return 0;
}

static void sc9830_dphy_write(struct sc9830_cam *cam, u8 code, u8 data)
{
	writel_relaxed(0, cam->csi2_base + CSI2_PHY_TST_CTRL1);
	udelay(1);
	writel_relaxed(BIT(1), cam->csi2_base + CSI2_PHY_TST_CTRL0);
	udelay(1);
	writel_relaxed(code | BIT(16), cam->csi2_base + CSI2_PHY_TST_CTRL1);
	udelay(1);
	writel_relaxed(0, cam->csi2_base + CSI2_PHY_TST_CTRL0);
	udelay(1);
	writel_relaxed(data, cam->csi2_base + CSI2_PHY_TST_CTRL1);
	udelay(1);
	writel_relaxed(BIT(1), cam->csi2_base + CSI2_PHY_TST_CTRL0);
	udelay(1);
}

static void sc9830_csi2_start(struct sc9830_cam *cam)
{
	u32 val;

	/* Power up PHY B (sub camera): clear bit 11, wait 500us, clear bit 10 */
	val = readl_relaxed(cam->aon_base + REG_AON_APB_PWR_CTRL);
	writel_relaxed(val & ~BIT(11), cam->aon_base + REG_AON_APB_PWR_CTRL);
	udelay(500);
	writel_relaxed(val & ~(BIT(11) | BIT(10)), cam->aon_base + REG_AON_APB_PWR_CTRL);

	/* Enable CSI2 clock & reset */
	writel_relaxed(readl_relaxed(cam->mm_ahb + REG_MM_AHB_CKG_EB) | BIT_MM_CKG_DCAM_MIPI_EB,
		       cam->mm_ahb + REG_MM_AHB_CKG_EB);
	writel_relaxed(readl_relaxed(cam->mm_ahb + REG_MM_AHB_RST) | BIT_MM_CSI_RST,
		       cam->mm_ahb + REG_MM_AHB_RST);
	udelay(5);
	writel_relaxed(readl_relaxed(cam->mm_ahb + REG_MM_AHB_RST) & ~BIT_MM_CSI_RST,
		       cam->mm_ahb + REG_MM_AHB_RST);

	/* Select PHY B */
	writel_relaxed(readl_relaxed(cam->mm_ahb + REG_MM_AHB_CSI_PHY_SEL) | 0x01,
		       cam->mm_ahb + REG_MM_AHB_CSI_PHY_SEL);

	/* D-PHY init (200 Mbps 1-lane) */
	writel_relaxed(0, cam->csi2_base + CSI2_PHY_SHUTDOWNZ);
	writel_relaxed(0, cam->csi2_base + CSI2_DPHY_RSTZ);
	writel_relaxed(BIT(0), cam->csi2_base + CSI2_PHY_TST_CTRL0);
	udelay(2);
	writel_relaxed(0, cam->csi2_base + CSI2_PHY_TST_CTRL0);
	udelay(2);

	sc9830_dphy_write(cam, 0x34, 0x14);
	sc9830_dphy_write(cam, 0x44, 0x06); /* ~200 Mbps hsfreqrange */
	sc9830_dphy_write(cam, 0x75, 0x8e); /* hsrxthssettle */
	sc9830_dphy_write(cam, 0x54, 0x14);
	sc9830_dphy_write(cam, 0x64, 0x14);
	sc9830_dphy_write(cam, 0x74, 0x14);

	writel_relaxed(0, cam->csi2_base + CSI2_PHY_TST_CTRL1);
	writel_relaxed(BIT(1), cam->csi2_base + CSI2_PHY_TST_CTRL0);
	writel_relaxed(BIT(16), cam->csi2_base + CSI2_PHY_TST_CTRL1);
	writel_relaxed(0, cam->csi2_base + CSI2_PHY_TST_CTRL0);

	/* 1 lane (N_LANES = 0), power up PHY & release resets */
	writel_relaxed(0, cam->csi2_base + CSI2_N_LANES);
	writel_relaxed(1, cam->csi2_base + CSI2_PHY_SHUTDOWNZ);
	writel_relaxed(0, cam->csi2_base + CSI2_DPHY_RSTZ);
	udelay(2);
	writel_relaxed(1, cam->csi2_base + CSI2_DPHY_RSTZ);
	writel_relaxed(0, cam->csi2_base + CSI2_RESETN);
	udelay(2);
	writel_relaxed(1, cam->csi2_base + CSI2_RESETN);
	writel_relaxed(0xffffffff, cam->csi2_base + CSI2_MSK1);
	writel_relaxed(0xffffffff, cam->csi2_base + CSI2_MSK2);
}

static void sc9830_csi2_stop(struct sc9830_cam *cam)
{
	u32 val;

	writel_relaxed(0, cam->csi2_base + CSI2_RESETN);
	writel_relaxed(0, cam->csi2_base + CSI2_PHY_SHUTDOWNZ);
	val = readl_relaxed(cam->aon_base + REG_AON_APB_PWR_CTRL);
	writel_relaxed(val | BIT(11) | BIT(10), cam->aon_base + REG_AON_APB_PWR_CTRL);
}

static void sc9830_sr030_power_on(struct sc9830_cam *cam)
{
	u16 reg = 0;

	gpiod_set_value_cansleep(cam->main_pwdn, 0);
	gpiod_set_value_cansleep(cam->main_rst, 0);
	gpiod_set_value_cansleep(cam->sub_pwdn, 0);
	gpiod_set_value_cansleep(cam->sub_rst, 0);
	msleep(1);

	if (!sc9830_adi_read(cam, ANA_LDO_VDDCAMMOT_VOL_PHYS, &reg))
		sc9830_adi_write(cam, ANA_LDO_VDDCAMMOT_VOL_PHYS, (reg & ~0xff) | 60);
	if (!sc9830_adi_read(cam, ANA_LDO_PD_CTRL_PHYS, &reg))
		sc9830_adi_write(cam, ANA_LDO_PD_CTRL_PHYS, reg & ~BIT_VDDCAMMOT_PD);
	msleep(2);

	if (!sc9830_adi_read(cam, ANA_LDO_VDDCAMA_VOL_PHYS, &reg))
		sc9830_adi_write(cam, ANA_LDO_VDDCAMA_VOL_PHYS, (reg & ~0xff) | 160);
	if (!sc9830_adi_read(cam, ANA_LDO_PD_CTRL_PHYS, &reg))
		sc9830_adi_write(cam, ANA_LDO_PD_CTRL_PHYS, reg & ~BIT_VDDCAMA_PD);
	msleep(3);

	writel_relaxed(0x00000101, cam->mm_clk + REG_MM_CLK_SENSOR);
	writel_relaxed(readl_relaxed(cam->mm_ahb + REG_MM_AHB_CKG_EB) | BIT_MM_CKG_SENSOR_EB,
		       cam->mm_ahb + REG_MM_AHB_CKG_EB);
	msleep(3);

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

static int sc9830_sr030_init_regs(struct sc9830_cam *cam)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(sr030pc50_init_regs); i++) {
		u8 reg = sr030pc50_init_regs[i].reg;
		u8 val = sr030pc50_init_regs[i].val;

		if (reg == 0xff) {
			msleep(val);
			continue;
		}
		ret = sr030_write8(cam, reg, val);
		if (ret) {
			dev_err(cam->dev, "SR030 reg[%d] 0x%02x=0x%02x failed (%d)\n", i, reg, val, ret);
			return ret;
		}
		usleep_range(150, 250);
	}
	return 0;
}

static void sc9830_dcam_set_next_buf(struct sc9830_cam *cam)
{
	dma_addr_t dma = cam->dummy_dma;

	if (!list_empty(&cam->buf_list)) {
		cam->cur_buf = list_first_entry(&cam->buf_list, struct sc9830_buf, list);
		list_del(&cam->cur_buf->list);
		dma = vb2_dma_contig_plane_dma_addr(&cam->cur_buf->vb.vb2_buf, 0);
	} else {
		cam->cur_buf = NULL;
	}
	writel_relaxed((u32)dma, cam->dcam_base + DCAM_FRM_ADDR0);
}

static irqreturn_t sc9830_dcam_isr(int irq, void *priv)
{
	struct sc9830_cam *cam = priv;
	u32 sts;
	unsigned long flags;

	sts = readl_relaxed(cam->dcam_base + DCAM_INT_STS);
	if (!sts)
		return IRQ_NONE;
	writel_relaxed(sts, cam->dcam_base + DCAM_INT_CLR);

	spin_lock_irqsave(&cam->irqlock, flags);
	cam->irq_count++;
	if (sts & DCAM_IRQ_PATH0_DONE) {
		if (cam->cur_buf) {
			cam->cur_buf->vb.vb2_buf.timestamp = ktime_get_ns();
			cam->cur_buf->vb.sequence = cam->sequence++;
			cam->cur_buf->vb.field = V4L2_FIELD_NONE;
			vb2_set_plane_payload(&cam->cur_buf->vb.vb2_buf, 0, CAM_SIZEIMAGE);
			vb2_buffer_done(&cam->cur_buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
		}
		sc9830_dcam_set_next_buf(cam);
		writel_relaxed(readl_relaxed(cam->dcam_base + DCAM_CONTROL) | BIT(9),
			       cam->dcam_base + DCAM_CONTROL);
	}
	spin_unlock_irqrestore(&cam->irqlock, flags);
	return IRQ_HANDLED;
}

static void sc9830_dcam_start(struct sc9830_cam *cam)
{
	unsigned long flags;

	/* Enable 256 MHz DCAM clock & reset DCAM */
	writel_relaxed(2, cam->mm_clk + REG_MM_CLK_DCAM);
	writel_relaxed(readl_relaxed(cam->mm_ahb + REG_MM_AHB_CKG_EB) | BIT_MM_CKG_DCAM_EB,
		       cam->mm_ahb + REG_MM_AHB_CKG_EB);
	writel_relaxed(readl_relaxed(cam->mm_ahb + REG_MM_AHB_RST) | BIT_MM_DCAM_RST,
		       cam->mm_ahb + REG_MM_AHB_RST);
	udelay(5);
	writel_relaxed(readl_relaxed(cam->mm_ahb + REG_MM_AHB_RST) & ~BIT_MM_DCAM_RST,
		       cam->mm_ahb + REG_MM_AHB_RST);

	writel_relaxed(0xffffffff, cam->dcam_base + DCAM_INT_CLR);
	writel_relaxed(0, cam->dcam_base + DCAM_INT_MASK);
	writel_relaxed(readl_relaxed(cam->dcam_base + DCAM_AHBM_STS) | BIT(8),
		       cam->dcam_base + DCAM_AHBM_STS);

	/* CSI2 input + YUV mode + continuous multi-frame (BIT 6) + YUYV order (BIT 7) */
	writel_relaxed(BIT(9), cam->dcam_base + DCAM_CFG);
	writel_relaxed(BIT(6) | BIT(7), cam->dcam_base + CAP_MIPI_CTRL);
	writel_relaxed(0, cam->dcam_base + CAP_MIPI_FRM_CTRL);
	writel_relaxed(0, cam->dcam_base + CAP_MIPI_IMG_DECI);
	writel_relaxed(0, cam->dcam_base + CAP_MIPI_START);
	writel_relaxed((CAM_WIDTH - 1) | ((CAM_HEIGHT - 1) << 16),
		       cam->dcam_base + CAP_MIPI_END);

	/* Path0: packed 1-frame YUV422 (DCAM_OUTPUT_YVYU_1FRAME = 2) */
	writel_relaxed(2 << 2, cam->dcam_base + DCAM_PATH0_CFG);
	writel_relaxed(CAM_WIDTH | (CAM_HEIGHT << 16), cam->dcam_base + DCAM_PATH0_SRC_SIZE);
	writel_relaxed(0, cam->dcam_base + DCAM_PATH0_TRIM_START);
	writel_relaxed(CAM_WIDTH | (CAM_HEIGHT << 16), cam->dcam_base + DCAM_PATH0_TRIM_SIZE);
	/* Path0 little-endian + AXI write/read little-endian */
	writel_relaxed((1 << 4) | BIT(18) | BIT(19), cam->dcam_base + DCAM_ENDIAN_SEL);

	spin_lock_irqsave(&cam->irqlock, flags);
	cam->sequence = 0;
	cam->irq_count = 0;
	sc9830_dcam_set_next_buf(cam);
	spin_unlock_irqrestore(&cam->irqlock, flags);

	/* Force copy, enable Path0, enable IRQs, start capture */
	writel_relaxed(BIT(0), cam->dcam_base + DCAM_CONTROL);
	writel_relaxed(BIT(9) | BIT(0), cam->dcam_base + DCAM_CFG);
	writel_relaxed(DCAM_IRQ_PATH0_DONE | DCAM_IRQ_CAP_SOF | DCAM_IRQ_CAP_EOF |
		       DCAM_IRQ_PATH0_OV | DCAM_IRQ_MIPI_OV,
		       cam->dcam_base + DCAM_INT_MASK);
	writel_relaxed(BIT(2) | BIT(9), cam->dcam_base + DCAM_CONTROL);
}

static void sc9830_dcam_stop(struct sc9830_cam *cam)
{
	writel_relaxed(0, cam->dcam_base + DCAM_INT_MASK);
	writel_relaxed(0, cam->dcam_base + DCAM_CONTROL);
	writel_relaxed(0, cam->dcam_base + DCAM_CFG);
	writel_relaxed(0xffffffff, cam->dcam_base + DCAM_INT_CLR);
}

/* ---- vb2 queue ops ---- */

static int sc9830_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			      unsigned int *nplanes, unsigned int sizes[],
			      struct device *alloc_devs[])
{
	if (*nplanes)
		return sizes[0] < CAM_SIZEIMAGE ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = CAM_SIZEIMAGE;
	return 0;
}

static void sc9830_buf_queue(struct vb2_buffer *vb)
{
	struct sc9830_cam *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct sc9830_buf *buf = container_of(to_vb2_v4l2_buffer(vb), struct sc9830_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(&cam->irqlock, flags);
	list_add_tail(&buf->list, &cam->buf_list);
	spin_unlock_irqrestore(&cam->irqlock, flags);
}

static void sc9830_return_buffers(struct sc9830_cam *cam, enum vb2_buffer_state state)
{
	struct sc9830_buf *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&cam->irqlock, flags);
	if (cam->cur_buf) {
		vb2_buffer_done(&cam->cur_buf->vb.vb2_buf, state);
		cam->cur_buf = NULL;
	}
	list_for_each_entry_safe(buf, tmp, &cam->buf_list, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&cam->irqlock, flags);
}

static int sc9830_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct sc9830_cam *cam = vb2_get_drv_priv(vq);
	int ret;

	ret = sc9830_mm_power_on(cam);
	if (ret) {
		sc9830_return_buffers(cam, VB2_BUF_STATE_QUEUED);
		return ret;
	}
	sc9830_sr030_power_on(cam);
	sc9830_csi2_start(cam);
	sc9830_dcam_start(cam);

	ret = sc9830_sr030_init_regs(cam);
	if (ret) {
		sc9830_dcam_stop(cam);
		sc9830_csi2_stop(cam);
		sc9830_sr030_power_off(cam);
		sc9830_return_buffers(cam, VB2_BUF_STATE_QUEUED);
		return ret;
	}

	msleep(50);
	dev_info(cam->dev, "streaming started: csi2_ver=0x%08x phy_state=0x%08x err1=0x%08x err2=0x%08x dcam_raw=0x%08x irqs=%u\n",
		 readl_relaxed(cam->csi2_base + CSI2_VERSION),
		 readl_relaxed(cam->csi2_base + CSI2_PHY_STATE),
		 readl_relaxed(cam->csi2_base + CSI2_ERR1),
		 readl_relaxed(cam->csi2_base + CSI2_ERR2),
		 readl_relaxed(cam->dcam_base + DCAM_INT_RAW),
		 cam->irq_count);
	return 0;
}

static void sc9830_stop_streaming(struct vb2_queue *vq)
{
	struct sc9830_cam *cam = vb2_get_drv_priv(vq);

	dev_info(cam->dev, "stopping stream: seq=%u irqs=%u phy_state=0x%08x dcam_raw=0x%08x\n",
		 cam->sequence, cam->irq_count,
		 readl_relaxed(cam->csi2_base + CSI2_PHY_STATE),
		 readl_relaxed(cam->dcam_base + DCAM_INT_RAW));

	sc9830_dcam_stop(cam);
	sc9830_csi2_stop(cam);
	sc9830_sr030_power_off(cam);
	sc9830_return_buffers(cam, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops sc9830_vb2_ops = {
	.queue_setup     = sc9830_queue_setup,
	.buf_queue       = sc9830_buf_queue,
	.start_streaming = sc9830_start_streaming,
	.stop_streaming  = sc9830_stop_streaming,
};

/* ---- V4L2 ioctls ---- */

static int sc9830_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "sc9830-cam", sizeof(cap->driver));
	strscpy(cap->card, "SC9830 SR030PC50 VGA Camera", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:sc9830-cam", sizeof(cap->bus_info));
	return 0;
}

static int sc9830_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index > 0)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_YUYV;
	return 0;
}

static int sc9830_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.pix.width        = CAM_WIDTH;
	f->fmt.pix.height       = CAM_HEIGHT;
	f->fmt.pix.pixelformat  = V4L2_PIX_FMT_YUYV;
	f->fmt.pix.field        = V4L2_FIELD_NONE;
	f->fmt.pix.bytesperline = CAM_BYTESPERLINE;
	f->fmt.pix.sizeimage    = CAM_SIZEIMAGE;
	f->fmt.pix.colorspace   = V4L2_COLORSPACE_SRGB;
	return 0;
}

static int sc9830_enum_framesizes(struct file *file, void *fh, struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index > 0 || fsize->pixel_format != V4L2_PIX_FMT_YUYV)
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->discrete.width = CAM_WIDTH;
	fsize->discrete.height = CAM_HEIGHT;
	return 0;
}

static const struct v4l2_ioctl_ops sc9830_ioctl_ops = {
	.vidioc_querycap         = sc9830_querycap,
	.vidioc_enum_fmt_vid_cap = sc9830_enum_fmt,
	.vidioc_g_fmt_vid_cap    = sc9830_g_fmt,
	.vidioc_try_fmt_vid_cap  = sc9830_g_fmt,
	.vidioc_s_fmt_vid_cap    = sc9830_g_fmt,
	.vidioc_enum_framesizes  = sc9830_enum_framesizes,
	.vidioc_reqbufs          = vb2_ioctl_reqbufs,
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

static int sc9830_cam_probe(struct platform_device *pdev)
{
	struct sc9830_cam *cam;
	u8 chip_id = 0;
	int ret;

	cam = devm_kzalloc(&pdev->dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;

	cam->dev = &pdev->dev;
	mutex_init(&cam->lock);
	spin_lock_init(&cam->irqlock);
	INIT_LIST_HEAD(&cam->buf_list);
	platform_set_drvdata(pdev, cam);

	dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));

	cam->dcam_base = devm_platform_ioremap_resource_byname(pdev, "dcam");
	if (IS_ERR(cam->dcam_base))
		return PTR_ERR(cam->dcam_base);
	cam->csi2_base = devm_platform_ioremap_resource_byname(pdev, "csi2");
	if (IS_ERR(cam->csi2_base))
		return PTR_ERR(cam->csi2_base);
	cam->irq = platform_get_irq(pdev, 0);
	if (cam->irq < 0)
		return cam->irq;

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
	if (!cam->i2c0)
		return -EPROBE_DEFER;

	cam->dummy_vaddr = dmam_alloc_coherent(&pdev->dev, CAM_SIZEIMAGE,
					       &cam->dummy_dma, GFP_KERNEL);
	if (!cam->dummy_vaddr) {
		ret = -ENOMEM;
		goto err_i2c;
	}

	/* Quick hardware presence check */
	ret = sc9830_mm_power_on(cam);
	if (ret)
		goto err_i2c;
	sc9830_sr030_power_on(cam);
	sr030_write8(cam, 0x03, 0x00);
	sr030_read8(cam, 0x04, &chip_id);
	sc9830_sr030_power_off(cam);
	if (chip_id != 0xb8) {
		dev_err(&pdev->dev, "SR030PC50 not detected (chip_id=0x%02x)\n", chip_id);
		ret = -ENODEV;
		goto err_i2c;
	}

	ret = devm_request_irq(&pdev->dev, cam->irq, sc9830_dcam_isr, 0, "sc9830-dcam", cam);
	if (ret)
		goto err_i2c;

	ret = v4l2_device_register(&pdev->dev, &cam->v4l2_dev);
	if (ret)
		goto err_i2c;

	cam->queue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	cam->queue.io_modes = VB2_MMAP | VB2_READ;
	cam->queue.drv_priv = cam;
	cam->queue.buf_struct_size = sizeof(struct sc9830_buf);
	cam->queue.ops = &sc9830_vb2_ops;
	cam->queue.mem_ops = &vb2_dma_contig_memops;
	cam->queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	cam->queue.dev = &pdev->dev;
	cam->queue.lock = &cam->lock;
	ret = vb2_queue_init(&cam->queue);
	if (ret)
		goto err_v4l2;

	strscpy(cam->vdev.name, "sc9830-sr030pc50", sizeof(cam->vdev.name));
	cam->vdev.v4l2_dev = &cam->v4l2_dev;
	cam->vdev.fops = &sc9830_fops;
	cam->vdev.ioctl_ops = &sc9830_ioctl_ops;
	cam->vdev.queue = &cam->queue;
	cam->vdev.release = video_device_release_empty;
	cam->vdev.lock = &cam->lock;
	cam->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING | V4L2_CAP_READWRITE;
	video_set_drvdata(&cam->vdev, cam);

	ret = video_register_device(&cam->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_v4l2;

	dev_info(&pdev->dev, "SC9830 SR030PC50 V4L2 camera registered as /dev/%s (640x480 YUYV)\n",
		 video_device_node_name(&cam->vdev));
	return 0;

err_v4l2:
	v4l2_device_unregister(&cam->v4l2_dev);
err_i2c:
	i2c_put_adapter(cam->i2c0);
	return ret;
}

static void sc9830_cam_remove(struct platform_device *pdev)
{
	struct sc9830_cam *cam = platform_get_drvdata(pdev);

	video_unregister_device(&cam->vdev);
	v4l2_device_unregister(&cam->v4l2_dev);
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

MODULE_DESCRIPTION("Spreadtrum SC9830 MIPI-CSI2/DCAM V4L2 camera driver");
MODULE_LICENSE("GPL");
