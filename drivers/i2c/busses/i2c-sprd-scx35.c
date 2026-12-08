// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SCX35 / SC9830 I2C bus controller driver (r6p0)
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define I2C_CTL			0x0000
#define I2C_CMD			0x0004
#define I2C_CLKD0		0x0008
#define I2C_CLKD1		0x000c
#define I2C_RST			0x0010

#define I2C_CTL_INT		BIT(0)
#define I2C_CTL_ACK		BIT(1)
#define I2C_CTL_BUSY		BIT(2)
#define I2C_CTL_EN		BIT(4)
#define I2C_CTL_PULLUP		BIT(10)

#define I2C_CMD_INT_ACK		BIT(0)
#define I2C_CMD_TX_ACK		BIT(1)
#define I2C_CMD_WRITE		BIT(2)
#define I2C_CMD_READ		BIT(3)
#define I2C_CMD_STOP		BIT(4)
#define I2C_CMD_START		BIT(5)
#define I2C_CMD_BUSY		BIT(7)

struct scx35_i2c {
	void __iomem *base;
	struct i2c_adapter adap;
	u32 bus_freq;
	bool pull_up;
};

static int scx35_i2c_wait_int(struct scx35_i2c *i2c)
{
	int loops = 5000;

	while (--loops) {
		if (readl_relaxed(i2c->base + I2C_CTL) & I2C_CTL_INT)
			return 0;
		udelay(10);
	}
	return -ETIMEDOUT;
}

static int scx35_i2c_wait_idle(struct scx35_i2c *i2c)
{
	int loops = 5000;

	while (--loops) {
		if (!(readl_relaxed(i2c->base + I2C_CMD) & I2C_CMD_BUSY))
			return 0;
		udelay(10);
	}
	return -ETIMEDOUT;
}

static int scx35_i2c_wait_int_clear(struct scx35_i2c *i2c)
{
	int loops = 5000;

	while (--loops) {
		if (!(readl_relaxed(i2c->base + I2C_CTL) & I2C_CTL_INT))
			return 0;
		udelay(1);
	}
	return -ETIMEDOUT;
}

static int scx35_i2c_send_cmd(struct scx35_i2c *i2c, u32 cmd, bool check_ack, u8 *rx_byte)
{
	int ret;
	u32 ctl, val;

	writel_relaxed(cmd, i2c->base + I2C_CMD);
	ret = scx35_i2c_wait_int(i2c);
	if (ret)
		return ret;
	/*
	 * The interrupt can come before the command has finished. Taking the
	 * byte or starting the next command then loses data.
	 */
	ret = scx35_i2c_wait_idle(i2c);
	if (ret)
		return ret;

	val = readl_relaxed(i2c->base + I2C_CMD);
	ctl = readl_relaxed(i2c->base + I2C_CTL);
	writel_relaxed((val & 0xff00) | I2C_CMD_INT_ACK, i2c->base + I2C_CMD);
	/* or the next wait would see this command's interrupt */
	ret = scx35_i2c_wait_int_clear(i2c);
	if (ret)
		return ret;

	if (rx_byte)
		*rx_byte = (val >> 8) & 0xff;
	if (check_ack && (ctl & I2C_CTL_ACK))
		return -ENXIO;
	return 0;
}

static void scx35_i2c_hw_init(struct scx35_i2c *i2c)
{
	u32 apb_clk = 26000000;
	u32 div = (apb_clk / (4 * i2c->bus_freq)) - 1;

	writel_relaxed(1, i2c->base + I2C_RST);
	udelay(10);
	writel_relaxed(0, i2c->base + I2C_RST);

	writel_relaxed(div & 0xffff, i2c->base + I2C_CLKD0);
	writel_relaxed((div >> 16) & 0xffff, i2c->base + I2C_CLKD1);
	writel_relaxed(I2C_CTL_EN | (i2c->pull_up ? I2C_CTL_PULLUP : 0),
		       i2c->base + I2C_CTL);
	writel_relaxed(I2C_CMD_INT_ACK, i2c->base + I2C_CMD);
}

static int scx35_i2c_xfer_msg(struct scx35_i2c *i2c, struct i2c_msg *msg, bool stop)
{
	u8 addr = (msg->addr << 1) | ((msg->flags & I2C_M_RD) ? 1 : 0);
	int i, ret;

	ret = scx35_i2c_send_cmd(i2c, ((u32)addr << 8) | I2C_CMD_START | I2C_CMD_WRITE, true, NULL);
	if (ret)
		goto out_stop;

	if (msg->flags & I2C_M_RD) {
		for (i = 0; i < msg->len; i++) {
			u32 cmd = I2C_CMD_READ;
			if (i == msg->len - 1) {
				cmd |= I2C_CMD_TX_ACK; /* NACK last byte */
				if (stop)
					cmd |= I2C_CMD_STOP;
			}
			ret = scx35_i2c_send_cmd(i2c, cmd, false, &msg->buf[i]);
			if (ret)
				goto out_stop;
		}
	} else {
		for (i = 0; i < msg->len; i++) {
			u32 cmd = ((u32)msg->buf[i] << 8) | I2C_CMD_WRITE;
			if (stop && i == msg->len - 1)
				cmd |= I2C_CMD_STOP;
			ret = scx35_i2c_send_cmd(i2c, cmd, true, NULL);
			if (ret)
				goto out_stop;
		}
	}

	if (stop)
		scx35_i2c_wait_idle(i2c);
	return 0;

out_stop:
	writel_relaxed(I2C_CMD_STOP | I2C_CMD_INT_ACK, i2c->base + I2C_CMD);
	scx35_i2c_wait_idle(i2c);
	return ret;
}

static int scx35_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	struct scx35_i2c *i2c = i2c_get_adapdata(adap);
	int i, ret;

	for (i = 0; i < num; i++) {
		ret = scx35_i2c_xfer_msg(i2c, &msgs[i], i == num - 1);
		if (ret) {
			scx35_i2c_hw_init(i2c);
			return ret;
		}
	}
	return num;
}

static u32 scx35_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm scx35_i2c_algo = {
	.master_xfer = scx35_i2c_xfer,
	.functionality = scx35_i2c_func,
};

static int scx35_i2c_probe(struct platform_device *pdev)
{
	struct scx35_i2c *i2c;
	struct resource *res;

	i2c = devm_kzalloc(&pdev->dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	i2c->base = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(i2c->base))
		return PTR_ERR(i2c->base);

	/* Ensure AP_APB_EB gate and 26 MHz source clock are enabled for I2C0..4 */
	if (res && res->start >= 0x70500000 && res->start <= 0x70900000) {
		u32 idx = (res->start - 0x70500000) >> 20;
		void __iomem *apb = ioremap(0x71300000, 0x10);
		void __iomem *clk = ioremap(0x21500068 + idx * 4, 0x4);
		if (apb) {
			writel_relaxed(readl_relaxed(apb) | BIT(8 + idx), apb);
			iounmap(apb);
		}
		if (clk) {
			writel_relaxed(0, clk);
			iounmap(clk);
		}
	}

	if (of_property_read_u32(pdev->dev.of_node, "clock-frequency", &i2c->bus_freq))
		i2c->bus_freq = 100000;

	i2c->pull_up = of_property_read_bool(pdev->dev.of_node,
					     "sprd,pull-up-mode");

	scx35_i2c_hw_init(i2c);

	i2c->adap.owner = THIS_MODULE;
	i2c->adap.algo = &scx35_i2c_algo;
	i2c->adap.dev.parent = &pdev->dev;
	i2c->adap.dev.of_node = pdev->dev.of_node;
	strscpy(i2c->adap.name, "scx35-i2c", sizeof(i2c->adap.name));
	i2c_set_adapdata(&i2c->adap, i2c);

	return devm_i2c_add_adapter(&pdev->dev, &i2c->adap);
}

static const struct of_device_id scx35_i2c_of_match[] = {
	{ .compatible = "sprd,sc9830-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, scx35_i2c_of_match);

static struct platform_driver scx35_i2c_driver = {
	.probe = scx35_i2c_probe,
	.driver = {
		.name = "sprd-scx35-i2c",
		.of_match_table = scx35_i2c_of_match,
	},
};
module_platform_driver(scx35_i2c_driver);

MODULE_DESCRIPTION("Spreadtrum SCX35/SC9830 I2C bus driver");
MODULE_LICENSE("GPL");
