// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum Marlin SC2331 power, UART0 FDL1 loader, SDIO transport,
 * and SDIO firmware loader for SC9830 / Samsung Galaxy J1 Mini LTE (SM-J105F).
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/mmc/card.h>
#include <linux/mmc/core.h>
#include <linux/mmc/host.h>
#include <linux/mmc/sdio.h>
#include <linux/mmc/sdio_func.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "../../mmc/host/sdhci.h"
#include "marlin_sdio.h"

/* SC9830 ADI registers */
#define SC9830_ADI_PHYS		0x40030000
#define SC9830_ADI_SIZE		0x9000
#define REG_ADI_RD_CMD		0x0024
#define REG_ADI_RD_DATA		0x0028
#define REG_ADI_FIFO_STS	0x002c
#define BIT_RD_CMD_BUSY		BIT(31)
#define BIT_FIFO_FULL		BIT(11)
#define BIT_FIFO_EMPTY		BIT(10)

#define ANA_LDO_PD_CTRL_PHYS	0x40038814
#define BIT_VDDCON_PD		BIT(13)	/* 0x2000: 1.6V Marlin core */
#define BIT_VDDWIFIPA_PD	BIT(11)	/* 0x0800: 3.3V Wi-Fi PA */

/* SC9830 AON APB registers */
#define SC9830_AON_APB_PHYS	0x402e0000
#define SC9830_AON_APB_SIZE	0x1000
#define AON_APB_EB1		0x0004
#define AON_APB_CGM_AUX0	0x0088
#define BIT_AUX0_EB		BIT(2)

/* SC9830 UART0 (Marlin FDL1 boot UART) */
#define SC9830_UART0_PHYS	0x70000000
#define SC9830_UART0_SIZE	0x100
#define SPRD_TXD		0x0000
#define SPRD_RXD		0x0004
#define SPRD_STS1		0x000c
#define SPRD_IEN		0x0010
#define SPRD_ICLR		0x0014
#define SPRD_LCR		0x0018
#define SPRD_CTL1		0x001c
#define SPRD_CLKD0		0x0024
#define SPRD_CLKD1		0x0028

/* Marlin SDIO IDs and protocol constants */
#define MARLIN_VENDOR_ID	0x0000
#define MARLIN_DEVICE_ID	0x2331
#define MARLIN_FDL_ADDR		0x80000000U
#define MARLIN_FW_ADDR		0x00100000U

#define BSL_CMD_CONNECT		0x0000
#define BSL_CMD_START_DATA	0x0001
#define BSL_CMD_MIDST_DATA	0x0002
#define BSL_CMD_END_DATA	0x0003
#define BSL_CMD_EXEC_DATA	0x0004
#define BSL_REP_ACK		0x0080
#define BSL_REP_VER		0x0081

typedef void (*sdio_cb_t)(void);
typedef void (*sdio_cb_para_t)(int);

struct sdio_chn_handler {
	sdio_cb_t cb;
	sdio_cb_para_t cb_para;
};

struct marlin_dev {
	struct device *dev;
	struct gpio_desc *gpio_reset;
	struct gpio_desc *gpio_wake_out;
	struct gpio_desc *gpio_wake_ack;
	struct gpio_desc *gpio_data_irq;
	struct gpio_desc *gpio_io_ready;
	void __iomem *adi_base;
	void __iomem *aon_base;
	void __iomem *uart0_base;

	int data_irq;
	int wake_ack_irq;

	struct mutex sdio_lock;
	struct sdio_func *func1;
	struct sdio_func func0;

	struct completion sdio_ready;
	struct completion dl_rx_done;
	struct completion wake_ack_done;
	struct work_struct irq_work;

	struct sdio_chn_handler chn_handlers[MARLIN_INVALID_CHN];
	atomic_t dl_finished;
	atomic_t wlan_open;
	bool marlin_awake;
};

static struct marlin_dev *g_marlin;

/* ---- SC9830 ADI helpers ---- */

static int sc9830_adi_read(struct marlin_dev *m, u32 paddr, u16 *out)
{
	int cnt = 2000;
	u32 val;

	writel_relaxed(paddr, m->adi_base + REG_ADI_RD_CMD);
	do {
		val = readl_relaxed(m->adi_base + REG_ADI_RD_DATA);
		if (!(val & BIT_RD_CMD_BUSY)) {
			*out = val & 0xffff;
			return 0;
		}
		udelay(1);
	} while (--cnt > 0);

	return -ETIMEDOUT;
}

static int sc9830_adi_write(struct marlin_dev *m, u32 paddr, u16 val)
{
	int cnt = 2000;

	while ((readl_relaxed(m->adi_base + REG_ADI_FIFO_STS) & BIT_FIFO_FULL) &&
	       --cnt > 0)
		udelay(1);
	if (cnt <= 0)
		return -ETIMEDOUT;

	writel_relaxed(val, m->adi_base + (paddr - SC9830_ADI_PHYS));

	cnt = 2000;
	while (!(readl_relaxed(m->adi_base + REG_ADI_FIFO_STS) & BIT_FIFO_EMPTY) &&
	       --cnt > 0)
		udelay(1);

	return cnt > 0 ? 0 : -ETIMEDOUT;
}

/* ---- CRC16-XMODEM & HDLC framing ---- */

static u16 crc16_xmodem(const u8 *data, size_t len)
{
	u16 crc = 0;
	size_t i;
	int b;

	for (i = 0; i < len; i++) {
		crc ^= (u16)data[i] << 8;
		for (b = 0; b < 8; b++) {
			if (crc & 0x8000)
				crc = (crc << 1) ^ 0x1021;
			else
				crc <<= 1;
		}
	}
	return crc;
}

static size_t hdlc_build_frame(u8 *out, u16 type, const u8 *payload, size_t len)
{
	u8 hdr[4];
	u16 crc;
	size_t i, pos = 0;

	hdr[0] = type >> 8;
	hdr[1] = type & 0xff;
	hdr[2] = len >> 8;
	hdr[3] = len & 0xff;

	crc = crc16_xmodem(hdr, 4);
	for (i = 0; i < len; i++) {
		int b;
		crc ^= (u16)payload[i] << 8;
		for (b = 0; b < 8; b++)
			crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
	}

	out[pos++] = 0x7e;
	for (i = 0; i < 4; i++) {
		if (hdr[i] == 0x7e || hdr[i] == 0x7d) {
			out[pos++] = 0x7d;
			out[pos++] = hdr[i] ^ 0x20;
		} else {
			out[pos++] = hdr[i];
		}
	}
	for (i = 0; i < len; i++) {
		u8 c = payload[i];
		if (c == 0x7e || c == 0x7d) {
			out[pos++] = 0x7d;
			out[pos++] = c ^ 0x20;
		} else {
			out[pos++] = c;
		}
	}
	{
		u8 cb[2] = { crc >> 8, crc & 0xff };
		for (i = 0; i < 2; i++) {
			if (cb[i] == 0x7e || cb[i] == 0x7d) {
				out[pos++] = 0x7d;
				out[pos++] = cb[i] ^ 0x20;
			} else {
				out[pos++] = cb[i];
			}
		}
	}
	out[pos++] = 0x7e;
	return pos;
}

/* ---- Polled UART0 FDL1 loader ---- */

static void uart0_init_115200(struct marlin_dev *m)
{
	void __iomem *u = m->uart0_base;
	int cnt = 256;

	writel_relaxed(0, u + SPRD_IEN);
	writel_relaxed(0xffff, u + SPRD_ICLR);
	writel_relaxed(0, u + SPRD_CTL1);
	writel_relaxed(0x1c, u + SPRD_LCR); /* 8N1 */
	writel_relaxed(26000000 / 115200, u + SPRD_CLKD0); /* 226 */
	writel_relaxed(0, u + SPRD_CLKD1);

	/* Drain RX FIFO */
	while ((readl_relaxed(u + SPRD_STS1) & 0xff) && --cnt > 0)
		readl_relaxed(u + SPRD_RXD);
}

static void uart0_write_buf(struct marlin_dev *m, const u8 *buf, size_t len)
{
	void __iomem *u = m->uart0_base;
	size_t i;

	for (i = 0; i < len; i++) {
		int wait = 50000;
		while ((((readl_relaxed(u + SPRD_STS1) >> 8) & 0xff) >= 120) &&
		       --wait > 0)
			udelay(5);
		writel_relaxed(buf[i], u + SPRD_TXD);
	}
}

static int uart0_read_byte(struct marlin_dev *m, u8 *out, unsigned int timeout_ms)
{
	void __iomem *u = m->uart0_base;
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);

	while (time_before(jiffies, deadline)) {
		if (readl_relaxed(u + SPRD_STS1) & 0xff) {
			*out = readl_relaxed(u + SPRD_RXD) & 0xff;
			return 0;
		}
		usleep_range(50, 150);
	}
	return -ETIMEDOUT;
}

static int uart0_recv_frame(struct marlin_dev *m, u8 *out, size_t max_len,
			    unsigned int timeout_ms)
{
	bool started = false, esc = false;
	size_t pos = 0;
	u8 c;

	while (1) {
		if (uart0_read_byte(m, &c, timeout_ms))
			return -ETIMEDOUT;
		if (c == 0x7e) {
			if (started && pos > 0)
				return pos;
			started = true;
			pos = 0;
			esc = false;
			continue;
		}
		if (!started)
			continue;
		if (esc) {
			c ^= 0x20;
			esc = false;
		} else if (c == 0x7d) {
			esc = true;
			continue;
		}
		if (pos < max_len)
			out[pos++] = c;
	}
}

static int marlin_download_fdl_uart(struct marlin_dev *m)
{
	const struct firmware *fw = NULL;
	u8 *txbuf;
	u8 rxbuf[64];
	u8 start_payload[8];
	size_t off, chunk, flen;
	int ret, rxlen, tries;

	ret = request_firmware(&fw, "sc2331_fdl.bin", m->dev);
	if (ret) {
		dev_err(m->dev, "request_firmware(sc2331_fdl.bin) failed: %d\n", ret);
		return ret;
	}

	txbuf = kmalloc(2048, GFP_KERNEL);
	if (!txbuf) {
		release_firmware(fw);
		return -ENOMEM;
	}

	uart0_init_115200(m);

	/* 1. Handshake */
	rxlen = -ETIMEDOUT;
	for (tries = 0; tries < 5; tries++) {
		u8 hs[16];
		memset(hs, 0x7e, sizeof(hs));
		uart0_write_buf(m, hs, sizeof(hs));
		rxlen = uart0_recv_frame(m, rxbuf, sizeof(rxbuf), 500);
		if (rxlen >= 6 && rxbuf[0] == 0x00 && rxbuf[1] == BSL_REP_VER)
			break;
	}
	if (rxlen < 6 || rxbuf[1] != BSL_REP_VER) {
		dev_err(m->dev, "UART0 FDL handshake failed (rxlen=%d)\n", rxlen);
		ret = -EIO;
		goto out;
	}
	dev_info(m->dev, "Marlin ROM handshake OK (%.5s)\n", rxbuf + 4);

	/* 2. CMD_CONNECT */
	flen = hdlc_build_frame(txbuf, BSL_CMD_CONNECT, NULL, 0);
	uart0_write_buf(m, txbuf, flen);
	rxlen = uart0_recv_frame(m, rxbuf, sizeof(rxbuf), 1000);
	if (rxlen < 4 || rxbuf[0] != 0x00 || rxbuf[1] != BSL_REP_ACK) {
		dev_err(m->dev, "FDL CMD_CONNECT failed\n");
		ret = -EIO;
		goto out;
	}

	/* 3. CMD_START_DATA */
	start_payload[0] = (MARLIN_FDL_ADDR >> 24) & 0xff;
	start_payload[1] = (MARLIN_FDL_ADDR >> 16) & 0xff;
	start_payload[2] = (MARLIN_FDL_ADDR >> 8) & 0xff;
	start_payload[3] = MARLIN_FDL_ADDR & 0xff;
	start_payload[4] = (fw->size >> 24) & 0xff;
	start_payload[5] = (fw->size >> 16) & 0xff;
	start_payload[6] = (fw->size >> 8) & 0xff;
	start_payload[7] = fw->size & 0xff;
	flen = hdlc_build_frame(txbuf, BSL_CMD_START_DATA, start_payload, 8);
	uart0_write_buf(m, txbuf, flen);
	rxlen = uart0_recv_frame(m, rxbuf, sizeof(rxbuf), 1000);
	if (rxlen < 4 || rxbuf[1] != BSL_REP_ACK) {
		dev_err(m->dev, "FDL CMD_START_DATA failed\n");
		ret = -EIO;
		goto out;
	}

	/* 4. CMD_MIDST_DATA */
	for (off = 0; off < fw->size; off += 528) {
		chunk = min_t(size_t, 528, fw->size - off);
		flen = hdlc_build_frame(txbuf, BSL_CMD_MIDST_DATA, fw->data + off, chunk);
		uart0_write_buf(m, txbuf, flen);
		rxlen = uart0_recv_frame(m, rxbuf, sizeof(rxbuf), 1000);
		if (rxlen < 4 || rxbuf[1] != BSL_REP_ACK) {
			dev_err(m->dev, "FDL CMD_MIDST_DATA failed at %zu\n", off);
			ret = -EIO;
			goto out;
		}
	}

	/* 5. CMD_END_DATA */
	flen = hdlc_build_frame(txbuf, BSL_CMD_END_DATA, NULL, 0);
	uart0_write_buf(m, txbuf, flen);
	rxlen = uart0_recv_frame(m, rxbuf, sizeof(rxbuf), 1000);
	if (rxlen < 4 || rxbuf[1] != BSL_REP_ACK) {
		dev_err(m->dev, "FDL CMD_END_DATA failed\n");
		ret = -EIO;
		goto out;
	}

	/* 6. CMD_EXEC_DATA */
	flen = hdlc_build_frame(txbuf, BSL_CMD_EXEC_DATA, NULL, 0);
	uart0_write_buf(m, txbuf, flen);
	rxlen = uart0_recv_frame(m, rxbuf, sizeof(rxbuf), 1000);
	if (rxlen < 4 || rxbuf[1] != BSL_REP_ACK) {
		dev_err(m->dev, "FDL CMD_EXEC_DATA failed\n");
		ret = -EIO;
		goto out;
	}

	dev_info(m->dev, "sc2331_fdl.bin (%zu bytes) downloaded and executing!\n", fw->size);
	ret = 0;
out:
	kfree(txbuf);
	release_firmware(fw);
	return ret;
}

/* ---- Power control ---- */

int marlin_get_data_irq_val(void)
{
	if (!g_marlin || !g_marlin->gpio_data_irq)
		return 0;
	return gpiod_get_value(g_marlin->gpio_data_irq);
}
EXPORT_SYMBOL_GPL(marlin_get_data_irq_val);

void marlin_pa_enable(bool enable)
{
	u16 pd = 0;

	if (!g_marlin)
		return;
	if (!sc9830_adi_read(g_marlin, ANA_LDO_PD_CTRL_PHYS, &pd)) {
		if (enable)
			pd &= ~BIT_VDDWIFIPA_PD;
		else
			pd |= BIT_VDDWIFIPA_PD;
		sc9830_adi_write(g_marlin, ANA_LDO_PD_CTRL_PHYS, pd);
	}
}
EXPORT_SYMBOL_GPL(marlin_pa_enable);

static int marlin_power_on(struct marlin_dev *m)
{
	u16 pd = 0;
	u32 aux0, eb1;
	int ret;

	gpiod_set_value_cansleep(m->gpio_reset, 0);
	gpiod_set_value_cansleep(m->gpio_wake_out, 0);
	msleep(2);

	ret = sc9830_adi_read(m, ANA_LDO_PD_CTRL_PHYS, &pd);
	if (ret)
		return ret;
	pd &= ~(BIT_VDDCON_PD | BIT_VDDWIFIPA_PD);
	ret = sc9830_adi_write(m, ANA_LDO_PD_CTRL_PHYS, pd);
	if (ret)
		return ret;

	aux0 = readl_relaxed(m->aon_base + AON_APB_CGM_AUX0);
	aux0 &= ~0x0f;
	writel_relaxed(aux0, m->aon_base + AON_APB_CGM_AUX0);

	eb1 = readl_relaxed(m->aon_base + AON_APB_EB1);
	eb1 |= BIT_AUX0_EB;
	writel_relaxed(eb1, m->aon_base + AON_APB_EB1);

	msleep(5);
	gpiod_set_value_cansleep(m->gpio_reset, 1);
	msleep(20);
	return 0;
}

static void marlin_power_off(struct marlin_dev *m)
{
	u16 pd = 0;

	gpiod_set_value_cansleep(m->gpio_reset, 0);
	if (!sc9830_adi_read(m, ANA_LDO_PD_CTRL_PHYS, &pd)) {
		pd |= BIT_VDDCON_PD | BIT_VDDWIFIPA_PD;
		sc9830_adi_write(m, ANA_LDO_PD_CTRL_PHYS, pd);
	}
}

/* ---- Exported SDIO transport API (matches stock sdiodev) ---- */

int sdio_chn_status(unsigned short chn, unsigned short *status)
{
	struct marlin_dev *m = g_marlin;
	u8 s0 = 0, s1 = 0;
	int err = 0, ret = 0;

	if (!m || !m->func1)
		return -ENODEV;

	mutex_lock(&m->sdio_lock);
	sdio_claim_host(m->func1);
	if (chn & 0x00ff) {
		s0 = sdio_readb(&m->func0, 0x840, &err);
		if (err || s0 == 0xff)
			ret = -EIO;
	}
	if (chn & 0xff00) {
		s1 = sdio_readb(&m->func0, 0x841, &err);
		if (err || s1 == 0xff)
			ret = -EIO;
	}
	sdio_release_host(m->func1);
	mutex_unlock(&m->sdio_lock);

	*status = ((u16)s0 | ((u16)s1 << 8)) & chn;
	return ret;
}
EXPORT_SYMBOL_GPL(sdio_chn_status);

int sdio_dev_get_chn_datalen(unsigned int chn)
{
	struct marlin_dev *m = g_marlin;
	u8 b0, b1, b2;
	int err = 0;

	if (!m || !m->func1 || chn >= MARLIN_INVALID_CHN)
		return -ENODEV;

	mutex_lock(&m->sdio_lock);
	sdio_claim_host(m->func1);
	b0 = sdio_readb(&m->func0, 0x800 + 4 * chn, &err);
	b1 = sdio_readb(&m->func0, 0x801 + 4 * chn, &err);
	b2 = sdio_readb(&m->func0, 0x802 + 4 * chn, &err);
	sdio_release_host(m->func1);
	mutex_unlock(&m->sdio_lock);

	if (err || b0 == 0xff || b1 == 0xff || b2 == 0xff)
		return -EIO;

	return (int)((u32)b0 | ((u32)b1 << 8) | ((u32)b2 << 16));
}
EXPORT_SYMBOL_GPL(sdio_dev_get_chn_datalen);

int sdio_dev_write(unsigned int chn, void *data_buf, unsigned int count)
{
	struct marlin_dev *m = g_marlin;
	int ret, avail;

	if (!m || !m->func1)
		return -ENODEV;

	if (chn != 0 && chn != 1) {
		avail = sdio_dev_get_chn_datalen(chn);
		if (avail < (int)count || avail <= 0) {
			dev_err(m->dev, "sdio_dev_write chn %u: avail=%d < count=%u\n",
				chn, avail, count);
			return -EIO;
		}
	}

	mutex_lock(&m->sdio_lock);
	sdio_claim_host(m->func1);
	/* SC2331 quirk: fixed address (incr_addr = 0) -> sdio_writesb in <=32KB chunks */
	{
		const u8 *p = data_buf;
		unsigned int rem = count;
		ret = 0;
		while (rem > 0) {
			unsigned int step = min_t(unsigned int, rem, 32768);
			ret = sdio_writesb(m->func1, chn, (void *)p, step);
			if (ret)
				break;
			p += step;
			rem -= step;
		}
	}
	sdio_release_host(m->func1);
	mutex_unlock(&m->sdio_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(sdio_dev_write);

int sdio_dev_read(unsigned int chn, void *read_buf, unsigned int *count)
{
	struct marlin_dev *m = g_marlin;
	int ret, len;

	if (!m || !m->func1)
		return -ENODEV;

	len = sdio_dev_get_chn_datalen(chn);
	if (len <= 0)
		return -EIO;

	mutex_lock(&m->sdio_lock);
	sdio_claim_host(m->func1);
	ret = sdio_readsb(m->func1, read_buf, chn, len);
	sdio_release_host(m->func1);
	mutex_unlock(&m->sdio_lock);

	if (count)
		*count = len;
	return ret;
}
EXPORT_SYMBOL_GPL(sdio_dev_read);

int sdio_read_wlan(unsigned int chn, void *read_buf, unsigned int *count)
{
	struct marlin_dev *m = g_marlin;
	const unsigned int len = 16384;
	int ret;

	if (!m || !m->func1)
		return -ENODEV;

	mutex_lock(&m->sdio_lock);
	sdio_claim_host(m->func1);
	ret = sdio_readsb(m->func1, read_buf, chn, len);
	sdio_release_host(m->func1);
	mutex_unlock(&m->sdio_lock);

	if (count)
		*count = len;
	return ret;
}
EXPORT_SYMBOL_GPL(sdio_read_wlan);

int sdiodev_readchn_init(int chn, void *callback, bool with_para)
{
	struct marlin_dev *m = g_marlin;

	if (!m || chn < 0 || chn >= MARLIN_INVALID_CHN)
		return -EINVAL;

	if (with_para)
		m->chn_handlers[chn].cb_para = callback;
	else
		m->chn_handlers[chn].cb = callback;
	return 0;
}
EXPORT_SYMBOL_GPL(sdiodev_readchn_init);

int sdiodev_readchn_uninit(unsigned int chn)
{
	struct marlin_dev *m = g_marlin;

	if (!m || chn >= MARLIN_INVALID_CHN)
		return -EINVAL;

	m->chn_handlers[chn].cb = NULL;
	m->chn_handlers[chn].cb_para = NULL;
	return 0;
}
EXPORT_SYMBOL_GPL(sdiodev_readchn_uninit);

int set_wlan_status(int status)
{
	if (g_marlin)
		atomic_set(&g_marlin->wlan_open, status);
	return 0;
}
EXPORT_SYMBOL_GPL(set_wlan_status);

int get_sprd_download_fin(void)
{
	return g_marlin ? atomic_read(&g_marlin->dl_finished) : 0;
}
EXPORT_SYMBOL_GPL(get_sprd_download_fin);

void set_sprd_download_fin(int dl_tag)
{
	if (g_marlin)
		atomic_set(&g_marlin->dl_finished, dl_tag);
}
EXPORT_SYMBOL_GPL(set_sprd_download_fin);

int set_marlin_wakeup(unsigned int chn, unsigned int user_id)
{
	struct marlin_dev *m = g_marlin;
	int woken;

	if (!m || !atomic_read(&m->dl_finished))
		return -EAGAIN;

	if (gpiod_get_value_cansleep(m->gpio_wake_ack)) {
		gpiod_set_value_cansleep(m->gpio_wake_out, 0);
		return 0;
	}

	/* Guarantee a clean 0 -> 1 rising edge on wake_out (GPIO 133) */
	gpiod_set_value_cansleep(m->gpio_wake_out, 0);
	udelay(50);

	reinit_completion(&m->wake_ack_done);
	gpiod_set_value_cansleep(m->gpio_wake_out, 1);

	woken = wait_for_completion_timeout(&m->wake_ack_done,
					    msecs_to_jiffies(100)) ||
		gpiod_get_value_cansleep(m->gpio_wake_ack);

	/* Stock protocol: pull wake_out back low immediately after wake_ack */
	gpiod_set_value_cansleep(m->gpio_wake_out, 0);

	if (!woken) {
		dev_warn_ratelimited(m->dev, "marlin wake_ack timeout\n");
		return -ETIMEDOUT;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(set_marlin_wakeup);

int set_marlin_sleep(unsigned int chn, unsigned int user_id)
{
	struct marlin_dev *m = g_marlin;

	if (!m)
		return 0;
	gpiod_set_value_cansleep(m->gpio_wake_out, 0);
	return 0;
}
EXPORT_SYMBOL_GPL(set_marlin_sleep);

/* ---- Interrupt handlers ---- */

static void marlin_irq_work_fn(struct work_struct *work)
{
	struct marlin_dev *m = container_of(work, struct marlin_dev, irq_work);
	unsigned short st = 0;
	int chn;

	if (sdio_chn_status(0xff00, &st))
		return;

	for (chn = 8; chn < MARLIN_INVALID_CHN; chn++) {
		if (!(st & BIT(chn)))
			continue;
		if (chn == MARLIN_DL_CHN_READ) {
			complete(&m->dl_rx_done);
		} else if (m->chn_handlers[chn].cb_para) {
			m->chn_handlers[chn].cb_para(chn);
		} else if (m->chn_handlers[chn].cb) {
			m->chn_handlers[chn].cb();
		} else {
			/* Flush unhandled channel so Marlin doesn't stall */
			int len = sdio_dev_get_chn_datalen(chn);
			if (len > 0 && len <= 16384) {
				void *tmp = kmalloc(len, GFP_KERNEL);
				if (tmp) {
					sdio_dev_read(chn, tmp, NULL);
					kfree(tmp);
				}
			}
		}
	}
}

static irqreturn_t marlin_data_irq_handler(int irq, void *dev_id)
{
	struct marlin_dev *m = dev_id;

	if (atomic_read(&m->dl_finished) &&
	    m->chn_handlers[MARLIN_WIFI_CHN_8].cb_para) {
		m->chn_handlers[MARLIN_WIFI_CHN_8].cb_para(MARLIN_WIFI_CHN_8);
	} else {
		schedule_work(&m->irq_work);
	}
	return IRQ_HANDLED;
}

static irqreturn_t marlin_wake_ack_handler(int irq, void *dev_id)
{
	struct marlin_dev *m = dev_id;

	complete(&m->wake_ack_done);
	return IRQ_HANDLED;
}

/* ---- SDIO Firmware Downloader (sc2331_fw.bin -> 0x00100000) ---- */

static u16 sdio_dl_csum(const u8 *data, size_t len)
{
	u32 sum = 0;

	while (len > 1) {
		sum += (u16)data[0] | ((u16)data[1] << 8);
		data += 2;
		len -= 2;
	}
	if (len)
		sum += data[0];
	sum = (sum & 0xffff) + (sum >> 16);
	sum += (sum >> 16);
	return (u16)(~sum);
}

static size_t sdio_dl_build_pkt(u8 *out, u16 type, const u8 *payload, size_t len)
{
	u16 dcsum, hcsum;

	if (type == BSL_CMD_MIDST_DATA) {
		out[0] = len & 0xff;
		out[1] = (len >> 8) & 0xff;
		out[2] = BSL_CMD_MIDST_DATA;
		out[3] = (len >> 16) & 0xff;
		out[4] = 0;
		out[5] = 0;
		hcsum = sdio_dl_csum(out, 6);
		out[6] = hcsum & 0xff;
		out[7] = (hcsum >> 8) & 0xff;
		if (len > 0)
			memcpy(out + 8, payload, len);
		return 8 + len;
	}

	if (type == BSL_CMD_END_DATA) {
		out[0] = 4;
		out[1] = 0;
		out[2] = BSL_CMD_END_DATA;
		out[3] = 0;
		dcsum = sdio_dl_csum(out + 8, 0); /* 0xffff */
		out[4] = dcsum & 0xff;
		out[5] = (dcsum >> 8) & 0xff;
		hcsum = sdio_dl_csum(out, 6);
		out[6] = hcsum & 0xff;
		out[7] = (hcsum >> 8) & 0xff;
		memset(out + 8, 0, 4);
		return 12;
	}

	out[0] = len & 0xff;
	out[1] = (len >> 8) & 0xff;
	out[2] = type & 0xff;
	out[3] = (type >> 8) & 0xff;
	if (len > 0)
		memcpy(out + 8, payload, len);
	dcsum = sdio_dl_csum(out + 8, len);
	out[4] = dcsum & 0xff;
	out[5] = (dcsum >> 8) & 0xff;
	hcsum = sdio_dl_csum(out, 6);
	out[6] = hcsum & 0xff;
	out[7] = (hcsum >> 8) & 0xff;
	return 8 + len;
}

static int sdio_dl_send_and_ack(struct marlin_dev *m, const u8 *pkt, size_t plen)
{
	u8 *rxbuf;
	unsigned int rxlen = 0;
	int ret, tries;

	rxbuf = kzalloc(64, GFP_KERNEL);
	if (!rxbuf)
		return -ENOMEM;

	reinit_completion(&m->dl_rx_done);
	ret = sdio_dev_write(MARLIN_DL_CHN_WRITE, (void *)pkt, plen);
	if (ret) {
		dev_err(m->dev, "SDIO DL write (%zu bytes) failed: %d\n", plen, ret);
		goto out;
	}

	/* Wait for data_irq OR poll chn 12 status */
	if (!wait_for_completion_timeout(&m->dl_rx_done, msecs_to_jiffies(200))) {
		unsigned short st = 0;
		for (tries = 0; tries < 50; tries++) {
			if (!sdio_chn_status(0xffff, &st) &&
			    (st & BIT(MARLIN_DL_CHN_READ)))
				break;
			msleep(10);
		}
		if (!(st & BIT(MARLIN_DL_CHN_READ))) {
			dev_err(m->dev, "SDIO DL ACK timeout (chn_st=0x%04x chn3=%d chn12=%d irq=%d)\n",
				st, sdio_dev_get_chn_datalen(3), sdio_dev_get_chn_datalen(12),
				gpiod_get_value_cansleep(m->gpio_data_irq));
			ret = -ETIMEDOUT;
			goto out;
		}
	}

	ret = sdio_dev_read(MARLIN_DL_CHN_READ, rxbuf, &rxlen);
	if (ret) {
		dev_err(m->dev, "SDIO DL read ACK failed: %d\n", ret);
		goto out;
	}

	/* Accept both BE (00 80 ...) and LE (len type=80 00 ...) ACK headers */
	if (rxlen < 4 || !((rxbuf[0] == 0x00 && rxbuf[1] == BSL_REP_ACK) ||
			   (rxbuf[2] == BSL_REP_ACK && rxbuf[3] == 0x00) ||
			   (rxbuf[0] == 0x7e && rxbuf[2] == BSL_REP_ACK))) {
		dev_err(m->dev, "SDIO DL bad ACK (len=%u): %*ph\n",
			rxlen, min_t(unsigned int, rxlen, 16), rxbuf);
		ret = -EIO;
		goto out;
	}
	ret = 0;
out:
	kfree(rxbuf);
	return ret;
}

static int marlin_download_fw_sdio(struct marlin_dev *m)
{
	const size_t chunk_sz = 128 * 1024; /* 0x20000 */
	const struct firmware *fw = NULL;
	u8 *txbuf;
	u8 start_payload[8];
	u8 exec_payload[4];
	size_t off, copy_len, rounded_size, plen;
	int ret, chn3_len;

	chn3_len = sdio_dev_get_chn_datalen(MARLIN_DL_CHN_WRITE);
	dev_info(m->dev, "Marlin SDIO FDL ready: chn3 avail=%d bytes\n", chn3_len);

	ret = request_firmware(&fw, "sc2331_fw.bin", m->dev);
	if (ret) {
		dev_err(m->dev, "request_firmware(sc2331_fw.bin) failed: %d\n", ret);
		return ret;
	}

	txbuf = kmalloc(chunk_sz + 64, GFP_KERNEL);
	if (!txbuf) {
		release_firmware(fw);
		return -ENOMEM;
	}

	rounded_size = round_up(fw->size, chunk_sz);

	/* 1. CMD_START_DATA (0x00100000, rounded_size) — no CMD_CONNECT on SDIO */
	start_payload[0] = (MARLIN_FW_ADDR >> 24) & 0xff;
	start_payload[1] = (MARLIN_FW_ADDR >> 16) & 0xff;
	start_payload[2] = (MARLIN_FW_ADDR >> 8) & 0xff;
	start_payload[3] = MARLIN_FW_ADDR & 0xff;
	start_payload[4] = (rounded_size >> 24) & 0xff;
	start_payload[5] = (rounded_size >> 16) & 0xff;
	start_payload[6] = (rounded_size >> 8) & 0xff;
	start_payload[7] = rounded_size & 0xff;
	plen = sdio_dl_build_pkt(txbuf, BSL_CMD_START_DATA, start_payload, 8);
	ret = sdio_dl_send_and_ack(m, txbuf, plen);
	if (ret)
		goto out;
	dev_info(m->dev, "SDIO FW CMD_START_DATA ACK OK (chn3 avail=%d)\n",
		 sdio_dev_get_chn_datalen(MARLIN_DL_CHN_WRITE));

	/* 2. CMD_MIDST_DATA (128 KiB chunks, last chunk padded with 0xff) */
	for (off = 0; off < rounded_size; off += chunk_sz) {
		copy_len = (off < fw->size) ? min_t(size_t, chunk_sz, fw->size - off) : 0;
		memset(txbuf + 8, 0xff, chunk_sz);
		if (copy_len > 0)
			memcpy(txbuf + 8, fw->data + off, copy_len);
		plen = sdio_dl_build_pkt(txbuf, BSL_CMD_MIDST_DATA, NULL, 0);
		/* Fill header for full chunk_sz without re-copying */
		txbuf[0] = chunk_sz & 0xff;
		txbuf[1] = (chunk_sz >> 8) & 0xff;
		txbuf[2] = BSL_CMD_MIDST_DATA;
		txbuf[3] = (chunk_sz >> 16) & 0xff;
		txbuf[4] = 0;
		txbuf[5] = 0;
		{
			u16 hc = sdio_dl_csum(txbuf, 6);
			txbuf[6] = hc & 0xff;
			txbuf[7] = (hc >> 8) & 0xff;
		}
		plen = 8 + chunk_sz;
		ret = sdio_dl_send_and_ack(m, txbuf, plen);
		if (ret) {
			dev_err(m->dev, "SDIO FW failed at offset %zu\n", off);
			goto out;
		}
	}

	/* 3. CMD_END_DATA */
	plen = sdio_dl_build_pkt(txbuf, BSL_CMD_END_DATA, NULL, 0);
	ret = sdio_dl_send_and_ack(m, txbuf, plen);
	if (ret)
		goto out;
	dev_info(m->dev, "SDIO FW CMD_END_DATA ACK OK\n");

	/* 4. CMD_EXEC_DATA (0x00100000) */
	exec_payload[0] = (MARLIN_FW_ADDR >> 24) & 0xff;
	exec_payload[1] = (MARLIN_FW_ADDR >> 16) & 0xff;
	exec_payload[2] = (MARLIN_FW_ADDR >> 8) & 0xff;
	exec_payload[3] = MARLIN_FW_ADDR & 0xff;
	plen = sdio_dl_build_pkt(txbuf, BSL_CMD_EXEC_DATA, exec_payload, 4);
	ret = sdio_dl_send_and_ack(m, txbuf, plen);
	if (ret)
		goto out;

	/* 5. Wait for sc2331_fw.bin to boot and send 4096-byte RF calibration on chn 0 */
	{
		const struct firmware *cali_fw = NULL;
		u8 *cali_buf = NULL;
		unsigned short st = 0;
		int tries;

		/* Wait for Marlin FW ready (chn 0 ready or wake_ack pulse) */
		msleep(300);
		for (tries = 0; tries < 30; tries++) {
			if (!sdio_chn_status(0xffff, &st) && (st & BIT(0)))
				break;
			msleep(50);
		}
		dev_info(m->dev, "Marlin FW boot status: chn_st=0x%04x, sending calibration...\n", st);

		if (!request_firmware(&cali_fw, "sc2331_cali.bin", m->dev) &&
		    cali_fw->size == 4096) {
			cali_buf = kmemdup(cali_fw->data, 4096, GFP_KERNEL);
			release_firmware(cali_fw);
		} else {
			if (cali_fw)
				release_firmware(cali_fw);
			cali_buf = kzalloc(4096, GFP_KERNEL);
			if (cali_buf) {
				cali_buf[0x268] = 1; /* cali_version */
				cali_buf[0x269] = 0; /* is_calibrated */
				memset(cali_buf + 0x26a, 1, 6);
			}
		}

		if (cali_buf) {
			reinit_completion(&m->dl_rx_done);
			ret = sdio_dev_write(0, cali_buf, 4096);
			if (ret) {
				dev_err(m->dev, "SDIO calibration write failed: %d\n", ret);
			} else {
				/* Wait for on-chip RF calibration result on chn 12 */
				for (tries = 0; tries < 60; tries++) {
					if (!sdio_chn_status(0xffff, &st) &&
					    (st & BIT(MARLIN_DL_CHN_READ)))
						break;
					msleep(50);
				}
				if (st & BIT(MARLIN_DL_CHN_READ)) {
					unsigned int rlen = 0;
					int clen = sdio_dev_get_chn_datalen(MARLIN_DL_CHN_READ);
					u8 *rbuf = kmalloc(max_t(int, clen, 4096), GFP_KERNEL);
					if (rbuf) {
						sdio_dev_read(MARLIN_DL_CHN_READ, rbuf, &rlen);
						dev_info(m->dev, "Marlin RF calibration OK (read %u bytes, is_cal=%u)\n",
							 rlen, rlen > 0x269 ? rbuf[0x269] : 0);
						kfree(rbuf);
					}
				} else {
					dev_warn(m->dev, "Marlin RF calibration read timeout (chn_st=0x%04x)\n", st);
				}
			}
			kfree(cali_buf);
		}
		msleep(100);
		sdio_chn_status(0xffff, &st);
		dev_info(m->dev, "Post-calibration SDIO chn_st=0x%04x irq=%d\n",
			 st, gpiod_get_value_cansleep(m->gpio_data_irq));
	}
	atomic_set(&m->dl_finished, 1);
	dev_info(m->dev, "sc2331_fw.bin (%zu bytes) downloaded and RUNNING!\n", fw->size);
	ret = 0;
out:
	kfree(txbuf);
	release_firmware(fw);
	return ret;
}

/* ---- SDIO driver ---- */

static int marlin_sdio_probe(struct sdio_func *func,
			     const struct sdio_device_id *id)
{
	struct marlin_dev *m = g_marlin;
	int ret;

	if (!m || func->num != 1)
		return -ENODEV;

	sdio_claim_host(func);
	ret = sdio_enable_func(func);
	if (ret) {
		sdio_release_host(func);
		return ret;
	}
	ret = sdio_set_block_size(func, 512);
	sdio_release_host(func);
	if (ret)
		return ret;

	m->func1 = func;
	m->func0.num = 0;
	m->func0.card = func->card;

	dev_info(&func->dev, "Marlin SC2331 SDIO func 1 ready (blksize=512)\n");
	complete(&m->sdio_ready);
	return 0;
}

static void marlin_sdio_remove(struct sdio_func *func)
{
	struct marlin_dev *m = g_marlin;

	if (m && m->func1 == func) {
		m->func1 = NULL;
		m->func0.card = NULL;
	}
	sdio_claim_host(func);
	sdio_disable_func(func);
	sdio_release_host(func);
}

static const struct sdio_device_id marlin_sdio_ids[] = {
	{ SDIO_DEVICE(MARLIN_VENDOR_ID, MARLIN_DEVICE_ID) },
	{ /* end */ }
};
MODULE_DEVICE_TABLE(sdio, marlin_sdio_ids);

static struct sdio_driver marlin_sdio_driver = {
	.name = "marlin_sdio",
	.id_table = marlin_sdio_ids,
	.probe = marlin_sdio_probe,
	.remove = marlin_sdio_remove,
};

/* ---- Platform driver ---- */

static void marlin_trigger_mmc1_rescan(struct marlin_dev *m)
{
	struct device_node *sdio_np = of_find_node_by_path("/soc/mmc@20400000");

	if (!sdio_np)
		return;
	{
		struct platform_device *sdio_pdev = of_find_device_by_node(sdio_np);
		of_node_put(sdio_np);
		if (sdio_pdev) {
			struct sdhci_host *sh = platform_get_drvdata(sdio_pdev);
			if (sh && sh->mmc) {
				sh->mmc->rescan_entered = 0;
				mmc_detect_change(sh->mmc, 0);
			}
			put_device(&sdio_pdev->dev);
		}
	}
}

static int marlin_plat_probe(struct platform_device *pdev)
{
	struct marlin_dev *m;
	int ret;

	m = devm_kzalloc(&pdev->dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;

	m->dev = &pdev->dev;
	mutex_init(&m->sdio_lock);
	init_completion(&m->sdio_ready);
	init_completion(&m->dl_rx_done);
	init_completion(&m->wake_ack_done);
	INIT_WORK(&m->irq_work, marlin_irq_work_fn);

	m->gpio_reset = devm_gpiod_get(&pdev->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(m->gpio_reset))
		return PTR_ERR(m->gpio_reset);
	m->gpio_wake_out = devm_gpiod_get(&pdev->dev, "wake-out", GPIOD_OUT_LOW);
	if (IS_ERR(m->gpio_wake_out))
		return PTR_ERR(m->gpio_wake_out);
	m->gpio_wake_ack = devm_gpiod_get(&pdev->dev, "wake-ack", GPIOD_IN);
	if (IS_ERR(m->gpio_wake_ack))
		return PTR_ERR(m->gpio_wake_ack);
	m->gpio_data_irq = devm_gpiod_get(&pdev->dev, "data-irq", GPIOD_IN);
	if (IS_ERR(m->gpio_data_irq))
		return PTR_ERR(m->gpio_data_irq);
	m->gpio_io_ready = devm_gpiod_get(&pdev->dev, "io-ready", GPIOD_IN);
	if (IS_ERR(m->gpio_io_ready))
		return PTR_ERR(m->gpio_io_ready);

	m->adi_base = devm_ioremap(&pdev->dev, SC9830_ADI_PHYS, SC9830_ADI_SIZE);
	m->aon_base = devm_ioremap(&pdev->dev, SC9830_AON_APB_PHYS, SC9830_AON_APB_SIZE);
	m->uart0_base = devm_ioremap(&pdev->dev, SC9830_UART0_PHYS, SC9830_UART0_SIZE);
	if (!m->adi_base || !m->aon_base || !m->uart0_base)
		return -ENOMEM;

	m->data_irq = gpiod_to_irq(m->gpio_data_irq);
	if (m->data_irq > 0) {
		ret = devm_request_irq(&pdev->dev, m->data_irq,
				       marlin_data_irq_handler,
				       IRQF_TRIGGER_RISING,
				       "marlin-data-irq", m);
		if (ret)
			dev_warn(&pdev->dev, "data_irq request failed: %d\n", ret);
	}

	m->wake_ack_irq = gpiod_to_irq(m->gpio_wake_ack);
	if (m->wake_ack_irq > 0) {
		ret = devm_request_irq(&pdev->dev, m->wake_ack_irq,
				       marlin_wake_ack_handler,
				       IRQF_TRIGGER_RISING,
				       "marlin-wake-ack", m);
		if (ret)
			dev_warn(&pdev->dev, "wake_ack_irq request failed: %d\n", ret);
	}

	platform_set_drvdata(pdev, m);
	g_marlin = m;

	ret = sdio_register_driver(&marlin_sdio_driver);
	if (ret)
		goto err_clear;

	ret = marlin_power_on(m);
	if (ret)
		goto err_sdio;

	ret = marlin_download_fdl_uart(m);
	if (ret)
		goto err_pwr;

	msleep(50);
	marlin_trigger_mmc1_rescan(m);

	if (!wait_for_completion_timeout(&m->sdio_ready, msecs_to_jiffies(3000))) {
		dev_err(&pdev->dev, "Timed out waiting for Marlin SDIO enumeration\n");
		ret = -ETIMEDOUT;
		goto err_pwr;
	}

	ret = marlin_download_fw_sdio(m);
	if (ret)
		goto err_pwr;

	return 0;

err_pwr:
	marlin_power_off(m);
err_sdio:
	sdio_unregister_driver(&marlin_sdio_driver);
err_clear:
	g_marlin = NULL;
	return ret;
}

static void marlin_plat_remove(struct platform_device *pdev)
{
	struct marlin_dev *m = platform_get_drvdata(pdev);

	cancel_work_sync(&m->irq_work);
	sdio_unregister_driver(&marlin_sdio_driver);
	marlin_power_off(m);
	g_marlin = NULL;
}

static const struct of_device_id marlin_of_match[] = {
	{ .compatible = "sprd,marlin" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, marlin_of_match);

static struct platform_driver marlin_plat_driver = {
	.probe = marlin_plat_probe,
	.remove = marlin_plat_remove,
	.driver = {
		.name = "sprd-marlin",
		.of_match_table = marlin_of_match,
	},
};

module_platform_driver(marlin_plat_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Spreadtrum Marlin SC2331 power, FDL1/FW loader, and SDIO transport");
