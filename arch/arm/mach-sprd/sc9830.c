// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC9830 / SC8830 (SCX35L) DT machine support
 */

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/irqchip.h>
#include <linux/reboot.h>
#include <linux/string.h>
#include <asm/mach/arch.h>

#define SC9830_AP_AHB_BASE	0x20e00000
#define SC9830_AP_CLK_SDIO1_CFG	0x21500040
#define SC9830_AP_APB_BASE	0x71300000
#define SC9830_AON_APB_BASE	0x402e0000
#define SC9830_INTC0_BASE	0x71400000
#define SC9830_INTC_STRIDE	0x00100000
#define INTC_IRQ_EN		0x0008

#define BIT_SDIO1_EB		BIT(9)
#define BIT_UART0_EB		BIT(13)
#define BIT_INTC0_3_EB		(BIT(19) | BIT(20) | BIT(21) | BIT(22) | BIT(10) | BIT_UART0_EB)
#define BIT_AON_GPIO_EB		BIT(3)
#define BIT_AON_INTC_EB		BIT(15)
#define BIT_AON_ADI_EB		BIT(16)

#define SC9830_ADI_PHYS		0x40030000
#define SC9830_ADI_SIZE		0x9000
#define REG_ADI_RD_CMD		0x0024
#define REG_ADI_RD_DATA		0x0028
#define REG_ADI_FIFO_STS	0x002c
#define BIT_RD_CMD_BUSY		BIT(31)
#define BIT_FIFO_FULL		BIT(11)
#define BIT_FIFO_EMPTY		BIT(10)

#define ANA_WDG_PHYS		0x40038040
#define ANA_GLB_PHYS		0x40038800
#define ANA_ARM_MODULE_EN	(ANA_GLB_PHYS + 0x0000)
#define ANA_RTC_CLK_EN		(ANA_GLB_PHYS + 0x0008)
#define ANA_POR_RST_MONITOR	(ANA_GLB_PHYS + 0x0124)
#define BIT_ANA_WDG_EN		BIT(2)
#define BIT_RTC_WDG_EN		BIT(2)
#define WDG_LOAD_LOW		(ANA_WDG_PHYS + 0x00)
#define WDG_LOAD_HIGH		(ANA_WDG_PHYS + 0x04)
#define WDG_CTRL		(ANA_WDG_PHYS + 0x08)
#define WDG_LOCK		(ANA_WDG_PHYS + 0x20)
#define WDG_UNLOCK_KEY		0xe551
#define HWRST_STATUS_RECOVERY	0x20
#define HWRST_STATUS_NORMAL	0x40

static void __iomem *sc9830_adi_base;

static u16 sc9830_adi_read(u32 paddr)
{
	int cnt = 2000;
	u32 val;

	writel_relaxed(paddr, sc9830_adi_base + REG_ADI_RD_CMD);
	do {
		val = readl_relaxed(sc9830_adi_base + REG_ADI_RD_DATA);
		if (!(val & BIT_RD_CMD_BUSY))
			return val & 0xffff;
		udelay(1);
	} while (--cnt > 0);

	return 0;
}

static void sc9830_adi_write(u32 paddr, u16 val)
{
	int cnt = 2000;

	while ((readl_relaxed(sc9830_adi_base + REG_ADI_FIFO_STS) & BIT_FIFO_FULL) &&
	       --cnt > 0)
		udelay(1);

	writel_relaxed(val, sc9830_adi_base + (paddr - SC9830_ADI_PHYS));

	cnt = 2000;
	while (!(readl_relaxed(sc9830_adi_base + REG_ADI_FIFO_STS) & BIT_FIFO_EMPTY) &&
	       --cnt > 0)
		udelay(1);
}

static void sc9830_adi_set(u32 paddr, u16 bits)
{
	u16 val = sc9830_adi_read(paddr);

	sc9830_adi_write(paddr, val | bits);
}

static void __init sc9830_init_irq(void)
{
	void __iomem *ap_ahb, *ap_clk, *ap_apb, *aon_apb, *intc;
	int i;

	irqchip_init();

	/* Enable SDIO1 (Wi-Fi) AHB clock and select 96 MHz source */
	ap_ahb = ioremap(SC9830_AP_AHB_BASE, SZ_4K);
	if (ap_ahb) {
		writel_relaxed(readl_relaxed(ap_ahb) | BIT_SDIO1_EB, ap_ahb);
		iounmap(ap_ahb);
	}
	ap_clk = ioremap(SC9830_AP_CLK_SDIO1_CFG, SZ_4K);
	if (ap_clk) {
		writel_relaxed(0x2, ap_clk); /* SDIO1: index 2 = clk_96m */
		writel_relaxed(0x0, ap_clk + 0x14); /* UART0 (0x21500054): index 0 = ext_26m */
		iounmap(ap_clk);
	}

	/*
	 * On SC9830, the GIC clock is gated when all CPUs enter WFI;
	 * INTC0..INTC3 must have IRQs enabled to wake the GIC/CPUs.
	 */
	ap_apb = ioremap(SC9830_AP_APB_BASE, SZ_4K);
	if (ap_apb) {
		writel_relaxed(readl_relaxed(ap_apb) | BIT_INTC0_3_EB, ap_apb);
		iounmap(ap_apb);
	}

	aon_apb = ioremap(SC9830_AON_APB_BASE, SZ_4K);
	if (aon_apb) {
		writel_relaxed(readl_relaxed(aon_apb) | BIT_AON_GPIO_EB |
			       BIT_AON_INTC_EB | BIT_AON_ADI_EB, aon_apb);
		iounmap(aon_apb);
	}

	/* Pre-map ADI controller + slave window for atomic restart */
	sc9830_adi_base = ioremap(SC9830_ADI_PHYS, SC9830_ADI_SIZE);

	for (i = 0; i < 4; i++) {
		intc = ioremap(SC9830_INTC0_BASE + i * SC9830_INTC_STRIDE, SZ_4K);
		if (intc) {
			writel_relaxed(0xffffffff, intc + INTC_IRQ_EN);
			iounmap(intc);
		}
	}
}

static void sc9830_restart(enum reboot_mode mode, const char *cmd)
{
	u16 status = HWRST_STATUS_NORMAL;

	if (!sc9830_adi_base)
		return;

	if (cmd && !strncmp(cmd, "recovery", 8))
		status = HWRST_STATUS_RECOVERY;

	sc9830_adi_write(ANA_POR_RST_MONITOR, status);
	sc9830_adi_set(ANA_ARM_MODULE_EN, BIT_ANA_WDG_EN);
	sc9830_adi_set(ANA_RTC_CLK_EN, BIT_RTC_WDG_EN);

	sc9830_adi_write(WDG_LOCK, WDG_UNLOCK_KEY);
	sc9830_adi_set(WDG_CTRL, BIT(2)); /* WDG_NEW_VER_EN */
	sc9830_adi_write(WDG_LOAD_HIGH, 0);
	sc9830_adi_write(WDG_LOAD_LOW, 0x50);
	sc9830_adi_set(WDG_CTRL, BIT(1) | BIT(3)); /* WDG_CNT_EN | WDG_RST_EN */
	sc9830_adi_write(WDG_LOCK, (u16)(~WDG_UNLOCK_KEY));

	mdelay(1000);
}

static const char *const sc9830_dt_compat[] __initconst = {
	"sprd,sc9830",
	"sprd,sp8835eb",
	NULL,
};

DT_MACHINE_START(SPRD_SC9830_DT, "Spreadtrum SC9830 (Flattened Device Tree)")
	.init_irq	= sc9830_init_irq,
	.restart	= sc9830_restart,
	.dt_compat	= sc9830_dt_compat,
MACHINE_END
