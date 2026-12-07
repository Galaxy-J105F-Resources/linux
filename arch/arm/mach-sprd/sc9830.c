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

#define SC9830_AP_APB_BASE	0x71300000
#define SC9830_AON_APB_BASE	0x402e0000
#define SC9830_INTC0_BASE	0x71400000
#define SC9830_INTC_STRIDE	0x00100000
#define INTC_IRQ_EN		0x0008

#define BIT_INTC0_3_EB		(BIT(19) | BIT(20) | BIT(21) | BIT(22) | BIT(10))
#define BIT_AON_INTC_EB		BIT(15)

#define SC9830_ADISLAVE_BASE	0x40038000
#define ANA_WDG_OFF		0x0040
#define ANA_GLB_OFF		0x0800
#define ANA_ARM_MODULE_EN	(ANA_GLB_OFF + 0x0000)
#define ANA_RTC_CLK_EN		(ANA_GLB_OFF + 0x0008)
#define ANA_POR_RST_MONITOR	(ANA_GLB_OFF + 0x0124)
#define WDG_LOAD_LOW		(ANA_WDG_OFF + 0x00)
#define WDG_LOAD_HIGH		(ANA_WDG_OFF + 0x04)
#define WDG_CTRL		(ANA_WDG_OFF + 0x08)
#define WDG_LOCK		(ANA_WDG_OFF + 0x20)
#define WDG_UNLOCK_KEY		0xe551
#define HWRST_STATUS_RECOVERY	0x20
#define HWRST_STATUS_NORMAL	0x40

static void __init sc9830_init_irq(void)
{
	void __iomem *ap_apb, *aon_apb, *intc;
	int i;

	irqchip_init();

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
		writel_relaxed(readl_relaxed(aon_apb) | BIT_AON_INTC_EB, aon_apb);
		iounmap(aon_apb);
	}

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
	void __iomem *adi = ioremap(SC9830_ADISLAVE_BASE, SZ_4K);
	u32 status = HWRST_STATUS_NORMAL;

	if (!adi)
		return;

	if (cmd && !strncmp(cmd, "recovery", 8))
		status = HWRST_STATUS_RECOVERY;

	/* ADI slave supports direct writes; avoid direct reads which can fault */
	writel_relaxed(status, adi + ANA_POR_RST_MONITOR);
	writel_relaxed(0xffff, adi + ANA_ARM_MODULE_EN);
	writel_relaxed(0xffff, adi + ANA_RTC_CLK_EN);
	writel_relaxed(WDG_UNLOCK_KEY, adi + WDG_LOCK);
	writel_relaxed(BIT(2), adi + WDG_CTRL);
	writel_relaxed(0, adi + WDG_LOAD_HIGH);
	writel_relaxed(0x50, adi + WDG_LOAD_LOW);
	writel_relaxed(BIT(2) | BIT(1) | BIT(3), adi + WDG_CTRL);
	writel_relaxed((u16)(~WDG_UNLOCK_KEY), adi + WDG_LOCK);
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
