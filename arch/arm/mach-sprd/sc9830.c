// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC9830 / SC8830 (SCX35L) DT machine support
 */

#include <linux/init.h>
#include <linux/io.h>
#include <linux/irqchip.h>
#include <asm/mach/arch.h>

#define SC9830_AP_APB_BASE	0x71300000
#define SC9830_AON_APB_BASE	0x402e0000
#define SC9830_INTC0_BASE	0x71400000
#define SC9830_INTC_STRIDE	0x00100000
#define INTC_IRQ_EN		0x0008

#define BIT_INTC0_3_EB		(BIT(19) | BIT(20) | BIT(21) | BIT(22))
#define BIT_AON_INTC_EB		BIT(15)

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

static const char *const sc9830_dt_compat[] __initconst = {
	"sprd,sc9830",
	"sprd,sp8835eb",
	NULL,
};

DT_MACHINE_START(SPRD_SC9830_DT, "Spreadtrum SC9830 (Flattened Device Tree)")
	.init_irq	= sc9830_init_irq,
	.dt_compat	= sc9830_dt_compat,
MACHINE_END
