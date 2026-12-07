// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC9830 / SCX35L 4-core SMP bringup
 */

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/smp.h>

#include <asm/smp_plat.h>

#define REG_AP_AHB_CA7_RST_SET		0x0008
#define REG_AP_AHB_HOLDING_PEN		0x0014
#define REG_AP_AHB_CPU_JUMP_BASE	0x0018

#define REG_PMU_APB_PD_CA7_C0_CFG	0x0004
#define BIT_PD_CA7_FORCE_SHUTDOWN	BIT(25)
#define BIT_PD_CA7_AUTO_SHUTDOWN_EN	BIT(24)
#define PD_CA7_DLY_CFG			((4 << 16) | (4 << 8) | 4)

static void __iomem *ap_ahb_base;
static void __iomem *pmu_apb_base;

static void __init sc9830_smp_prepare_cpus(unsigned int max_cpus)
{
	struct device_node *np;

	np = of_find_compatible_node(NULL, NULL, "sprd,sc9830-ap-ahb");
	if (np) {
		ap_ahb_base = of_iomap(np, 0);
		of_node_put(np);
	}

	np = of_find_compatible_node(NULL, NULL, "sprd,sc9830-pmu-apb");
	if (np) {
		pmu_apb_base = of_iomap(np, 0);
		of_node_put(np);
	}

	if (!ap_ahb_base || !pmu_apb_base)
		pr_err("sc9830-smp: failed to map ap_ahb or pmu_apb\n");
}

static int sc9830_poweron_cpu(unsigned int cpu)
{
	void __iomem *pd_reg;
	u32 val;
	int retries = 10;

	if (cpu < 1 || cpu > 3)
		return -EINVAL;

	pd_reg = pmu_apb_base + REG_PMU_APB_PD_CA7_C0_CFG + (cpu << 2);

	val = readl_relaxed(ap_ahb_base + REG_AP_AHB_CA7_RST_SET);
	val |= BIT(cpu);
	writel_relaxed(val, ap_ahb_base + REG_AP_AHB_CA7_RST_SET);

	writel_relaxed(PD_CA7_DLY_CFG, pd_reg);

	val = (readl_relaxed(pd_reg) | BIT_PD_CA7_AUTO_SHUTDOWN_EN) &
	      ~BIT_PD_CA7_FORCE_SHUTDOWN;
	writel_relaxed(val, pd_reg);
	dmb();
	udelay(1000);

	while (((readl_relaxed(pd_reg) & BIT_PD_CA7_FORCE_SHUTDOWN) ||
		!(readl_relaxed(ap_ahb_base + REG_AP_AHB_CA7_RST_SET) & BIT(cpu))) &&
	       --retries) {
		val = readl_relaxed(ap_ahb_base + REG_AP_AHB_CA7_RST_SET) | BIT(cpu);
		writel_relaxed(val, ap_ahb_base + REG_AP_AHB_CA7_RST_SET);
		val = (readl_relaxed(pd_reg) | BIT_PD_CA7_AUTO_SHUTDOWN_EN) &
		      ~BIT_PD_CA7_FORCE_SHUTDOWN;
		writel_relaxed(val, pd_reg);
		dmb();
		udelay(500);
	}

	val = readl_relaxed(ap_ahb_base + REG_AP_AHB_CA7_RST_SET) & ~BIT(cpu);
	writel_relaxed(val, ap_ahb_base + REG_AP_AHB_CA7_RST_SET);
	dsb();

	return 0;
}

static int sc9830_boot_secondary(unsigned int cpu, struct task_struct *idle)
{
	unsigned int phys_cpu = cpu_logical_map(cpu) & 0xf;
	u32 val;

	if (!ap_ahb_base || !pmu_apb_base)
		return -ENODEV;

	if (phys_cpu < 1 || phys_cpu > 3)
		return -EINVAL;

	writel_relaxed(__pa_symbol(secondary_startup),
		       ap_ahb_base + REG_AP_AHB_CPU_JUMP_BASE + (phys_cpu << 2));

	val = readl_relaxed(ap_ahb_base + REG_AP_AHB_HOLDING_PEN);
	val |= BIT(phys_cpu);
	writel_relaxed(val, ap_ahb_base + REG_AP_AHB_HOLDING_PEN);
	dsb();

	sc9830_poweron_cpu(phys_cpu);
	arch_send_wakeup_ipi_mask(cpumask_of(cpu));

	return 0;
}

static const struct smp_operations sc9830_smp_ops __initconst = {
	.smp_prepare_cpus	= sc9830_smp_prepare_cpus,
	.smp_boot_secondary	= sc9830_boot_secondary,
};

CPU_METHOD_OF_DECLARE(sprd_sc9830_smp, "sprd,sc9830-smp", &sc9830_smp_ops);
