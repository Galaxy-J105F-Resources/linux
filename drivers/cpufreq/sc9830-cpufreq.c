// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC9830 / SCX35L Cortex-A7 CPUFreq driver
 * Uses the hardware CA7 clock mux (0x20e00054) and divider (0x20e00038)
 * with U-Boot's configured MPLL (0x402e0044/0x402e0048) and fixed PLLs.
 */

#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#define CA7_CKG_PHYS		0x20e00000
#define CA7_CKG_SIZE		0x100
#define REG_CA7_CLK_DIV		0x38	/* bits [6:4] = mcu_div (div = val + 1) */
#define REG_CA7_CLK_SEL		0x54	/* bits [2:0] = mcu_sel */
#define MASK_MCU_DIV		(0x7 << 4)
#define SHIFT_MCU_DIV		4
#define MASK_MCU_SEL		0x7

#define AON_APB_PHYS		0x402e0000
#define AON_APB_SIZE		0x100
#define REG_AON_MPLL_CFG1	0x44
#define REG_AON_MPLL_CFG2	0x48
#define BIT_PLL_SDM_EN		BIT(24)

#define SEL_512M		1
#define SEL_768M		2
#define SEL_MPLL		6

struct sc9830_opp {
	u32 freq_khz;
	u8 sel;
	u8 div;
};

struct sc9830_cpufreq {
	void __iomem *ckg_base;
	void __iomem *aon_base;
	struct mutex lock;
	u32 mpll_khz;
	struct sc9830_opp opps[5];
	struct cpufreq_frequency_table freq_table[6];
};

static struct sc9830_cpufreq *g_cf;

static u32 sc9830_read_mpll_khz(struct sc9830_cpufreq *cf)
{
	u32 cfg1 = readl_relaxed(cf->aon_base + REG_AON_MPLL_CFG1);
	u32 cfg2 = readl_relaxed(cf->aon_base + REG_AON_MPLL_CFG2);
	u32 nint = (cfg2 >> 24) & 0x3f;
	u32 kint = (cfg1 & BIT_PLL_SDM_EN) ? (cfg2 & 0xfffff) : 0;
	u64 khz = (u64)nint * 26000ULL;

	if (kint)
		khz += div_u64((u64)kint * 26000ULL + 524288ULL, 1048576ULL);
	if (khz < 600000 || khz > 1600000)
		return 1200000;
	return (u32)khz;
}

static unsigned int sc9830_cpufreq_get(unsigned int cpu)
{
	struct sc9830_cpufreq *cf = g_cf;
	u32 sel, div, parent_khz;

	if (!cf)
		return 0;

	sel = readl_relaxed(cf->ckg_base + REG_CA7_CLK_SEL) & MASK_MCU_SEL;
	div = ((readl_relaxed(cf->ckg_base + REG_CA7_CLK_DIV) & MASK_MCU_DIV) >> SHIFT_MCU_DIV) + 1;

	switch (sel) {
	case 0:
		parent_khz = 26000;
		break;
	case SEL_512M:
		parent_khz = 512000;
		break;
	case SEL_768M:
		parent_khz = 768000;
		break;
	case SEL_MPLL:
		parent_khz = cf->mpll_khz;
		break;
	default:
		parent_khz = cf->mpll_khz;
		break;
	}
	return parent_khz / div;
}

static int sc9830_cpufreq_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	struct sc9830_cpufreq *cf = g_cf;
	const struct sc9830_opp *opp = &cf->opps[index];
	u32 cur_sel, cur_div, reg;

	mutex_lock(&cf->lock);

	cur_sel = readl_relaxed(cf->ckg_base + REG_CA7_CLK_SEL) & MASK_MCU_SEL;
	cur_div = (readl_relaxed(cf->ckg_base + REG_CA7_CLK_DIV) & MASK_MCU_DIV) >> SHIFT_MCU_DIV;

	if (opp->div > cur_div) {
		/* Increase divider first so transient clock never exceeds target */
		reg = readl_relaxed(cf->ckg_base + REG_CA7_CLK_DIV);
		reg = (reg & ~MASK_MCU_DIV) | ((u32)opp->div << SHIFT_MCU_DIV);
		writel_relaxed(reg, cf->ckg_base + REG_CA7_CLK_DIV);
		udelay(2);
	}

	if (opp->sel != cur_sel) {
		reg = readl_relaxed(cf->ckg_base + REG_CA7_CLK_SEL);
		reg = (reg & ~MASK_MCU_SEL) | opp->sel;
		writel_relaxed(reg, cf->ckg_base + REG_CA7_CLK_SEL);
		udelay(2);
	}

	if (opp->div < cur_div) {
		reg = readl_relaxed(cf->ckg_base + REG_CA7_CLK_DIV);
		reg = (reg & ~MASK_MCU_DIV) | ((u32)opp->div << SHIFT_MCU_DIV);
		writel_relaxed(reg, cf->ckg_base + REG_CA7_CLK_DIV);
		udelay(2);
	}

	mutex_unlock(&cf->lock);
	return 0;
}

static int sc9830_cpufreq_init(struct cpufreq_policy *policy)
{
	policy->freq_table = g_cf->freq_table;
	policy->cpuinfo.transition_latency = 50000; /* 50 us */
	cpumask_setall(policy->cpus);
	return 0;
}

static struct cpufreq_driver sc9830_cpufreq_driver = {
	.name		= "sc9830-cpufreq",
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= sc9830_cpufreq_target_index,
	.get		= sc9830_cpufreq_get,
	.init		= sc9830_cpufreq_init,
};

static int __init sc9830_cpufreq_driver_init(void)
{
	struct sc9830_cpufreq *cf;
	int i, ret;

	if (!of_machine_is_compatible("sprd,sc9830"))
		return -ENODEV;

	cf = kzalloc(sizeof(*cf), GFP_KERNEL);
	if (!cf)
		return -ENOMEM;

	mutex_init(&cf->lock);
	cf->ckg_base = ioremap(CA7_CKG_PHYS, CA7_CKG_SIZE);
	cf->aon_base = ioremap(AON_APB_PHYS, AON_APB_SIZE);
	if (!cf->ckg_base || !cf->aon_base) {
		ret = -ENOMEM;
		goto err_unmap;
	}

	cf->mpll_khz = sc9830_read_mpll_khz(cf);

	cf->opps[0] = (struct sc9830_opp){ 384000,           SEL_768M, 1 };
	cf->opps[1] = (struct sc9830_opp){ 512000,           SEL_512M, 0 };
	cf->opps[2] = (struct sc9830_opp){ cf->mpll_khz / 2, SEL_MPLL, 1 };
	cf->opps[3] = (struct sc9830_opp){ 768000,           SEL_768M, 0 };
	cf->opps[4] = (struct sc9830_opp){ cf->mpll_khz,     SEL_MPLL, 0 };

	for (i = 0; i < 5; i++) {
		cf->freq_table[i].driver_data = i;
		cf->freq_table[i].frequency = cf->opps[i].freq_khz;
	}
	cf->freq_table[5].frequency = CPUFREQ_TABLE_END;

	g_cf = cf;
	ret = cpufreq_register_driver(&sc9830_cpufreq_driver);
	if (ret) {
		g_cf = NULL;
		goto err_unmap;
	}

	pr_info("sc9830-cpufreq: registered (MPLL=%u kHz, cur=%u kHz)\n",
		cf->mpll_khz, sc9830_cpufreq_get(0));
	return 0;

err_unmap:
	if (cf->ckg_base)
		iounmap(cf->ckg_base);
	if (cf->aon_base)
		iounmap(cf->aon_base);
	kfree(cf);
	return ret;
}
late_initcall(sc9830_cpufreq_driver_init);

MODULE_DESCRIPTION("Spreadtrum SC9830 Cortex-A7 CPUFreq driver");
MODULE_LICENSE("GPL");
