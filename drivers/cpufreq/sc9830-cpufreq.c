// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC9830 / SCX35L Cortex-A7 CPUFreq + DCDC_ARM DVFS driver
 * Uses the hardware CA7 clock mux (0x20e00054), divider (0x20e00038),
 * MPLL (0x402e0044/0x402e0048), and SC2723 PMIC DCDC_ARM (0x40038a04 via ADI).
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

#define SC9830_ADI_PHYS		0x40030000
#define SC9830_ADI_SIZE		0x10000
#define REG_ADI_RD_CMD		0x24
#define REG_ADI_RD_DATA		0x28
#define REG_ADI_FIFO_STS	0x2c
#define BIT_ADI_RD_BUSY		BIT(31)
#define BIT_ADI_FIFO_EMPTY	BIT(10)
#define BIT_ADI_FIFO_FULL	BIT(11)

#define ANA_REG_GLB_PWR_SEL	0x400388c0
#define BIT_PWR_SEL_DCDC_ARM	BIT(2)
#define ANA_REG_GLB_DCDC_ARM	0x40038a04
#define DCDC_ARM_MASK		0x3ff
#define DCDC_ARM_MIN_UV		600000
#define DCDC_ARM_STEP_UV	3125
#define DCDC_ARM_SAFE_MAX_UV	1250000

#define SEL_512M		1
#define SEL_768M		2
#define SEL_MPLL		6

struct sc9830_opp {
	u32 freq_khz;
	u32 volt_uv;
	u8 sel;
	u8 div;
};

struct sc9830_cpufreq {
	void __iomem *ckg_base;
	void __iomem *aon_base;
	void __iomem *adi_base;
	struct mutex lock;
	u32 mpll_khz;
	u32 cur_uv;
	struct sc9830_opp opps[5];
	struct cpufreq_frequency_table freq_table[6];
};

static struct sc9830_cpufreq *g_cf;
static unsigned int cur_vddarm_uv;
module_param(cur_vddarm_uv, uint, 0444);

static int sc9830_adi_read(struct sc9830_cpufreq *cf, u32 paddr, u16 *val)
{
	int timeout = 2000;
	u32 rd;

	writel_relaxed(paddr & 0xffff, cf->adi_base + REG_ADI_RD_CMD);
	do {
		rd = readl_relaxed(cf->adi_base + REG_ADI_RD_DATA);
		if (!(rd & BIT_ADI_RD_BUSY)) {
			*val = rd & 0xffff;
			return 0;
		}
		udelay(1);
	} while (--timeout > 0);
	return -ETIMEDOUT;
}

static int sc9830_adi_write(struct sc9830_cpufreq *cf, u32 paddr, u16 val)
{
	int timeout = 2000;

	while (readl_relaxed(cf->adi_base + REG_ADI_FIFO_STS) & BIT_ADI_FIFO_FULL) {
		if (--timeout <= 0)
			return -ETIMEDOUT;
		udelay(1);
	}
	writel_relaxed(val, cf->adi_base + (paddr - SC9830_ADI_PHYS));
	timeout = 2000;
	while (!(readl_relaxed(cf->adi_base + REG_ADI_FIFO_STS) & BIT_ADI_FIFO_EMPTY)) {
		if (--timeout <= 0)
			break;
		udelay(1);
	}
	return 0;
}

static u32 sc9830_get_vddarm_uv(struct sc9830_cpufreq *cf)
{
	u16 reg = 0;

	if (sc9830_adi_read(cf, ANA_REG_GLB_DCDC_ARM, &reg))
		return 1200000;
	return DCDC_ARM_MIN_UV + (u32)(reg & DCDC_ARM_MASK) * DCDC_ARM_STEP_UV;
}

static void sc9830_set_vddarm_uv(struct sc9830_cpufreq *cf, u32 target_uv)
{
	u16 reg = 0;
	u32 steps, new_reg;

	if (target_uv == cf->cur_uv || target_uv < 900000 || target_uv > 1350000)
		return;
	if (sc9830_adi_read(cf, ANA_REG_GLB_DCDC_ARM, &reg))
		return;

	steps = DIV_ROUND_UP(target_uv - DCDC_ARM_MIN_UV, DCDC_ARM_STEP_UV);
	if (steps > DCDC_ARM_MASK)
		steps = DCDC_ARM_MASK;
	new_reg = (reg & ~DCDC_ARM_MASK) | steps;

	if (!sc9830_adi_write(cf, ANA_REG_GLB_DCDC_ARM, (u16)new_reg)) {
		if (target_uv > cf->cur_uv) {
			u32 dly = ((target_uv - cf->cur_uv) / 50000 + 1) * 15;
			udelay(dly);
		}
		cf->cur_uv = sc9830_get_vddarm_uv(cf);
		cur_vddarm_uv = cf->cur_uv;
	}
}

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

	/* Raise voltage BEFORE increasing frequency */
	if (opp->volt_uv > cf->cur_uv)
		sc9830_set_vddarm_uv(cf, opp->volt_uv);

	cur_sel = readl_relaxed(cf->ckg_base + REG_CA7_CLK_SEL) & MASK_MCU_SEL;
	cur_div = (readl_relaxed(cf->ckg_base + REG_CA7_CLK_DIV) & MASK_MCU_DIV) >> SHIFT_MCU_DIV;

	if (opp->div > cur_div) {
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

	/* Lower voltage AFTER decreasing frequency */
	if (opp->volt_uv < cf->cur_uv)
		sc9830_set_vddarm_uv(cf, opp->volt_uv);

	mutex_unlock(&cf->lock);
	return 0;
}

static int sc9830_cpufreq_init(struct cpufreq_policy *policy)
{
	policy->freq_table = g_cf->freq_table;
	policy->cpuinfo.transition_latency = 100000; /* 100 us incl. DCDC slew */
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
	u32 boot_uv;
	int i, ret;

	if (!of_machine_is_compatible("sprd,sc9830"))
		return -ENODEV;

	cf = kzalloc(sizeof(*cf), GFP_KERNEL);
	if (!cf)
		return -ENOMEM;

	mutex_init(&cf->lock);
	cf->ckg_base = ioremap(CA7_CKG_PHYS, CA7_CKG_SIZE);
	cf->aon_base = ioremap(AON_APB_PHYS, AON_APB_SIZE);
	cf->adi_base = ioremap(SC9830_ADI_PHYS, SC9830_ADI_SIZE);
	if (!cf->ckg_base || !cf->aon_base || !cf->adi_base) {
		ret = -ENOMEM;
		goto err_unmap;
	}

	cf->mpll_khz = sc9830_read_mpll_khz(cf);

	/* Switch SC2723 DCDC_ARM from OTP to SW register control safely */
	{
		u16 pwr_sel = 0;

		if (!sc9830_adi_read(cf, ANA_REG_GLB_PWR_SEL, &pwr_sel) &&
		    !(pwr_sel & BIT_PWR_SEL_DCDC_ARM)) {
			u32 steps = DIV_ROUND_UP(DCDC_ARM_SAFE_MAX_UV - DCDC_ARM_MIN_UV,
						 DCDC_ARM_STEP_UV);
			u16 arm_reg = 0;

			sc9830_adi_read(cf, ANA_REG_GLB_DCDC_ARM, &arm_reg);
			sc9830_adi_write(cf, ANA_REG_GLB_DCDC_ARM,
					 (arm_reg & ~DCDC_ARM_MASK) | (steps & DCDC_ARM_MASK));
			udelay(20);
			sc9830_adi_write(cf, ANA_REG_GLB_PWR_SEL,
					 pwr_sel | BIT_PWR_SEL_DCDC_ARM);
			udelay(50);
		}
	}

	boot_uv = sc9830_get_vddarm_uv(cf);
	if (boot_uv < 1100000)
		boot_uv = DCDC_ARM_SAFE_MAX_UV;
	cf->cur_uv = boot_uv;
	cur_vddarm_uv = boot_uv;

	cf->opps[0] = (struct sc9830_opp){ 384000,           950000,  SEL_768M, 1 };
	cf->opps[1] = (struct sc9830_opp){ 512000,           950000,  SEL_512M, 0 };
	cf->opps[2] = (struct sc9830_opp){ cf->mpll_khz / 2, 1050000, SEL_MPLL, 1 };
	cf->opps[3] = (struct sc9830_opp){ 768000,           1050000, SEL_768M, 0 };
	cf->opps[4] = (struct sc9830_opp){ cf->mpll_khz,     boot_uv, SEL_MPLL, 0 };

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

	pr_info("sc9830-cpufreq: registered (MPLL=%u kHz, cur=%u kHz, boot vddarm=%u uV)\n",
		cf->mpll_khz, sc9830_cpufreq_get(0), boot_uv);
	return 0;

err_unmap:
	if (cf->ckg_base)
		iounmap(cf->ckg_base);
	if (cf->aon_base)
		iounmap(cf->aon_base);
	if (cf->adi_base)
		iounmap(cf->adi_base);
	kfree(cf);
	return ret;
}
late_initcall(sc9830_cpufreq_driver_init);

MODULE_DESCRIPTION("Spreadtrum SC9830 Cortex-A7 CPUFreq + DCDC_ARM DVFS driver");
MODULE_LICENSE("GPL");
