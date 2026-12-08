// SPDX-License-Identifier: GPL-2.0
/*
 * Power domain and core clock of the Mali-400 on the Spreadtrum SC9830.
 *
 * The sequence follows the vendor's Mali platform code. The core clock
 * select lives inside the GPU domain, so it is only touched while the
 * domain is on; the chosen parent is kept here and written at power-on.
 */
#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>

/* PMU */
#define PD_GPU_TOP_CFG		0x20
#define PD_GPU_FORCE_SHUTDOWN	BIT(25)
#define PWR_STATUS0_DBG		0xbc
#define PD_GPU_TOP_STATE	GENMASK(27, 24)		/* 0 = up */
/* AON APB */
#define APB_EB0			0x0
#define GPU_EB			BIT(27)
/* GPU APB clock control */
#define CLK_GPU_SEL		GENMASK(2, 0)
#define CLK_GPU_DIV		GENMASK(5, 4)

#define NUM_PARENTS		6
#define DEFAULT_PARENT		2			/* 256 MHz */

struct sc9830_gpu {
	struct generic_pm_domain genpd;
	struct clk_hw hw;
	struct regmap *pmu;
	struct regmap *aon;
	void __iomem *clk_ctrl;
	struct mutex lock;	/* on, parent and the clock register */
	u8 parent;
	bool on;
};

static void sc9830_gpu_write_clock(struct sc9830_gpu *gpu)
{
	u32 val = readl(gpu->clk_ctrl);

	val &= ~(CLK_GPU_SEL | CLK_GPU_DIV);		/* divide by 1 */
	val |= FIELD_PREP(CLK_GPU_SEL, gpu->parent);
	writel(val, gpu->clk_ctrl);
}

static void sc9830_gpu_shut_down(struct sc9830_gpu *gpu)
{
	regmap_clear_bits(gpu->aon, APB_EB0, GPU_EB);
	regmap_set_bits(gpu->pmu, PD_GPU_TOP_CFG, PD_GPU_FORCE_SHUTDOWN);
}

static int sc9830_gpu_wait_up(struct sc9830_gpu *gpu)
{
	int tries, i;
	u32 val;

	/* The status can glitch: want three clear reads in a row. */
	for (tries = 0; tries < 2000; tries++) {
		for (i = 0; i < 3; i++) {
			regmap_read(gpu->pmu, PWR_STATUS0_DBG, &val);
			if (val & PD_GPU_TOP_STATE)
				break;
		}
		if (i == 3)
			return 0;
		udelay(50);
	}
	return -ETIMEDOUT;
}

static int sc9830_gpu_power_on(struct generic_pm_domain *genpd)
{
	struct sc9830_gpu *gpu = container_of(genpd, struct sc9830_gpu, genpd);
	int ret;

	guard(mutex)(&gpu->lock);
	regmap_clear_bits(gpu->pmu, PD_GPU_TOP_CFG, PD_GPU_FORCE_SHUTDOWN);
	udelay(100);
	regmap_set_bits(gpu->aon, APB_EB0, GPU_EB);
	ret = sc9830_gpu_wait_up(gpu);
	if (ret) {
		/* Touching an unpowered block hangs the bus: stay away. */
		sc9830_gpu_shut_down(gpu);
		return ret;
	}
	sc9830_gpu_write_clock(gpu);
	udelay(100);
	gpu->on = true;
	return 0;
}

static int sc9830_gpu_power_off(struct generic_pm_domain *genpd)
{
	struct sc9830_gpu *gpu = container_of(genpd, struct sc9830_gpu, genpd);

	guard(mutex)(&gpu->lock);
	gpu->on = false;
	sc9830_gpu_shut_down(gpu);
	return 0;
}

static u8 sc9830_gpu_get_parent(struct clk_hw *hw)
{
	return container_of(hw, struct sc9830_gpu, hw)->parent;
}

static int sc9830_gpu_set_parent(struct clk_hw *hw, u8 index)
{
	struct sc9830_gpu *gpu = container_of(hw, struct sc9830_gpu, hw);

	guard(mutex)(&gpu->lock);
	gpu->parent = index;
	if (gpu->on)
		sc9830_gpu_write_clock(gpu);
	return 0;
}

static const struct clk_ops sc9830_gpu_clk_ops = {
	.get_parent = sc9830_gpu_get_parent,
	.set_parent = sc9830_gpu_set_parent,
	.determine_rate = __clk_mux_determine_rate,
};

static void sc9830_gpu_del_genpd(void *data)
{
	struct sc9830_gpu *gpu = data;

	of_genpd_del_provider(gpu->genpd.dev.of_node);
	pm_genpd_remove(&gpu->genpd);
	sc9830_gpu_shut_down(gpu);
}

static int sc9830_gpu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_parent_data parents[NUM_PARENTS] = {};
	struct clk_init_data init = {};
	struct sc9830_gpu *gpu;
	int i, ret;

	gpu = devm_kzalloc(dev, sizeof(*gpu), GFP_KERNEL);
	if (!gpu)
		return -ENOMEM;
	ret = devm_mutex_init(dev, &gpu->lock);
	if (ret)
		return ret;
	gpu->parent = DEFAULT_PARENT;

	gpu->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "sprd,pmu-apb");
	if (IS_ERR(gpu->pmu))
		return PTR_ERR(gpu->pmu);
	gpu->aon = syscon_regmap_lookup_by_phandle(dev->of_node, "sprd,aon-apb");
	if (IS_ERR(gpu->aon))
		return PTR_ERR(gpu->aon);
	gpu->clk_ctrl = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(gpu->clk_ctrl))
		return PTR_ERR(gpu->clk_ctrl);

	for (i = 0; i < NUM_PARENTS; i++)
		parents[i].index = i;
	init.name = "sc9830-gpu-core";
	init.ops = &sc9830_gpu_clk_ops;
	init.parent_data = parents;
	init.num_parents = NUM_PARENTS;
	gpu->hw.init = &init;
	ret = devm_clk_hw_register(dev, &gpu->hw);
	if (ret)
		return ret;
	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &gpu->hw);
	if (ret)
		return ret;

	/* Start from a known state; the consumer powers it on. */
	sc9830_gpu_shut_down(gpu);
	gpu->genpd.name = "sc9830-gpu";
	gpu->genpd.power_on = sc9830_gpu_power_on;
	gpu->genpd.power_off = sc9830_gpu_power_off;
	ret = pm_genpd_init(&gpu->genpd, NULL, true);
	if (ret)
		return ret;
	ret = of_genpd_add_provider_simple(dev->of_node, &gpu->genpd);
	if (ret) {
		pm_genpd_remove(&gpu->genpd);
		return ret;
	}
	return devm_add_action_or_reset(dev, sc9830_gpu_del_genpd, gpu);
}

static const struct of_device_id sc9830_gpu_of_match[] = {
	{ .compatible = "sprd,sc9830-gpu-power" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc9830_gpu_of_match);

static struct platform_driver sc9830_gpu_driver = {
	.probe = sc9830_gpu_probe,
	.driver = {
		.name = "sc9830-gpu-power",
		.of_match_table = sc9830_gpu_of_match,
	},
};
module_platform_driver(sc9830_gpu_driver);

MODULE_DESCRIPTION("Spreadtrum SC9830 GPU power domain and clock");
MODULE_LICENSE("GPL");
