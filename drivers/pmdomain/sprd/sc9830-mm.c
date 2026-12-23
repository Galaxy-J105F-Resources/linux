// SPDX-License-Identifier: GPL-2.0
/*
 * Multimedia power domain of the Spreadtrum SC9830: camera, video and JPEG.
 *
 * Also has the reset lines of the blocks in it that need one.
 */
#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>
#include <linux/reset-controller.h>

/* PMU */
#define PD_MM_TOP_CFG		0x1c
#define PD_MM_FORCE_SHUTDOWN	BIT(25)
#define PWR_STATUS0_DBG		0xbc
#define PD_MM_TOP_STATE		GENMASK(31, 28)		/* 0 = up */
/* AON APB */
#define APB_EB0			0x0
#define MM_EB			BIT(25)
/* MM AHB */
#define MM_AHB_EB		0x0
#define MM_CKG_EB		BIT(6)
#define MM_AHB_RST		0x4
#define MM_CKG_CFG		0x8
#define MM_AXI_CKG_EN		(BIT(7) | BIT(8))	/* the domain's own bus */

struct sc9830_mm {
	struct generic_pm_domain genpd;
	struct reset_controller_dev rcdev;
	struct regmap *pmu;
	struct regmap *aon;
	struct regmap *ahb;
};

static const u32 sc9830_mm_resets[] = {
	BIT(4),		/* 0: VSP, video */
};

static int sc9830_mm_wait_up(struct sc9830_mm *mm)
{
	int tries, i;
	u32 val;

	/* The status can glitch: want three clear reads in a row. */
	for (tries = 0; tries < 1000; tries++) {
		for (i = 0; i < 3; i++) {
			regmap_read(mm->pmu, PWR_STATUS0_DBG, &val);
			if (val & PD_MM_TOP_STATE)
				break;
		}
		if (i == 3)
			return 0;
		udelay(10);
	}
	return -ETIMEDOUT;
}

/*
 * Also runs when the domain is up already, and changes nothing then. There is no
 * way back down: what the blocks need after a power cut has not been worked out.
 */
static int sc9830_mm_power_on(struct generic_pm_domain *genpd)
{
	struct sc9830_mm *mm = container_of(genpd, struct sc9830_mm, genpd);
	int ret;

	regmap_clear_bits(mm->pmu, PD_MM_TOP_CFG, PD_MM_FORCE_SHUTDOWN);
	ret = sc9830_mm_wait_up(mm);
	if (ret)
		return ret;	/* touching an unpowered block hangs the bus */
	regmap_set_bits(mm->aon, APB_EB0, MM_EB);
	udelay(10);
	regmap_set_bits(mm->ahb, MM_AHB_EB, MM_CKG_EB);
	regmap_set_bits(mm->ahb, MM_CKG_CFG, MM_AXI_CKG_EN);
	udelay(10);
	return 0;
}

static int sc9830_mm_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct sc9830_mm *mm = container_of(rcdev, struct sc9830_mm, rcdev);

	return regmap_set_bits(mm->ahb, MM_AHB_RST, sc9830_mm_resets[id]);
}

static int sc9830_mm_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct sc9830_mm *mm = container_of(rcdev, struct sc9830_mm, rcdev);

	return regmap_clear_bits(mm->ahb, MM_AHB_RST, sc9830_mm_resets[id]);
}

static int sc9830_mm_reset(struct reset_controller_dev *rcdev, unsigned long id)
{
	int ret = sc9830_mm_assert(rcdev, id);

	udelay(5);
	return ret ?: sc9830_mm_deassert(rcdev, id);
}

/* The domain must be on; it is while a consumer in it is runtime active. */
static const struct reset_control_ops sc9830_mm_reset_ops = {
	.assert = sc9830_mm_assert,
	.deassert = sc9830_mm_deassert,
	.reset = sc9830_mm_reset,
};

static int sc9830_mm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sc9830_mm *mm;
	int ret;

	mm = devm_kzalloc(dev, sizeof(*mm), GFP_KERNEL);
	if (!mm)
		return -ENOMEM;
	mm->ahb = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(mm->ahb))
		return PTR_ERR(mm->ahb);
	mm->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "sprd,pmu-apb");
	if (IS_ERR(mm->pmu))
		return PTR_ERR(mm->pmu);
	mm->aon = syscon_regmap_lookup_by_phandle(dev->of_node, "sprd,aon-apb");
	if (IS_ERR(mm->aon))
		return PTR_ERR(mm->aon);

	mm->rcdev.owner = THIS_MODULE;
	mm->rcdev.ops = &sc9830_mm_reset_ops;
	mm->rcdev.of_node = dev->of_node;
	mm->rcdev.nr_resets = ARRAY_SIZE(sc9830_mm_resets);
	ret = devm_reset_controller_register(dev, &mm->rcdev);
	if (ret)
		return ret;

	mm->genpd.name = "sc9830-mm";
	mm->genpd.power_on = sc9830_mm_power_on;
	ret = pm_genpd_init(&mm->genpd, NULL, true);
	if (ret)
		return ret;
	ret = of_genpd_add_provider_simple(dev->of_node, &mm->genpd);
	if (ret)
		pm_genpd_remove(&mm->genpd);
	return ret;
}

static const struct of_device_id sc9830_mm_of_match[] = {
	{ .compatible = "sprd,sc9830-mm-power" },
	{ }
};

static struct platform_driver sc9830_mm_driver = {
	.probe = sc9830_mm_probe,
	.driver = {
		.name = "sc9830-mm-power",
		.of_match_table = sc9830_mm_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(sc9830_mm_driver);
