// SPDX-License-Identifier: GPL-2.0
/*
 * SC9830 AP AHB clock gates. Only the gates this project needs; the
 * bootloader leaves the rest on. The registers are those of the syscon
 * this node sits in (AHB_EB at offset 0).
 */
#include <linux/clk-provider.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include <dt-bindings/clock/sprd,sc9830-clk.h>

#include "common.h"
#include "gate.h"

static SPRD_GATE_CLK_FW_NAME(dma_eb, "dma-eb", "ext-26m", 0x0,
			     BIT(5), 0, 0);

static struct sprd_clk_common *sc9830_apahb_gate[] = {
	&dma_eb.common,
};

static struct clk_hw_onecell_data sc9830_apahb_gate_hws = {
	.hws	= {
		[CLK_APAHB_DMA_EB]	= &dma_eb.common.hw,
	},
	.num	= CLK_APAHB_GATE_NUM,
};

static const struct sprd_clk_desc sc9830_apahb_gate_desc = {
	.clk_clks	= sc9830_apahb_gate,
	.num_clk_clks	= ARRAY_SIZE(sc9830_apahb_gate),
	.hw_clks	= &sc9830_apahb_gate_hws,
};

static const struct of_device_id sprd_sc9830_clk_ids[] = {
	{ .compatible = "sprd,sc9830-apahb-gate",
	  .data = &sc9830_apahb_gate_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_sc9830_clk_ids);

static int sc9830_clk_probe(struct platform_device *pdev)
{
	const struct sprd_clk_desc *desc = device_get_match_data(&pdev->dev);
	int ret;

	if (!desc)
		return -ENODEV;
	ret = sprd_clk_regmap_init(pdev, desc);
	if (ret)
		return ret;
	return sprd_clk_probe(&pdev->dev, desc->hw_clks);
}

static struct platform_driver sc9830_clk_driver = {
	.probe	= sc9830_clk_probe,
	.driver	= {
		.name		= "sc9830-clk",
		.of_match_table	= sprd_sc9830_clk_ids,
	},
};
module_platform_driver(sc9830_clk_driver);

MODULE_DESCRIPTION("Spreadtrum SC9830 AP AHB clock gates");
MODULE_LICENSE("GPL");
