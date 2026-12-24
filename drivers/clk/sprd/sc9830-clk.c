// SPDX-License-Identifier: GPL-2.0
/*
 * SC9830 clocks: AP AHB gates, multimedia gates and the video clock. Only
 * those this project needs; the bootloader leaves the rest on. The registers
 * of the gates are those of the syscon their node sits in (EB at offset 0).
 */
#include <linux/clk-provider.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <dt-bindings/clock/sprd,sc9830-clk.h>

#include "common.h"
#include "gate.h"
#include "mux.h"

static SPRD_GATE_CLK_FW_NAME(dma_eb, "dma-eb", "ext-26m", 0x0,
			     BIT(5), 0, 0);
static SPRD_GATE_CLK_FW_NAME(sdio0_eb, "sdio0-eb", "ext-26m", 0x0,
			     BIT(8), 0, 0);

static struct sprd_clk_common *sc9830_apahb_gate[] = {
	&dma_eb.common,
	&sdio0_eb.common,
};

static struct clk_hw_onecell_data sc9830_apahb_gate_hws = {
	.hws	= {
		[CLK_APAHB_DMA_EB]	= &dma_eb.common.hw,
		[CLK_APAHB_SDIO0_EB]	= &sdio0_eb.common.hw,
	},
	.num	= CLK_APAHB_GATE_NUM,
};

static const struct sprd_clk_desc sc9830_apahb_gate_desc = {
	.clk_clks	= sc9830_apahb_gate,
	.num_clk_clks	= ARRAY_SIZE(sc9830_apahb_gate),
	.hw_clks	= &sc9830_apahb_gate_hws,
};

static SPRD_GATE_CLK_FW_NAME(vsp_eb, "vsp-eb", "ext-26m", 0x0,
			     BIT(3), 0, 0);
static SPRD_GATE_CLK_FW_NAME(vsp_axi, "vsp-axi", "ext-26m", 0x8,
			     BIT(5), 0, 0);

static struct sprd_clk_common *sc9830_mm_gate[] = {
	&vsp_eb.common,
	&vsp_axi.common,
};

static struct clk_hw_onecell_data sc9830_mm_gate_hws = {
	.hws	= {
		[CLK_MM_VSP_EB]		= &vsp_eb.common.hw,
		[CLK_MM_VSP_AXI]	= &vsp_axi.common.hw,
	},
	.num	= CLK_MM_GATE_NUM,
};

static const struct sprd_clk_desc sc9830_mm_gate_desc = {
	.clk_clks	= sc9830_mm_gate,
	.num_clk_clks	= ARRAY_SIZE(sc9830_mm_gate),
	.hw_clks	= &sc9830_mm_gate_hws,
};

/* 76.8, 128, 256 and 312 MHz */
static const struct clk_parent_data vsp_parents[] = {
	{ .index = 0 }, { .index = 1 }, { .index = 2 }, { .index = 3 },
};
static SPRD_MUX_CLK_DATA(vsp_clk, "vsp-clk", vsp_parents, 0x30,
			 0, 2, 0);

static struct sprd_clk_common *sc9830_mm_clk[] = {
	&vsp_clk.common,
};

static struct clk_hw_onecell_data sc9830_mm_clk_hws = {
	.hws	= {
		[CLK_MM_VSP]		= &vsp_clk.common.hw,
	},
	.num	= CLK_MM_NUM,
};

static const struct sprd_clk_desc sc9830_mm_clk_desc = {
	.clk_clks	= sc9830_mm_clk,
	.num_clk_clks	= ARRAY_SIZE(sc9830_mm_clk),
	.hw_clks	= &sc9830_mm_clk_hws,
};

static const struct of_device_id sprd_sc9830_clk_ids[] = {
	{ .compatible = "sprd,sc9830-apahb-gate",
	  .data = &sc9830_apahb_gate_desc },
	{ .compatible = "sprd,sc9830-mm-gate",
	  .data = &sc9830_mm_gate_desc },
	{ .compatible = "sprd,sc9830-mm-clk",
	  .data = &sc9830_mm_clk_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_sc9830_clk_ids);

static int sc9830_clk_probe(struct platform_device *pdev)
{
	const struct sprd_clk_desc *desc = device_get_match_data(&pdev->dev);
	int ret;

	if (!desc)
		return -ENODEV;
	/* Has the clock core power the domain up around every register access */
	if (pdev->dev.pm_domain) {
		ret = devm_pm_runtime_enable(&pdev->dev);
		if (ret)
			return ret;
	}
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

MODULE_DESCRIPTION("Spreadtrum SC9830 clocks");
MODULE_LICENSE("GPL");
