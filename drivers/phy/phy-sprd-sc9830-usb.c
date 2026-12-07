// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC9830 / SCX35L USB2 OTG PHY driver
 */

#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define REG_AP_AHB_AHB_EB		0x0000
#define BIT_OTG_EB			BIT(4)

#define REG_AP_AHB_AHB_RST		0x0004
#define BIT_OTG_SOFT_RST		BIT(4)
#define BIT_OTG_UTMI_SOFT_RST		BIT(5)
#define BIT_OTG_PHY_SOFT_RST		BIT(6)

#define REG_AP_AHB_OTG_PHY_TUNE		0x3020
#define REG_AON_APB_PWR_CTRL		0x0024
#define BIT_AON_USB_PHY_PD		BIT(0)

struct sc9830_usb_phy {
	struct regmap *ap_ahb;
	struct regmap *aon_apb;
	u32 tune_value;
};

static int sc9830_usb_phy_init(struct phy *phy)
{
	struct sc9830_usb_phy *sphy = phy_get_drvdata(phy);
	u32 rst_mask = BIT_OTG_SOFT_RST | BIT_OTG_UTMI_SOFT_RST | BIT_OTG_PHY_SOFT_RST;

	regmap_update_bits(sphy->aon_apb, REG_AON_APB_PWR_CTRL, BIT_AON_USB_PHY_PD, 0);
	regmap_update_bits(sphy->ap_ahb, REG_AP_AHB_AHB_EB, BIT_OTG_EB, BIT_OTG_EB);
	mdelay(2);

	regmap_update_bits(sphy->ap_ahb, REG_AP_AHB_AHB_RST, rst_mask, rst_mask);
	mdelay(5);
	regmap_update_bits(sphy->ap_ahb, REG_AP_AHB_AHB_RST, rst_mask, 0);

	regmap_write(sphy->ap_ahb, REG_AP_AHB_OTG_PHY_TUNE, sphy->tune_value);
	mdelay(3);

	return 0;
}

static int sc9830_usb_phy_exit(struct phy *phy)
{
	struct sc9830_usb_phy *sphy = phy_get_drvdata(phy);

	regmap_update_bits(sphy->ap_ahb, REG_AP_AHB_AHB_EB, BIT_OTG_EB, 0);
	regmap_update_bits(sphy->aon_apb, REG_AON_APB_PWR_CTRL,
			   BIT_AON_USB_PHY_PD, BIT_AON_USB_PHY_PD);
	return 0;
}

static const struct phy_ops sc9830_usb_phy_ops = {
	.init = sc9830_usb_phy_init,
	.exit = sc9830_usb_phy_exit,
	.owner = THIS_MODULE,
};

static int sc9830_usb_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sc9830_usb_phy *sphy;
	struct phy_provider *provider;
	struct phy *phy;

	sphy = devm_kzalloc(dev, sizeof(*sphy), GFP_KERNEL);
	if (!sphy)
		return -ENOMEM;

	sphy->ap_ahb = syscon_regmap_lookup_by_phandle(dev->of_node, "sprd,ap-ahb");
	if (IS_ERR(sphy->ap_ahb))
		return dev_err_probe(dev, PTR_ERR(sphy->ap_ahb), "failed to get ap-ahb\n");

	sphy->aon_apb = syscon_regmap_lookup_by_phandle(dev->of_node, "sprd,aon-apb");
	if (IS_ERR(sphy->aon_apb))
		return dev_err_probe(dev, PTR_ERR(sphy->aon_apb), "failed to get aon-apb\n");

	if (of_property_read_u32(dev->of_node, "sprd,tune-value", &sphy->tune_value))
		sphy->tune_value = 0x78e33;

	phy = devm_phy_create(dev, NULL, &sc9830_usb_phy_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	phy_set_drvdata(phy, sphy);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id sc9830_usb_phy_of_match[] = {
	{ .compatible = "sprd,sc9830-usb-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc9830_usb_phy_of_match);

static struct platform_driver sc9830_usb_phy_driver = {
	.probe = sc9830_usb_phy_probe,
	.driver = {
		.name = "sprd-sc9830-usb-phy",
		.of_match_table = sc9830_usb_phy_of_match,
	},
};
module_platform_driver(sc9830_usb_phy_driver);

MODULE_DESCRIPTION("Spreadtrum SC9830 USB2 PHY driver");
MODULE_LICENSE("GPL");
