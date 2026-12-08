// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5701 I2C battery charger driver (24/7 USB power keep-alive)
 */

#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

#define SM5701_STATUS1			0x06
#define SM5701_STATUS1_VBUSOK		BIT(2)
#define SM5701_STATUS1_VBUSOVP		BIT(4)

#define SM5701_STATUS2			0x07
#define SM5701_STATUS2_TOPOFF		BIT(0)
#define SM5701_STATUS2_DONE		BIT(1)
#define SM5701_STATUS2_FASTTMROFF	BIT(2)
#define SM5701_STATUS2_CHGON		BIT(3)

#define SM5701_CNTL			0x09
#define SM5701_CNTL_OPMODE_MASK		0x07
#define SM5701_OPMODE_CHARGER_ON	0x04

#define SM5701_VBUSCNTL			0x0a
#define SM5701_VBUSCNTL_LIMIT_MASK	0x3f
#define SM5701_VBUSCNTL_1000MA		0x24

struct sm5701_chg {
	struct i2c_client *client;
	struct power_supply *psy;
	struct delayed_work keepalive_work;
};

static int sm5701_ensure_charging(struct sm5701_chg *chg)
{
	int val;

	val = i2c_smbus_read_byte_data(chg->client, SM5701_VBUSCNTL);
	if (val >= 0) {
		u8 vbus = (val & ~SM5701_VBUSCNTL_LIMIT_MASK) | SM5701_VBUSCNTL_1000MA;
		i2c_smbus_write_byte_data(chg->client, SM5701_VBUSCNTL, vbus);
	}

	val = i2c_smbus_read_byte_data(chg->client, SM5701_CNTL);
	if (val < 0)
		return val;

	if ((val & SM5701_CNTL_OPMODE_MASK) != SM5701_OPMODE_CHARGER_ON) {
		u8 cntl = (val & ~SM5701_CNTL_OPMODE_MASK) | SM5701_OPMODE_CHARGER_ON;
		return i2c_smbus_write_byte_data(chg->client, SM5701_CNTL, cntl);
	}
	return 0;
}

static void sm5701_keepalive_work(struct work_struct *work)
{
	struct sm5701_chg *chg = container_of(work, struct sm5701_chg,
					      keepalive_work.work);
	int st1 = i2c_smbus_read_byte_data(chg->client, SM5701_STATUS1);
	int st2 = i2c_smbus_read_byte_data(chg->client, SM5701_STATUS2);

	if (st1 >= 0 && (st1 & SM5701_STATUS1_VBUSOK)) {
		if (st2 >= 0 && (st2 & SM5701_STATUS2_FASTTMROFF)) {
			/* Reset safety timer by cycling CNTL off/on */
			int cntl = i2c_smbus_read_byte_data(chg->client, SM5701_CNTL);
			if (cntl >= 0) {
				i2c_smbus_write_byte_data(chg->client, SM5701_CNTL,
							  cntl & ~SM5701_CNTL_OPMODE_MASK);
				i2c_smbus_write_byte_data(chg->client, SM5701_CNTL,
							  (cntl & ~SM5701_CNTL_OPMODE_MASK) |
							  SM5701_OPMODE_CHARGER_ON);
			}
		} else {
			sm5701_ensure_charging(chg);
		}
	}

	schedule_delayed_work(&chg->keepalive_work, msecs_to_jiffies(60000));
}

static int sm5701_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct sm5701_chg *chg = power_supply_get_drvdata(psy);
	int st1, st2;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		st1 = i2c_smbus_read_byte_data(chg->client, SM5701_STATUS1);
		if (st1 < 0)
			return st1;
		val->intval = !!(st1 & SM5701_STATUS1_VBUSOK);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		st1 = i2c_smbus_read_byte_data(chg->client, SM5701_STATUS1);
		st2 = i2c_smbus_read_byte_data(chg->client, SM5701_STATUS2);
		if (st1 < 0 || st2 < 0)
			return -EIO;
		if (!(st1 & SM5701_STATUS1_VBUSOK))
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (st2 & SM5701_STATUS2_DONE)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (st2 & (SM5701_STATUS2_CHGON | SM5701_STATUS2_TOPOFF))
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		st1 = i2c_smbus_read_byte_data(chg->client, SM5701_STATUS1);
		if (st1 < 0)
			return st1;
		val->intval = (st1 & SM5701_STATUS1_VBUSOVP) ?
			POWER_SUPPLY_HEALTH_OVERVOLTAGE : POWER_SUPPLY_HEALTH_GOOD;
		return 0;
	default:
		return -EINVAL;
	}
}

static enum power_supply_property sm5701_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
};

static const struct power_supply_desc sm5701_psy_desc = {
	.name = "sm5701-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sm5701_props,
	.num_properties = ARRAY_SIZE(sm5701_props),
	.get_property = sm5701_get_property,
};

static int sm5701_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct sm5701_chg *chg;
	int ret;

	chg = devm_kzalloc(&client->dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->client = client;
	i2c_set_clientdata(client, chg);

	ret = sm5701_ensure_charging(chg);
	if (ret < 0)
		return dev_err_probe(&client->dev, ret, "failed to communicate with SM5701\n");

	psy_cfg.drv_data = chg;
	psy_cfg.fwnode = dev_fwnode(&client->dev);
	chg->psy = devm_power_supply_register(&client->dev, &sm5701_psy_desc, &psy_cfg);
	if (IS_ERR(chg->psy))
		return PTR_ERR(chg->psy);

	INIT_DELAYED_WORK(&chg->keepalive_work, sm5701_keepalive_work);
	schedule_delayed_work(&chg->keepalive_work, msecs_to_jiffies(60000));

	dev_info(&client->dev, "SM5701 charger initialized (24/7 USB keep-alive active)\n");
	return 0;
}

static void sm5701_remove(struct i2c_client *client)
{
	struct sm5701_chg *chg = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&chg->keepalive_work);
}

static const struct of_device_id sm5701_of_match[] = {
	{ .compatible = "sm,sm5701-charger" },
	{ .compatible = "sm,sm5701" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5701_of_match);

static struct i2c_driver sm5701_driver = {
	.driver = {
		.name = "sm5701-charger",
		.of_match_table = sm5701_of_match,
	},
	.probe = sm5701_probe,
	.remove = sm5701_remove,
};
module_i2c_driver(sm5701_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5701 I2C charger driver");
MODULE_LICENSE("GPL");
