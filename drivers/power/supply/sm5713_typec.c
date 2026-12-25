// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5713 USB Type-C port: the current the other end offers
 *
 * A Type-C source says with a resistor on the CC pin whether it supplies the
 * USB default current, 1.5 A or 3 A.  The SM5713 decodes it by itself; this
 * driver only reads the result, and writes no register: the boot chain has
 * set the port up, and power delivery is not handled.
 *
 * Register layout from drivers/usb/typec/sm5713/sm5713_typec.c and .h of
 * map220v/kernel_samsung_a51-linux at 9941c7a0f25c:
 * Copyrights (C) 2018 Samsung Electronics, Inc.
 * Copyrights (C) 2018 Silicon Mitus, Inc.
 */

#include <linux/bitfield.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/power_supply.h>

#define SM5713_TYPEC_CC_STATUS		0x28
#define SM5713_TYPEC_ATTACH_TYPE	GENMASK(2, 0)
#define SM5713_TYPEC_ATTACH_SOURCE	1
#define SM5713_TYPEC_ADV_CURR		GENMASK(4, 3)
#define SM5713_TYPEC_ADV_CURR_1A5	1
#define SM5713_TYPEC_ADV_CURR_3A	2

static int sm5713_typec_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct i2c_client *client = power_supply_get_drvdata(psy);
	bool attached;
	int status;

	status = i2c_smbus_read_byte_data(client, SM5713_TYPEC_CC_STATUS);
	if (status < 0)
		return status;

	attached = FIELD_GET(SM5713_TYPEC_ATTACH_TYPE, status) ==
		   SM5713_TYPEC_ATTACH_SOURCE;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = attached;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		/* 0: the USB default, which the cable detection knows better */
		val->intval = 0;
		if (!attached)
			return 0;
		switch (FIELD_GET(SM5713_TYPEC_ADV_CURR, status)) {
		case SM5713_TYPEC_ADV_CURR_1A5:
			val->intval = 1500000;
			break;
		case SM5713_TYPEC_ADV_CURR_3A:
			val->intval = 3000000;
			break;
		}
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property sm5713_typec_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc sm5713_typec_desc = {
	.name		= "sm5713-typec",
	.type		= POWER_SUPPLY_TYPE_USB,
	.properties	= sm5713_typec_props,
	.num_properties	= ARRAY_SIZE(sm5713_typec_props),
	.get_property	= sm5713_typec_get_property,
};

static int sm5713_typec_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = {
		.drv_data = client,
		.fwnode = dev_fwnode(&client->dev),
	};
	struct power_supply *psy;
	int ret;

	ret = i2c_smbus_read_byte_data(client, SM5713_TYPEC_CC_STATUS);
	if (ret < 0)
		return dev_err_probe(&client->dev, ret,
				     "failed to read the CC status\n");

	psy = devm_power_supply_register(&client->dev, &sm5713_typec_desc, &cfg);

	if (IS_ERR(psy))
		return dev_err_probe(&client->dev, PTR_ERR(psy),
				     "failed to register the power supply\n");

	return 0;
}

static const struct of_device_id sm5713_typec_of_match[] = {
	{ .compatible = "samsung,sm5713-typec" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5713_typec_of_match);

static const struct i2c_device_id sm5713_typec_i2c_id[] = {
	{ "sm5713-typec" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sm5713_typec_i2c_id);

static struct i2c_driver sm5713_typec_driver = {
	.driver = {
		.name = "sm5713-typec",
		.of_match_table = sm5713_typec_of_match,
	},
	.probe = sm5713_typec_probe,
	.id_table = sm5713_typec_i2c_id,
};
module_i2c_driver(sm5713_typec_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5713 USB Type-C current detection");
MODULE_LICENSE("GPL");
