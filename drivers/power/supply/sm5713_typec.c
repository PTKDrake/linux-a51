// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5713 USB Type-C port: chargers and accessories
 *
 * A Type-C source says with a resistor on the CC pin whether it supplies the
 * USB default current, 1.5 A or 3 A; an accessory shows a pull-down there and
 * waits for 5 V.  The SM5713 looks for both by itself, as the boot chain set it
 * up.  This driver only reads the result and writes no register.  For an
 * accessory it turns the 5 V on, connects the data pair and makes the USB
 * controller the host.  Power delivery is not handled.
 *
 * Register layout from drivers/usb/typec/sm5713/sm5713_typec.c and .h of
 * map220v/kernel_samsung_a51-linux at 9941c7a0f25c:
 * Copyrights (C) 2018 Samsung Electronics, Inc.
 * Copyrights (C) 2018 Silicon Mitus, Inc.
 */

#include <linux/bitfield.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mux/consumer.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>

#define SM5713_TYPEC_CC_STATUS		0x28
#define SM5713_TYPEC_ATTACH_TYPE	GENMASK(2, 0)
#define SM5713_TYPEC_ATTACH_SOURCE	1
#define SM5713_TYPEC_ATTACH_SINK	2
#define SM5713_TYPEC_ADV_CURR		GENMASK(4, 3)
#define SM5713_TYPEC_ADV_CURR_1A5	1
#define SM5713_TYPEC_ADV_CURR_3A	2

/* A person plugs the accessory in: nobody notices half a second */
#define SM5713_TYPEC_POLL_PERIOD	msecs_to_jiffies(500)

/**
 * struct sm5713_typec - state of the port
 * @client:	I2C client
 * @work:	looks for an accessory
 * @vbus:	5 V for the accessory
 * @data:	switch of the data pair, state 1 is the USB controller
 * @role:	role switch of the USB controller, NULL without host support
 * @host:	an accessory is being served
 * @failed:	it could not be served; wait until it is unplugged
 */
struct sm5713_typec {
	struct i2c_client *client;
	struct delayed_work work;
	struct regulator *vbus;
	struct mux_control *data;
	struct usb_role_switch *role;
	bool host;
	bool failed;
};

static int sm5713_typec_host_on(struct sm5713_typec *port)
{
	int ret;

	ret = mux_control_select(port->data, 1);
	if (ret)
		return ret;

	ret = regulator_enable(port->vbus);
	if (ret)
		goto err_data;

	ret = usb_role_switch_set_role(port->role, USB_ROLE_HOST);
	if (ret)
		goto err_vbus;

	port->host = true;
	return 0;

err_vbus:
	regulator_disable(port->vbus);
err_data:
	mux_control_deselect(port->data);
	return ret;
}

static void sm5713_typec_host_off(struct sm5713_typec *port)
{
	int ret;

	ret = usb_role_switch_set_role(port->role, USB_ROLE_DEVICE);
	if (ret)
		dev_err(&port->client->dev,
			"failed to leave the host role: %d\n", ret);

	regulator_disable(port->vbus);
	mux_control_deselect(port->data);
	port->host = false;
}

static void sm5713_typec_work(struct work_struct *work)
{
	struct sm5713_typec *port = container_of(to_delayed_work(work),
						 struct sm5713_typec, work);
	struct device *dev = &port->client->dev;
	bool accessory;
	int status, ret;

	status = i2c_smbus_read_byte_data(port->client, SM5713_TYPEC_CC_STATUS);
	if (status < 0)
		goto again;

	accessory = FIELD_GET(SM5713_TYPEC_ATTACH_TYPE, status) ==
		    SM5713_TYPEC_ATTACH_SINK;

	if (!accessory)
		port->failed = false;

	if (accessory && !port->host && !port->failed) {
		ret = sm5713_typec_host_on(port);
		port->failed = ret;
		if (ret)
			dev_err(dev, "failed to serve the accessory: %d\n", ret);
		else
			dev_info(dev, "accessory attached, USB host\n");
	} else if (!accessory && port->host) {
		sm5713_typec_host_off(port);
		dev_info(dev, "accessory gone, USB device\n");
	}

again:
	schedule_delayed_work(&port->work, SM5713_TYPEC_POLL_PERIOD);
}

static void sm5713_typec_stop(void *data)
{
	struct sm5713_typec *port = data;

	cancel_delayed_work_sync(&port->work);
	if (port->host)
		sm5713_typec_host_off(port);
	usb_role_switch_put(port->role);
}

static int sm5713_typec_start(struct sm5713_typec *port)
{
	struct device *dev = &port->client->dev;
	int ret;

	/* Boards that only charge through the port do not name a switch */
	if (!device_property_present(dev, "usb-role-switch"))
		return 0;

	port->data = devm_mux_control_get(dev, NULL);
	if (IS_ERR(port->data))
		return dev_err_probe(dev, PTR_ERR(port->data),
				     "failed to get the data switch\n");

	port->vbus = devm_regulator_get(dev, "vbus");
	if (IS_ERR(port->vbus))
		return dev_err_probe(dev, PTR_ERR(port->vbus),
				     "failed to get the 5 V supply\n");

	port->role = usb_role_switch_get(dev);
	if (IS_ERR_OR_NULL(port->role)) {
		ret = port->role ? PTR_ERR(port->role) : -ENODEV;
		port->role = NULL;
		return dev_err_probe(dev, ret, "failed to get the role switch\n");
	}

	ret = devm_add_action_or_reset(dev, sm5713_typec_stop, port);
	if (ret)
		return ret;

	schedule_delayed_work(&port->work, 0);
	return 0;
}

static int sm5713_typec_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct sm5713_typec *port = power_supply_get_drvdata(psy);
	bool attached;
	int status;

	status = i2c_smbus_read_byte_data(port->client, SM5713_TYPEC_CC_STATUS);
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
		.fwnode = dev_fwnode(&client->dev),
	};
	struct sm5713_typec *port;
	struct power_supply *psy;
	int ret;

	ret = i2c_smbus_read_byte_data(client, SM5713_TYPEC_CC_STATUS);
	if (ret < 0)
		return dev_err_probe(&client->dev, ret,
				     "failed to read the CC status\n");

	port = devm_kzalloc(&client->dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;

	port->client = client;
	INIT_DELAYED_WORK(&port->work, sm5713_typec_work);
	i2c_set_clientdata(client, port);
	cfg.drv_data = port;

	psy = devm_power_supply_register(&client->dev, &sm5713_typec_desc, &cfg);

	if (IS_ERR(psy))
		return dev_err_probe(&client->dev, PTR_ERR(psy),
				     "failed to register the power supply\n");

	return sm5713_typec_start(port);
}

/* The I2C bus is gone while suspended.  An accessory keeps its 5 V. */
static int sm5713_typec_suspend(struct device *dev)
{
	struct sm5713_typec *port = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&port->work);
	return 0;
}

static int sm5713_typec_resume(struct device *dev)
{
	struct sm5713_typec *port = dev_get_drvdata(dev);

	if (port->role)
		schedule_delayed_work(&port->work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sm5713_typec_pm_ops, sm5713_typec_suspend,
				sm5713_typec_resume);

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
		.pm = pm_sleep_ptr(&sm5713_typec_pm_ops),
	},
	.probe = sm5713_typec_probe,
	.id_table = sm5713_typec_i2c_id,
};
module_i2c_driver(sm5713_typec_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5713 USB Type-C port");
MODULE_LICENSE("GPL");
