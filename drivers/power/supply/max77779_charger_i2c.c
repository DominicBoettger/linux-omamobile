// SPDX-License-Identifier: GPL-2.0-only
/*
 * I2C transport driver for the Maxim MAX77779 battery charger.
 */

#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regmap.h>

#include "max77779_charger.h"

static int max77779_charger_i2c_probe(struct i2c_client *client)
{
	struct regmap *map;

	map = devm_regmap_init_i2c(client, &max77779_charger_regmap);
	if (IS_ERR(map))
		return PTR_ERR(map);

	return max77779_charger_probe(&client->dev, map);
}

static void max77779_charger_i2c_shutdown(struct i2c_client *client)
{
	max77779_charger_shutdown(&client->dev);
}

static const struct of_device_id max77779_charger_i2c_of_match[] = {
	{ .compatible = "maxim,max77779-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77779_charger_i2c_of_match);

static const struct i2c_device_id max77779_charger_i2c_id[] = {
	{ "max77779-charger" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max77779_charger_i2c_id);

static struct i2c_driver max77779_charger_i2c_driver = {
	.driver = {
		.name = "max77779-charger",
		.of_match_table = max77779_charger_i2c_of_match,
	},
	.probe = max77779_charger_i2c_probe,
	.shutdown = max77779_charger_i2c_shutdown,
	.id_table = max77779_charger_i2c_id,
};
module_i2c_driver(max77779_charger_i2c_driver);

MODULE_DESCRIPTION("Maxim MAX77779 battery charger I2C driver");
MODULE_LICENSE("GPL");
