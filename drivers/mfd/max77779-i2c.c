// SPDX-License-Identifier: GPL-2.0-only
//
// I2C transport driver for the Maxim MAX77779 PMIC block

#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/mfd/max77779.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regmap.h>

static int max77779_pmic_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regmap *map;

	map = devm_regmap_init_i2c(client, &max77779_pmic_regmap_config);
	if (IS_ERR(map))
		return dev_err_probe(dev, PTR_ERR(map), "can't init the regmap\n");

	return max77779_pmic_probe(dev, map, client->irq);
}

static const struct of_device_id max77779_pmic_i2c_of_match[] = {
	{ .compatible = "maxim,max77779-pmic" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77779_pmic_i2c_of_match);

static const struct i2c_device_id max77779_pmic_i2c_id[] = {
	{ "max77779-pmic" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max77779_pmic_i2c_id);

static struct i2c_driver max77779_pmic_i2c_driver = {
	.driver = {
		.name = "max77779-pmic",
		.of_match_table = max77779_pmic_i2c_of_match,
	},
	.probe = max77779_pmic_i2c_probe,
	.id_table = max77779_pmic_i2c_id,
};
module_i2c_driver(max77779_pmic_i2c_driver);

MODULE_AUTHOR("W4HO <87742609+W4HO-ham@users.noreply.github.com>");
MODULE_DESCRIPTION("Maxim MAX77779 PMIC block I2C driver");
MODULE_LICENSE("GPL");
