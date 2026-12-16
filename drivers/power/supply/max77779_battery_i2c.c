// SPDX-License-Identifier: GPL-2.0-only
/*
 * I2C transport driver for the MAX77779 fuel gauge.
 */

#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regmap.h>

#include "max77779_battery.h"

/* The gauge's non-volatile shadow registers, at a second I2C address */
#define MAX77779_NVM_ADDR		0x37

/* The PMIC function of the same chip, a second I2C address */
#define MAX77779_PMIC_ADDR		0x66
#define MAX77779_PMIC_FW_REV		0x62
#define MAX77779_PMIC_FW_SUB_REV	0x63

static int max77779_battery_i2c_read_fw_rev(struct device *dev, u8 *rev,
					    u8 *sub_rev)
{
	struct i2c_client *client = to_i2c_client(dev);
	union i2c_smbus_data r, s;
	int ret;

	ret = i2c_smbus_xfer(client->adapter, MAX77779_PMIC_ADDR, 0,
			     I2C_SMBUS_READ, MAX77779_PMIC_FW_REV,
			     I2C_SMBUS_BYTE_DATA, &r);
	if (ret)
		return ret;
	ret = i2c_smbus_xfer(client->adapter, MAX77779_PMIC_ADDR, 0,
			     I2C_SMBUS_READ, MAX77779_PMIC_FW_SUB_REV,
			     I2C_SMBUS_BYTE_DATA, &s);
	if (ret)
		return ret;

	*rev = r.byte;
	*sub_rev = s.byte;
	return 0;
}

static struct regmap *max77779_battery_i2c_alloc_nvm(struct device *dev,
						     void **ctx)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct i2c_client *nvm_client;
	struct regmap *nvm;

	nvm_client = i2c_new_dummy_device(client->adapter, MAX77779_NVM_ADDR);
	if (IS_ERR(nvm_client))
		return ERR_CAST(nvm_client);

	nvm = regmap_init_i2c(nvm_client, &max77779_nvm_regmap);
	if (IS_ERR(nvm)) {
		i2c_unregister_device(nvm_client);
		return nvm;
	}

	*ctx = nvm_client;
	return nvm;
}

static void max77779_battery_i2c_free_nvm(struct regmap *nvm, void *ctx)
{
	struct i2c_client *nvm_client = ctx;

	regmap_exit(nvm);
	i2c_unregister_device(nvm_client);
}

static const struct max77779_battery_bus_ops max77779_battery_i2c_ops = {
	.rsense_required = true,
	.read_fw_rev = max77779_battery_i2c_read_fw_rev,
	.alloc_nvm_regmap = max77779_battery_i2c_alloc_nvm,
	.free_nvm_regmap = max77779_battery_i2c_free_nvm,
};

static int max77779_battery_i2c_probe(struct i2c_client *client)
{
	struct regmap *map;

	map = devm_regmap_init_i2c(client, &max77779_regmap);
	if (IS_ERR(map))
		return PTR_ERR(map);

	return max77779_battery_probe(&client->dev, map,
				      &max77779_battery_i2c_ops);
}

static const struct of_device_id max77779_battery_i2c_of_match[] = {
	{ .compatible = "maxim,max77779-fg" },
	{}
};
MODULE_DEVICE_TABLE(of, max77779_battery_i2c_of_match);

static const struct i2c_device_id max77779_battery_i2c_ids[] = {
	{ "max77779-battery" },
	{}
};
MODULE_DEVICE_TABLE(i2c, max77779_battery_i2c_ids);

static struct i2c_driver max77779_battery_i2c_driver = {
	.driver = {
		.name = "max77779-battery",
		.of_match_table = max77779_battery_i2c_of_match,
	},
	.probe = max77779_battery_i2c_probe,
	.id_table = max77779_battery_i2c_ids,
};
module_i2c_driver(max77779_battery_i2c_driver);

MODULE_DESCRIPTION("MAX77779 fuel gauge I2C driver");
MODULE_LICENSE("GPL");
