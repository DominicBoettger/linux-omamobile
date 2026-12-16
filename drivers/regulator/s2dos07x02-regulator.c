// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S2DOS07x02 I2C display VDDD buck regulator driver.
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define S2DOS07X02_REG_VOUT		0x03
#define S2DOS07X02_REG_EN		0x04

#define S2DOS07X02_MIN_UV		850000
#define S2DOS07X02_STEP_UV		12500
#define S2DOS07X02_N_VOLTAGES		101
#define S2DOS07X02_VOUT_OFFSET		0x9b

struct s2dos07x02_data {
	struct i2c_client *client;
	bool laguna;
	bool enabled;
	u8 vout;
};

static int s2dos07x02_is_enabled(struct regulator_dev *rdev)
{
	struct s2dos07x02_data *data = rdev_get_drvdata(rdev);
	int ret;

	ret = i2c_smbus_read_byte_data(data->client, S2DOS07X02_REG_EN);
	if (ret < 0)
		return ret == -ETIMEDOUT ? data->enabled : ret;

	data->enabled = ret != 0;
	return data->enabled;
}

static int s2dos07x02_enable(struct regulator_dev *rdev)
{
	struct s2dos07x02_data *data = rdev_get_drvdata(rdev);
	int ret;

	if (data->enabled)
		return 0;

	ret = i2c_smbus_write_byte_data(data->client, S2DOS07X02_REG_EN, 1);
	if (ret < 0) {
		if (data->laguna && ret == -ETIMEDOUT) {
			data->enabled = true;
			return 0;
		}
		return ret;
	}

	data->enabled = true;
	usleep_range(200, 210);

	ret = i2c_smbus_write_byte_data(data->client, S2DOS07X02_REG_VOUT,
					 data->vout);
	if (data->laguna && ret == -ETIMEDOUT)
		return 0;
	return ret;
}

static int s2dos07x02_disable(struct regulator_dev *rdev)
{
	struct s2dos07x02_data *data = rdev_get_drvdata(rdev);
	int ret;

	if (!data->enabled)
		return 0;

	ret = i2c_smbus_write_byte_data(data->client, S2DOS07X02_REG_EN, 0);
	if (ret < 0) {
		if (data->laguna && ret == -ETIMEDOUT) {
			data->enabled = false;
			return 0;
		}
		return ret;
	}

	data->enabled = false;
	return 0;
}

static int s2dos07x02_get_voltage_sel(struct regulator_dev *rdev)
{
	struct s2dos07x02_data *data = rdev_get_drvdata(rdev);
	int ret;

	ret = i2c_smbus_read_byte_data(data->client, S2DOS07X02_REG_VOUT);
	if (ret < 0) {
		if (ret != -ETIMEDOUT)
			return ret;
		ret = data->vout;
	}

	if (ret < S2DOS07X02_VOUT_OFFSET)
		return -EINVAL;

	return ret - S2DOS07X02_VOUT_OFFSET;
}

static int s2dos07x02_set_voltage_sel(struct regulator_dev *rdev,
				      unsigned int sel)
{
	struct s2dos07x02_data *data = rdev_get_drvdata(rdev);
	u8 reg_val = S2DOS07X02_VOUT_OFFSET + sel;
	int ret;

	data->vout = reg_val;
	ret = i2c_smbus_write_byte_data(data->client, S2DOS07X02_REG_VOUT,
					 reg_val);
	if (data->laguna && ret == -ETIMEDOUT)
		return 0;
	return ret;
}

static const struct regulator_ops s2dos07x02_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.is_enabled = s2dos07x02_is_enabled,
	.enable = s2dos07x02_enable,
	.disable = s2dos07x02_disable,
	.get_voltage_sel = s2dos07x02_get_voltage_sel,
	.set_voltage_sel = s2dos07x02_set_voltage_sel,
};

static const struct regulator_desc s2dos07x02_desc = {
	.name = "s2dos07x02",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &s2dos07x02_ops,
	.n_voltages = S2DOS07X02_N_VOLTAGES,
	.min_uV = S2DOS07X02_MIN_UV,
	.uV_step = S2DOS07X02_STEP_UV,
};

static int s2dos07x02_probe(struct i2c_client *client)
{
	struct regulator_config cfg = {};
	struct device *dev = &client->dev;
	struct s2dos07x02_data *data;
	struct regulator_dev *rdev;
	int ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->client = client;
	data->laguna = of_machine_is_compatible("google,lga");
	if (data->laguna) {
		client->adapter->timeout = 50;
		client->adapter->retries = 2;
	}

	ret = i2c_smbus_read_byte_data(client, S2DOS07X02_REG_EN);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to read enable state\n");
	data->enabled = ret != 0;

	ret = i2c_smbus_read_byte_data(client, S2DOS07X02_REG_VOUT);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to read vout\n");
	data->vout = ret;

	cfg.dev = dev;
	cfg.of_node = dev->of_node;
	cfg.driver_data = data;
	cfg.init_data = of_get_regulator_init_data(dev, dev->of_node,
						   &s2dos07x02_desc);
	if (!cfg.init_data)
		return -ENOMEM;

	rdev = devm_regulator_register(dev, &s2dos07x02_desc, &cfg);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev),
				     "failed to register regulator\n");

	return 0;
}

static const struct of_device_id s2dos07x02_of_match[] = {
	{ .compatible = "samsung,s2dos07x02" },
	{}
};
MODULE_DEVICE_TABLE(of, s2dos07x02_of_match);

static struct i2c_driver s2dos07x02_driver = {
	.driver = {
		.name = "s2dos07x02-regulator",
		.of_match_table = s2dos07x02_of_match,
	},
	.probe = s2dos07x02_probe,
};
module_i2c_driver(s2dos07x02_driver);

MODULE_DESCRIPTION("Samsung S2DOS07x02 I2C buck regulator driver");
MODULE_LICENSE("GPL");
