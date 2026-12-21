// SPDX-License-Identifier: GPL-2.0-only
/*
 * WL2866D Camera PMIC Regulator Driver
 * Based on Will Semiconductor WL2866D V1.6 datasheet
 */

#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>

#define WL2866D_NUM_REGULATORS	4

/* Register addresses */
#define WL2866D_REG_CHIP_REV	0x00
#define WL2866D_REG_DISCHARGE	0x02
#define WL2866D_REG_DVDD1_VOUT	0x03
#define WL2866D_REG_DVDD2_VOUT	0x04
#define WL2866D_REG_AVDD1_VOUT	0x05
#define WL2866D_REG_AVDD2_VOUT	0x06
#define WL2866D_REG_ENABLE	0x0E

/* Voltage parameters */
#define WL2866D_DVDD_MIN_UV	600000
#define WL2866D_DVDD_STEP_UV	6000
#define WL2866D_AVDD_MIN_UV	1200000
#define WL2866D_AVDD_STEP_UV	12500

enum wl2866d_regulator_id {
	WL2866D_DVDD1,
	WL2866D_DVDD2,
	WL2866D_AVDD1,
	WL2866D_AVDD2,
};

struct wl2866d {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *en_gpio;
};

static const struct regmap_config wl2866d_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x0F,
};

static int wl2866d_regulator_enable(struct regulator_dev *rdev)
{
	struct wl2866d *wl = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	int ret;

	/* Enable discharge mode first */
	ret = regmap_update_bits(wl->regmap, WL2866D_REG_DISCHARGE,
				 BIT(7) | BIT(id), BIT(7) | BIT(id));
	if (ret < 0)
		return ret;

	/* Enable the regulator */
	return regmap_update_bits(wl->regmap, WL2866D_REG_ENABLE,
				  BIT(id), BIT(id));
}

static int wl2866d_regulator_disable(struct regulator_dev *rdev)
{
	struct wl2866d *wl = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);

	return regmap_update_bits(wl->regmap, WL2866D_REG_ENABLE,
				  BIT(id), 0);
}

static int wl2866d_regulator_is_enabled(struct regulator_dev *rdev)
{
	struct wl2866d *wl = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	unsigned int enable_reg;
	int ret;

	ret = regmap_read(wl->regmap, WL2866D_REG_ENABLE, &enable_reg);
	if (ret < 0)
		return ret;

	return !!(enable_reg & BIT(id));
}

static int wl2866d_dvdd_get_voltage_sel(struct regulator_dev *rdev)
{
	struct wl2866d *wl = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	u8 reg;
	unsigned int val;
	int ret;

	reg = (id == WL2866D_DVDD1) ? WL2866D_REG_DVDD1_VOUT : WL2866D_REG_DVDD2_VOUT;
	ret = regmap_read(wl->regmap, reg, &val);
	if (ret < 0)
		return ret;

	return val;
}

static int wl2866d_avdd_get_voltage_sel(struct regulator_dev *rdev)
{
	struct wl2866d *wl = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	u8 reg;
	unsigned int val;
	int ret;

	reg = (id == WL2866D_AVDD1) ? WL2866D_REG_AVDD1_VOUT : WL2866D_REG_AVDD2_VOUT;
	ret = regmap_read(wl->regmap, reg, &val);
	if (ret < 0)
		return ret;

	return val;
}

static int wl2866d_dvdd_set_voltage_sel(struct regulator_dev *rdev, unsigned int selector)
{
	struct wl2866d *wl = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	u8 reg = (id == WL2866D_DVDD1) ? WL2866D_REG_DVDD1_VOUT : WL2866D_REG_DVDD2_VOUT;

	return regmap_write(wl->regmap, reg, selector);
}

static int wl2866d_avdd_set_voltage_sel(struct regulator_dev *rdev, unsigned int selector)
{
	struct wl2866d *wl = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	u8 reg = (id == WL2866D_AVDD1) ? WL2866D_REG_AVDD1_VOUT : WL2866D_REG_AVDD2_VOUT;

	return regmap_write(wl->regmap, reg, selector);
}

static int wl2866d_dvdd_list_voltage(struct regulator_dev *rdev, unsigned int selector)
{
	if (selector > 255)
		return -EINVAL;
	return WL2866D_DVDD_MIN_UV + selector * WL2866D_DVDD_STEP_UV;
}

static int wl2866d_avdd_list_voltage(struct regulator_dev *rdev, unsigned int selector)
{
	if (selector > 255)
		return -EINVAL;
	return WL2866D_AVDD_MIN_UV + selector * WL2866D_AVDD_STEP_UV;
}

static int wl2866d_dvdd_map_voltage(struct regulator_dev *rdev,
				    int min_uV, int max_uV)
{
	if (min_uV < WL2866D_DVDD_MIN_UV)
		return -EINVAL;

	return DIV_ROUND_CLOSEST(min_uV - WL2866D_DVDD_MIN_UV, WL2866D_DVDD_STEP_UV);
}

static int wl2866d_avdd_map_voltage(struct regulator_dev *rdev,
				    int min_uV, int max_uV)
{
	if (min_uV < WL2866D_AVDD_MIN_UV)
		return -EINVAL;

	return DIV_ROUND_CLOSEST(min_uV - WL2866D_AVDD_MIN_UV, WL2866D_AVDD_STEP_UV);
}

static const struct regulator_ops wl2866d_dvdd_ops = {
	.enable = wl2866d_regulator_enable,
	.disable = wl2866d_regulator_disable,
	.is_enabled = wl2866d_regulator_is_enabled,
	.get_voltage_sel = wl2866d_dvdd_get_voltage_sel,
	.set_voltage_sel = wl2866d_dvdd_set_voltage_sel,
	.list_voltage = wl2866d_dvdd_list_voltage,
	.map_voltage = wl2866d_dvdd_map_voltage,
};

static const struct regulator_ops wl2866d_avdd_ops = {
	.enable = wl2866d_regulator_enable,
	.disable = wl2866d_regulator_disable,
	.is_enabled = wl2866d_regulator_is_enabled,
	.get_voltage_sel = wl2866d_avdd_get_voltage_sel,
	.set_voltage_sel = wl2866d_avdd_set_voltage_sel,
	.list_voltage = wl2866d_avdd_list_voltage,
	.map_voltage = wl2866d_avdd_map_voltage,
};

#define WL2866D_DVDD_REG(_name, _id) \
[WL2866D_##_id] = { \
	.name = _name, \
	.id = WL2866D_##_id, \
	.ops = &wl2866d_dvdd_ops, \
	.type = REGULATOR_VOLTAGE, \
	.owner = THIS_MODULE, \
	.min_uV = WL2866D_DVDD_MIN_UV, \
	.uV_step = WL2866D_DVDD_STEP_UV, \
	.n_voltages = 256, \
	.vsel_mask = 0xFF, \
	.enable_reg = WL2866D_REG_ENABLE, \
	.enable_mask = BIT(WL2866D_##_id), \
}

#define WL2866D_AVDD_REG(_name, _id) \
[WL2866D_##_id] = { \
	.name = _name, \
	.id = WL2866D_##_id, \
	.ops = &wl2866d_avdd_ops, \
	.type = REGULATOR_VOLTAGE, \
	.owner = THIS_MODULE, \
	.min_uV = WL2866D_AVDD_MIN_UV, \
	.uV_step = WL2866D_AVDD_STEP_UV, \
	.n_voltages = 256, \
	.vsel_mask = 0xFF, \
	.enable_reg = WL2866D_REG_ENABLE, \
	.enable_mask = BIT(WL2866D_##_id), \
}

static const struct regulator_desc wl2866d_regulators[] = {
	WL2866D_DVDD_REG("wl2866d_dvdd1", DVDD1),
	WL2866D_DVDD_REG("wl2866d_dvdd2", DVDD2),
	WL2866D_AVDD_REG("wl2866d_avdd1", AVDD1),
	WL2866D_AVDD_REG("wl2866d_avdd2", AVDD2),
};

static int wl2866d_probe(struct i2c_client *client)
{
	struct regulator_config config = { };
	struct regulator_dev *rdev;
	struct wl2866d *wl;
	unsigned int chip_rev;
	int ret, i;

	wl = devm_kzalloc(&client->dev, sizeof(*wl), GFP_KERNEL);
	if (!wl)
		return -ENOMEM;

	wl->dev = &client->dev;
	wl->regmap = devm_regmap_init_i2c(client, &wl2866d_regmap_config);
	if (IS_ERR(wl->regmap)) {
		dev_err(&client->dev, "Failed to initialize regmap\n");
		return PTR_ERR(wl->regmap);
	}

	i2c_set_clientdata(client, wl);

	/* Read chip revision from register 0x00 */
	ret = regmap_read(wl->regmap, WL2866D_REG_CHIP_REV, &chip_rev);
	if (ret < 0) {
		dev_err(&client->dev, "Failed to read chip revision: %d\n", ret);
		return ret;
	}

	dev_dbg(&client->dev, "WL2866D chip revision: 0x%02x\n", chip_rev);

	/* Get enable GPIO */
	wl->en_gpio = devm_gpiod_get_optional(&client->dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(wl->en_gpio)) {
		dev_err(&client->dev, "Failed to get enable GPIO\n");
		return PTR_ERR(wl->en_gpio);
	}

	/* Enable the PMIC via EN pin */
	if (wl->en_gpio) {
		gpiod_set_value(wl->en_gpio, 1);
		usleep_range(1000, 2000);
	}

	/* Register regulators */
	config.dev = &client->dev;
	config.driver_data = wl;

	for (i = 0; i < WL2866D_NUM_REGULATORS; i++) {
		rdev = devm_regulator_register(&client->dev, &wl2866d_regulators[i], &config);
		if (IS_ERR(rdev)) {
			dev_err(&client->dev, "Failed to register %s regulator: %ld\n",
				wl2866d_regulators[i].name, PTR_ERR(rdev));
			return PTR_ERR(rdev);
		}
	}

	return 0;
}

static const struct of_device_id wl2866d_of_match[] = {
	{ .compatible = "willsemi,wl2866d" },
	{ .compatible = "ovti,wl2866d" },
	{ }
};
MODULE_DEVICE_TABLE(of, wl2866d_of_match);

static const struct i2c_device_id wl2866d_i2c_id[] = {
	{ "wl2866d", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, wl2866d_i2c_id);

static struct i2c_driver wl2866d_driver = {
	.driver = {
		.name = "wl2866d",
		.of_match_table = wl2866d_of_match,
		.probe_type = PROBE_FORCE_SYNCHRONOUS,
	},
	.probe = wl2866d_probe,
	.id_table = wl2866d_i2c_id,
};
module_i2c_driver(wl2866d_driver);

MODULE_AUTHOR("Linux Kernel");
MODULE_DESCRIPTION("WL2866D Camera PMIC Regulator Driver");
MODULE_LICENSE("GPL v2");
