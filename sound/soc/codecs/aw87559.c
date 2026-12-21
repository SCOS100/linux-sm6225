// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW87559 Smart K speaker amplifier driver.
 */

#define pr_fmt(fmt) "aw87559: " fmt

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define AW87559_REG_CHIP_ID	0x00
#define AW87559_CHIP_ID		0x5a
#define AW87559_SOFT_RESET	0xaa

struct aw87559 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *reset_gpio;
	bool powered;
};

static const struct regmap_config aw87559_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

static int aw87559_hw_power_on(struct aw87559 *aw)
{
	if (!aw->reset_gpio)
		return 0;

	gpiod_set_value_cansleep(aw->reset_gpio, 0);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(aw->reset_gpio, 1);
	usleep_range(2000, 3000);
	aw->powered = true;
	return 0;
}

static int aw87559_hw_power_off(struct aw87559 *aw)
{
	if (!aw->reset_gpio)
		return 0;

	gpiod_set_value_cansleep(aw->reset_gpio, 0);
	usleep_range(2000, 3000);
	aw->powered = false;
	return 0;
}

static int aw87559_soft_reset(struct aw87559 *aw)
{
	int ret;

	ret = regmap_write(aw->regmap, AW87559_REG_CHIP_ID,
			   AW87559_SOFT_RESET);
	if (ret)
		return ret;
	usleep_range(1000, 2000);
	return 0;
}

static int aw87559_dapm_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct aw87559 *aw = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		aw87559_hw_power_on(aw);
		aw87559_soft_reset(aw);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		aw87559_hw_power_off(aw);
		break;
	default:
		break;
	}
	return 0;
}

static const struct snd_soc_dapm_widget aw87559_widgets[] = {
	SND_SOC_DAPM_INPUT("IN"),
	SND_SOC_DAPM_OUT_DRV_E("SPK PA", SND_SOC_NOPM, 0, 0, NULL, 0,
			       aw87559_dapm_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("OUT"),
};

static const struct snd_soc_dapm_route aw87559_routes[] = {
	{ "SPK PA", NULL, "IN" },
	{ "OUT", NULL, "SPK PA" },
};

static int aw87559_component_probe(struct snd_soc_component *component)
{
	struct aw87559 *aw = dev_get_drvdata(component->dev);

	snd_soc_component_set_drvdata(component, aw);
	return 0;
}

static const struct snd_soc_component_driver aw87559_component_driver = {
	.probe = aw87559_component_probe,
	.dapm_widgets = aw87559_widgets,
	.num_dapm_widgets = ARRAY_SIZE(aw87559_widgets),
	.dapm_routes = aw87559_routes,
	.num_dapm_routes = ARRAY_SIZE(aw87559_routes),
};

static int aw87559_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct aw87559 *aw;
	unsigned int chip_id;
	int ret;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;

	aw->dev = dev;
	aw->regmap = devm_regmap_init_i2c(client, &aw87559_regmap_config);
	if (IS_ERR(aw->regmap))
		return dev_err_probe(dev, PTR_ERR(aw->regmap),
				     "failed to allocate regmap\n");

	aw->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						 GPIOD_OUT_LOW);
	if (IS_ERR(aw->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(aw->reset_gpio),
				     "failed to get reset GPIO\n");

	i2c_set_clientdata(client, aw);

	aw87559_hw_power_on(aw);
	ret = regmap_read(aw->regmap, AW87559_REG_CHIP_ID, &chip_id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read chip ID\n");
	if (chip_id != AW87559_CHIP_ID)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected chip ID 0x%02x\n", chip_id);
	aw87559_soft_reset(aw);
	aw87559_hw_power_off(aw);

	ret = devm_snd_soc_register_component(dev, &aw87559_component_driver,
					      NULL, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register component\n");

	return 0;
}

static void aw87559_remove(struct i2c_client *client)
{
	struct aw87559 *aw = i2c_get_clientdata(client);

	aw87559_hw_power_off(aw);
}

static const struct of_device_id aw87559_of_match[] = {
	{ .compatible = "awinic,aw87559" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw87559_of_match);

static const struct i2c_device_id aw87559_id_table[] = {
	{ "aw87559" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw87559_id_table);

static struct i2c_driver aw87559_driver = {
	.driver = {
		.name = "aw87559",
		.of_match_table = aw87559_of_match,
	},
	.probe = aw87559_probe,
	.remove = aw87559_remove,
	.id_table = aw87559_id_table,
};
module_i2c_driver(aw87559_driver);

MODULE_DESCRIPTION("Awinic AW87559 speaker amplifier driver");
MODULE_LICENSE("GPL");
