// SPDX-License-Identifier: GPL-2.0-only
/*
 * Southchip SC8551 switched-capacitor battery charger driver.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

#include "sc8551_reg.h"

enum sc8551_role {
	SC8551_ROLE_STANDALONE = 0,
	SC8551_ROLE_SLAVE,
	SC8551_ROLE_MASTER,
};

static const int sc8551_role_standalone = SC8551_ROLE_STANDALONE;
static const int sc8551_role_slave = SC8551_ROLE_SLAVE;
static const int sc8551_role_master = SC8551_ROLE_MASTER;

enum sc8551_adc_channel {
	SC8551_ADC_IBUS,
	SC8551_ADC_VBUS,
	SC8551_ADC_VAC,
	SC8551_ADC_VOUT,
	SC8551_ADC_VBAT,
	SC8551_ADC_IBAT,
	SC8551_ADC_TBUS,
	SC8551_ADC_TBAT,
	SC8551_ADC_TDIE,
	SC8551_ADC_MAX,
};

static const u32 sc8551_adc_lsb[SC8551_ADC_MAX] = {
	[SC8551_ADC_IBUS] = SC8551_IBUS_ADC_LSB,
	[SC8551_ADC_VBUS] = SC8551_VBUS_ADC_LSB,
	[SC8551_ADC_VAC] = SC8551_VAC_ADC_LSB,
	[SC8551_ADC_VOUT] = SC8551_VOUT_ADC_LSB,
	[SC8551_ADC_VBAT] = SC8551_VBAT_ADC_LSB,
	[SC8551_ADC_IBAT] = SC8551_IBAT_ADC_LSB,
	[SC8551_ADC_TBUS] = SC8551_TSBUS_ADC_LSB,
	[SC8551_ADC_TBAT] = SC8551_TSBAT_ADC_LSB,
	[SC8551_ADC_TDIE] = SC8551_TDIE_ADC_LSB,
};

struct sc8551 {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct mutex lock;
	enum sc8551_role role;
	bool usb_present;
};

static const struct regmap_config sc8551_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x36,
};

static int sc8551_read_adc_raw(struct sc8551 *sc,
			       enum sc8551_adc_channel channel, s16 *raw)
{
	u8 buf[2];
	u8 reg = SC8551_REG_16 + channel * 2;
	int ret;

	ret = regmap_bulk_read(sc->regmap, reg, buf, sizeof(buf));
	if (ret)
		return ret;

	*raw = (buf[0] << 8) | buf[1];
	return 0;
}

static int sc8551_read_adc(struct sc8551 *sc,
			   enum sc8551_adc_channel channel, s64 divisor)
{
	s16 raw;
	int ret;

	mutex_lock(&sc->lock);
	ret = sc8551_read_adc_raw(sc, channel, &raw);
	mutex_unlock(&sc->lock);
	if (ret)
		return ret;

	return div_s64((s64)raw * sc8551_adc_lsb[channel], divisor);
}

static int sc8551_apply_linear(struct sc8551 *sc, const char *property,
			       u8 reg, u8 mask, u8 shift,
			       unsigned int base, unsigned int step)
{
	unsigned int value;
	unsigned int max = mask >> shift;
	int ret;

	ret = device_property_read_u32(sc->dev, property, &value);
	if (ret)
		return 0;

	if (value < base)
		value = base;
	value = min((value - base) / step, max);

	return regmap_update_bits(sc->regmap, reg, mask, value << shift);
}

static int sc8551_apply_raw(struct sc8551 *sc, const char *property,
			    u8 reg, u8 mask, u8 shift)
{
	unsigned int value;
	unsigned int max = mask >> shift;
	int ret;

	ret = device_property_read_u32(sc->dev, property, &value);
	if (ret)
		return 0;

	return regmap_update_bits(sc->regmap, reg, mask,
				  min(value, max) << shift);
}

static int sc8551_apply_disable(struct sc8551 *sc, const char *property,
				u8 reg, u8 mask, u8 shift)
{
	unsigned int value;

	value = device_property_read_bool(sc->dev, property) ? 1 : 0;

	return regmap_update_bits(sc->regmap, reg, mask, value << shift);
}

static int sc8551_apply_die_therm(struct sc8551 *sc)
{
	unsigned int value;
	int ret;

	ret = device_property_read_u32(sc->dev,
				       "southchip,die-therm-threshold-celsius", &value);
	if (ret)
		return 0;

	if (value < SC8551_TDIE_ALM_BASE)
		value = SC8551_TDIE_ALM_BASE;

	value = (value - SC8551_TDIE_ALM_BASE) * 10 / SC8551_TDIE_ALM_LSB;
	value = min(value, 0xffU);

	return regmap_update_bits(sc->regmap, SC8551_REG_2A,
				  SC8551_TDIE_ALM_MASK,
				  value << SC8551_TDIE_ALM_SHIFT);
}

static int sc8551_apply_ac_ovp(struct sc8551 *sc)
{
	unsigned int value;
	int ret;

	ret = device_property_read_u32(sc->dev,
				       "southchip,ac-ovp-threshold-microvolt", &value);
	if (ret)
		return 0;

	if (value == 6500000) {
		value = 0x07;
	} else {
		if (value < 11000000)
			value = 11000000;
		value = (value - 11000000) / 1000000;
		value = min(value, SC8551_AC_OVP_MASK);
	}

	return regmap_update_bits(sc->regmap, SC8551_REG_05,
				  SC8551_AC_OVP_MASK,
				  value << SC8551_AC_OVP_SHIFT);
}

static int sc8551_parse_config(struct sc8551 *sc)
{
	int ret;

	ret = sc8551_apply_disable(sc, "southchip,bat-ovp-disable",
				   SC8551_REG_00, SC8551_BAT_OVP_DIS_MASK,
				   SC8551_BAT_OVP_DIS_SHIFT);
	if (ret)
		return ret;

	ret = sc8551_apply_disable(sc, "southchip,bat-ovp-alarm-disable",
				   SC8551_REG_01,
				   SC8551_BAT_OVP_ALM_DIS_MASK,
				   SC8551_BAT_OVP_ALM_DIS_SHIFT);
	if (ret)
		return ret;

	ret = sc8551_apply_disable(sc, "southchip,bat-ocp-disable",
				   SC8551_REG_02, SC8551_BAT_OCP_DIS_MASK,
				   SC8551_BAT_OCP_DIS_SHIFT);
	if (ret)
		return ret;

	ret = sc8551_apply_disable(sc, "southchip,bat-ocp-alarm-disable",
				   SC8551_REG_03,
				   SC8551_BAT_OCP_ALM_DIS_MASK,
				   SC8551_BAT_OCP_ALM_DIS_SHIFT);
	if (ret)
		return ret;

	ret = sc8551_apply_disable(sc, "southchip,bat-ucp-alarm-disable",
				   SC8551_REG_04,
				   SC8551_BAT_UCP_ALM_DIS_MASK,
				   SC8551_BAT_UCP_ALM_DIS_SHIFT);
	if (ret)
		return ret;

	ret = sc8551_apply_disable(sc, "southchip,bus-ovp-alarm-disable",
				   SC8551_REG_07,
				   SC8551_BUS_OVP_ALM_DIS_MASK,
				   SC8551_BUS_OVP_ALM_DIS_SHIFT);
	if (ret)
		return ret;

	ret = sc8551_apply_disable(sc, "southchip,bus-ocp-disable",
				   SC8551_REG_08, SC8551_BUS_OCP_DIS_MASK,
				   SC8551_BUS_OCP_DIS_SHIFT);
	if (ret)
		return ret;

	ret = sc8551_apply_disable(sc, "southchip,bus-ocp-alarm-disable",
				   SC8551_REG_09,
				   SC8551_BUS_OCP_ALM_DIS_MASK,
				   SC8551_BUS_OCP_ALM_DIS_SHIFT);
	if (ret)
		return ret;

	ret = sc8551_apply_disable(sc, "southchip,bat-therm-disable",
				   SC8551_REG_0C, SC8551_TSBAT_DIS_MASK,
				   SC8551_TSBAT_DIS_SHIFT);
	if (ret)
		return ret;

	ret = sc8551_apply_disable(sc, "southchip,bus-therm-disable",
				   SC8551_REG_0C, SC8551_TSBUS_DIS_MASK,
				   SC8551_TSBUS_DIS_SHIFT);
	if (ret)
		return ret;

	ret = sc8551_apply_linear(sc, "southchip,bat-ovp-threshold-microvolt",
				  SC8551_REG_00, SC8551_BAT_OVP_MASK,
				  SC8551_BAT_OVP_SHIFT,
				  SC8551_BAT_OVP_BASE * 1000,
				  SC8551_BAT_OVP_LSB * 1000);
	if (ret)
		return ret;

	ret = sc8551_apply_linear(sc, "southchip,bat-ovp-alarm-threshold-microvolt",
				  SC8551_REG_01, SC8551_BAT_OVP_ALM_MASK,
				  SC8551_BAT_OVP_ALM_SHIFT,
				  SC8551_BAT_OVP_ALM_BASE * 1000,
				  SC8551_BAT_OVP_ALM_LSB * 1000);
	if (ret)
		return ret;

	ret = sc8551_apply_linear(sc, "southchip,bat-ocp-threshold-microamp",
				  SC8551_REG_02, SC8551_BAT_OCP_MASK,
				  SC8551_BAT_OCP_SHIFT,
				  SC8551_BAT_OCP_BASE * 1000,
				  SC8551_BAT_OCP_LSB * 1000);
	if (ret)
		return ret;

	ret = sc8551_apply_linear(sc, "southchip,bat-ocp-alarm-threshold-microamp",
				  SC8551_REG_03, SC8551_BAT_OCP_ALM_MASK,
				  SC8551_BAT_OCP_ALM_SHIFT,
				  SC8551_BAT_OCP_ALM_BASE * 1000,
				  SC8551_BAT_OCP_ALM_LSB * 1000);
	if (ret)
		return ret;

	ret = sc8551_apply_linear(sc, "southchip,bat-ucp-alarm-threshold-microamp",
				  SC8551_REG_04, SC8551_BAT_UCP_ALM_MASK,
				  SC8551_BAT_UCP_ALM_SHIFT,
				  SC8551_BAT_UCP_ALM_BASE * 1000,
				  SC8551_BAT_UCP_ALM_LSB * 1000);
	if (ret)
		return ret;

	ret = sc8551_apply_linear(sc, "southchip,bus-ovp-threshold-microvolt",
				  SC8551_REG_06, SC8551_BUS_OVP_MASK,
				  SC8551_BUS_OVP_SHIFT,
				  SC8551_BUS_OVP_BASE * 1000,
				  SC8551_BUS_OVP_LSB * 1000);
	if (ret)
		return ret;

	ret = sc8551_apply_linear(sc, "southchip,bus-ovp-alarm-threshold-microvolt",
				  SC8551_REG_07, SC8551_BUS_OVP_ALM_MASK,
				  SC8551_BUS_OVP_ALM_SHIFT,
				  SC8551_BUS_OVP_ALM_BASE * 1000,
				  SC8551_BUS_OVP_ALM_LSB * 1000);
	if (ret)
		return ret;

	ret = sc8551_apply_linear(sc, "southchip,bus-ocp-threshold-microamp",
				  SC8551_REG_08, SC8551_BUS_OCP_MASK,
				  SC8551_BUS_OCP_SHIFT,
				  SC8551_BUS_OCP_BASE * 1000,
				  SC8551_BUS_OCP_LSB * 1000);
	if (ret)
		return ret;

	ret = sc8551_apply_linear(sc, "southchip,bus-ocp-alarm-threshold-microamp",
				  SC8551_REG_09, SC8551_BUS_OCP_ALM_MASK,
				  SC8551_BUS_OCP_ALM_SHIFT,
				  SC8551_BUS_OCP_ALM_BASE * 1000,
				  SC8551_BUS_OCP_ALM_LSB * 1000);
	if (ret)
		return ret;

	ret = sc8551_apply_raw(sc, "southchip,bat-therm-threshold",
			       SC8551_REG_29, 0xff, 0);
	if (ret)
		return ret;

	ret = sc8551_apply_raw(sc, "southchip,bus-therm-threshold",
			       SC8551_REG_28, 0xff, 0);
	if (ret)
		return ret;

	ret = sc8551_apply_die_therm(sc);
	if (ret)
		return ret;

	return sc8551_apply_ac_ovp(sc);
}

static int sc8551_init_hardware(struct sc8551 *sc)
{
	unsigned int sense_mohm = 5000;
	u8 val;
	int ret;

	/* Soft reset and disable the watchdog. */
	ret = regmap_update_bits(sc->regmap, SC8551_REG_0B,
				 SC8551_REG_RST_MASK,
				 SC8551_REG_RST_ENABLE <<
				 SC8551_REG_RST_SHIFT);
	if (ret)
		return ret;
	usleep_range(10000, 11000);
	ret = regmap_update_bits(sc->regmap, SC8551_REG_0B,
				 SC8551_WATCHDOG_DIS_MASK,
				 SC8551_WATCHDOG_DISABLE <<
				 SC8551_WATCHDOG_DIS_SHIFT);
	if (ret)
		return ret;

	/* Soft-start timeout 100 ms. */
	ret = regmap_update_bits(sc->regmap, SC8551_REG_2B,
				 SC8551_SS_TIMEOUT_SET_MASK,
				 SC8551_SS_TIMEOUT_100MS <<
				 SC8551_SS_TIMEOUT_SET_SHIFT);
	if (ret)
		return ret;

	device_property_read_u32(sc->dev, "shunt-resistor-micro-ohms",
				 &sense_mohm);
	if (sense_mohm == 2000)
		val = SC8551_SET_IBAT_SNS_RES_2MHM;
	else if (sense_mohm == 5000)
		val = SC8551_SET_IBAT_SNS_RES_5MHM;
	else
		return dev_err_probe(sc->dev, -EINVAL,
				     "unsupported sense resistor %u micro-ohm\n",
				     sense_mohm);
	ret = regmap_update_bits(sc->regmap, SC8551_REG_2B,
				 SC8551_SET_IBAT_SNS_RES_MASK,
				 val << SC8551_SET_IBAT_SNS_RES_SHIFT);
	if (ret)
		return ret;

	ret = sc8551_parse_config(sc);
	if (ret)
		return ret;

	/* ADC: continuous conversion, all channels enabled. */
	ret = regmap_write(sc->regmap, SC8551_REG_14,
			   SC8551_ADC_ENABLE << SC8551_ADC_EN_SHIFT);
	if (ret)
		return ret;
	ret = regmap_write(sc->regmap, SC8551_REG_15, 0x00);
	if (ret)
		return ret;
	ret = regmap_write(sc->regmap, SC8551_REG_34, 0x01);
	if (ret)
		return ret;

	/* Enable ADC-done and battery-OVP-alarm interrupts. */
	ret = regmap_update_bits(sc->regmap, SC8551_REG_0F,
				 SC8551_ADC_DONE_MASK_MASK |
				 SC8551_BAT_OVP_ALM_MASK_MASK,
				 SC8551_ADC_DONE_MASK_MASK |
				 SC8551_BAT_OVP_ALM_MASK_MASK);
	if (ret)
		return ret;

	/* Regulation thresholds and VDROP behaviour. */
	ret = regmap_update_bits(sc->regmap, SC8551_REG_2C,
				 SC8551_IBAT_REG_MASK,
				 SC8551_IBAT_REG_300MA <<
				 SC8551_IBAT_REG_SHIFT);
	if (ret)
		return ret;
	ret = regmap_update_bits(sc->regmap, SC8551_REG_2C,
				 SC8551_VBAT_REG_MASK,
				 SC8551_VBAT_REG_100MV <<
				 SC8551_VBAT_REG_SHIFT);
	if (ret)
		return ret;
	ret = regmap_update_bits(sc->regmap, SC8551_REG_05,
				 SC8551_VDROP_THRESHOLD_SET_MASK |
				 SC8551_VDROP_DEGLITCH_SET_MASK,
				 (SC8551_VDROP_THRESHOLD_400MV <<
				  SC8551_VDROP_THRESHOLD_SET_SHIFT) |
				 (SC8551_VDROP_DEGLITCH_5MS <<
				  SC8551_VDROP_DEGLITCH_SET_SHIFT));
	if (ret)
		return ret;
	ret = regmap_update_bits(sc->regmap, SC8551_REG_2B,
				 SC8551_EN_REGULATION_MASK,
				 SC8551_EN_REGULATION_DISABLE <<
				 SC8551_EN_REGULATION_SHIFT);
	if (ret)
		return ret;

	ret = regmap_write(sc->regmap, SC8551_REG_2E, 0x08);
	if (ret)
		return ret;
	ret = regmap_write(sc->regmap, SC8551_REG_34, 0x01);
	if (ret)
		return ret;

	if (sc->role == SC8551_ROLE_SLAVE) {
		ret = regmap_update_bits(sc->regmap, SC8551_REG_35,
					 SC8551_VBUS_RANGE_DIS_MASK,
					 SC8551_VBUS_RANGE_DISABLE <<
					 SC8551_VBUS_RANGE_DIS_SHIFT);
		if (ret)
			return ret;
	}

	return 0;
}

static int sc8551_detect(struct sc8551 *sc)
{
	unsigned int val;
	int ret;

	ret = regmap_read(sc->regmap, SC8551_REG_13, &val);
	if (ret)
		return ret;

	if ((val & SC8551_DEV_ID_MASK) != SC8551_DEVICE_ID &&
	    val != SC8551A_DEVICE_ID)
		dev_warn(sc->dev, "unexpected device id 0x%02x\n", val);

	return 0;
}

static irqreturn_t sc8551_irq_handler(int irq, void *data)
{
	struct sc8551 *sc = data;
	unsigned int status, flags, fault_status, fault_flags;
	int ret;

	ret = regmap_read(sc->regmap, SC8551_REG_0D, &status);
	if (!ret)
		sc->usb_present = !!(status &
				     SC8551_ADAPTER_INSERT_STAT_MASK);

	/* Reading the flag registers clears the latched interrupts. */
	regmap_read(sc->regmap, SC8551_REG_0E, &flags);
	regmap_read(sc->regmap, SC8551_REG_10, &fault_status);
	regmap_read(sc->regmap, SC8551_REG_11, &fault_flags);
	if (fault_flags)
		dev_dbg(sc->dev, "fault flags 0x%02x\n", fault_flags);

	power_supply_changed(sc->psy);
	return IRQ_HANDLED;
}

static enum power_supply_property sc8551_properties[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
};

static int sc8551_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct sc8551 *sc = power_supply_get_drvdata(psy);
	unsigned int reg;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = sc->usb_present;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		ret = regmap_read(sc->regmap, SC8551_REG_0C, &reg);
		if (ret)
			return ret;
		val->intval = (reg & SC8551_CHG_EN_MASK) ?
			POWER_SUPPLY_STATUS_CHARGING :
			POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = sc8551_read_adc(sc, SC8551_ADC_VBAT, 10000);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = sc8551_read_adc(sc, SC8551_ADC_IBAT, 10000);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = sc8551_read_adc(sc, SC8551_ADC_TBAT, 1000000);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int sc8551_probe(struct i2c_client *client)
{
	struct power_supply_desc psy_desc = {
		.type = POWER_SUPPLY_TYPE_MAINS,
		.properties = sc8551_properties,
		.num_properties = ARRAY_SIZE(sc8551_properties),
		.get_property = sc8551_get_property,
	};
	struct power_supply_config psy_cfg = {};
	struct device *dev = &client->dev;
	const int *role;
	struct sc8551 *sc;
	unsigned int status;
	int ret;

	sc = devm_kzalloc(dev, sizeof(*sc), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;

	sc->dev = dev;
	sc->regmap = devm_regmap_init_i2c(client, &sc8551_regmap_config);
	if (IS_ERR(sc->regmap))
		return dev_err_probe(dev, PTR_ERR(sc->regmap),
				     "failed to allocate regmap\n");
	mutex_init(&sc->lock);

	role = device_get_match_data(dev);
	sc->role = role ? *role : SC8551_ROLE_STANDALONE;

	ret = sc8551_detect(sc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to detect device\n");

	i2c_set_clientdata(client, sc);

	ret = sc8551_init_hardware(sc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialise device\n");

	if (!regmap_read(sc->regmap, SC8551_REG_0D, &status))
		sc->usb_present = !!(status & SC8551_ADAPTER_INSERT_STAT_MASK);

	psy_cfg.drv_data = sc;
	psy_cfg.fwnode = dev_fwnode(dev);
	psy_desc.name = "sc8551";
	switch (sc->role) {
	case SC8551_ROLE_MASTER:
		psy_desc.name = "sc8551-master";
		break;
	case SC8551_ROLE_SLAVE:
		psy_desc.name = "sc8551-slave";
		break;
	default:
		break;
	}

	sc->psy = devm_power_supply_register(dev, &psy_desc, &psy_cfg);
	if (IS_ERR(sc->psy))
		return dev_err_probe(dev, PTR_ERR(sc->psy),
				     "failed to register power supply\n");

	if (client->irq) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						sc8551_irq_handler,
						IRQF_ONESHOT,
						"sc8551 charger", sc);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request IRQ\n");
	}

	return 0;
}

static const struct of_device_id sc8551_match_table[] = {
	{ .compatible = "southchip,sc8551",
	  .data = &sc8551_role_standalone },
	{ .compatible = "southchip,sc8551-master",
	  .data = &sc8551_role_master },
	{ .compatible = "southchip,sc8551-slave",
	  .data = &sc8551_role_slave },
	{ }
};
MODULE_DEVICE_TABLE(of, sc8551_match_table);

static const struct i2c_device_id sc8551_id_table[] = {
	{ "sc8551", SC8551_ROLE_STANDALONE },
	{ "sc8551-master", SC8551_ROLE_MASTER },
	{ "sc8551-slave", SC8551_ROLE_SLAVE },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sc8551_id_table);

static struct i2c_driver sc8551_driver = {
	.driver = {
		.name = "sc8551-charger",
		.of_match_table = sc8551_match_table,
	},
	.probe = sc8551_probe,
	.id_table = sc8551_id_table,
};
module_i2c_driver(sc8551_driver);

MODULE_DESCRIPTION("Southchip SC8551 charger driver");
MODULE_LICENSE("GPL");
