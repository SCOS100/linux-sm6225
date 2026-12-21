// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5602 battery fuel gauge driver.
 */

#define pr_fmt(fmt) "sm5602: " fmt

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "sm5602_fg.h"

#define SM5602_REG_DEVICE_ID		0x00
#define SM5602_REG_CNTL			0x01
#define SM5602_REG_INT_MASK		0x03
#define SM5602_REG_STATUS		0x04
#define SM5602_REG_SOC			0x05
#define SM5602_REG_OCV			0x06
#define SM5602_REG_VOLTAGE		0x07
#define SM5602_REG_CURRENT		0x08
#define SM5602_REG_TEMP_IN		0x09
#define SM5602_REG_TEMP_EX		0x0a
#define SM5602_REG_V_L_ALARM		0x0c
#define SM5602_REG_V_H_ALARM		0x0d
#define SM5602_REG_T_IN_H_ALARM		0x0f
#define SM5602_REG_SOC_L_ALARM		0x10
#define SM5602_REG_FG_OP_STATUS		0x11
#define SM5602_REG_TOPOFF_SOC		0x12
#define SM5602_REG_PARAM_CTRL		0x13
#define SM5602_REG_VIT_PERIOD		0x1a
#define SM5602_REG_CURRENT_RATE		0x1b
#define SM5602_REG_BAT_CAP		0x62
#define SM5602_REG_CURRENT_OFFSET	0x73
#define SM5602_REG_CURRENT_SLOPE	0x74
#define SM5602_REG_MISC			0x90
#define SM5602_REG_RESET		0x91
#define SM5602_REG_RSNS_SEL		0x95

#define SM5602_STATUS_BATT_PRESENT	BIT(15)
#define SM5602_STATUS_HIGH_TEMP		BIT(3)
#define SM5602_STATUS_LOW_TEMP		BIT(2)
#define SM5602_STATUS_TOPOFF		BIT(7)
#define SM5602_STATUS_LOW_SOC2		BIT(6)
#define SM5602_STATUS_LOW_SOC1		BIT(5)
#define SM5602_OP_STATUS_CHG_DISCHG	BIT(15)

#define SM5602_TABLE_MAX		3
#define SM5602_TABLE_LEN		24
#define SM5602_ADD_TABLE_LEN		8
#define SM5602_TEMP_TABLE_LEN		101
#define SM5602_SOFT_RESET		0xa6

enum sm5602_temp_type {
	SM5602_TEMP_IN = 0,
	SM5602_TEMP_EX,
};

struct sm5602 {
	struct device *dev;
	struct i2c_client *client;
	struct mutex lock;
	struct power_supply *psy;
	struct power_supply_desc psy_desc;

	/* Configuration from DT */
	bool en_temp_ex;
	bool en_temp_in;
	bool en_batt_det;
	int aging_ctrl;
	int cycle_cfg;
	int rsns;
	int fg_irq_set;
	int low_soc1;
	int low_soc2;
	int v_l_alarm;
	int v_h_alarm;
	int battery_table_num;
	u32 common_param_version;
	u32 battery_param_version;
	int t_l_alarm_in;
	int t_h_alarm_in;
	u32 t_l_alarm_ex;
	u32 t_h_alarm_ex;
	int misc;

	/* Battery model parameters */
	int battery_id;
	u32 battery_table[SM5602_TABLE_MAX][SM5602_TABLE_LEN];
	int battery_temp_table[SM5602_TEMP_TABLE_LEN];
	int alpha;
	int beta;
	int rs;
	int rs_value[4];
	int vit_period;
	int mix_value;
	int volt_cal;
	int curr_offset;
	int curr_slope;
	int cap;
	int min_cap;
	int batt_v_max;
	int batt_max_voltage_uv;
	int topoff_soc;
	int top_off;
	int temp_std;
	int fcm_offset;
	u32 design_charge_ua;
	int n_tem_poff;
	int n_tem_poff_offset;
	int en_high_fg_temp_offset;
	int high_fg_temp_offset_denom;
	int high_fg_temp_offset_fact;
	int en_low_fg_temp_offset;
	int low_fg_temp_offset_denom;
	int low_fg_temp_offset_fact;
	int en_high_fg_temp_cal;
	int high_fg_temp_p_cal_denom;
	int high_fg_temp_p_cal_fact;
	int high_fg_temp_n_cal_denom;
	int high_fg_temp_n_cal_fact;
	int en_low_fg_temp_cal;
	int low_fg_temp_p_cal_denom;
	int low_fg_temp_p_cal_fact;
	int low_fg_temp_n_cal_denom;
	int low_fg_temp_n_cal_fact;
	int en_high_temp_cal;
	int high_temp_p_cal_denom;
	int high_temp_p_cal_fact;
	int high_temp_n_cal_denom;
	int high_temp_n_cal_fact;
	int en_low_temp_cal;
	int low_temp_p_cal_denom;
	int low_temp_p_cal_fact;
	int low_temp_n_cal_denom;
	int low_temp_n_cal_fact;

	/* Runtime state */
	bool present;
	bool full;
	bool over_temp;
	bool under_temp;
	bool soc_low;
	bool soc_critical;
	bool charging;
	int soc_raw;		/* 0.1% units */
	int soc;		/* percent */
	int voltage_mv;
	int current_ma;
	int temp_c;
	int ocv_mv;
	int fcc_ma;
	int rmc_ma;
	int cycle_count;
	int batt_health;
	int capacity_level;
	struct delayed_work monitor_work;
};

static int sm5602_read_word(struct sm5602 *sm, u8 reg, u16 *val)
{
	int ret;

	ret = i2c_smbus_read_word_data(sm->client, reg);
	if (ret < 0)
		return ret;

	*val = (u16)ret;
	return 0;
}

static int sm5602_write_word(struct sm5602 *sm, u8 reg, u16 val)
{
	int ret;

	ret = i2c_smbus_write_word_data(sm->client, reg, val);
	if (ret < 0)
		return ret;

	return 0;
}

static int sm5602_update_bits(struct sm5602 *sm, u8 reg, u16 mask, u16 val)
{
	u16 tmp;
	int ret;

	ret = sm5602_read_word(sm, reg, &tmp);
	if (ret)
		return ret;

	tmp &= ~mask;
	tmp |= val & mask;
	return sm5602_write_word(sm, reg, tmp);
}

static int sm5602_read_status(struct sm5602 *sm)
{
	u16 status, op_status;
	int ret;

	ret = sm5602_read_word(sm, SM5602_REG_STATUS, &status);
	if (ret)
		return ret;
	ret = sm5602_read_word(sm, SM5602_REG_FG_OP_STATUS, &op_status);
	if (ret)
		return ret;

	sm->present = !!(status & SM5602_STATUS_BATT_PRESENT);
	sm->over_temp = !!(status & SM5602_STATUS_HIGH_TEMP);
	sm->under_temp = !!(status & SM5602_STATUS_LOW_TEMP);
	sm->full = !!(status & SM5602_STATUS_TOPOFF);
	sm->soc_low = !!(status & SM5602_STATUS_LOW_SOC1);
	sm->soc_critical = !!(status & SM5602_STATUS_LOW_SOC2);
	sm->charging = !(op_status & SM5602_OP_STATUS_CHG_DISCHG);

	return 0;
}

static int sm5602_read_soc(struct sm5602 *sm, int *soc)
{
	u16 data;
	int ret;

	ret = sm5602_read_word(sm, SM5602_REG_SOC, &data);
	if (ret)
		return ret;

	*soc = ((data & 0x7f00) >> 8) * 10 +
	       (((data & 0x00ff) * 10) / 256);
	if (data & 0x8000)
		*soc = -*soc;

	return 0;
}

static int sm5602_read_ocv(struct sm5602 *sm, int *ocv)
{
	u16 data;
	int ret;

	ret = sm5602_read_word(sm, SM5602_REG_OCV, &data);
	if (ret)
		return ret;

	*ocv = (((data & 0x0fff) * 1000) / 2048) +
	       (((data & 0xf000) >> 11) * 1000);
	return 0;
}

static int sm5602_read_voltage(struct sm5602 *sm, int *mV)
{
	u16 data;
	int ret;

	ret = sm5602_read_word(sm, SM5602_REG_VOLTAGE, &data);
	if (ret)
		return ret;

	*mV = (1800 * (data & 0x7fff)) / 19622;
	if (data & 0x8000)
		*mV = -*mV;
	*mV += 2700;

	return 0;
}

static int sm5602_read_current(struct sm5602 *sm, int *mA)
{
	u16 data;
	int rsns, mult, ret;

	ret = sm5602_read_word(sm, SM5602_REG_CURRENT, &data);
	if (ret)
		return ret;

	if (sm->rsns == 0)
		rsns = 5;
	else
		rsns = sm->rsns * 10;
	mult = (rsns == 10) ? 1 : 2;
	*mA = div_s64((s64)(data & 0x7fff) * 1000, 4088) * mult;
	if (data & 0x8000)
		*mA = -*mA;

	return 0;
}

static int sm5602_read_fcc(struct sm5602 *sm, int *fcc)
{
	u16 data;
	int ret;

	ret = sm5602_read_word(sm, SM5602_REG_BAT_CAP, &data);
	if (ret)
		return ret;

	*fcc = div_s64((s64)(data & 0x7fff) * 1000, 2048);
	return 0;
}

static int sm5602_read_rmc(struct sm5602 *sm, int *rmc)
{
	u16 data;
	int ret;

	ret = sm5602_read_word(sm, FG_REG_RMC, &data);
	if (ret)
		return ret;

	*rmc = div_s64((s64)(data & 0x7fff) * 1000, 2048);
	return 0;
}

static int sm5602_read_cycle(struct sm5602 *sm, int *cycle)
{
	u16 data;
	int ret;

	ret = sm5602_read_word(sm, FG_REG_SOC_CYCLE, &data);
	if (ret)
		return ret;

	*cycle = data & 0x01ff;
	return 0;
}

static int sm5602_temp_to_degree(struct sm5602 *sm, u16 uval)
{
	s16 val;
	int i, temp;

	if (uval >= 0x8001 && uval <= 0x823b)
		uval = 0;
	val = uval;

	if (val >= sm->battery_temp_table[0])
		temp = -20;
	else if (val <= sm->battery_temp_table[SM5602_TEMP_TABLE_LEN - 1])
		temp = 80;
	else {
		temp = -20;
		for (i = 0; i < SM5602_TEMP_TABLE_LEN; i++) {
			if (val >= sm->battery_temp_table[i]) {
				temp = -20 + i;
				if (temp >= 1 && val != sm->battery_temp_table[i])
					temp--;
				break;
			}
		}
	}
	return temp;
}

static int sm5602_read_temp(struct sm5602 *sm, enum sm5602_temp_type type,
			    int *temp)
{
	u16 data;
	int ret;

	if (type == SM5602_TEMP_IN) {
		ret = sm5602_read_word(sm, SM5602_REG_TEMP_IN, &data);
		if (ret)
			return ret;
		*temp = data & 0xff;
		if (data & 0x8000)
			*temp = -*temp;
		return 0;
	}

	ret = sm5602_read_word(sm, SM5602_REG_TEMP_EX, &data);
	if (ret)
		return ret;
	*temp = sm5602_temp_to_degree(sm, data);
	return 0;
}

static int sm5602_calibrate_current(struct sm5602 *sm)
{
	int temp_gap = sm->temp_c - sm->temp_std;
	int offset = sm->curr_offset;
	int n_slope, p_slope, delta_p, delta_n;
	int p_temp, n_temp, value;
	int ret;

	if (sm->en_high_fg_temp_offset && temp_gap > 0) {
		if (offset & 0x80)
			offset = -(offset & 0x7f);
		offset += (temp_gap / sm->high_fg_temp_offset_denom) *
			  sm->high_fg_temp_offset_fact;
		if (offset < 0) {
			offset = -offset;
			offset |= 0x80;
		}
	} else if (sm->en_low_fg_temp_offset && temp_gap < 0) {
		if (offset & 0x80)
			offset = -(offset & 0x7f);
		offset += ((-temp_gap) / sm->low_fg_temp_offset_denom) *
			  sm->low_fg_temp_offset_fact;
		if (offset < 0) {
			offset = -offset;
			offset |= 0x80;
		}
	}
	value = offset | (offset << 8);
	ret = sm5602_write_word(sm, SM5602_REG_CURRENT_OFFSET, value);
	if (ret)
		return ret;

	n_slope = (sm->curr_slope >> 8) & 0xff;
	p_slope = sm->curr_slope & 0xff;
	delta_p = delta_n = 0;

	if (sm->en_high_fg_temp_cal && temp_gap > 0) {
		delta_p = (temp_gap / sm->high_fg_temp_p_cal_denom) *
			  sm->high_fg_temp_p_cal_fact;
		delta_n = (temp_gap / sm->high_fg_temp_n_cal_denom) *
			  sm->high_fg_temp_n_cal_fact;
	} else if (sm->en_low_fg_temp_cal && temp_gap < 0) {
		delta_p = ((-temp_gap) / sm->low_fg_temp_p_cal_denom) *
			  sm->low_fg_temp_p_cal_fact;
		delta_n = ((-temp_gap) / sm->low_fg_temp_n_cal_denom) *
			  sm->low_fg_temp_n_cal_fact;
	}
	p_slope += delta_p;
	n_slope += delta_n;

	p_temp = n_temp = 0;
	if (sm->en_high_temp_cal && temp_gap > 0) {
		p_temp = (temp_gap / sm->high_temp_p_cal_denom) *
			 sm->high_temp_p_cal_fact;
		n_temp = (temp_gap / sm->high_temp_n_cal_denom) *
			 sm->high_temp_n_cal_fact;
	} else if (sm->en_low_temp_cal && temp_gap < 0) {
		p_temp = ((-temp_gap) / sm->low_temp_p_cal_denom) *
			 sm->low_temp_p_cal_fact;
		n_temp = ((-temp_gap) / sm->low_temp_n_cal_denom) *
			 sm->low_temp_n_cal_fact;
	}
	p_slope += p_temp;
	n_slope += n_temp;
	value = (n_slope << 8) | p_slope;
	return sm5602_write_word(sm, SM5602_REG_CURRENT_SLOPE, value);
}

static int sm5602_refresh(struct sm5602 *sm)
{
	int soc_raw, voltage, cur_ma, temp, ocv, fcc, rmc, cycle;
	int ret;

	mutex_lock(&sm->lock);
	ret = sm5602_read_status(sm);
	if (ret)
		goto out;

	if (!sm->present) {
		sm->soc = 0;
		sm->voltage_mv = 0;
		sm->current_ma = 0;
		sm->temp_c = 0;
		goto out;
	}

	ret = sm5602_read_soc(sm, &soc_raw);
	if (ret)
		goto out;
	sm->soc_raw = soc_raw;
	sm->soc = clamp(soc_raw / 10, 0, 100);

	ret = sm5602_read_ocv(sm, &ocv);
	if (ret)
		goto out;
	sm->ocv_mv = ocv;

	ret = sm5602_read_voltage(sm, &voltage);
	if (ret)
		goto out;
	sm->voltage_mv = voltage;

	ret = sm5602_read_current(sm, &cur_ma);
	if (ret)
		goto out;
	sm->current_ma = cur_ma;

	ret = sm5602_read_cycle(sm, &cycle);
	if (ret)
		goto out;
	sm->cycle_count = cycle;

	ret = sm5602_read_fcc(sm, &fcc);
	if (ret)
		goto out;
	sm->fcc_ma = fcc;

	ret = sm5602_read_rmc(sm, &rmc);
	if (ret)
		goto out;
	sm->rmc_ma = rmc;

	if (sm->en_temp_in)
		ret = sm5602_read_temp(sm, SM5602_TEMP_IN, &temp);
	else if (sm->en_temp_ex)
		ret = sm5602_read_temp(sm, SM5602_TEMP_EX, &temp);
	else {
		temp = 0;
		ret = 0;
	}
	if (ret)
		goto out;
	sm->temp_c = temp;

	sm5602_calibrate_current(sm);

out:
	mutex_unlock(&sm->lock);
	return ret;
}

static int sm5602_get_status(struct sm5602 *sm)
{
	if (!sm->present)
		return POWER_SUPPLY_STATUS_UNKNOWN;
	if (sm->full && sm->soc > 95)
		return POWER_SUPPLY_STATUS_FULL;
	if (sm->current_ma > 0)
		return POWER_SUPPLY_STATUS_CHARGING;
	if (sm->current_ma < 0)
		return POWER_SUPPLY_STATUS_DISCHARGING;
	return POWER_SUPPLY_STATUS_NOT_CHARGING;
}

static int sm5602_get_capacity_level(struct sm5602 *sm)
{
	if (!sm->present)
		return POWER_SUPPLY_CAPACITY_LEVEL_UNKNOWN;
	if (sm->full)
		return POWER_SUPPLY_CAPACITY_LEVEL_FULL;
	if (sm->soc_low)
		return POWER_SUPPLY_CAPACITY_LEVEL_LOW;
	if (sm->soc_critical)
		return POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
	return POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
}

static int sm5602_get_health(struct sm5602 *sm)
{
	if (!sm->present)
		return POWER_SUPPLY_HEALTH_UNKNOWN;
	if (sm->over_temp)
		return POWER_SUPPLY_HEALTH_OVERHEAT;
	if (sm->under_temp)
		return POWER_SUPPLY_HEALTH_COLD;
	return POWER_SUPPLY_HEALTH_GOOD;
}

static int sm5602_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct sm5602 *sm = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = sm5602_get_status(sm);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = sm->present;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = sm->voltage_mv * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = sm->current_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = sm->soc;
		break;
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		val->intval = sm5602_get_capacity_level(sm);
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = sm->temp_c * 10;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = sm->fcc_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = sm->design_charge_ua;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = sm5602_get_health(sm);
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LIPO;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "SM5602";
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = sm->cycle_count;
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = sm->rmc_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_STATE_OF_HEALTH:
		val->intval = 100;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static enum power_supply_property sm5602_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
};

static void sm5602_monitor_work(struct work_struct *work)
{
	struct sm5602 *sm = container_of(work, struct sm5602,
					 monitor_work.work);
	int old_soc = sm->soc;
	int old_status = sm5602_get_status(sm);

	if (!sm5602_refresh(sm)) {
		if (old_soc != sm->soc ||
		    old_status != sm5602_get_status(sm))
			power_supply_changed(sm->psy);
	}

	schedule_delayed_work(&sm->monitor_work,
			      msecs_to_jiffies(sm->charging ? 5000 : 10000));
}

static int sm5602_read_prop_array(struct device_node *np, int id,
				  const char *name, u32 *values,
				  size_t count)
{
	char prop[96];

	snprintf(prop, sizeof(prop), "siliconmitus,battery%d-%s", id, name);
	return of_property_read_u32_array(np, prop, values, count);
}

static int sm5602_read_prop_u32(struct device_node *np, int id,
				const char *name, u32 *value)
{
	char prop[96];

	snprintf(prop, sizeof(prop), "siliconmitus,battery%d-%s", id, name);
	return of_property_read_u32(np, prop, value);
}

static int sm5602_parse_battery_params(struct sm5602 *sm)
{
	struct device_node *np, *battery_np;
	u32 table[SM5602_TABLE_LEN];
	u32 vals[SM5602_TEMP_TABLE_LEN];
	u32 v;
	int i, j, ret;

	np = of_get_child_by_name(sm->dev->of_node, "battery-params");
	if (!np)
		return dev_err_probe(sm->dev, -EINVAL,
				     "missing battery-params node\n");

	sm->battery_id = 0;
	of_property_read_u32(np, "siliconmitus,battery-id", &sm->battery_id);
	if (sm->battery_id < 0 || sm->battery_id >= SM5602_TABLE_MAX) {
		ret = -EINVAL;
		goto out;
	}

	ret = sm5602_read_prop_u32(np, sm->battery_id, "alpha", &v);
	if (ret)
		goto out;
	sm->alpha = v;
	ret = sm5602_read_prop_u32(np, sm->battery_id, "beta", &v);
	if (ret)
		goto out;
	sm->beta = v;
	ret = sm5602_read_prop_u32(np, sm->battery_id, "rs", &v);
	if (ret)
		goto out;
	sm->rs = v;

	ret = sm5602_read_prop_array(np, sm->battery_id, "rs-value",
				     vals, 4);
	if (ret)
		goto out;
	for (i = 0; i < 4; i++)
		sm->rs_value[i] = vals[i];

	ret = sm5602_read_prop_u32(np, sm->battery_id, "vit-period", &v);
	if (ret)
		goto out;
	sm->vit_period = v;

	ret = sm5602_read_prop_array(np, sm->battery_id, "battery-type",
				     vals, 3);
	if (ret)
		goto out;
	sm->batt_v_max = vals[0];
	sm->min_cap = vals[1];
	sm->cap = vals[2];

	ret = sm5602_read_prop_array(np, sm->battery_id, "tem-poff",
				     vals, 2);
	if (ret)
		goto out;
	sm->n_tem_poff = vals[0];
	sm->n_tem_poff_offset = vals[1];

	ret = sm5602_read_prop_u32(np, sm->battery_id, "max-voltage-uv", &v);
	if (!ret)
		sm->batt_max_voltage_uv = v;

	ret = sm5602_read_prop_array(np, sm->battery_id, "topoff-soc",
				     vals, 2);
	if (ret)
		goto out;
	sm->topoff_soc = vals[0];
	sm->top_off = vals[1];

	ret = sm5602_read_prop_u32(np, sm->battery_id, "mix-value", &v);
	if (ret)
		goto out;
	sm->mix_value = v;

	ret = sm5602_read_prop_u32(np, sm->battery_id, "volt-cal", &v);
	if (ret)
		goto out;
	sm->volt_cal = v;

	ret = sm5602_read_prop_u32(np, sm->battery_id, "curr-offset", &v);
	if (ret)
		goto out;
	sm->curr_offset = v;

	ret = sm5602_read_prop_u32(np, sm->battery_id, "curr-slope", &v);
	if (ret)
		goto out;
	sm->curr_slope = v;

	ret = sm5602_read_prop_u32(np, sm->battery_id, "temp-std", &v);
	if (ret)
		goto out;
	sm->temp_std = v;

	ret = sm5602_read_prop_array(np, sm->battery_id, "temp-offset",
				     vals, 6);
	if (ret)
		goto out;
	sm->en_high_fg_temp_offset = vals[0];
	sm->high_fg_temp_offset_denom = vals[1];
	sm->high_fg_temp_offset_fact = vals[2];
	sm->en_low_fg_temp_offset = vals[3];
	sm->low_fg_temp_offset_denom = vals[4];
	sm->low_fg_temp_offset_fact = vals[5];

	ret = sm5602_read_prop_array(np, sm->battery_id, "temp-cal",
				     vals, 10);
	if (ret)
		goto out;
	sm->en_high_fg_temp_cal = vals[0];
	sm->high_fg_temp_p_cal_denom = vals[1];
	sm->high_fg_temp_p_cal_fact = vals[2];
	sm->high_fg_temp_n_cal_denom = vals[3];
	sm->high_fg_temp_n_cal_fact = vals[4];
	sm->en_low_fg_temp_cal = vals[5];
	sm->low_fg_temp_p_cal_denom = vals[6];
	sm->low_fg_temp_p_cal_fact = vals[7];
	sm->low_fg_temp_n_cal_denom = vals[8];
	sm->low_fg_temp_n_cal_fact = vals[9];

	ret = sm5602_read_prop_array(np, sm->battery_id, "ext-temp-cal",
				     vals, 10);
	if (ret)
		goto out;
	sm->en_high_temp_cal = vals[0];
	sm->high_temp_p_cal_denom = vals[1];
	sm->high_temp_p_cal_fact = vals[2];
	sm->high_temp_n_cal_denom = vals[3];
	sm->high_temp_n_cal_fact = vals[4];
	sm->en_low_temp_cal = vals[5];
	sm->low_temp_p_cal_denom = vals[6];
	sm->low_temp_p_cal_fact = vals[7];
	sm->low_temp_n_cal_denom = vals[8];
	sm->low_temp_n_cal_fact = vals[9];

	ret = sm5602_read_prop_u32(np, sm->battery_id, "fcm-offset", &v);
	if (ret)
		goto out;
	sm->fcm_offset = v;

	ret = sm5602_read_prop_array(np, sm->battery_id, "thermal-table",
				     vals, SM5602_TEMP_TABLE_LEN);
	if (ret)
		goto out;
	for (i = 0; i < SM5602_TEMP_TABLE_LEN; i++)
		sm->battery_temp_table[i] = vals[i];

	ret = sm5602_read_prop_u32(np, sm->battery_id, "param-version", &v);
	if (ret)
		goto out;
	sm->battery_param_version = v;

	for (i = 0; i < SM5602_TABLE_MAX; i++) {
		size_t len = (i == 2) ? SM5602_ADD_TABLE_LEN :
					SM5602_TABLE_LEN;

		memset(table, 0, sizeof(table));
		ret = sm5602_read_prop_array(np, sm->battery_id,
					     i == 0 ? "battery-table0" :
					     i == 1 ? "battery-table1" :
						      "battery-table2",
					     table, len);
		if (ret)
			goto out;
		for (j = 0; j < len; j++)
			sm->battery_table[i][j] = table[j];
	}

	battery_np = of_parse_phandle(sm->dev->of_node,
				      "monitored-battery", 0);
	if (battery_np) {
		u32 val;

		if (!of_property_read_u32(battery_np,
					  "voltage-max-design-microvolt", &val))
			sm->batt_max_voltage_uv = val;
		if (!of_property_read_u32(battery_np,
					  "charge-full-design-microamp-hours",
					  &val))
			sm->design_charge_ua = val * 1000;
		of_node_put(battery_np);
	}
	if (!sm->design_charge_ua)
		sm->design_charge_ua = 5000000;

	ret = 0;
out:
	of_node_put(np);
	return ret;
}

static int sm5602_parse_common_dt(struct sm5602 *sm)
{
	struct device_node *np = sm->dev->of_node;
	u32 val;

	sm->en_temp_ex = of_property_read_bool(np, "siliconmitus,en-temp-ex");
	sm->en_temp_in = of_property_read_bool(np, "siliconmitus,en-temp-in");
	sm->en_batt_det = of_property_read_bool(np, "siliconmitus,en-batt-det");
	if (!of_property_read_u32(np, "siliconmitus,misc", &val))
		sm->misc = val;
	else
		sm->misc = 0x0800;

	if (!of_property_read_u32(np, "siliconmitus,aging-ctrl", &val))
		sm->aging_ctrl = val;
	else
		sm->aging_ctrl = 0x121;

	if (!of_property_read_u32(np, "siliconmitus,cycle-cfg", &val))
		sm->cycle_cfg = val;
	else
		sm->cycle_cfg = 0x7000;

	if (!of_property_read_u32(np, "siliconmitus,rsns", &val))
		sm->rsns = val;
	else
		sm->rsns = 0;

	if (!of_property_read_u32(np, "siliconmitus,fg-irq-set", &val))
		sm->fg_irq_set = val;
	else
		sm->fg_irq_set = 0x07ff;

	if (!of_property_read_u32(np, "siliconmitus,low-soc1", &val))
		sm->low_soc1 = val;
	else
		sm->low_soc1 = 1;

	if (!of_property_read_u32(np, "siliconmitus,low-soc2", &val))
		sm->low_soc2 = val;
	else
		sm->low_soc2 = 15;

	if (!of_property_read_u32(np, "siliconmitus,v-l-alarm", &val))
		sm->v_l_alarm = val;
	else
		sm->v_l_alarm = 3400;

	if (!of_property_read_u32(np, "siliconmitus,v-h-alarm", &val))
		sm->v_h_alarm = val;
	else
		sm->v_h_alarm = 4450;

	if (!of_property_read_u32(np, "siliconmitus,battery-table-num", &val))
		sm->battery_table_num = val;
	else
		sm->battery_table_num = 0;

	if (!of_property_read_u32(np, "siliconmitus,param-version", &val))
		sm->common_param_version = val;
	else
		sm->common_param_version = 5;

	if (!of_property_read_u32(np, "siliconmitus,t-l-alarm-in", &val))
		sm->t_l_alarm_in = val;
	else
		sm->t_l_alarm_in = 54;

	if (!of_property_read_u32(np, "siliconmitus,t-h-alarm-in", &val))
		sm->t_h_alarm_in = val;
	else
		sm->t_h_alarm_in = 1;

	if (!of_property_read_u32(np, "siliconmitus,t-l-alarm-ex", &val))
		sm->t_l_alarm_ex = val;
	else
		sm->t_l_alarm_ex = 54834;

	if (!of_property_read_u32(np, "siliconmitus,t-h-alarm-ex", &val))
		sm->t_h_alarm_ex = val;
	else
		sm->t_h_alarm_ex = 38239;

	return 0;
}

static int sm5602_reg_init(struct sm5602 *sm)
{
	u16 data, mask;
	u8 table_reg;
	int i, j, ret, cnt;

	ret = sm5602_read_word(sm, SM5602_REG_INT_MASK, &data);
	if (ret)
		return ret;
	data |= sm->fg_irq_set;
	ret = sm5602_write_word(sm, SM5602_REG_INT_MASK, 0x4000 | data);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, SM5602_REG_INT_MASK, 0x07ff & data);
	if (ret)
		return ret;

	ret = sm5602_update_bits(sm, SM5602_REG_SOC_L_ALARM, 0x001f,
				 sm->low_soc1);
	if (ret)
		return ret;
	ret = sm5602_update_bits(sm, SM5602_REG_SOC_L_ALARM, 0x1f00,
				 sm->low_soc2 << 8);
	if (ret)
		return ret;

	if (sm->v_l_alarm >= 2000 && sm->v_l_alarm < 3000)
		data = 0xfeff & ((sm->v_l_alarm / 10) * 256);
	else if (sm->v_l_alarm >= 3000 && sm->v_l_alarm < 4000)
		data = 0x0100 | ((sm->v_l_alarm / 10) * 256);
	else
		return -EINVAL;
	ret = sm5602_write_word(sm, SM5602_REG_V_L_ALARM, data);
	if (ret)
		return ret;

	if (sm->v_h_alarm >= 3000 && sm->v_h_alarm < 4000)
		data = 0xfeff & ((sm->v_h_alarm / 10) * 256);
	else if (sm->v_h_alarm >= 4000 && sm->v_h_alarm < 5000)
		data = 0x0100 | ((sm->v_h_alarm / 10) * 256);
	else
		return -EINVAL;
	ret = sm5602_write_word(sm, SM5602_REG_V_H_ALARM, data);
	if (ret)
		return ret;

	data = 0;
	if (sm->t_h_alarm_in < 0)
		data |= 0x8000 | (((-sm->t_h_alarm_in) & 0x7f) << 8);
	else
		data |= ((sm->t_h_alarm_in & 0x7f) << 8);
	if (sm->t_l_alarm_in < 0)
		data |= 0x0080 | ((-sm->t_l_alarm_in) & 0x7f);
	else
		data |= sm->t_l_alarm_in & 0x7f;
	ret = sm5602_write_word(sm, SM5602_REG_T_IN_H_ALARM, data);
	if (ret)
		return ret;

	cnt = 0;
	do {
		data = FG_PARAM_UNLOCK_CODE |
		       ((sm->battery_table_num & 3) << 6) |
		       (FG_TABLE_LEN - 1);
		ret = sm5602_write_word(sm, SM5602_REG_PARAM_CTRL, data);
		if (ret)
			return ret;
		msleep(60);
		ret = sm5602_read_word(sm, SM5602_REG_FG_OP_STATUS, &data);
		if (ret)
			return ret;
	} while ((data & 3) != 3 && cnt++ <= 3);

	ret = sm5602_write_word(sm, SM5602_REG_VIT_PERIOD, sm->vit_period);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, FG_REG_AGING_CTRL, sm->aging_ctrl);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, FG_REG_SOC_CYCLE_CFG, sm->cycle_cfg);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, SM5602_REG_RSNS_SEL, sm->rsns);
	if (ret)
		return ret;

	for (i = 0; i < SM5602_TABLE_MAX - 1; i++) {
		table_reg = 0xa0 + i * FG_TABLE_LEN;
		for (j = 0; j < FG_TABLE_LEN; j++) {
			ret = sm5602_write_word(sm, table_reg + j,
						sm->battery_table[i][j]);
			if (ret)
				return ret;
		}
	}
	for (j = 0; j < SM5602_ADD_TABLE_LEN; j++) {
		ret = sm5602_write_word(sm, 0xd0 + j,
					sm->battery_table[2][j]);
		if (ret)
			return ret;
	}

	ret = sm5602_write_word(sm, FG_REG_RS, sm->rs);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, FG_REG_ALPHA, sm->alpha);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, FG_REG_BETA, sm->beta);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, FG_REG_RS_0, sm->rs_value[0]);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, FG_REG_RS_1, sm->rs_value[1]);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, FG_REG_RS_2, sm->rs_value[2]);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, FG_REG_RS_3, sm->rs_value[3]);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, SM5602_REG_CURRENT_RATE, sm->mix_value);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, FG_REG_VOLT_CAL, sm->volt_cal);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, SM5602_REG_CURRENT_OFFSET,
				sm->curr_offset);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, SM5602_REG_CURRENT_SLOPE,
				sm->curr_slope);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, SM5602_REG_BAT_CAP, sm->cap);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, SM5602_REG_MISC, sm->misc);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, SM5602_REG_TOPOFF_SOC, sm->topoff_soc);
	if (ret)
		return ret;

	ret = sm5602_read_word(sm, SM5602_REG_CNTL, &data);
	if (ret)
		return ret;
	if (sm->en_temp_in)
		data |= ENABLE_EN_TEMP_IN;
	if (sm->en_temp_ex)
		data |= ENABLE_EN_TEMP_EX;
	if (sm->en_batt_det)
		data |= ENABLE_EN_BATT_DET;
	ret = sm5602_write_word(sm, SM5602_REG_CNTL, data);
	if (ret)
		return ret;

	data = (sm->common_param_version << 8) | sm->battery_param_version;
	ret = sm5602_write_word(sm, FG_PARAM_VERION, data);
	if (ret)
		return ret;

	ret = sm5602_write_word(sm, FG_REG_SWADDR, 0x6a);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, FG_REG_SWDATA, sm->t_l_alarm_ex >> 1);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, FG_REG_SWADDR, 0x6b);
	if (ret)
		return ret;
	ret = sm5602_write_word(sm, FG_REG_SWDATA, sm->t_h_alarm_ex >> 1);
	if (ret)
		return ret;

	msleep(20);
	mask = FG_PARAM_LOCK_CODE |
	       ((sm->battery_table_num & 3) << 6) |
	       (FG_TABLE_LEN - 1);
	ret = sm5602_write_word(sm, SM5602_REG_PARAM_CTRL, mask);
	if (ret)
		return ret;
	msleep(160);

	return 0;
}

static int sm5602_check_init_needed(struct sm5602 *sm, bool *needed)
{
	u16 op_status, param_version;
	int ret;

	ret = sm5602_read_word(sm, SM5602_REG_FG_OP_STATUS, &op_status);
	if (ret)
		return ret;
	ret = sm5602_read_word(sm, FG_PARAM_VERION, &param_version);
	if (ret)
		return ret;

	*needed = !(((op_status & INIT_CHECK_MASK) == DISABLE_RE_INIT) &&
		    (((param_version & 0xff00) >> 8) >=
		     sm->common_param_version) &&
		    ((param_version & 0x00ff) >=
		     sm->battery_param_version));
	return 0;
}

static int sm5602_check_device(struct sm5602 *sm)
{
	u16 data;
	int ret;

	ret = sm5602_read_word(sm, SM5602_REG_DEVICE_ID, &data);
	if (ret)
		return ret;

	if (((data & 0x00f0) >> 4) != 1)
		return -ENODEV;

	return 0;
}

static int sm5602_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sm5602 *sm;
	struct power_supply_config psy_cfg = {};
	bool init_needed;
	int ret;

	sm = devm_kzalloc(dev, sizeof(*sm), GFP_KERNEL);
	if (!sm)
		return -ENOMEM;

	sm->dev = dev;
	sm->client = client;
	mutex_init(&sm->lock);
	i2c_set_clientdata(client, sm);

	ret = sm5602_check_device(sm);
	if (ret)
		return dev_err_probe(dev, ret, "failed to detect SM5602\n");

	ret = sm5602_parse_common_dt(sm);
	if (ret)
		return ret;

	ret = sm5602_parse_battery_params(sm);
	if (ret)
		return ret;

	ret = sm5602_check_init_needed(sm, &init_needed);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read init state\n");
	if (init_needed) {
		ret = sm5602_write_word(sm, SM5602_REG_RESET,
					SM5602_SOFT_RESET);
		if (ret)
			return dev_err_probe(dev, ret, "soft reset failed\n");
		msleep(600);
		ret = sm5602_reg_init(sm);
		if (ret)
			return dev_err_probe(dev, ret,
					     "initialisation failed\n");
	}

	INIT_DELAYED_WORK(&sm->monitor_work, sm5602_monitor_work);
	sm->psy_desc.name = "bms";
	sm->psy_desc.type = POWER_SUPPLY_TYPE_BATTERY;
	sm->psy_desc.properties = sm5602_properties;
	sm->psy_desc.num_properties = ARRAY_SIZE(sm5602_properties);
	sm->psy_desc.get_property = sm5602_get_property;
	psy_cfg.drv_data = sm;
	psy_cfg.fwnode = dev_fwnode(dev);

	ret = sm5602_refresh(sm);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read battery\n");

	sm->psy = devm_power_supply_register(dev, &sm->psy_desc, &psy_cfg);
	if (IS_ERR(sm->psy))
		return dev_err_probe(dev, PTR_ERR(sm->psy),
				     "failed to register power supply\n");

	schedule_delayed_work(&sm->monitor_work, 0);
	return 0;
}

static void sm5602_remove(struct i2c_client *client)
{
	struct sm5602 *sm = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&sm->monitor_work);
	mutex_destroy(&sm->lock);
}

static const struct of_device_id sm5602_of_match[] = {
	{ .compatible = "siliconmitus,sm5602" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5602_of_match);

static const struct i2c_device_id sm5602_id[] = {
	{ "sm5602" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sm5602_id);

static struct i2c_driver sm5602_driver = {
	.driver = {
		.name = "sm5602",
		.of_match_table = sm5602_of_match,
	},
	.probe = sm5602_probe,
	.remove = sm5602_remove,
	.id_table = sm5602_id,
};
module_i2c_driver(sm5602_driver);

MODULE_AUTHOR("Silicon Mitus");
MODULE_DESCRIPTION("Silicon Mitus SM5602 fuel gauge driver");
MODULE_LICENSE("GPL");
