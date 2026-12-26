// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5713 switch-mode charger
 *
 * The SM5713 combines a switch-mode charger, a fuel gauge and a MUIC in one
 * package.  Only the charger is handled here; it lives on I2C address 0x49 so
 * no MFD is needed to reach it.  Register layout and the status encoding come
 * from the vendor driver, DOWNSTREAM_READONLY/drivers/battery_v2/
 * sm5713_charger.c and DOWNSTREAM_READONLY/include/linux/mfd/
 * sm5713-private.h.
 *
 * The boot chain leaves the charger programmed and enabled, but the charger
 * has a 90 second hardware watchdog that stops charging when it lapses.  On
 * this board the watchdog has always expired by the time Linux boots, which
 * shows up as bit 7 of STATUS2 being set and bit 3 (charging) being clear -
 * the pack simply never charges.  The vendor driver re-arms the watchdog on
 * every work cycle while charging, which is what this driver does too.
 *
 * Re-arming the watchdog is what keeps the pack charging, so it is only done
 * while the battery's own thermistor reads a temperature inside the window
 * Samsung uses.  Without a valid reading there is no charging.  The float
 * voltage the boot chain programmed is a ceiling here: it is lowered in the warm
 * range and never raised.  The charge current it leaves says nothing about the
 * battery: it was 500 mA after a start with an empty one.
 */

#include <linux/bitops.h>
#include <linux/debugfs.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/workqueue.h>

/* Charger registers (SM5713_CHG_REG_* in the vendor header) */
#define SM5713_CHG_STATUS1	0x0d
#define SM5713_CHG_STATUS2	0x0e
#define SM5713_CHG_STATUS3	0x0f
#define SM5713_CHG_CNTL1	0x13
#define SM5713_CHG_CNTL2	0x14
#define SM5713_CHG_CHGCNTL2	0x18
#define SM5713_CHG_CHGCNTL4	0x1a
#define SM5713_CHG_VBUSCNTL	0x15
#define SM5713_CHG_WDTCNTL	0x22
#define SM5713_CHG_BSTCNTL1	0x23
#define SM5713_CHG_FACTORY1	0x25
#define SM5713_CHG_FLED1CNTL1	0x41
#define SM5713_CHG_FLED1CNTL2	0x42
#define SM5713_CHG_DEVICEID	0x50

/* STATUS1 */
#define SM5713_CHG_STATUS1_VBUS_POK	BIT(0)
#define SM5713_CHG_STATUS1_VBUS_UV	BIT(1)
#define SM5713_CHG_STATUS1_VBUS_OV	BIT(2)

/* STATUS2 */
#define SM5713_CHG_STATUS2_NO_VBUS	BIT(2)
#define SM5713_CHG_STATUS2_CHARGING	BIT(3)
#define SM5713_CHG_STATUS2_TOPOFF	BIT(5)
#define SM5713_CHG_STATUS2_WDT_EXPIRED	BIT(7)

/* CNTL1 */
#define SM5713_CHG_CNTL1_ENQ4FET	BIT(3)

/* WDTCNTL: writing the reset bit re-arms the charger watchdog; self-clearing */
#define SM5713_CHG_WDTCNTL_RESET	BIT(6)
/* WDTCNTL[0] enables the watchdog; bits [2:1] select its timeout */
#define SM5713_CHG_WDTCNTL_EN		BIT(0)

/*
 * VBUSCNTL[6:0] sets the input current limit in 25 mA steps above 100 mA;
 * FACTORY1 bit 0 makes the part ignore the limit, so a part left in factory
 * mode must not be re-programmed.
 */
#define SM5713_CHG_VBUSCNTL_MASK	GENMASK(6, 0)
#define SM5713_CHG_FACTORY1_IN_FACTORY	BIT(0)

/* Input current limits per source, in mA (VCUSCNTL resolution is 25 mA) */
/*
 * Fast-charge (constant current) is CHGCNTL2[6:0] in 50 mA steps from
 * 100 mA; the battery regulation voltage is CHGCNTL4[5:0] (3.70-3.85 V in
 * 50 mV, 3.90/4.00 V then 4.05-4.62 V in 10 mV steps).  Encodings follow the
 * vendor driver (drivers/battery_v2/sm5713_charger.c: chg_set_fast_charging_
 * current and chg_set_batreg).
 */
#define SM5713_CHG_CHGCNTL2_MASK	GENMASK(6, 0)
#define SM5713_CHG_CHGCNTL4_VMASK	GENMASK(5, 0)
#define SM5713_CHG_CC_MIN_MA		100
#define SM5713_CHG_CC_STEP_MA		50
/* The part allows 3500 mA, the stock device tree (max_charging_current) 2400 */
#define SM5713_CHG_CC_MAX_MA		2400

/* Float voltage codes from 4.05 V up, in 10 mV steps */
#define SM5713_CHG_FLOAT_CODE(mv)	(((mv) - 4050) / 10 + 6)
#define SM5713_CHG_FLOAT_MAX_MV		4350
#define SM5713_CHG_FLOAT_WARM_MV	4150

/*
 * Battery temperature window, in 0.1 degC, and the charge current in each
 * range: the battery,* properties of the SM-A515F stock device tree
 * (temp_high/low_threshold and _recovery, swelling_*).
 */
#define SM5713_CHG_T_HOT		500
#define SM5713_CHG_T_HOT_CLEAR		480
#define SM5713_CHG_T_WARM		410
#define SM5713_CHG_T_WARM_CLEAR		390
#define SM5713_CHG_T_COOL		150
#define SM5713_CHG_T_COOL_CLEAR		170
#define SM5713_CHG_T_COLD		50
#define SM5713_CHG_T_COLD_CLEAR		70
#define SM5713_CHG_T_FREEZING		0
#define SM5713_CHG_T_FREEZING_CLEAR	20
#define SM5713_CHG_CC_WARM_MA		1400
#define SM5713_CHG_CC_COOL_MA		900
#define SM5713_CHG_CC_COLD_MA		350

/*
 * The part itself gets hot at 9 V.  Its own thermistor on the board and the
 * limits are the chg_* values of the battery node.
 */
#define SM5713_CHG_T_CHIP_HOT		500
#define SM5713_CHG_T_CHIP_HOT_CLEAR	480
#define SM5713_CHG_CC_CHIP_HOT_MA	1700
#define SM5713_CHG_LIMIT_CHIP_HOT	1000U

/* Conversions per temperature reading; the extremes are dropped */
#define SM5713_CHG_NTC_SAMPLES		5

#define SM5713_CHG_LIMIT_SDP		500
#define SM5713_CHG_LIMIT_CDP		1500
#define SM5713_CHG_LIMIT_DCP		1800
/* The most to draw from a Type-C source that offers 3 A */
#define SM5713_CHG_LIMIT_TYPEC		2400U

/*
 * The watchdog is 90 s, so 30 s leaves room for scheduling delays while still
 * being far cheaper than the fuel gauge poll.
 */
#define SM5713_CHG_WDT_PERIOD		msecs_to_jiffies(30000)

/*
 * OTG (host mode) power: CNTL2[3:0] selects the operation mode and BSTCNTL1
 * sets the boost output and current limit.  Values from the vendor
 * (drivers/battery_v2/sm5713_charger_oper.c): CNTL2 mode 0x7 = USB OTG and
 * 0x5 = charging on VBUS, BSTCNTL1 output 0x6 = 5.1 V and bits [7:6] = 0x1
 * for a 900 mA OTG current limit.
 */
#define SM5713_CHG_CNTL2_MODE_MASK	GENMASK(3, 0)
#define SM5713_CHG_OP_MODE_CHG_VBUS	0x5
#define SM5713_CHG_OP_MODE_USB_OTG	0x7
#define SM5713_CHG_OP_MODE_FLASH_BOOST	0x8
#define SM5713_CHG_BSTOUT_MASK		GENMASK(3, 0)
#define SM5713_CHG_BSTOUT_4500MV	0x1
#define SM5713_CHG_BSTOUT_5100MV	0x6
#define SM5713_CHG_OTG_CURRENT_900MA	(0x1 << 6)

/*
 * Flash LED 1 as a torch: FLED1CNTL2[6:4] is the current, 50 mA plus 25 mA a
 * step.  Steps 1 to 5 are the brightness levels of the stock device tree.
 */
#define SM5713_CHG_FLED_MODE_MASK	GENMASK(1, 0)
#define SM5713_CHG_FLED_MODE_TORCH	0x1
#define SM5713_CHG_FLED_TORCH_MASK	GENMASK(6, 4)
#define SM5713_CHG_FLED_TORCH_MAX	5

/* Cable type comes from the MUIC's own 1 s poll, so matching it is enough */
#define SM5713_CHG_CABLE_PERIOD		msecs_to_jiffies(2000)

enum sm5713_chg_zone {
	SM5713_ZONE_UNKNOWN,	/* no valid reading: no charging */
	SM5713_ZONE_FREEZING,	/* no charging */
	SM5713_ZONE_COLD,
	SM5713_ZONE_COOL,
	SM5713_ZONE_NORMAL,
	SM5713_ZONE_WARM,
	SM5713_ZONE_HOT,	/* no charging */
};

struct sm5713_ntc_point {
	u32 adc;
	s32 temp;
};

/**
 * struct sm5713_ntc - a thermistor on the ADC
 * @chan:	ADC channel
 * @curve:	ascending ADC value, falling temperature
 * @points:	number of entries in @curve
 */
struct sm5713_ntc {
	struct iio_channel *chan;
	struct sm5713_ntc_point *curve;
	int points;
};

/**
 * struct sm5713_charger - charger state
 * @dev:	device pointer
 * @regmap:	register map for the charger I2C address
 * @psy:	power supply registered for this charger
 * @lock:	serialises register access and the watchdog work
 * @wdt_work:	periodic watchdog re-arm
 * @cable_work:	periodic cable type poll
 * @limit_work:	periodic charge-limit enforcement
 * @muic:	MUIC power supply, used to detect the cable type.  This and @typec
 *		are only held while in use, or their drivers could not go away
 * @typec:	Type-C power supply, tells the current the source offers
 * @input_limit_ma: input current limit currently requested
 * @input_limit_user: the user set the input limit, so the cable poll must
 *		not overwrite it from the MUIC cable type
 * @end_threshold: battery level (percent) at which charging must stop, 0 = off
 * @limit_active: charging is currently inhibited by @end_threshold
 * @vbus:	cached VBUS presence
 * @charging:	cached charging state
 * @told_vbus:	@vbus as user space was last told
 * @told_charging: @charging as user space was last told
 * @told_typec:	whether user space was last told of a Type-C source
 * @health:	cached health
 * @wdt_expired: cached watchdog expiry flag
 * @wdt_recovery_logged: the current expiry was already reported
 * @suspended:	system sleep: the I2C bus is gone, no work may run
 * @otg:	the part boosts VBUS for an accessory, nothing to charge from
 * @torch:	flash LED, at torch currents only
 * @torch_on:	the torch is lit
 * @nb:		hears of changes on the Type-C port
 * @bat_ntc:	battery thermistor
 * @chip_ntc:	thermistor next to the charger, without a channel on boards that
 *		have none
 * @chip_hot:	the charger is hot, take less
 * @zone:	temperature range the battery is in
 * @temp:	last valid battery temperature, 0.1 degC
 * @cc_max_ma:	charge current ceiling, the user can lower it
 * @float_code:	float voltage ceiling, CHGCNTL4 encoding
 */
struct sm5713_charger {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct mutex lock;
	struct delayed_work wdt_work;
	struct delayed_work cable_work;
	struct delayed_work limit_work;
	struct power_supply *muic;
	struct power_supply *typec;
	unsigned int input_limit_ma;
	bool input_limit_user;
	unsigned int end_threshold;
	bool limit_active;
	bool vbus;
	bool charging;
	bool told_vbus;
	bool told_charging;
	bool told_typec;
	int health;
	bool wdt_expired;
	bool wdt_recovery_logged;
	bool suspended;
	bool otg;
	struct led_classdev torch;
	bool torch_on;
	struct notifier_block nb;
	struct sm5713_ntc bat_ntc;
	struct sm5713_ntc chip_ntc;
	bool chip_hot;
	enum sm5713_chg_zone zone;
	int temp;
	unsigned int cc_max_ma;
	u32 float_code;
};

static int sm5713_chg_read(struct sm5713_charger *chg, u8 reg, u32 *val)
{
	return regmap_read(chg->regmap, reg, val);
}

static int sm5713_chg_update_bits(struct sm5713_charger *chg, u8 reg,
				  u32 mask, u32 val)
{
	return regmap_update_bits(chg->regmap, reg, mask, val);
}

/**
 * sm5713_chg_refresh() - latch the status registers
 * @chg: charger state
 *
 * Returns 0 on success, or a negative error code if the charger did not
 * answer.
 */
static int sm5713_chg_refresh(struct sm5713_charger *chg)
{
	bool was_charging = chg->charging;
	bool was_expired = chg->wdt_expired;
	u32 st1, st2;

	if (sm5713_chg_read(chg, SM5713_CHG_STATUS1, &st1))
		return -EIO;
	if (sm5713_chg_read(chg, SM5713_CHG_STATUS2, &st2))
		return -EIO;

	/* While boosting, the voltage on VBUS is our own: nothing to charge from */
	chg->vbus = !chg->otg && (st1 & SM5713_CHG_STATUS1_VBUS_POK);
	chg->charging = st2 & SM5713_CHG_STATUS2_CHARGING;
	chg->wdt_expired = st2 & SM5713_CHG_STATUS2_WDT_EXPIRED;
	if (!chg->wdt_expired)
		chg->wdt_recovery_logged = false;

	/* These are the two ways charging silently ends despite VBUS. */
	if (chg->wdt_expired && !was_expired)
		dev_warn(chg->dev,
			 "charger watchdog expired, charging may have stopped\n");
	if (chg->vbus && was_charging && !chg->charging)
		dev_info_ratelimited(chg->dev,
				     "charging stopped while VBUS is present\n");

	if (!(st1 & SM5713_CHG_STATUS1_VBUS_POK))
		chg->health = POWER_SUPPLY_HEALTH_GOOD;
	else if (st1 & SM5713_CHG_STATUS1_VBUS_OV)
		chg->health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else if (st1 & SM5713_CHG_STATUS1_VBUS_UV)
		chg->health = POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
	else
		chg->health = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

/* Re-enable charging a few percent below the configured threshold. */
#define SM5713_CHG_LIMIT_HYSTERESIS	3

/**
 * __sm5713_chg_update_limit() - decide whether the charge limit inhibits charging
 * @chg:	charger state, @chg->lock held
 *
 * The level comes from the battery power supply, so this only flips state; the
 * caller applies it to the charger registers.
 */
static void __sm5713_chg_update_limit(struct sm5713_charger *chg)
{
	union power_supply_propval val;
	struct power_supply *bat;
	int ret;

	if (!chg->end_threshold) {
		chg->limit_active = false;
		return;
	}

	bat = power_supply_get_by_name("battery");
	if (!bat)
		return;

	ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_CAPACITY, &val);
	power_supply_put(bat);
	if (ret)
		return;

	if (!chg->limit_active && val.intval >= chg->end_threshold)
		chg->limit_active = true;
	else if (chg->limit_active &&
		 val.intval <= (int)chg->end_threshold -
			       SM5713_CHG_LIMIT_HYSTERESIS)
		chg->limit_active = false;
}

/**
 * sm5713_chg_read_temp() - temperature from a thermistor
 * @ntc:	the thermistor
 * @temp:	returned temperature in 0.1 degC
 *
 * An open or shorted thermistor reads outside the curve and is an error, not
 * a temperature.
 */
static int sm5713_chg_read_temp(const struct sm5713_ntc *ntc, int *temp)
{
	const struct sm5713_ntc_point *p = ntc->curve;
	int i, ret, raw, min = INT_MAX, max = 0, sum = 0;

	for (i = 0; i < SM5713_CHG_NTC_SAMPLES; i++) {
		ret = iio_read_channel_raw(ntc->chan, &raw);
		if (ret < 0)
			return ret;
		min = min(min, raw);
		max = max(max, raw);
		sum += raw;
	}
	raw = (sum - min - max) / (SM5713_CHG_NTC_SAMPLES - 2);

	if (raw < p[0].adc || raw > p[ntc->points - 1].adc)
		return -ERANGE;

	for (i = 1; i < ntc->points - 1; i++)
		if (raw <= p[i].adc)
			break;

	*temp = p[i - 1].temp + (p[i].temp - p[i - 1].temp) *
		(raw - (int)p[i - 1].adc) / (int)(p[i].adc - p[i - 1].adc);

	return 0;
}

static enum sm5713_chg_zone sm5713_chg_temp_zone(enum sm5713_chg_zone old,
						 int temp)
{
	bool was_cold = old == SM5713_ZONE_COLD || old == SM5713_ZONE_FREEZING;
	bool was_warm = old == SM5713_ZONE_WARM || old == SM5713_ZONE_HOT;

	if (temp >= SM5713_CHG_T_HOT ||
	    (old == SM5713_ZONE_HOT && temp > SM5713_CHG_T_HOT_CLEAR))
		return SM5713_ZONE_HOT;
	if (temp <= SM5713_CHG_T_FREEZING ||
	    (old == SM5713_ZONE_FREEZING && temp < SM5713_CHG_T_FREEZING_CLEAR))
		return SM5713_ZONE_FREEZING;
	if (temp >= SM5713_CHG_T_WARM ||
	    (was_warm && temp > SM5713_CHG_T_WARM_CLEAR))
		return SM5713_ZONE_WARM;
	if (temp <= SM5713_CHG_T_COLD ||
	    (was_cold && temp < SM5713_CHG_T_COLD_CLEAR))
		return SM5713_ZONE_COLD;
	if (temp <= SM5713_CHG_T_COOL ||
	    ((was_cold || old == SM5713_ZONE_COOL) &&
	     temp < SM5713_CHG_T_COOL_CLEAR))
		return SM5713_ZONE_COOL;

	return SM5713_ZONE_NORMAL;
}

static void __sm5713_chg_update_chip(struct sm5713_charger *chg)
{
	bool was_hot = chg->chip_hot;
	int temp;

	if (!chg->chip_ntc.chan)
		return;

	/* Without a reading, be careful */
	if (sm5713_chg_read_temp(&chg->chip_ntc, &temp))
		chg->chip_hot = true;
	else
		chg->chip_hot = temp >= SM5713_CHG_T_CHIP_HOT ||
				(was_hot && temp > SM5713_CHG_T_CHIP_HOT_CLEAR);

	if (chg->chip_hot != was_hot)
		dev_info(chg->dev, "charger %s\n",
			 chg->chip_hot ? "hot, taking less" : "cool again");
}

static void __sm5713_chg_update_zone(struct sm5713_charger *chg)
{
	enum sm5713_chg_zone old = chg->zone;
	int temp, ret;

	ret = sm5713_chg_read_temp(&chg->bat_ntc, &temp);
	if (ret) {
		chg->zone = SM5713_ZONE_UNKNOWN;
		if (old != SM5713_ZONE_UNKNOWN)
			dev_warn(chg->dev,
				 "no battery temperature (%d), charging stopped\n",
				 ret);
		return;
	}

	chg->temp = temp;
	chg->zone = sm5713_chg_temp_zone(old, temp);
	if (chg->zone == old)
		return;
	if (chg->zone == SM5713_ZONE_HOT || chg->zone == SM5713_ZONE_FREEZING)
		dev_warn(chg->dev, "battery at %d.%d degC, charging stopped\n",
			 temp / 10, abs(temp % 10));
	else
		dev_info(chg->dev, "battery at %d.%d degC\n",
			 temp / 10, abs(temp % 10));
}

/**
 * __sm5713_chg_program_limits() - charge current and float voltage for the zone
 * @chg:	charger state, @chg->lock held
 *
 * Return: 0 when the limits are in the part, so that charging may go on.
 */
static int __sm5713_chg_program_limits(struct sm5713_charger *chg)
{
	unsigned int cc = chg->cc_max_ma;
	u32 vfloat = chg->float_code;
	u32 factory;
	int ret;

	switch (chg->zone) {
	case SM5713_ZONE_COLD:
		cc = min(cc, SM5713_CHG_CC_COLD_MA);
		break;
	case SM5713_ZONE_COOL:
		cc = min(cc, SM5713_CHG_CC_COOL_MA);
		break;
	case SM5713_ZONE_WARM:
		cc = min(cc, SM5713_CHG_CC_WARM_MA);
		vfloat = min(vfloat, SM5713_CHG_FLOAT_CODE(SM5713_CHG_FLOAT_WARM_MV));
		break;
	case SM5713_ZONE_NORMAL:
		break;
	default:
		return -EINVAL;
	}

	if (chg->chip_hot)
		cc = min(cc, SM5713_CHG_CC_CHIP_HOT_MA);

	/* A part in factory mode ignores its limits */
	ret = sm5713_chg_read(chg, SM5713_CHG_FACTORY1, &factory);
	if (ret)
		return ret;
	if (factory & SM5713_CHG_FACTORY1_IN_FACTORY)
		return -EOPNOTSUPP;

	ret = sm5713_chg_update_bits(chg, SM5713_CHG_CHGCNTL2,
				     SM5713_CHG_CHGCNTL2_MASK,
				     (cc - SM5713_CHG_CC_MIN_MA) /
				     SM5713_CHG_CC_STEP_MA);
	if (ret)
		return ret;

	return sm5713_chg_update_bits(chg, SM5713_CHG_CHGCNTL4,
				      SM5713_CHG_CHGCNTL4_VMASK, vfloat);
}

/**
 * __sm5713_chg_apply() - open or close the charge path
 * @chg:	charger state, @chg->lock held
 *
 * Decides from scratch every time and writes the result every time, so a
 * decision cannot get lost between the two works that call this.
 *
 * Return: true when charging is allowed.
 */
static bool __sm5713_chg_apply(struct sm5713_charger *chg)
{
	bool allow;

	__sm5713_chg_update_limit(chg);
	__sm5713_chg_update_zone(chg);
	__sm5713_chg_update_chip(chg);

	allow = !chg->limit_active && !__sm5713_chg_program_limits(chg);
	if (sm5713_chg_update_bits(chg, SM5713_CHG_CNTL1,
				   SM5713_CHG_CNTL1_ENQ4FET,
				   allow ? SM5713_CHG_CNTL1_ENQ4FET : 0))
		return false;

	return allow;
}

/*
 * The LED is fed from VBUS while there is some, else from the boost converter.
 * Called on every change and from the limit work, which notices the cable.
 */
static int __sm5713_chg_torch_supply(struct sm5713_charger *chg)
{
	bool boost;
	u32 st1;
	int ret;

	if (chg->otg)
		return 0;

	ret = sm5713_chg_read(chg, SM5713_CHG_STATUS1, &st1);
	if (ret)
		return ret;
	boost = chg->torch_on && !(st1 & SM5713_CHG_STATUS1_VBUS_POK);
	if (boost) {
		ret = sm5713_chg_update_bits(chg, SM5713_CHG_BSTCNTL1,
					     SM5713_CHG_BSTOUT_MASK,
					     SM5713_CHG_BSTOUT_4500MV);
		if (ret)
			return ret;
	}

	return sm5713_chg_update_bits(chg, SM5713_CHG_CNTL2,
				      SM5713_CHG_CNTL2_MODE_MASK,
				      boost ? SM5713_CHG_OP_MODE_FLASH_BOOST :
					      SM5713_CHG_OP_MODE_CHG_VBUS);
}

static int sm5713_chg_torch_set(struct led_classdev *cdev,
				enum led_brightness level)
{
	struct sm5713_charger *chg = container_of(cdev, struct sm5713_charger,
						  torch);
	int ret = 0, err;

	mutex_lock(&chg->lock);
	chg->torch_on = level;
	if (level) {
		ret = sm5713_chg_update_bits(chg, SM5713_CHG_FLED1CNTL2,
					     SM5713_CHG_FLED_TORCH_MASK,
					     level << 4);
		if (!ret)
			ret = __sm5713_chg_torch_supply(chg);
		if (ret)
			chg->torch_on = false;
	}
	err = sm5713_chg_update_bits(chg, SM5713_CHG_FLED1CNTL1,
				     SM5713_CHG_FLED_MODE_MASK,
				     chg->torch_on ? SM5713_CHG_FLED_MODE_TORCH : 0);
	if (!chg->torch_on)
		__sm5713_chg_torch_supply(chg);
	mutex_unlock(&chg->lock);

	return ret ?: err;
}

/**
 * sm5713_chg_limit_work() - enforce charge limit and temperature window
 * @work:	delayed work
 */
static void sm5713_chg_limit_work(struct work_struct *work)
{
	struct sm5713_charger *chg =
		container_of(to_delayed_work(work), struct sm5713_charger,
			     limit_work);

	mutex_lock(&chg->lock);
	if (!chg->otg)
		__sm5713_chg_apply(chg);
	if (chg->torch_on)
		__sm5713_chg_torch_supply(chg);
	mutex_unlock(&chg->lock);

	if (!chg->suspended)
		schedule_delayed_work(&chg->limit_work,
				      SM5713_CHG_CABLE_PERIOD);
}

/**
 * sm5713_chg_kick_watchdog() - keep a plugged charger running
 * @chg: charger state
 *
 * Charging stops once the charger watchdog lapses, so re-arm it whenever VBUS
 * is present and the battery may be charged.  Not re-arming it otherwise makes
 * the part itself the second way charging stops.
 */
static void sm5713_chg_kick_watchdog(struct sm5713_charger *chg)
{
	mutex_lock(&chg->lock);

	if (chg->otg || sm5713_chg_refresh(chg))
		goto out;

	if (!__sm5713_chg_apply(chg) || !chg->vbus)
		goto out;

	/*
	 * A charger whose watchdog fired has usually fallen out of the charging
	 * mode as well.  Put the mode back before feeding the watchdog,
	 * otherwise the kick only re-arms a stopped charger.
	 */
	if (chg->wdt_expired) {
		if (!chg->wdt_recovery_logged) {
			dev_warn(chg->dev,
				 "charger watchdog expired, re-entering charging mode\n");
			chg->wdt_recovery_logged = true;
		}
		sm5713_chg_update_bits(chg, SM5713_CHG_CNTL2,
				       SM5713_CHG_CNTL2_MODE_MASK,
				       SM5713_CHG_OP_MODE_CHG_VBUS);
	}
	sm5713_chg_update_bits(chg, SM5713_CHG_WDTCNTL,
			       SM5713_CHG_WDTCNTL_RESET |
			       SM5713_CHG_WDTCNTL_EN,
			       SM5713_CHG_WDTCNTL_RESET |
			       SM5713_CHG_WDTCNTL_EN);
out:
	mutex_unlock(&chg->lock);
}

/**
 * sm5713_chg_set_cc_current() - set the constant charge current ceiling
 * @chg:	charger state, @chg->lock held
 * @mA:		requested current, clamped to the safe range
 *
 * The temperature window may keep the programmed current below this.
 *
 * Return: 0 on success, -errno otherwise.
 */
static int sm5713_chg_set_cc_current(struct sm5713_charger *chg, unsigned int mA)
{
	if (chg->zone == SM5713_ZONE_UNKNOWN)
		return -EAGAIN;

	chg->cc_max_ma = clamp(mA, SM5713_CHG_CC_MIN_MA, SM5713_CHG_CC_MAX_MA);
	__sm5713_chg_apply(chg);
	dev_info(chg->dev, "constant charge current up to %u mA\n",
		 chg->cc_max_ma);

	return 0;
}

/**
 * sm5713_chg_get_cc_current() - read back the constant charge current
 * @chg:	charger state
 * @mA:		returned current in mA
 */
static int sm5713_chg_get_cc_current(struct sm5713_charger *chg, int *mA)
{
	u32 reg;

	if (sm5713_chg_read(chg, SM5713_CHG_CHGCNTL2, &reg))
		return -EIO;

	*mA = SM5713_CHG_CC_MIN_MA +
	      (reg & SM5713_CHG_CHGCNTL2_MASK) * SM5713_CHG_CC_STEP_MA;

	return 0;
}

/**
 * sm5713_chg_get_cc_voltage() - read back the battery regulation voltage
 * @chg:	charger state
 * @uV:		returned voltage in microvolts
 */
static int sm5713_chg_get_cc_voltage(struct sm5713_charger *chg, int *uV)
{
	unsigned int off, mV;
	u32 reg;

	if (sm5713_chg_read(chg, SM5713_CHG_CHGCNTL4, &reg))
		return -EIO;

	off = reg & SM5713_CHG_CHGCNTL4_VMASK;
	if (off <= 3)
		mV = 3700 + 50 * off;			/* 3.70 - 3.85 V */
	else if (off <= 5)
		mV = 3900 + 100 * (off - 4);		/* 3.90 / 4.00 V */
	else
		mV = 4050 + 10 * (off - 6);		/* 4.05 - 4.62 V */

	*uV = mV * 1000;

	return 0;
}

/**
 * sm5713_chg_apply_input_limit() - program the input current limit
 * @chg: charger state
 * @limit: limit in mA
 *
 * Writes the limit and caches it.  A part left in factory mode ignores the
 * register, so leave it alone there rather than pretending the limit took.
 */
static int sm5713_chg_apply_input_limit(struct sm5713_charger *chg,
				       unsigned int limit)
{
	u32 factory, vbuscntl;
	unsigned int code;

	if (limit < 100)
		code = 0;
	else
		code = ((limit - 100) / 25) & SM5713_CHG_VBUSCNTL_MASK;

	if (sm5713_chg_read(chg, SM5713_CHG_FACTORY1, &factory))
		return -EIO;

	if (factory & SM5713_CHG_FACTORY1_IN_FACTORY)
		return -EOPNOTSUPP;

	if (sm5713_chg_read(chg, SM5713_CHG_VBUSCNTL, &vbuscntl))
		return -EIO;

	if ((vbuscntl & SM5713_CHG_VBUSCNTL_MASK) == code) {
		chg->input_limit_ma = limit;
		return 0;
	}

	sm5713_chg_update_bits(chg, SM5713_CHG_VBUSCNTL,
			       SM5713_CHG_VBUSCNTL_MASK, code);
	chg->input_limit_ma = limit;

	dev_info(chg->dev, "input current limit %u mA (VBUSCNTL %#04x)\n",
		 limit, code);

	return 0;
}

/**
 * sm5713_chg_typec_limit() - the current a Type-C source offers
 * @chg: charger state
 *
 * Return: the offer in mA, 0 when there is none above the USB default.
 */
static unsigned int sm5713_chg_typec_limit(struct sm5713_charger *chg)
{
	union power_supply_propval val;

	if (!chg->typec ||
	    power_supply_get_property(chg->typec,
				      POWER_SUPPLY_PROP_CURRENT_MAX, &val))
		return 0;

	return min(val.intval / 1000U, SM5713_CHG_LIMIT_TYPEC);
}

/* With a power delivery contract its current counts, not the resistor's */
static bool sm5713_chg_has_contract(struct sm5713_charger *chg)
{
	union power_supply_propval val;

	return chg->typec &&
	       !power_supply_get_property(chg->typec,
					  POWER_SUPPLY_PROP_USB_TYPE, &val) &&
	       val.intval == POWER_SUPPLY_USB_TYPE_PD;
}

/*
 * The Type-C driver says that the voltage is about to change: take less at once,
 * not at the next poll.
 */
static int sm5713_chg_psy_event(struct notifier_block *nb, unsigned long event,
				void *data)
{
	struct sm5713_charger *chg = container_of(nb, struct sm5713_charger, nb);
	struct power_supply *psy = data;

	if (event == PSY_EVENT_PROP_CHANGED && !chg->suspended &&
	    !strcmp(psy->desc->name, "sm5713-typec"))
		mod_delayed_work(system_highpri_wq, &chg->cable_work, 0);

	return NOTIFY_OK;
}

/*
 * Tell user space about the cable and the charging.  Nothing interrupts us
 * here, and nobody asks again without being told: UPower would believe in mains
 * power for ever after the cable is gone, and the phone would never go to sleep.
 */
static void sm5713_chg_notify(struct sm5713_charger *chg)
{
	struct power_supply *typec = power_supply_get_by_name("sm5713-typec");
	union power_supply_propval val;
	bool tell = false, tell_typec = false;

	mutex_lock(&chg->lock);
	if (!sm5713_chg_refresh(chg)) {
		tell = chg->vbus != chg->told_vbus ||
		       chg->charging != chg->told_charging;
		chg->told_vbus = chg->vbus;
		chg->told_charging = chg->charging;
	}
	if (typec &&
	    !power_supply_get_property(typec, POWER_SUPPLY_PROP_ONLINE, &val)) {
		tell_typec = val.intval != chg->told_typec;
		chg->told_typec = val.intval;
	}
	mutex_unlock(&chg->lock);

	if (tell)
		power_supply_changed(chg->psy);
	if (tell_typec)
		power_supply_changed(typec);
	if (typec)
		power_supply_put(typec);
}

/**
 * sm5713_chg_cable_work() - follow the cable type detected by the MUIC
 * @work: work item
 *
 * A standard downstream port (a PC) may only supply 500 mA, a charging
 * downstream port 1.5 A and a dedicated charger 1.8 A.  Programming one
 * conservative limit for every source either draws too much from a PC or
 * leaves a real charger unused.  A Type-C source may offer more than its data
 * lines tell, a PC port included.
 */
static void sm5713_chg_cable_work(struct work_struct *work)
{
	struct sm5713_charger *chg =
		container_of(to_delayed_work(work), struct sm5713_charger,
			     cable_work);
	union power_supply_propval val;
	unsigned int limit;

	mutex_lock(&chg->lock);

	chg->muic = power_supply_get_by_name("sm5713-muic");
	chg->typec = power_supply_get_by_name("sm5713-typec");

	if (chg->muic) {
		if (power_supply_get_property(chg->muic,
					      POWER_SUPPLY_PROP_USB_TYPE, &val)) {
			limit = SM5713_CHG_LIMIT_SDP;
		} else {
			switch (val.intval) {
			case POWER_SUPPLY_USB_TYPE_DCP:
				limit = SM5713_CHG_LIMIT_DCP;
				break;
			case POWER_SUPPLY_USB_TYPE_CDP:
				limit = SM5713_CHG_LIMIT_CDP;
				break;
			default:
				limit = SM5713_CHG_LIMIT_SDP;
				break;
			}

			if (val.intval != POWER_SUPPLY_USB_TYPE_UNKNOWN)
				limit = max(limit, sm5713_chg_typec_limit(chg));
		}

		if (sm5713_chg_has_contract(chg))
			limit = sm5713_chg_typec_limit(chg);
		if (chg->chip_hot)
			limit = min(limit, SM5713_CHG_LIMIT_CHIP_HOT);

		if (!chg->input_limit_user)
			sm5713_chg_apply_input_limit(chg, limit);
		power_supply_put(chg->muic);
		chg->muic = NULL;
	}
	if (chg->typec) {
		power_supply_put(chg->typec);
		chg->typec = NULL;
	}

	mutex_unlock(&chg->lock);

	if (chg->suspended)
		return;

	sm5713_chg_notify(chg);
	schedule_delayed_work(&chg->cable_work, SM5713_CHG_CABLE_PERIOD);
}

static void sm5713_chg_wdt_work(struct work_struct *work)
{
	struct sm5713_charger *chg =
		container_of(to_delayed_work(work), struct sm5713_charger,
			     wdt_work);

	/* Resume restarts this; the I2C bus is gone while suspended. */
	if (chg->suspended)
		return;

	sm5713_chg_kick_watchdog(chg);
	sm5713_chg_cable_work(&chg->cable_work.work);
	schedule_delayed_work(&chg->wdt_work, SM5713_CHG_WDT_PERIOD);
}

/**
 * sm5713_chg_set_otg_boost() - output 5 V on VBUS for a host-mode accessory
 * @chg:	charger state
 * @on:		true to enter USB OTG mode, false to return to charging
 *
 * The keyboard, stick or hub on the other end of an OTG cable is powered from
 * this boost, so without it the accessory stays completely dead.  Charging and
 * boosting are mutually exclusive, hence the operation mode switch.
 */
static int sm5713_chg_set_otg_boost(struct sm5713_charger *chg, bool on)
{
	int ret;

	mutex_lock(&chg->lock);

	if (on) {
		ret = sm5713_chg_update_bits(chg, SM5713_CHG_BSTCNTL1,
					     GENMASK(7, 0),
					     SM5713_CHG_BSTOUT_5100MV |
					     SM5713_CHG_OTG_CURRENT_900MA);
		if (!ret)
			ret = sm5713_chg_update_bits(chg,
						     SM5713_CHG_CNTL2,
						     SM5713_CHG_CNTL2_MODE_MASK,
						     SM5713_CHG_OP_MODE_USB_OTG);
	} else {
		ret = sm5713_chg_update_bits(chg, SM5713_CHG_CNTL2,
					     SM5713_CHG_CNTL2_MODE_MASK,
					     SM5713_CHG_OP_MODE_CHG_VBUS);
	}

	if (!ret)
		chg->otg = on;

	mutex_unlock(&chg->lock);

	if (!ret && !on)
		sm5713_chg_kick_watchdog(chg);

	dev_info(chg->dev, "otg boost %s\n", on ? "on (5.1 V)" : "off");

	return ret;
}

static ssize_t sm5713_chg_otg_write(struct file *file,
				    const char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct sm5713_charger *chg = s->private;
	unsigned int value;
	char buf[8];

	if (count == 0 || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';

	if (kstrtouint(buf, 0, &value))
		return -EINVAL;

	if (sm5713_chg_set_otg_boost(chg, value))
		return -EIO;

	return count;
}

static int sm5713_chg_vbus_enable(struct regulator_dev *rdev)
{
	return sm5713_chg_set_otg_boost(rdev_get_drvdata(rdev), true);
}

static int sm5713_chg_vbus_disable(struct regulator_dev *rdev)
{
	return sm5713_chg_set_otg_boost(rdev_get_drvdata(rdev), false);
}

static int sm5713_chg_vbus_is_enabled(struct regulator_dev *rdev)
{
	struct sm5713_charger *chg = rdev_get_drvdata(rdev);

	return chg->otg;
}

static const struct regulator_ops sm5713_chg_vbus_ops = {
	.enable		= sm5713_chg_vbus_enable,
	.disable	= sm5713_chg_vbus_disable,
	.is_enabled	= sm5713_chg_vbus_is_enabled,
};

static const struct regulator_desc sm5713_chg_vbus_desc = {
	.name		= "sm5713-otg-vbus",
	.of_match	= "usb-otg-vbus",
	.ops		= &sm5713_chg_vbus_ops,
	.type		= REGULATOR_VOLTAGE,
	.owner		= THIS_MODULE,
	.fixed_uV	= 5100000,
	.n_voltages	= 1,
};

static int sm5713_chg_otg_show(struct seq_file *s, void *unused)
{
	struct sm5713_charger *chg = s->private;
	u32 cntl2 = 0, bst = 0;

	mutex_lock(&chg->lock);
	sm5713_chg_read(chg, SM5713_CHG_CNTL2, &cntl2);
	sm5713_chg_read(chg, SM5713_CHG_BSTCNTL1, &bst);
	mutex_unlock(&chg->lock);

	seq_printf(s, "cntl2=%#04x (mode %#x) bstcntl1=%#04x vbus=%d\n",
		   cntl2, (unsigned int)(cntl2 & SM5713_CHG_CNTL2_MODE_MASK),
		   bst, chg->vbus);

	return 0;
}
static int sm5713_chg_otg_open(struct inode *inode, struct file *file)
{
	return single_open(file, sm5713_chg_otg_show, inode->i_private);
}

static const struct file_operations sm5713_chg_otg_fops = {
	.owner		= THIS_MODULE,
	.open		= sm5713_chg_otg_open,
	.read		= seq_read,
	.write		= sm5713_chg_otg_write,
	.llseek		= seq_lseek,
	.release	= single_release,
};

static int sm5713_chg_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct sm5713_charger *chg = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&chg->lock);
	if (sm5713_chg_refresh(chg)) {
		ret = -EIO;
		goto out;
	}

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (chg->charging)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if (chg->vbus)
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = chg->vbus;
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = chg->vbus;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		if (chg->wdt_expired)
			val->intval = POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE;
		else if (chg->zone == SM5713_ZONE_HOT)
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (chg->zone == SM5713_ZONE_FREEZING)
			val->intval = POWER_SUPPLY_HEALTH_COLD;
		else
			val->intval = chg->health;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		if (chg->zone == SM5713_ZONE_UNKNOWN)
			ret = -ENODATA;
		else
			val->intval = chg->temp;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = chg->charging ?
			POWER_SUPPLY_CHARGE_TYPE_FAST :
			POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = chg->input_limit_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = sm5713_chg_get_cc_current(chg, &val->intval);
		if (!ret)
			val->intval *= 1000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = sm5713_chg_get_cc_voltage(chg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = chg->end_threshold;
		break;
	default:
		ret = -EINVAL;
		break;
	}

out:
	mutex_unlock(&chg->lock);
	return ret;
}

static int sm5713_chg_set_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   const union power_supply_propval *val)
{
	struct sm5713_charger *chg = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&chg->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = sm5713_chg_apply_input_limit(chg,
						   val->intval / 1000);
		if (!ret)
			chg->input_limit_user = true;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = sm5713_chg_set_cc_current(chg, val->intval / 1000);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (val->intval < 0 || val->intval > 100) {
			ret = -ERANGE;
			break;
		}
		chg->end_threshold = val->intval;
		/* Apply the new decision now rather than at the next kick. */
		if (!chg->otg)
			__sm5713_chg_apply(chg);
		dev_info(chg->dev, "charge limit %u%% (%s)\n",
			 chg->end_threshold,
			 chg->limit_active ? "inhibit" : "allow");
		break;
	default:
		ret = -EINVAL;
		break;
	}

	mutex_unlock(&chg->lock);

	return ret;
}

static int sm5713_chg_property_is_writeable(struct power_supply *psy,
					    enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return 1;
	default:
		return 0;
	}
}

static enum power_supply_property sm5713_chg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc sm5713_chg_desc = {
	.name		= "sm5713-charger",
	.type		= POWER_SUPPLY_TYPE_MAINS,
	.properties	= sm5713_chg_props,
	.num_properties	= ARRAY_SIZE(sm5713_chg_props),
	.get_property	= sm5713_chg_get_property,
	.set_property	= sm5713_chg_set_property,
	.property_is_writeable = sm5713_chg_property_is_writeable,
};

static const struct regmap_config sm5713_chg_regmap_config = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= SM5713_CHG_DEVICEID,
};

static int sm5713_chg_parse_ntc(struct sm5713_charger *chg,
				struct sm5713_ntc *ntc, const char *channel,
				const char *prop)
{
	int i, n;

	ntc->chan = devm_iio_channel_get(chg->dev, channel);
	if (IS_ERR(ntc->chan))
		return dev_err_probe(chg->dev, PTR_ERR(ntc->chan),
				     "no %s channel\n", channel);

	n = device_property_count_u32(chg->dev, prop);
	if (n < 4 || n % 2)
		return dev_err_probe(chg->dev, -EINVAL, "bad %s\n", prop);

	ntc->curve = devm_kcalloc(chg->dev, n / 2, sizeof(*ntc->curve),
				  GFP_KERNEL);
	if (!ntc->curve)
		return -ENOMEM;
	ntc->points = n / 2;

	/* <adc temp> pairs, the layout of struct sm5713_ntc_point */
	n = device_property_read_u32_array(chg->dev, prop, (u32 *)ntc->curve, n);
	if (n)
		return n;

	for (i = 1; i < ntc->points; i++)
		if (ntc->curve[i].adc <= ntc->curve[i - 1].adc ||
		    ntc->curve[i].temp >= ntc->curve[i - 1].temp)
			return dev_err_probe(chg->dev, -EINVAL,
					     "%s is not monotonic\n", prop);

	return 0;
}

/* The voltage that the boot chain programmed is the most ever used. */
static int sm5713_chg_read_ceilings(struct sm5713_charger *chg)
{
	int ret;
	u32 val;

	chg->cc_max_ma = SM5713_CHG_CC_MAX_MA;

	ret = sm5713_chg_read(chg, SM5713_CHG_CHGCNTL4, &val);
	if (ret)
		return ret;
	chg->float_code = min(val & SM5713_CHG_CHGCNTL4_VMASK,
			      SM5713_CHG_FLOAT_CODE(SM5713_CHG_FLOAT_MAX_MV));

	return 0;
}

static int sm5713_chg_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct regulator_config reg_cfg = {};
	struct regulator_dev *rdev;
	struct sm5713_charger *chg;
	u32 id;
	int ret;

	chg = devm_kzalloc(&client->dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = &client->dev;
	mutex_init(&chg->lock);
	INIT_DELAYED_WORK(&chg->wdt_work, sm5713_chg_wdt_work);
	INIT_DELAYED_WORK(&chg->limit_work, sm5713_chg_limit_work);
	INIT_DELAYED_WORK(&chg->cable_work, sm5713_chg_cable_work);

	chg->regmap = devm_regmap_init_i2c(client, &sm5713_chg_regmap_config);
	if (IS_ERR(chg->regmap))
		return dev_err_probe(&client->dev, PTR_ERR(chg->regmap),
				     "Failed to init register map\n");

	ret = sm5713_chg_read(chg, SM5713_CHG_DEVICEID, &id);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "Failed to read device ID\n");

	/* Without these the driver stays away and the charger watchdog lapses */
	ret = sm5713_chg_parse_ntc(chg, &chg->bat_ntc, "battery-temp",
				   "siliconmitus,battery-ntc-table");
	if (ret)
		return ret;
	if (device_property_present(chg->dev, "siliconmitus,charger-ntc-table")) {
		ret = sm5713_chg_parse_ntc(chg, &chg->chip_ntc, "charger-temp",
					   "siliconmitus,charger-ntc-table");
		if (ret)
			return ret;
	}
	ret = sm5713_chg_read_ceilings(chg);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "Failed to read the charge limits\n");

	dev_info(&client->dev, "SM5713 charger, device ID %#04x\n", id);

	psy_cfg.drv_data = chg;
	psy_cfg.fwnode = dev_fwnode(&client->dev);
	chg->psy = devm_power_supply_register(&client->dev, &sm5713_chg_desc,
					      &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(&client->dev, PTR_ERR(chg->psy),
				     "Failed to register power supply\n");

	i2c_set_clientdata(client, chg);

	if (IS_ENABLED(CONFIG_LEDS_CLASS)) {
		chg->torch.name = "white:torch";
		chg->torch.max_brightness = SM5713_CHG_FLED_TORCH_MAX;
		chg->torch.brightness_set_blocking = sm5713_chg_torch_set;
		chg->torch.flags = LED_CORE_SUSPENDRESUME;
		ret = devm_led_classdev_register(&client->dev, &chg->torch);
		if (ret)
			return dev_err_probe(&client->dev, ret,
					     "Failed to register the torch\n");
	}

	reg_cfg.dev = &client->dev;
	reg_cfg.driver_data = chg;
	rdev = devm_regulator_register(&client->dev, &sm5713_chg_vbus_desc,
				       &reg_cfg);
	if (IS_ERR(rdev))
		return dev_err_probe(&client->dev, PTR_ERR(rdev),
				     "Failed to register the OTG supply\n");

	debugfs_create_file("otg_boost", 0644, NULL, chg,
			    &sm5713_chg_otg_fops);

	chg->nb.notifier_call = sm5713_chg_psy_event;
	ret = power_supply_reg_notifier(&chg->nb);
	if (ret)
		return ret;

	sm5713_chg_kick_watchdog(chg);
	sm5713_chg_cable_work(&chg->cable_work.work);
	schedule_delayed_work(&chg->wdt_work, SM5713_CHG_WDT_PERIOD);
	if (!chg->suspended)
		schedule_delayed_work(&chg->limit_work,
				      SM5713_CHG_CABLE_PERIOD);

	return 0;
}

/*
 * System sleep.  The I2C adapter is suspended, so nobody can watch the battery
 * temperature.  The charger's own watchdog is left armed on purpose: it ends
 * charging within 90 s, and the first kick after resume starts it again.
 */
static int sm5713_chg_suspend(struct device *dev)
{
	struct sm5713_charger *chg = dev_get_drvdata(dev);

	chg->suspended = true;
	cancel_delayed_work_sync(&chg->wdt_work);
	cancel_delayed_work_sync(&chg->cable_work);
	cancel_delayed_work_sync(&chg->limit_work);

	return 0;
}

static int sm5713_chg_resume(struct device *dev)
{
	struct sm5713_charger *chg = dev_get_drvdata(dev);

	chg->suspended = false;
	schedule_delayed_work(&chg->wdt_work, 0);
	schedule_delayed_work(&chg->limit_work, SM5713_CHG_CABLE_PERIOD);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sm5713_chg_pm_ops, sm5713_chg_suspend,
				sm5713_chg_resume);

static void sm5713_chg_remove(struct i2c_client *client)
{
	struct sm5713_charger *chg = i2c_get_clientdata(client);

	power_supply_unreg_notifier(&chg->nb);
	debugfs_lookup_and_remove("otg_boost", NULL);
	cancel_delayed_work_sync(&chg->cable_work);
	cancel_delayed_work_sync(&chg->wdt_work);
	cancel_delayed_work_sync(&chg->limit_work);
}

static const struct of_device_id sm5713_chg_of_match[] = {
	{ .compatible = "samsung,sm5713-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5713_chg_of_match);

static const struct i2c_device_id sm5713_chg_i2c_id[] = {
	{ "sm5713-charger" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sm5713_chg_i2c_id);

static struct i2c_driver sm5713_chg_driver = {
	.driver = {
		.name = "sm5713-charger",
		.of_match_table = sm5713_chg_of_match,
		.pm = pm_ptr(&sm5713_chg_pm_ops),
	},
	.probe = sm5713_chg_probe,
	.remove = sm5713_chg_remove,
	.id_table = sm5713_chg_i2c_id,
};
module_i2c_driver(sm5713_chg_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5713 charger driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
