// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 000exploit <illialoo99@gmail.com>
 *
 * OnePlus DASH MCU controller driver.
 *
 * Clean-room implementation of the DASH MCU protocol, based on observed
 * device behavior and protocol documentation; no vendor driver code was
 * copied.  Drives the board MCU over AP_CLK/AP_DATA and reports charger
 * state through the power supply framework.
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

/*
 * Runtime protocol values, see DASH-PROTOCOL.md.
 */
#define DASHMCU_REPLY_ALLOW_DATA	0x02
#define DASHMCU_REPLY_REJECT_DATA	0x11

#define DASHMCU_BYTE_PRESENT		0x52
#define DASHMCU_BYTE_ABSENT		0x54
#define DASHMCU_BYTE_ALLOW_READING	0x58
#define DASHMCU_BYTE_FULL_A		0x59
#define DASHMCU_BYTE_FULL_B		0x5a
#define DASHMCU_BYTE_ADAPTER_FW		0x5b
#define DASHMCU_BYTE_TEMP_OVER		0x5c
#define DASHMCU_BYTE_BTB_TEMP_OVER	0x5d

#define DASHMCU_DEFAULT_SOC_MAX		85
#define DASHMCU_DEFAULT_TEMP_MIN	165
#define DASHMCU_DEFAULT_TEMP_MAX	430
#define DASHMCU_HARD_TEMP_MAX		450
/* Safe USB DCP default; boards with a higher-rated DASH path override in DT. */
#define DASHMCU_DEFAULT_ICL_UA		1500000
#define DASHMCU_MAX_ICL_UA		4800000
#define DASHMCU_VOLTAGE_MAX_UV		5000000

#define DASHMCU_WATCHDOG_MS		15000
#define DASHMCU_RETRIGGER_MS		200
#define DASHMCU_RETRIGGER_COUNT		4
#define DASHMCU_FW_UPDATE_DELAY_MS	2200

#define DASHMCU_FW_MAX_SIZE		(64 * 1024)
#define DASHMCU_FW_HEADER_SIZE		2
#define DASHMCU_FW_CHUNK_SIZE		16
#define DASHMCU_FW_LEGACY_RECORD_SIZE	34
#define DASHMCU_FW_LEGACY_DATA_SIZE	32
#define DASHMCU_FW_N76E_RECORD_SIZE	18
#define DASHMCU_FW_N76E_DATA_SIZE	16

/*
 * STM8 app image lives at 0x8800..0x9fff.  The lower 2 KiB of the 8 KiB
 * flash (0x8000..0x87ff) contains the MCU bootloader; record-32 updates
 * must never touch it.  The N76E layout uses a different memory map and
 * is validated separately.
 */
#define DASHMCU_FW_STM8_APP_START	0x8800
#define DASHMCU_FW_STM8_APP_END		0xa000
#define DASHMCU_FW_STM8_FOOTER		0x9fe0

enum dashmcu_fw_format {
	DASHMCU_FW_FORMAT_NONE = 0,
	DASHMCU_FW_FORMAT_RECORD32,
	DASHMCU_FW_FORMAT_RECORD16,
};

struct dashmcu_fw_layout {
	size_t record_size;
	size_t data_size;
	unsigned int records;
	u32 start_addr;
	u32 end_addr;
};

enum dashmcu_fw_status {
	DASHMCU_FW_STATUS_NONE = 0,
	DASHMCU_FW_STATUS_STORED,
	DASHMCU_FW_STATUS_UPDATING,
	DASHMCU_FW_STATUS_READY,
	DASHMCU_FW_STATUS_FAILED,
};

/*
 * Legacy /dev/dash firmware-loading ABI.  Only registered when explicitly
 * requested through device tree or the dashmcu.compat_dashd command line
 * parameter.  Only firmware uploads are supported; all legacy control
 * ioctls are intentionally mocked and the kernel always owns the DASH
 * protocol state machine.
 */
#define DASH_IOC_MAGIC			0xff
#define DASH_NOTIFY_FIRMWARE_UPDATE	_IO(DASH_IOC_MAGIC, 1)

static int dashmcu_compat_dashd = -1;
module_param_named(compat_dashd, dashmcu_compat_dashd, int, 0444);
MODULE_PARM_DESC(compat_dashd,
		 "Register legacy /dev/dash firmware upload node (-1: DT, 0: off, 1: on); control ioctls are ignored");

static bool dashmcu_enabled = true;
module_param_named(enabled, dashmcu_enabled, bool, 0444);
MODULE_PARM_DESC(enabled,
		 "Enable DASH MCU sessions by default (0 disables them, default: 1)");

struct dashmcu {
	struct device *dev;
	struct i2c_client *client;

	struct power_supply *battery_psy;
	struct power_supply *usb_psy;
	struct power_supply *dash_psy;
	struct power_supply_desc dash_psy_desc;
	struct notifier_block psy_nb;

	struct gpio_desc *mcu_en;
	struct gpio_desc *usb_sw1;
	struct gpio_desc *usb_sw2;
	struct gpio_desc *ap_clk;
	struct gpio_desc *ap_data;

	struct pinctrl *pinctrl;
	struct pinctrl_state *pinctrl_default;
	struct pinctrl_state *pinctrl_data_active;
	struct pinctrl_state *pinctrl_data_suspend;

	int irq;
	struct mutex lock;		/* serializes state and bit-banging */
	struct mutex irq_mutex;		/* serializes arm/disarm users */
	spinlock_t irq_state_lock;	/* protects irq_armed */
	bool irq_armed;
	bool irq_requested;
	bool removing;

	struct workqueue_struct *wq;
	struct work_struct irq_work;
	struct delayed_work check_work;
	struct delayed_work retrigger_work;
	struct delayed_work watchdog_work;
	struct delayed_work fw_update_work;

	unsigned int soc_max;
	int temp_min;
	int temp_max;
	int dash_icl_ua;
	u8 reply_device_type;
	bool icl_voted;
	int saved_typec_role;
	bool typec_role_saved;

	bool session_active;
	bool usb_switch_on;
	bool dash_present;
	bool fast_chg_started;
	bool switch_to_normal;
	bool normal_to_warm;
	bool stopped;
	unsigned int retrigger_count;
	bool awake;

	bool compat_dashd;
	bool enabled;
	int fw_status;
	int fw_format;
	bool sysfs_created;

	atomic_t irq_count;
	int last_mcu_byte;

	unsigned char *fw_blob;
	size_t fw_len;
	unsigned char *fw_upload;
	size_t fw_upload_len;

	struct miscdevice misc;
	bool misc_registered;
	wait_queue_head_t read_wq;
};

static const char *const dashmcu_psy_name = "dashmcu";

static int dashmcu_get_prop_from_psy(struct dashmcu *d,
				     struct power_supply *psy,
				     enum power_supply_property prop,
				     union power_supply_propval *val)
{
	int ret;

	if (!psy)
		return -ENODEV;

	ret = power_supply_get_property(psy, prop, val);
	if (ret)
		dev_dbg(d->dev, "failed to read prop %d: %d\n", prop, ret);

	return ret;
}

/*
 * Charge control helpers.
 */
static void dashmcu_vote_icl_locked(struct dashmcu *d)
{
	union power_supply_propval val = {
		.intval = d->dash_icl_ua,
	};
	int ret;

	ret = power_supply_set_property(d->usb_psy,
					POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
					&val);
	if (ret) {
		dev_dbg(d->dev, "failed to set DASH input current limit: %d\n",
			ret);
		return;
	}

	d->icl_voted = true;
}

static void dashmcu_unvote_icl_locked(struct dashmcu *d)
{
	union power_supply_propval val = {
		.intval = -1,
	};
	int ret;

	if (!d->icl_voted)
		return;

	ret = power_supply_set_property(d->usb_psy,
					POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
					&val);
	if (ret)
		dev_dbg(d->dev, "failed to clear DASH input current vote: %d\n",
			ret);

	d->icl_voted = false;
}

static void dashmcu_set_typec_role_locked(struct dashmcu *d, int role)
{
	union power_supply_propval val = {
		.intval = role,
	};
	int ret;

	ret = power_supply_set_property(d->usb_psy,
					POWER_SUPPLY_PROP_TYPEC_POWER_ROLE,
					&val);
	if (ret)
		dev_dbg(d->dev, "failed to set Type-C role %d: %d\n",
			role, ret);
}

static void dashmcu_force_sink_locked(struct dashmcu *d)
{
	union power_supply_propval val;

	if (!d->typec_role_saved &&
	    !dashmcu_get_prop_from_psy(d, d->usb_psy,
				       POWER_SUPPLY_PROP_TYPEC_POWER_ROLE,
				       &val)) {
		d->saved_typec_role = val.intval;
		d->typec_role_saved = true;
	}

	dashmcu_set_typec_role_locked(d, POWER_SUPPLY_TYPEC_PR_SINK);
}

static void dashmcu_restore_typec_role_locked(struct dashmcu *d)
{
	int role = d->typec_role_saved ? d->saved_typec_role :
					 POWER_SUPPLY_TYPEC_PR_DUAL;

	dashmcu_set_typec_role_locked(d, role);
	d->typec_role_saved = false;
}

static void dashmcu_hold_wake_locked(struct dashmcu *d)
{
	if (d->awake)
		return;

	pm_stay_awake(d->dev);
	d->awake = true;
}

static void dashmcu_release_wake_locked(struct dashmcu *d)
{
	if (!d->awake)
		return;

	pm_relax(d->dev);
	d->awake = false;
}

static void dashmcu_notify_changed(struct dashmcu *d)
{
	if (d->dash_psy)
		power_supply_changed(d->dash_psy);
}

/*
 * Hardware access.  All functions below must be called with d->lock held.
 */
static int dashmcu_data_active_locked(struct dashmcu *d)
{
	int ret;

	gpiod_direction_input(d->ap_data);
	ret = pinctrl_select_state(d->pinctrl, d->pinctrl_data_active);
	if (ret) {
		dev_err(d->dev, "failed to select AP data active state: %d\n",
			ret);
		return ret;
	}

	return 0;
}

static irqreturn_t dashmcu_irq(int irq, void *data);
static void dashmcu_irq_release_locked(struct dashmcu *d);

static void dashmcu_data_suspend_locked(struct dashmcu *d)
{
	int ret;

	/*
	 * The data line is used as an interrupt source while idle.  Release
	 * the IRQ before switching it to an output so gpiolib does not keep
	 * the line tied to the interrupt controller.
	 */
	dashmcu_irq_release_locked(d);
	gpiod_direction_output(d->ap_data, 0);
	ret = pinctrl_select_state(d->pinctrl, d->pinctrl_data_suspend);
	if (ret)
		dev_dbg(d->dev, "failed to select AP data suspend state: %d\n",
			ret);
}

static void dashmcu_irq_release_locked(struct dashmcu *d)
{
	unsigned long flags;
	bool requested;

	mutex_lock(&d->irq_mutex);
	spin_lock_irqsave(&d->irq_state_lock, flags);
	d->irq_armed = false;
	requested = d->irq_requested;
	d->irq_requested = false;
	spin_unlock_irqrestore(&d->irq_state_lock, flags);
	if (requested)
		free_irq(d->irq, d);
	mutex_unlock(&d->irq_mutex);
}

static int dashmcu_arm_irq_locked(struct dashmcu *d)
{
	unsigned long flags;
	int ret;

	if (d->removing)
		return -ENODEV;

	spin_lock_irqsave(&d->irq_state_lock, flags);
	if (d->irq_armed) {
		spin_unlock_irqrestore(&d->irq_state_lock, flags);
		return 0;
	}
	spin_unlock_irqrestore(&d->irq_state_lock, flags);

	ret = dashmcu_data_active_locked(d);
	if (ret)
		return ret;

	/* Let the MCU see the rising clock edge before the IRQ is armed. */
	gpiod_set_value_cansleep(d->ap_clk, 0);
	usleep_range(10000, 10001);
	gpiod_set_value_cansleep(d->ap_clk, 1);

	mutex_lock(&d->irq_mutex);
	if (d->removing) {
		mutex_unlock(&d->irq_mutex);
		return -ENODEV;
	}

	spin_lock_irqsave(&d->irq_state_lock, flags);
	if (d->irq_armed) {
		spin_unlock_irqrestore(&d->irq_state_lock, flags);
		mutex_unlock(&d->irq_mutex);
		return 0;
	}
	d->irq_armed = true;
	spin_unlock_irqrestore(&d->irq_state_lock, flags);

	if (!d->irq_requested) {
		ret = request_irq(d->irq, dashmcu_irq, IRQF_TRIGGER_RISING,
				  "dashmcu", d);
		if (ret) {
			spin_lock_irqsave(&d->irq_state_lock, flags);
			d->irq_armed = false;
			spin_unlock_irqrestore(&d->irq_state_lock, flags);
			mutex_unlock(&d->irq_mutex);
			dev_err(d->dev, "failed to request AP data IRQ: %d\n",
				ret);
			return ret;
		}
		d->irq_requested = true;
	}
	mutex_unlock(&d->irq_mutex);
	return 0;
}

/* Read one 7-bit frame, MSB first, clocked by AP_CLK. */
static u8 dashmcu_read_byte_locked(struct dashmcu *d)
{
	unsigned int i;
	u8 data = 0;
	int bit;

	/*
	 * The MCU needs a short setup delay after raising AP_DATA before the
	 * first clock edge; the stock driver gets it from a 25 ms sleep in
	 * its IRQ work before waking the reader.  Without it the last bits
	 * of the frame can be sampled during a transition.
	 */
	usleep_range(25000, 25001);

	for (i = 0; i < 7; i++) {
		gpiod_set_value_cansleep(d->ap_clk, 0);
		usleep_range(1000, 1001);
		gpiod_set_value_cansleep(d->ap_clk, 1);
		usleep_range(19000, 19001);
		bit = gpiod_get_value_cansleep(d->ap_data);
		data |= (u8)(!!bit) << (6 - i);
	}

	return data;
}

/* Write one 3-bit frame: data bit 1, data bit 0, device type. */
static void dashmcu_write_byte_locked(struct dashmcu *d, u8 data)
{
	unsigned int i;
	int value;

	usleep_range(2000, 2001);
	dashmcu_data_suspend_locked(d);

	for (i = 0; i < 3; i++) {
		if (i == 0)
			value = !!(data & BIT(1));
		else if (i == 1)
			value = !!(data & BIT(0));
		else
			value = d->reply_device_type;

		gpiod_set_value_cansleep(d->ap_data, value);
		gpiod_set_value_cansleep(d->ap_clk, 0);
		usleep_range(1000, 1001);
		gpiod_set_value_cansleep(d->ap_clk, 1);
		usleep_range(19000, 19001);
	}
}

static void dashmcu_mcu_init_locked(struct dashmcu *d)
{
	gpiod_set_value_cansleep(d->ap_clk, 0);
	usleep_range(1000, 1001);
	gpiod_set_value_cansleep(d->mcu_en, 1);
	usleep_range(1000, 1001);
	gpiod_set_value_cansleep(d->mcu_en, 0);
}

static void dashmcu_mux_disable_locked(struct dashmcu *d)
{
	gpiod_set_value_cansleep(d->usb_sw1, 0);
	gpiod_set_value_cansleep(d->usb_sw2, 0);
	gpiod_set_value_cansleep(d->mcu_en, 0);
	d->usb_switch_on = false;
}

static void dashmcu_mux_enable_locked(struct dashmcu *d)
{
	/* Keep the MCU reset pulse after the data switch settles. */
	gpiod_set_value_cansleep(d->mcu_en, 1);
	usleep_range(10000, 10001);
	gpiod_set_value_cansleep(d->usb_sw1, 1);
	gpiod_set_value_cansleep(d->usb_sw2, 1);
	usleep_range(10000, 10001);
	gpiod_set_value_cansleep(d->mcu_en, 1);
	usleep_range(10000, 10001);
	gpiod_set_value_cansleep(d->mcu_en, 0);
	usleep_range(5000, 5001);
	d->usb_switch_on = true;
}

/*
 * Stop the byte protocol but leave the USB data switch and Type-C role
 * untouched.  On this platform the normal charger path only stays alive
 * while D+/D- are routed to the MCU; turning the switch off makes PMIC
 * suspend USBIN.  The transport is torn down only on USB removal.
 */
static void dashmcu_stop_protocol_locked(struct dashmcu *d)
{
	cancel_delayed_work(&d->retrigger_work);
	cancel_delayed_work(&d->watchdog_work);

	if (d->session_active)
		d->session_active = false;
	dashmcu_irq_release_locked(d);
	dashmcu_data_active_locked(d);
}

static void dashmcu_stop_transport_locked(struct dashmcu *d)
{
	dashmcu_stop_protocol_locked(d);
	if (d->usb_switch_on)
		dashmcu_mux_disable_locked(d);
	dashmcu_restore_typec_role_locked(d);

	/*
	 * Return D+/D- to the normal path before dropping the DASH ICL
	 * vote and restarting PMIC AICL, so AICL ramps against the normal
	 * DCP adapter state rather than the tail of the DASH session.
	 */
	usleep_range(100000, 101000);
	dashmcu_unvote_icl_locked(d);
}

static void dashmcu_clear_protocol_locked(struct dashmcu *d, bool clear_latches)
{
	d->dash_present = false;
	d->fast_chg_started = false;

	if (!clear_latches)
		return;

	d->switch_to_normal = false;
	d->normal_to_warm = false;
	d->stopped = false;
	d->retrigger_count = 0;
}

static int dashmcu_start_session_locked(struct dashmcu *d)
{
	union power_supply_propval val;
	int real_type = -EINVAL;
	int usb_type = -EINVAL;
	int capacity = -EINVAL;
	int temp = -EINVAL;
	int ret;

	if (d->session_active)
		return 0;
	if (!d->enabled)
		return -ENODEV;

	if (!dashmcu_get_prop_from_psy(d, d->usb_psy,
				       POWER_SUPPLY_PROP_REAL_TYPE, &val))
		real_type = val.intval;
	if (!dashmcu_get_prop_from_psy(d, d->usb_psy,
				       POWER_SUPPLY_PROP_TYPE, &val))
		usb_type = val.intval;
	if (!dashmcu_get_prop_from_psy(d, d->battery_psy,
				       POWER_SUPPLY_PROP_CAPACITY, &val))
		capacity = val.intval;
	if (!dashmcu_get_prop_from_psy(d, d->battery_psy,
				       POWER_SUPPLY_PROP_TEMP, &val))
		temp = val.intval;

	dev_info(d->dev,
		 "starting DASH session: real_type=%d usb_type=%d cap=%d temp=%d\n",
		 real_type, usb_type, capacity, temp);

	dashmcu_force_sink_locked(d);

	d->dash_present = false;
	d->fast_chg_started = false;
	d->retrigger_count = 0;
	atomic_set(&d->irq_count, 0);
	d->last_mcu_byte = -1;

	/*
	 * Arm the IRQ before the MCU reset pulse in the mux sequence so a
	 * response produced immediately after reset is not missed.
	 */
	ret = dashmcu_arm_irq_locked(d);
	if (ret)
		goto err;

	dashmcu_mux_enable_locked(d);
	d->session_active = true;

	dev_info(d->dev,
		 "DASH session armed: irq=%d irq_count=%u last_byte=%d ap_data=%d\n",
		 d->irq, atomic_read(&d->irq_count), d->last_mcu_byte,
		 gpiod_get_value_cansleep(d->ap_data));

	mod_delayed_work(d->wq, &d->retrigger_work,
			 msecs_to_jiffies(DASHMCU_RETRIGGER_MS));
	dashmcu_notify_changed(d);
	return 0;

err:
	dashmcu_stop_transport_locked(d);
	return ret;
}

/*
 * Protocol notifications.  These implement the effects of the MCU
 * notifications described in DASH-PROTOCOL.md for the kernel state machine.
 * The legacy /dev/dash ioctl interface is intentionally mocked and never
 * calls these helpers.
 */
static void dashmcu_notify_fast_present_locked(struct dashmcu *d, int sub)
{
	switch (sub) {
	case 1:
		d->dash_present = true;
		d->normal_to_warm = false;
		dashmcu_hold_wake_locked(d);
		mod_delayed_work(d->wq, &d->watchdog_work,
				 msecs_to_jiffies(DASHMCU_WATCHDOG_MS));
		break;
	case 2:
		dashmcu_write_byte_locked(d, DASHMCU_REPLY_REJECT_DATA);
		d->stopped = true;
		d->dash_present = false;
		dashmcu_stop_transport_locked(d);
		dashmcu_release_wake_locked(d);
		break;
	case 3:
		d->dash_present = true;
		/*
		 * Raise the limit (and apply the charger AICL tuning)
		 * before allowing the MCU/adapter to enable high current.
		 */
		dashmcu_vote_icl_locked(d);
		dashmcu_write_byte_locked(d, DASHMCU_REPLY_ALLOW_DATA);
		d->fast_chg_started = true;
		break;
	default:
		dev_warn(d->dev, "unknown FAST_PRESENT subcommand %d\n", sub);
		break;
	}

	dashmcu_notify_changed(d);
}

static void dashmcu_notify_fast_absent_locked(struct dashmcu *d, int sub)
{
	switch (sub) {
	case 1:
		dev_info(d->dev, "DASH absent reported\n");
		d->fast_chg_started = false;
		d->switch_to_normal = false;
		d->normal_to_warm = false;
		d->stopped = true;
		dashmcu_write_byte_locked(d,
					  DASHMCU_REPLY_REJECT_DATA);
		dashmcu_stop_transport_locked(d);
		break;
	case 2:
		d->dash_present = false;
		dashmcu_release_wake_locked(d);
		break;
	default:
		dev_warn(d->dev, "unknown FAST_ABSENT subcommand %d\n", sub);
		break;
	}

	dashmcu_notify_changed(d);
}

static void dashmcu_notify_allow_reading_locked(struct dashmcu *d)
{
	d->fast_chg_started = true;

	if (d->battery_psy)
		power_supply_changed(d->battery_psy);

	mod_delayed_work(d->wq, &d->watchdog_work,
			 msecs_to_jiffies(DASHMCU_WATCHDOG_MS));
	dashmcu_write_byte_locked(d, DASHMCU_REPLY_ALLOW_DATA);
	dashmcu_notify_changed(d);
}

static void dashmcu_notify_btb_temp_over_locked(struct dashmcu *d)
{
	mod_delayed_work(d->wq, &d->watchdog_work,
			 msecs_to_jiffies(DASHMCU_WATCHDOG_MS));
	dashmcu_write_byte_locked(d, DASHMCU_REPLY_ALLOW_DATA);
}

static void dashmcu_notify_full_locked(struct dashmcu *d, int sub)
{
	if (sub == 1) {
		dev_info(d->dev, "DASH full reported, switching to normal\n");
		d->stopped = true;
		dashmcu_stop_transport_locked(d);
	} else if (sub == 2) {
		d->switch_to_normal = true;
		d->fast_chg_started = false;
		d->stopped = true;
		dashmcu_release_wake_locked(d);
	} else {
		dev_warn(d->dev, "unknown FULL subcommand %d\n", sub);
	}

	dashmcu_notify_changed(d);
}

static void dashmcu_notify_temp_over_locked(struct dashmcu *d, int sub)
{
	if (sub == 1) {
		dev_info(d->dev, "DASH temp over reported, switching to normal\n");
		d->stopped = true;
		dashmcu_stop_transport_locked(d);
	} else if (sub == 2) {
		d->normal_to_warm = true;
		d->fast_chg_started = false;
		d->dash_present = false;
		d->stopped = true;
		dashmcu_release_wake_locked(d);
	} else {
		dev_warn(d->dev, "unknown TEMP_OVER subcommand %d\n", sub);
	}

	dashmcu_notify_changed(d);
}

static void dashmcu_notify_adapter_update_locked(struct dashmcu *d, int sub)
{
	if (sub == 1) {
		dev_info(d->dev, "adapter firmware update requested\n");
	} else if (sub == 2) {
		d->fast_chg_started = false;
		d->dash_present = true;
		dashmcu_write_byte_locked(d, DASHMCU_REPLY_ALLOW_DATA);

		/*
		 * Adapter firmware is not embedded or uploaded by the
		 * kernel.  Keep the state consistent and do not leave the
		 * phone in a half-updated mode.
		 */
		dev_warn(d->dev,
			 "adapter requested firmware update; switching to normal\n");
		d->stopped = true;
		dashmcu_stop_transport_locked(d);
	} else {
		dev_warn(d->dev,
			 "unknown ADAPTER_FW_UPDATE subcommand %d\n", sub);
	}

	dashmcu_notify_changed(d);
}

static void dashmcu_notify_undefined_locked(struct dashmcu *d)
{
	if (!d->fast_chg_started)
		return;

	dev_warn(d->dev, "undefined DASH command received\n");
	d->stopped = true;
	dashmcu_stop_transport_locked(d);
	msleep(500);
	d->fast_chg_started = false;
	d->switch_to_normal = false;
	d->normal_to_warm = false;
	dashmcu_release_wake_locked(d);
	dashmcu_notify_changed(d);
}

static void dashmcu_notify_invalid_data_locked(struct dashmcu *d)
{
	if (!d->fast_chg_started)
		return;

	dev_warn(d->dev, "invalid DASH data received\n");
	d->stopped = true;
	dashmcu_stop_transport_locked(d);
	d->fast_chg_started = false;
	d->switch_to_normal = false;
	d->normal_to_warm = false;
	dashmcu_release_wake_locked(d);
	dashmcu_notify_changed(d);
}

/*
 * Core protocol byte dispatcher.
 */
static void dashmcu_handle_rx_locked(struct dashmcu *d, u8 byte)
{
	union power_supply_propval val;
	int capacity = -EINVAL;
	int temp = -EINVAL;

	d->last_mcu_byte = byte;
	dev_info(d->dev, "MCU byte 0x%02x\n", byte);

	switch (byte) {
	case DASHMCU_BYTE_PRESENT:
		if (!dashmcu_get_prop_from_psy(d, d->battery_psy,
					       POWER_SUPPLY_PROP_CAPACITY,
					       &val))
			capacity = val.intval;
		if (!dashmcu_get_prop_from_psy(d, d->battery_psy,
					       POWER_SUPPLY_PROP_TEMP, &val))
			temp = val.intval;

		if (capacity >= 1 && capacity <= (int)d->soc_max &&
		    temp >= d->temp_min && temp <= d->temp_max) {
			dev_info(d->dev,
				 "DASH handshake accepted: cap=%d temp=%d\n",
				 capacity, temp);
			dashmcu_notify_fast_present_locked(d, 1);
			dashmcu_notify_fast_present_locked(d, 3);
		} else {
			dev_info(d->dev,
				 "DASH handshake rejected: cap=%d temp=%d\n",
				 capacity, temp);
			dashmcu_notify_fast_present_locked(d, 2);
		}
		break;

	case DASHMCU_BYTE_ABSENT:
		dashmcu_notify_fast_absent_locked(d, 1);
		dashmcu_notify_fast_absent_locked(d, 2);
		break;

	case DASHMCU_BYTE_ALLOW_READING:
		dashmcu_notify_allow_reading_locked(d);
		break;

	case DASHMCU_BYTE_FULL_A:
	case DASHMCU_BYTE_FULL_B:
		dashmcu_notify_full_locked(d, 1);
		msleep(2000);
		dashmcu_notify_full_locked(d, 2);
		break;

	case DASHMCU_BYTE_ADAPTER_FW:
		dashmcu_notify_adapter_update_locked(d, 1);
		dashmcu_notify_adapter_update_locked(d, 2);
		break;

	case DASHMCU_BYTE_TEMP_OVER:
		dashmcu_notify_temp_over_locked(d, 1);
		msleep(2000);
		dashmcu_notify_temp_over_locked(d, 2);
		break;

	case DASHMCU_BYTE_BTB_TEMP_OVER:
		dashmcu_notify_btb_temp_over_locked(d);
		break;

	default:
		if (!(byte & 0xf0)) {
			/* 0x00..0x0f: nothing to do, only re-arm. */
			break;
		}

		if (byte == 0x50 || byte == 0x51 ||
		    byte == 0x53 || (byte >= 0x55 && byte <= 0x57) ||
		    (byte >= 0x5e && byte <= 0x5f))
			dashmcu_notify_undefined_locked(d);
		else
			dashmcu_notify_invalid_data_locked(d);
		break;
	}
}

static void dashmcu_irq_work(struct work_struct *work)
{
	struct dashmcu *d = container_of(work, struct dashmcu, irq_work);
	u8 byte;

	mutex_lock(&d->lock);
	dashmcu_irq_release_locked(d);

	if (d->removing || !d->session_active)
		goto out;

	if (dashmcu_data_active_locked(d)) {
		d->stopped = true;
		dashmcu_stop_transport_locked(d);
		dashmcu_clear_protocol_locked(d, false);
		dashmcu_release_wake_locked(d);
		dashmcu_notify_changed(d);
		goto out;
	}

	byte = dashmcu_read_byte_locked(d);
	dashmcu_handle_rx_locked(d, byte);

	if (d->session_active && !d->removing) {
		if (dashmcu_arm_irq_locked(d)) {
			d->stopped = true;
			dashmcu_stop_transport_locked(d);
			dashmcu_clear_protocol_locked(d, false);
			dashmcu_release_wake_locked(d);
			dashmcu_notify_changed(d);
		}
	}

out:
	mutex_unlock(&d->lock);
}

static irqreturn_t dashmcu_irq(int irq, void *data)
{
	struct dashmcu *d = data;
	unsigned long flags;

	spin_lock_irqsave(&d->irq_state_lock, flags);
	if (!d->irq_armed) {
		spin_unlock_irqrestore(&d->irq_state_lock, flags);
		return IRQ_NONE;
	}

	d->irq_armed = false;
	atomic_inc(&d->irq_count);
	spin_unlock_irqrestore(&d->irq_state_lock, flags);

	queue_work(d->wq, &d->irq_work);

	return IRQ_HANDLED;
}

/*
 * Workqueue state monitoring and retrigger logic.
 */
static void dashmcu_retrigger_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct dashmcu *d = container_of(dwork, struct dashmcu, retrigger_work);
	int ret;

	mutex_lock(&d->lock);
	if (d->removing || !d->session_active)
		goto out;

	if (d->dash_present) {
		d->retrigger_count = 0;
		goto out;
	}

	if (!d->usb_switch_on)
		goto out;

	if (d->retrigger_count >= DASHMCU_RETRIGGER_COUNT) {
		int restore_role = d->typec_role_saved ?
				   d->saved_typec_role :
				   POWER_SUPPLY_TYPEC_PR_DUAL;

		dev_info(d->dev,
			 "retriggering DASH USB switch (irq_count=%u last_byte=%d ap_data=%d)\n",
			 atomic_read(&d->irq_count), d->last_mcu_byte,
			 gpiod_get_value_cansleep(d->ap_data));
		d->retrigger_count = 0;

		dashmcu_irq_release_locked(d);
		dashmcu_mux_disable_locked(d);
		dashmcu_set_typec_role_locked(d, restore_role);
		usleep_range(10000, 10001);

		dashmcu_set_typec_role_locked(d,
					      POWER_SUPPLY_TYPEC_PR_SINK);
		ret = dashmcu_arm_irq_locked(d);
		if (ret) {
			d->stopped = true;
			dashmcu_stop_transport_locked(d);
			dashmcu_clear_protocol_locked(d, false);
			dashmcu_release_wake_locked(d);
			dashmcu_notify_changed(d);
			goto out;
		}
		dashmcu_mux_enable_locked(d);
	} else {
		d->retrigger_count++;
		mod_delayed_work(d->wq, &d->retrigger_work,
				 msecs_to_jiffies(DASHMCU_RETRIGGER_MS));
	}

out:
	mutex_unlock(&d->lock);
}

static void dashmcu_watchdog_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct dashmcu *d = container_of(dwork, struct dashmcu, watchdog_work);

	mutex_lock(&d->lock);
	if (d->removing || !d->session_active) {
		mutex_unlock(&d->lock);
		return;
	}

	dev_err(d->dev,
		"MCU watchdog expired, switching to normal (irq_count=%u last_byte=%d)\n",
		atomic_read(&d->irq_count), d->last_mcu_byte);
	dashmcu_stop_transport_locked(d);
	dashmcu_clear_protocol_locked(d, true);
	d->stopped = true;
	dashmcu_release_wake_locked(d);
	dashmcu_notify_changed(d);
	mutex_unlock(&d->lock);
}

static bool dashmcu_usb_charger_valid(struct dashmcu *d)
{
	union power_supply_propval val;
	int ret;

	/*
	 * REAL_TYPE is the APSD-detected charger type on Qualcomm chargers.
	 * Fall back to the standard TYPE property on platforms that do not
	 * provide REAL_TYPE.
	 */
	ret = dashmcu_get_prop_from_psy(d, d->usb_psy,
					POWER_SUPPLY_PROP_REAL_TYPE, &val);
	if (ret)
		ret = dashmcu_get_prop_from_psy(d, d->usb_psy,
						POWER_SUPPLY_PROP_TYPE, &val);
	if (ret)
		return false;

	return val.intval == POWER_SUPPLY_TYPE_USB_DCP ||
	       val.intval == POWER_SUPPLY_TYPE_USB_FLOAT;
}

static void dashmcu_check_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct dashmcu *d = container_of(dwork, struct dashmcu, check_work);
	union power_supply_propval val;
	bool usb_present = false;
	int capacity = -EINVAL;
	int temp = -EINVAL;
	int ret;

	mutex_lock(&d->lock);
	if (d->removing)
		goto out;
	if (!d->enabled)
		goto out;

	ret = dashmcu_get_prop_from_psy(d, d->usb_psy,
					POWER_SUPPLY_PROP_PRESENT, &val);
	if (ret)
		goto out;
	usb_present = !!val.intval;

	if (!usb_present) {
		if (d->session_active || d->usb_switch_on ||
		    d->switch_to_normal || d->normal_to_warm ||
		    d->stopped || d->typec_role_saved) {
			dashmcu_stop_transport_locked(d);
			dashmcu_clear_protocol_locked(d, true);
			dashmcu_release_wake_locked(d);
			dashmcu_notify_changed(d);
			dev_info(d->dev, "USB removed, DASH state cleared\n");
		}
		if (d->fw_status == DASHMCU_FW_STATUS_STORED &&
		    !delayed_work_pending(&d->fw_update_work))
			queue_delayed_work(d->wq, &d->fw_update_work,
				msecs_to_jiffies(DASHMCU_FW_UPDATE_DELAY_MS));
		goto out;
	}

	ret = dashmcu_get_prop_from_psy(d, d->battery_psy,
					POWER_SUPPLY_PROP_TEMP, &val);
	if (!ret)
		temp = val.intval;

	ret = dashmcu_get_prop_from_psy(d, d->battery_psy,
					POWER_SUPPLY_PROP_CAPACITY, &val);
	if (!ret)
		capacity = val.intval;

	if (d->session_active) {
		/*
		 * Match the stock daemon: temp_min/temp_max gate session
		 * start and the 0x52 handshake, but do not cut an active
		 * session at 43 C while the charger MCU/thermal loop is
		 * still running normally.  Only bail out on a missing
		 * sensor or at the 45 C hard limit (JEITA warm region starts
		 * at 45.1 C).
		 */
		if (temp == -EINVAL ||
		    temp < d->temp_min || temp >= DASHMCU_HARD_TEMP_MAX) {
			if (temp == -EINVAL)
				dev_err(d->dev,
					"battery temperature unavailable, stopping DASH\n");
			else
				dev_err(d->dev,
					"battery temperature %d out of hard DASH range, stopping\n",
					temp);
			d->stopped = true;
			d->normal_to_warm = true;
			dashmcu_stop_transport_locked(d);
			dashmcu_clear_protocol_locked(d, false);
			dashmcu_release_wake_locked(d);
			dashmcu_notify_changed(d);
		}
		goto out;
	}

	if (d->stopped || d->switch_to_normal || d->normal_to_warm)
		goto out;

	if (temp == -EINVAL || temp < d->temp_min || temp > d->temp_max)
		goto out;

	if (capacity < 1 || capacity > (int)d->soc_max)
		goto out;

	if (!dashmcu_usb_charger_valid(d))
		goto out;

	dashmcu_start_session_locked(d);

out:
	mutex_unlock(&d->lock);
}

static int dashmcu_psy_notify(struct notifier_block *nb, unsigned long event,
			      void *data)
{
	struct dashmcu *d = container_of(nb, struct dashmcu, psy_nb);
	struct power_supply *psy = data;

	if (event != PSY_EVENT_PROP_CHANGED)
		return NOTIFY_DONE;
	if (psy != d->usb_psy && psy != d->battery_psy)
		return NOTIFY_DONE;

	mod_delayed_work(d->wq, &d->check_work, msecs_to_jiffies(100));
	return NOTIFY_OK;
}

/*
 * Power supply reporting.
 */
static enum power_supply_property dashmcu_properties[] = {
	POWER_SUPPLY_PROP_TYPE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
};

static int dashmcu_get_property(struct power_supply *psy,
				enum power_supply_property prop,
				union power_supply_propval *val)
{
	struct dashmcu *d = power_supply_get_drvdata(psy);
	bool present;
	bool online;
	int ret;

	switch (prop) {
	case POWER_SUPPLY_PROP_TYPE:
		val->intval = POWER_SUPPLY_TYPE_USB_DCP;
		return 0;
	case POWER_SUPPLY_PROP_PRESENT:
		mutex_lock(&d->lock);
		present = d->session_active || d->dash_present;
		mutex_unlock(&d->lock);
		val->intval = present;
		return 0;
	case POWER_SUPPLY_PROP_ONLINE:
		mutex_lock(&d->lock);
		online = d->session_active && d->fast_chg_started;
		mutex_unlock(&d->lock);
		val->intval = online;
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		mutex_lock(&d->lock);
		val->intval = d->dash_icl_ua;
		mutex_unlock(&d->lock);
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		mutex_lock(&d->lock);
		online = d->session_active && d->fast_chg_started;
		val->intval = online ? d->dash_icl_ua : 0;
		mutex_unlock(&d->lock);
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = DASHMCU_VOLTAGE_MAX_UV;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		mutex_lock(&d->lock);
		online = d->session_active;
		mutex_unlock(&d->lock);
		if (!online) {
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
			return 0;
		}
		ret = dashmcu_get_prop_from_psy(d, d->battery_psy, prop,
						val);
		if (ret)
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
	case POWER_SUPPLY_PROP_CAPACITY:
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
	case POWER_SUPPLY_PROP_TEMP:
	case POWER_SUPPLY_PROP_HEALTH:
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		ret = dashmcu_get_prop_from_psy(d, d->battery_psy, prop,
						val);
		return ret;
	default:
		return -EINVAL;
	}
}

static int dashmcu_set_property(struct power_supply *psy,
				enum power_supply_property prop,
				const union power_supply_propval *val)
{
	struct dashmcu *d = power_supply_get_drvdata(psy);

	switch (prop) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		if (val->intval < 0 || val->intval > DASHMCU_MAX_ICL_UA)
			return -EINVAL;

		mutex_lock(&d->lock);
		d->dash_icl_ua = val->intval;
		if (d->session_active)
			dashmcu_vote_icl_locked(d);
		mutex_unlock(&d->lock);
		return 0;
	default:
		return -EINVAL;
	}
}

static int dashmcu_property_is_writeable(struct power_supply *psy,
					 enum power_supply_property prop)
{
	return prop == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
}

/*
 * Optional legacy /dev/dash compatibility interface.
 */
static int dashmcu_i2c_write(struct dashmcu *d, u8 cmd, u8 len,
			     const u8 *buf)
{
	int ret;

	ret = i2c_smbus_write_i2c_block_data(d->client, cmd, len, buf);
	if (ret < 0)
		dev_err(d->dev, "MCU I2C write cmd 0x%02x failed: %d\n",
			cmd, ret);
	return ret;
}

static int dashmcu_i2c_read(struct dashmcu *d, u8 cmd, u8 len, u8 *buf)
{
	int ret;

	ret = i2c_smbus_read_i2c_block_data(d->client, cmd, len, buf);
	if (ret < 0) {
		dev_err(d->dev, "MCU I2C read cmd 0x%02x failed: %d\n",
			cmd, ret);
		return ret;
	}
	if (ret != len) {
		dev_err(d->dev, "MCU I2C read cmd 0x%02x short: %d\n",
			cmd, ret);
		return -EIO;
	}
	return 0;
}

static int dashmcu_fw_parse_layout(const u8 *fw, size_t fw_len, int fmt,
				   struct dashmcu_fw_layout *layout)
{
	size_t record_size, data_size, records, i;
	u32 prev = 0, prev_end = 0, last_addr = 0, start = 0, end = 0;

	switch (fmt) {
	case DASHMCU_FW_FORMAT_RECORD32:
		record_size = DASHMCU_FW_LEGACY_RECORD_SIZE;
		data_size = DASHMCU_FW_LEGACY_DATA_SIZE;
		break;
	case DASHMCU_FW_FORMAT_RECORD16:
		record_size = DASHMCU_FW_N76E_RECORD_SIZE;
		data_size = DASHMCU_FW_N76E_DATA_SIZE;
		break;
	default:
		return -EINVAL;
	}

	if (!fw || !fw_len || fw_len % record_size)
		return -EINVAL;

	records = fw_len / record_size;
	if (!records)
		return -EINVAL;

	for (i = 0; i < records; i++) {
		const u8 *rec = fw + i * record_size;
		u32 addr = rec[0] | ((u32)rec[1] << 8);

		if (addr & ((u32)data_size - 1))
			return -EINVAL;
		if (i && addr <= prev)
			return -EINVAL;
		if (addr > 0x10000 - data_size)
			return -EINVAL;
		/*
		 * Record-32 is the board MCU's STM8 application image.  Keep
		 * it inside application flash so an external blob cannot
		 * erase or overwrite the bootloader at 0x8000..0x87ff.
		 */
		if (fmt == DASHMCU_FW_FORMAT_RECORD32) {
			if (addr < DASHMCU_FW_STM8_APP_START ||
			    addr + data_size > DASHMCU_FW_STM8_APP_END)
				return -EINVAL;
			if (!i && addr != DASHMCU_FW_STM8_APP_START)
				return -EINVAL;
			/*
			 * The stock image has one sparse gap before the final
			 * version/footer record at 0x9fe0.  Reject truncated
			 * prefixes or missing middle records instead of erasing
			 * and programming only part of the application flash.
			 */
			if (i && addr != prev_end &&
			    (addr != DASHMCU_FW_STM8_FOOTER ||
			     i != records - 1))
				return -EINVAL;
		}
		if (!i)
			start = addr;
		prev = addr;
		prev_end = addr + data_size;
		last_addr = addr;
		end = addr + data_size;
	}

	if (fmt == DASHMCU_FW_FORMAT_RECORD32 &&
	    (last_addr != DASHMCU_FW_STM8_FOOTER ||
	     end != DASHMCU_FW_STM8_APP_END))
		return -EINVAL;

	layout->record_size = record_size;
	layout->data_size = data_size;
	layout->records = records;
	layout->start_addr = start;
	layout->end_addr = end;
	return 0;
}

static int dashmcu_fw_detect_format(const u8 *fw, size_t fw_len, int *fmt,
				    struct dashmcu_fw_layout *layout)
{
	struct dashmcu_fw_layout l32, l16;
	int ret32, ret16;

	ret32 = dashmcu_fw_parse_layout(fw, fw_len,
					DASHMCU_FW_FORMAT_RECORD32, &l32);
	ret16 = dashmcu_fw_parse_layout(fw, fw_len,
					DASHMCU_FW_FORMAT_RECORD16, &l16);
	if (!ret32 && !ret16)
		return -EINVAL;	/* ambiguous layout */
	if (!ret32) {
		*fmt = DASHMCU_FW_FORMAT_RECORD32;
		*layout = l32;
		return 0;
	}
	if (!ret16) {
		*fmt = DASHMCU_FW_FORMAT_RECORD16;
		*layout = l16;
		return 0;
	}
	return -EINVAL;
}

static const char *dashmcu_fw_format_name(int fmt)
{
	switch (fmt) {
	case DASHMCU_FW_FORMAT_RECORD32:
		return "record-32";
	case DASHMCU_FW_FORMAT_RECORD16:
		return "record-16";
	default:
		return "none";
	}
}

static int dashmcu_fw_set_addr_locked(struct dashmcu *d, u32 addr)
{
	u8 addr_u8[2] = { addr >> 8, addr & 0xff };

	return dashmcu_i2c_write(d, 0x01, 2, addr_u8);
}

static int dashmcu_fw_check_locked(struct dashmcu *d, const u8 *fw,
				   const struct dashmcu_fw_layout *layout)
{
	u8 data[DASHMCU_FW_CHUNK_SIZE];
	unsigned int rec_idx = 0;
	u32 addr = layout->start_addr;
	int ret;

	ret = dashmcu_fw_set_addr_locked(d, addr);
	if (ret < 0)
		return ret;
	usleep_range(2000, 2001);

	while (addr < layout->end_addr) {
		ret = dashmcu_i2c_read(d, 0x03, DASHMCU_FW_CHUNK_SIZE, data);
		if (ret < 0)
			return ret;
		usleep_range(2000, 2001);

		if (rec_idx < layout->records) {
			const u8 *rec = fw + rec_idx * layout->record_size;
			u32 rec_addr = rec[0] | ((u32)rec[1] << 8);
			u32 rec_end = rec_addr + layout->data_size;

			if (addr >= rec_addr && addr < rec_end) {
				size_t off = addr - rec_addr;

				if (memcmp(data,
					   rec + DASHMCU_FW_HEADER_SIZE + off,
					   DASHMCU_FW_CHUNK_SIZE)) {
					dev_err(d->dev,
						"firmware mismatch at 0x%04x\n",
						addr);
					return -EINVAL;
				}
				if (addr + DASHMCU_FW_CHUNK_SIZE == rec_end)
					rec_idx++;
			}
		}

		addr += DASHMCU_FW_CHUNK_SIZE;
	}

	if (rec_idx != layout->records) {
		dev_err(d->dev, "firmware check incomplete (%u/%u)\n",
			rec_idx, layout->records);
		return -EINVAL;
	}

	return 0;
}

static int dashmcu_fw_write_locked(struct dashmcu *d, const u8 *fw,
				   const struct dashmcu_fw_layout *layout)
{
	u8 zero = 0;
	u8 status;
	unsigned int i;
	int ret;

	for (i = 0; i < layout->records; i++) {
		const u8 *rec = fw + i * layout->record_size;
		u32 rec_addr = rec[0] | ((u32)rec[1] << 8);
		size_t off;

		ret = dashmcu_fw_set_addr_locked(d, rec_addr);
		if (ret < 0)
			return ret;

		for (off = 0; off < layout->data_size;
		     off += DASHMCU_FW_CHUNK_SIZE) {
			ret = dashmcu_i2c_write(d, 0x02,
						DASHMCU_FW_CHUNK_SIZE,
						rec + DASHMCU_FW_HEADER_SIZE +
						off);
			if (ret < 0)
				return ret;
			ret = dashmcu_i2c_write(d, 0x05, 1, &zero);
			if (ret < 0)
				return ret;
			ret = dashmcu_i2c_read(d, 0x05, 1, &status);
			if (ret < 0)
				return ret;
		}

		usleep_range(2000, 2001);
	}

	return 0;
}

static int dashmcu_fw_erase_locked(struct dashmcu *d,
				   const struct dashmcu_fw_layout *layout)
{
	u8 zero = 0;
	u8 status;
	u32 addr = layout->start_addr;
	int ret;

	if (addr >= layout->end_addr ||
	    (layout->end_addr - addr) % DASHMCU_FW_CHUNK_SIZE)
		return -EINVAL;

	while (addr < layout->end_addr) {
		ret = dashmcu_fw_set_addr_locked(d, addr);
		if (ret < 0)
			return ret;

		ret = dashmcu_i2c_write(d, 0x04, 1, &zero);
		if (ret < 0)
			return ret;
		usleep_range(1000, 1001);
		ret = dashmcu_i2c_read(d, 0x04, 1, &status);
		if (ret < 0)
			return ret;

		addr += DASHMCU_FW_CHUNK_SIZE;
	}

	usleep_range(10000, 10001);
	return 0;
}

static void dashmcu_fw_update_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct dashmcu *d = container_of(dwork, struct dashmcu, fw_update_work);
	struct dashmcu_fw_layout layout;
	const u8 *fw;
	size_t fw_len;
	unsigned int attempt;
	int fmt;
	int ret;

	mutex_lock(&d->lock);
	if (d->removing)
		goto out;

	if (!d->fw_blob || !d->fw_len) {
		d->fw_status = DASHMCU_FW_STATUS_FAILED;
		dev_err(d->dev, "firmware update requested without firmware\n");
		goto out;
	}

	fw = d->fw_blob;
	fw_len = d->fw_len;
	ret = dashmcu_fw_detect_format(fw, fw_len, &fmt, &layout);
	if (ret) {
		d->fw_status = DASHMCU_FW_STATUS_FAILED;
		dev_err(d->dev,
			"unsupported external firmware format (%zu bytes)\n",
			fw_len);
		goto out;
	}
	d->fw_format = fmt;

	if (d->session_active || d->usb_switch_on) {
		dev_info(d->dev,
			 "DASH session active, deferring firmware update\n");
		goto out;
	}

	d->fw_status = DASHMCU_FW_STATUS_UPDATING;
	dashmcu_hold_wake_locked(d);

	ret = dashmcu_fw_check_locked(d, fw, &layout);
	if (ret) {
		u8 zero = 0;
		u8 status;

		dev_info(d->dev, "updating MCU firmware (%s, %u records)\n",
			 dashmcu_fw_format_name(fmt), layout.records);
		for (attempt = 0; attempt < 4; attempt++) {
			if (attempt) {
				gpiod_set_value_cansleep(d->mcu_en, 1);
				usleep_range(10000, 10001);
				gpiod_set_value_cansleep(d->mcu_en, 0);
				msleep(1000);
			}

			ret = dashmcu_fw_erase_locked(d, &layout);
			if (!ret)
				ret = dashmcu_fw_write_locked(d, fw, &layout);
			if (!ret)
				ret = dashmcu_fw_check_locked(d, fw,
							      &layout);
			if (!ret)
				break;
			dev_err(d->dev, "firmware update attempt %u failed: %d\n",
				attempt + 1, ret);
		}

		if (!ret) {
			ret = dashmcu_i2c_write(d, 0x06, 1, &zero);
			if (!ret)
				ret = dashmcu_i2c_read(d, 0x06, 1, &status);
		}
	}

	if (ret) {
		d->fw_status = DASHMCU_FW_STATUS_FAILED;
		dev_err(d->dev, "MCU firmware update failed; continuing\n");
	} else {
		d->fw_status = DASHMCU_FW_STATUS_READY;
		dev_info(d->dev, "MCU firmware ready\n");
	}

	dashmcu_release_wake_locked(d);
	mod_delayed_work(d->wq, &d->check_work, msecs_to_jiffies(50));

out:
	mutex_unlock(&d->lock);
}

static int dashmcu_dash_open(struct inode *inode, struct file *filp)
{
	struct miscdevice *misc = filp->private_data;
	struct dashmcu *d = container_of(misc, struct dashmcu, misc);

	filp->private_data = d;
	return 0;
}

static ssize_t dashmcu_dash_read(struct file *filp, char __user *buf,
				 size_t count, loff_t *ppos)
{
	struct dashmcu *d = filp->private_data;
	int ret;

	(void)buf;
	(void)ppos;

	if (!count)
		return 0;

	/*
	 * Legacy dashd monitor threads block here; MCU bytes are never
	 * delivered to userspace, the kernel owns the protocol.
	 */
	ret = wait_event_interruptible(d->read_wq,
				       READ_ONCE(d->removing));
	if (ret)
		return ret;

	return -ENODEV;
}

static int dashmcu_store_fw(struct dashmcu *d, const void *buf, size_t count,
			    bool schedule)
{
	struct dashmcu_fw_layout layout;
	unsigned char *blob;
	unsigned char *old;
	int fmt;
	int ret;

	if (!count || count > DASHMCU_FW_MAX_SIZE)
		return -EINVAL;

	ret = dashmcu_fw_detect_format(buf, count, &fmt, &layout);
	if (ret) {
		dev_err(d->dev,
			"rejected external firmware blob (%zu bytes): invalid record layout\n",
			count);
		return ret;
	}

	blob = kmemdup(buf, count, GFP_KERNEL);
	if (!blob)
		return -ENOMEM;

	mutex_lock(&d->lock);
	if (d->removing) {
		ret = -ENODEV;
		goto out;
	}

	old = d->fw_blob;
	d->fw_blob = blob;
	d->fw_len = count;
	d->fw_format = fmt;
	d->fw_status = DASHMCU_FW_STATUS_STORED;
	if (schedule)
		mod_delayed_work(d->wq, &d->fw_update_work,
				 msecs_to_jiffies(DASHMCU_FW_UPDATE_DELAY_MS));
	blob = NULL;
	mutex_unlock(&d->lock);
	kfree(old);
	dev_info(d->dev,
		 "external firmware stored (%zu bytes, %s, %u records)\n",
		 count, dashmcu_fw_format_name(fmt), layout.records);
	return 0;

out:
	mutex_unlock(&d->lock);
	kfree(blob);
	return ret;
}

static ssize_t dashmcu_dash_write(struct file *filp, const char __user *buf,
				  size_t count, loff_t *ppos)
{
	struct dashmcu *d = filp->private_data;
	unsigned char *blob;
	int ret;

	if (!count || count > DASHMCU_FW_MAX_SIZE)
		return -EINVAL;

	blob = memdup_user(buf, count);
	if (IS_ERR(blob))
		return PTR_ERR(blob);

	ret = dashmcu_store_fw(d, blob, count, false);
	kfree(blob);
	return ret ? ret : count;
}

static long dashmcu_dash_ioctl(struct file *filp, unsigned int cmd,
			       unsigned long arg)
{
	struct dashmcu *d = filp->private_data;

	(void)arg;

	if (cmd == DASH_NOTIFY_FIRMWARE_UPDATE) {
		mutex_lock(&d->lock);
		if (!d->removing)
			mod_delayed_work(d->wq, &d->fw_update_work,
					 msecs_to_jiffies(DASHMCU_FW_UPDATE_DELAY_MS));
		mutex_unlock(&d->lock);
	}

	/*
	 * Legacy dashd control ioctls are no-ops: dashd must not be able
	 * to drive DASH state, vote ICL, arm IRQ or alter the transport.
	 */
	return 0;
}

static const struct file_operations dashmcu_dash_fops = {
	.owner		= THIS_MODULE,
	.open		= dashmcu_dash_open,
	.read		= dashmcu_dash_read,
	.write		= dashmcu_dash_write,
	.unlocked_ioctl	= dashmcu_dash_ioctl,
	.llseek		= no_llseek,
};

/*
 * Runtime threshold and firmware-update sysfs interface.
 * The attributes live in /sys/class/power_supply/dashmcu/.
 */
static struct dashmcu *dashmcu_from_psy_dev(struct device *dev)
{
	struct power_supply *psy = to_power_supply(dev);

	return power_supply_get_drvdata(psy);
}

static ssize_t enabled_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	bool val;

	mutex_lock(&d->lock);
	val = d->enabled;
	mutex_unlock(&d->lock);

	return scnprintf(buf, PAGE_SIZE, "%d\n", val);
}

static ssize_t enabled_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	bool val;
	int ret = 0;

	if (kstrtobool(buf, &val))
		return -EINVAL;

	mutex_lock(&d->lock);
	if (d->removing) {
		ret = -ENODEV;
	} else if (d->enabled != val) {
		d->enabled = val;
		if (!val) {
			if (d->session_active || d->usb_switch_on ||
			    d->dash_present || d->typec_role_saved) {
				dashmcu_stop_transport_locked(d);
				dashmcu_clear_protocol_locked(d, true);
				dashmcu_release_wake_locked(d);
				dashmcu_notify_changed(d);
			}
		} else {
			dashmcu_clear_protocol_locked(d, true);
			mod_delayed_work(d->wq, &d->check_work,
					 msecs_to_jiffies(100));
		}
		dev_info(d->dev, "DASH MCU %s via sysfs\n",
			 val ? "enabled" : "disabled");
	}
	mutex_unlock(&d->lock);

	return ret ? ret : count;
}

static DEVICE_ATTR_RW(enabled);

static ssize_t soc_max_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	unsigned int val;

	mutex_lock(&d->lock);
	val = d->soc_max;
	mutex_unlock(&d->lock);

	return scnprintf(buf, PAGE_SIZE, "%u\n", val);
}

static ssize_t soc_max_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	unsigned int val;
	int ret = 0;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	if (val < 1 || val > 100)
		return -EINVAL;

	mutex_lock(&d->lock);
	if (d->removing) {
		ret = -ENODEV;
	} else {
		d->soc_max = val;
		mod_delayed_work(d->wq, &d->check_work,
				 msecs_to_jiffies(100));
	}
	mutex_unlock(&d->lock);

	return ret ? ret : count;
}

static ssize_t temp_min_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	int val;

	mutex_lock(&d->lock);
	val = d->temp_min;
	mutex_unlock(&d->lock);

	return scnprintf(buf, PAGE_SIZE, "%d\n", val);
}

static ssize_t temp_min_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	int val;
	int ret = 0;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	if (val < 0 || val > 600)
		return -EINVAL;

	mutex_lock(&d->lock);
	if (d->removing) {
		ret = -ENODEV;
	} else if (val >= d->temp_max) {
		ret = -EINVAL;
	} else {
		d->temp_min = val;
		mod_delayed_work(d->wq, &d->check_work,
				 msecs_to_jiffies(100));
	}
	mutex_unlock(&d->lock);

	return ret ? ret : count;
}

static ssize_t temp_max_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	int val;

	mutex_lock(&d->lock);
	val = d->temp_max;
	mutex_unlock(&d->lock);

	return scnprintf(buf, PAGE_SIZE, "%d\n", val);
}

static ssize_t temp_max_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	int val;
	int ret = 0;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	if (val < 0 || val > 600)
		return -EINVAL;

	mutex_lock(&d->lock);
	if (d->removing) {
		ret = -ENODEV;
	} else if (val <= d->temp_min) {
		ret = -EINVAL;
	} else {
		d->temp_max = val;
		mod_delayed_work(d->wq, &d->check_work,
				 msecs_to_jiffies(100));
	}
	mutex_unlock(&d->lock);

	return ret ? ret : count;
}

static DEVICE_ATTR_RW(soc_max);
static DEVICE_ATTR_RW(temp_min);
static DEVICE_ATTR_RW(temp_max);

static ssize_t device_type_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	int val;

	mutex_lock(&d->lock);
	val = d->reply_device_type;
	mutex_unlock(&d->lock);

	return scnprintf(buf, PAGE_SIZE, "%d\n", val);
}

static ssize_t device_type_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	unsigned int val;
	int ret = 0;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	if (val > 1)
		return -EINVAL;

	mutex_lock(&d->lock);
	if (d->removing)
		ret = -ENODEV;
	else
		d->reply_device_type = val;
	mutex_unlock(&d->lock);

	return ret ? ret : count;
}

static DEVICE_ATTR_RW(device_type);

static ssize_t icl_ua_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	int val;

	mutex_lock(&d->lock);
	val = d->dash_icl_ua;
	mutex_unlock(&d->lock);

	return scnprintf(buf, PAGE_SIZE, "%d\n", val);
}

static ssize_t icl_ua_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	unsigned int val;
	int ret = 0;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	if (!val || val > DASHMCU_MAX_ICL_UA)
		return -EINVAL;

	mutex_lock(&d->lock);
	if (d->removing) {
		ret = -ENODEV;
	} else {
		d->dash_icl_ua = val;
		if (d->session_active)
			dashmcu_vote_icl_locked(d);
	}
	mutex_unlock(&d->lock);

	return ret ? ret : count;
}

static DEVICE_ATTR_RW(icl_ua);

static const char *const dashmcu_fw_status_names[] = {
	[DASHMCU_FW_STATUS_NONE] = "none",
	[DASHMCU_FW_STATUS_STORED] = "stored",
	[DASHMCU_FW_STATUS_UPDATING] = "updating",
	[DASHMCU_FW_STATUS_READY] = "ready",
	[DASHMCU_FW_STATUS_FAILED] = "failed",
};

static ssize_t firmware_status_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	int status;

	mutex_lock(&d->lock);
	status = d->fw_status;
	mutex_unlock(&d->lock);

	if (status < 0 || status >= ARRAY_SIZE(dashmcu_fw_status_names))
		status = DASHMCU_FW_STATUS_FAILED;

	return scnprintf(buf, PAGE_SIZE, "%s\n",
			 dashmcu_fw_status_names[status]);
}

static DEVICE_ATTR_RO(firmware_status);

static ssize_t firmware_format_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	int fmt;

	mutex_lock(&d->lock);
	fmt = d->fw_format;
	mutex_unlock(&d->lock);

	return scnprintf(buf, PAGE_SIZE, "%s\n", dashmcu_fw_format_name(fmt));
}

static DEVICE_ATTR_RO(firmware_format);

static ssize_t firmware_write(struct file *filp, struct kobject *kobj,
			      struct bin_attribute *attr, char *buf,
			      loff_t off, size_t count)
{
	struct device *dev = kobj_to_dev(kobj);
	struct dashmcu *d = dashmcu_from_psy_dev(dev);
	struct dashmcu_fw_layout layout;
	unsigned char *upload = NULL;
	size_t upload_len = 0;
	bool valid = false;
	int fmt;
	int ret;

	if (!count)
		return 0;
	if (off < 0 || off > DASHMCU_FW_MAX_SIZE ||
	    count > DASHMCU_FW_MAX_SIZE - off)
		return -EFBIG;

	mutex_lock(&d->lock);
	if (d->removing) {
		ret = -ENODEV;
		goto out;
	}

	if (!off) {
		kfree(d->fw_upload);
		d->fw_upload = kmalloc(DASHMCU_FW_MAX_SIZE, GFP_KERNEL);
		d->fw_upload_len = 0;
		if (!d->fw_upload) {
			ret = -ENOMEM;
			goto out;
		}
	}

	if (!d->fw_upload || off != d->fw_upload_len) {
		ret = -EINVAL;
		goto out;
	}

	memcpy(d->fw_upload + off, buf, count);
	d->fw_upload_len = off + count;

	/*
	 * kernfs splits user writes into PAGE_SIZE chunks.  Keep staging
	 * them until the accumulated blob is a complete valid record layout;
	 * a short final chunk that is still invalid is reported as an error.
	 */
	valid = !dashmcu_fw_detect_format(d->fw_upload, d->fw_upload_len,
					  &fmt, &layout);
	if (valid || count < PAGE_SIZE) {
		upload = d->fw_upload;
		upload_len = d->fw_upload_len;
		d->fw_upload = NULL;
		d->fw_upload_len = 0;
	}
	mutex_unlock(&d->lock);

	if (!upload)
		return count;

	if (!valid) {
		dev_err(d->dev,
			"rejected external firmware blob (%zu bytes): invalid record layout\n",
			upload_len);
		kfree(upload);
		return -EINVAL;
	}

	ret = dashmcu_store_fw(d, upload, upload_len, true);
	kfree(upload);
	return ret ? ret : count;

out:
	mutex_unlock(&d->lock);
	return ret;
}

static BIN_ATTR(firmware, 0200, NULL, firmware_write, DASHMCU_FW_MAX_SIZE);

static struct attribute *dashmcu_attrs[] = {
	&dev_attr_enabled.attr,
	&dev_attr_soc_max.attr,
	&dev_attr_temp_min.attr,
	&dev_attr_temp_max.attr,
	&dev_attr_device_type.attr,
	&dev_attr_icl_ua.attr,
	&dev_attr_firmware_status.attr,
	&dev_attr_firmware_format.attr,
	NULL,
};

static struct bin_attribute *dashmcu_bin_attrs[] = {
	&bin_attr_firmware,
	NULL,
};

static const struct attribute_group dashmcu_group = {
	.attrs = dashmcu_attrs,
	.bin_attrs = dashmcu_bin_attrs,
};

static const struct attribute_group *dashmcu_groups[] = {
	&dashmcu_group,
	NULL,
};

/*
 * Probe / remove.
 */
static int dashmcu_parse_dt(struct dashmcu *d)
{
	struct device *dev = d->dev;
	struct device_node *np = dev->of_node;
	u32 val;
	int ret;

	if (!np)
		return -EINVAL;

	d->soc_max = DASHMCU_DEFAULT_SOC_MAX;
	d->temp_min = DASHMCU_DEFAULT_TEMP_MIN;
	d->temp_max = DASHMCU_DEFAULT_TEMP_MAX;
	d->dash_icl_ua = DASHMCU_DEFAULT_ICL_UA;
	d->reply_device_type = 0;
	d->enabled = dashmcu_enabled;
	d->fw_status = DASHMCU_FW_STATUS_NONE;
	d->fw_format = DASHMCU_FW_FORMAT_NONE;
	atomic_set(&d->irq_count, 0);
	d->last_mcu_byte = -1;

	if (!of_property_read_u32(np, "dash,icl-ua", &val)) {
		if (!val || val > DASHMCU_MAX_ICL_UA)
			return -EINVAL;
		d->dash_icl_ua = val;
	}

	if (!of_property_read_u32(np, "dash,device-type", &val)) {
		if (val > 1)
			return -EINVAL;
		d->reply_device_type = val;
	}

	d->compat_dashd = of_property_read_bool(np, "dash,compat-dashd");
	if (dashmcu_compat_dashd >= 0)
		d->compat_dashd = !!dashmcu_compat_dashd;

	d->mcu_en = devm_gpiod_get(dev, "mcu-en", GPIOD_OUT_LOW);
	if (IS_ERR(d->mcu_en)) {
		ret = PTR_ERR(d->mcu_en);
		dev_err(dev, "failed to get mcu-en gpio: %d\n", ret);
		return ret;
	}

	d->usb_sw1 = devm_gpiod_get(dev, "usb-sw-1", GPIOD_OUT_LOW);
	if (IS_ERR(d->usb_sw1)) {
		ret = PTR_ERR(d->usb_sw1);
		dev_err(dev, "failed to get usb-sw-1 gpio: %d\n", ret);
		return ret;
	}

	d->usb_sw2 = devm_gpiod_get(dev, "usb-sw-2", GPIOD_OUT_LOW);
	if (IS_ERR(d->usb_sw2)) {
		ret = PTR_ERR(d->usb_sw2);
		dev_err(dev, "failed to get usb-sw-2 gpio: %d\n", ret);
		return ret;
	}

	d->ap_clk = devm_gpiod_get(dev, "ap-clk", GPIOD_OUT_LOW);
	if (IS_ERR(d->ap_clk)) {
		ret = PTR_ERR(d->ap_clk);
		dev_err(dev, "failed to get ap-clk gpio: %d\n", ret);
		return ret;
	}

	d->ap_data = devm_gpiod_get(dev, "ap-data", GPIOD_IN);
	if (IS_ERR(d->ap_data)) {
		ret = PTR_ERR(d->ap_data);
		dev_err(dev, "failed to get ap-data gpio: %d\n", ret);
		return ret;
	}

	d->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(d->pinctrl)) {
		ret = PTR_ERR(d->pinctrl);
		dev_err(dev, "failed to get pinctrl: %d\n", ret);
		return ret;
	}

	d->pinctrl_default = pinctrl_lookup_state(d->pinctrl, "default");
	if (IS_ERR(d->pinctrl_default)) {
		dev_err(dev, "failed to look up default pinctrl state\n");
		return PTR_ERR(d->pinctrl_default);
	}

	d->pinctrl_data_active = pinctrl_lookup_state(d->pinctrl,
						      "data-active");
	if (IS_ERR(d->pinctrl_data_active)) {
		dev_err(dev, "failed to look up data-active pinctrl state\n");
		return PTR_ERR(d->pinctrl_data_active);
	}

	d->pinctrl_data_suspend = pinctrl_lookup_state(d->pinctrl,
						       "data-suspend");
	if (IS_ERR(d->pinctrl_data_suspend)) {
		dev_err(dev, "failed to look up data-suspend pinctrl state\n");
		return PTR_ERR(d->pinctrl_data_suspend);
	}

	ret = pinctrl_select_state(d->pinctrl, d->pinctrl_default);
	if (ret) {
		dev_err(dev, "failed to select default pinctrl state: %d\n",
			ret);
		return ret;
	}

	return 0;
}

static int dashmcu_probe(struct i2c_client *client,
			 const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = {};
	struct dashmcu *d;
	int ret;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;

	d->dev = dev;
	d->client = client;
	i2c_set_clientdata(client, d);

	ret = dashmcu_parse_dt(d);
	if (ret)
		return ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		dev_err(dev, "I2C adapter lacks required functionality\n");
		return -EINVAL;
	}

	d->battery_psy = power_supply_get_by_name("battery");
	if (!d->battery_psy)
		return -EPROBE_DEFER;

	d->usb_psy = power_supply_get_by_name("usb");
	if (!d->usb_psy) {
		power_supply_put(d->battery_psy);
		return -EPROBE_DEFER;
	}

	mutex_init(&d->lock);
	mutex_init(&d->irq_mutex);
	spin_lock_init(&d->irq_state_lock);
	init_waitqueue_head(&d->read_wq);

	d->wq = alloc_ordered_workqueue("dashmcu", WQ_MEM_RECLAIM);
	if (!d->wq) {
		ret = -ENOMEM;
		goto err_put_psy;
	}

	INIT_WORK(&d->irq_work, dashmcu_irq_work);
	INIT_DELAYED_WORK(&d->check_work, dashmcu_check_work);
	INIT_DELAYED_WORK(&d->retrigger_work, dashmcu_retrigger_work);
	INIT_DELAYED_WORK(&d->watchdog_work, dashmcu_watchdog_work);
	INIT_DELAYED_WORK(&d->fw_update_work, dashmcu_fw_update_work);

	d->irq = gpiod_to_irq(d->ap_data);
	if (d->irq < 0) {
		ret = d->irq;
		dev_err(dev, "failed to map AP data IRQ: %d\n", ret);
		goto err_wq;
	}

	ret = device_init_wakeup(dev, true);
	if (ret) {
		dev_err(dev, "failed to initialize wakeup source: %d\n", ret);
		goto err_irq;
	}

	psy_cfg.drv_data = d;
	psy_cfg.of_node = dev->of_node;
	d->dash_psy_desc.name = dashmcu_psy_name;
	d->dash_psy_desc.type = POWER_SUPPLY_TYPE_USB_DCP;
	d->dash_psy_desc.properties = dashmcu_properties;
	d->dash_psy_desc.num_properties = ARRAY_SIZE(dashmcu_properties);
	d->dash_psy_desc.get_property = dashmcu_get_property;
	d->dash_psy_desc.set_property = dashmcu_set_property;
	d->dash_psy_desc.property_is_writeable =
						dashmcu_property_is_writeable;

	d->dash_psy = power_supply_register(dev, &d->dash_psy_desc, &psy_cfg);
	if (IS_ERR(d->dash_psy)) {
		ret = PTR_ERR(d->dash_psy);
		d->dash_psy = NULL;
		dev_err(dev, "failed to register DASH power supply: %d\n",
			ret);
		goto err_irq;
	}

	ret = sysfs_create_groups(&d->dash_psy->dev.kobj, dashmcu_groups);
	if (ret) {
		dev_err(dev, "failed to create sysfs attributes: %d\n", ret);
		goto err_dash_psy;
	}
	d->sysfs_created = true;

	d->psy_nb.notifier_call = dashmcu_psy_notify;
	ret = power_supply_reg_notifier(&d->psy_nb);
	if (ret) {
		dev_err(dev, "failed to register power supply notifier: %d\n",
			ret);
		goto err_sysfs;
	}

	if (d->compat_dashd) {
		d->misc.minor = MISC_DYNAMIC_MINOR;
		d->misc.name = "dash";
		d->misc.fops = &dashmcu_dash_fops;
		d->misc.parent = dev;
		ret = misc_register(&d->misc);
		if (ret) {
			dev_err(dev, "failed to register /dev/dash: %d\n", ret);
			goto err_notifier;
		}
		d->misc_registered = true;
	}

	mutex_lock(&d->lock);
	dashmcu_mcu_init_locked(d);
	mutex_unlock(&d->lock);

	mod_delayed_work(d->wq, &d->check_work, msecs_to_jiffies(500));

	dev_info(dev, "DASH MCU ready (legacy_fw=%d)\n", d->compat_dashd);
	return 0;

err_notifier:
	power_supply_unreg_notifier(&d->psy_nb);
err_sysfs:
	if (d->sysfs_created) {
		sysfs_remove_groups(&d->dash_psy->dev.kobj, dashmcu_groups);
		d->sysfs_created = false;
	}
err_dash_psy:
	power_supply_unregister(d->dash_psy);
err_irq:
	device_init_wakeup(dev, false);
err_wq:
	destroy_workqueue(d->wq);
err_put_psy:
	power_supply_put(d->usb_psy);
	power_supply_put(d->battery_psy);
	return ret;
}

static int dashmcu_remove(struct i2c_client *client)
{
	struct dashmcu *d = i2c_get_clientdata(client);

	if (!d)
		return 0;

	mutex_lock(&d->lock);
	d->removing = true;
	mutex_unlock(&d->lock);
	wake_up_interruptible(&d->read_wq);

	if (d->sysfs_created) {
		sysfs_remove_groups(&d->dash_psy->dev.kobj, dashmcu_groups);
		d->sysfs_created = false;
	}

	dashmcu_irq_release_locked(d);
	power_supply_unreg_notifier(&d->psy_nb);

	mutex_lock(&d->lock);
	dashmcu_stop_transport_locked(d);
	dashmcu_clear_protocol_locked(d, true);
	dashmcu_release_wake_locked(d);
	mutex_unlock(&d->lock);

	cancel_work_sync(&d->irq_work);
	cancel_delayed_work_sync(&d->check_work);
	cancel_delayed_work_sync(&d->retrigger_work);
	cancel_delayed_work_sync(&d->watchdog_work);
	cancel_delayed_work_sync(&d->fw_update_work);
	destroy_workqueue(d->wq);

	if (d->misc_registered)
		misc_deregister(&d->misc);

	power_supply_unregister(d->dash_psy);
	device_init_wakeup(d->dev, false);

	power_supply_put(d->usb_psy);
	power_supply_put(d->battery_psy);
	kfree(d->fw_blob);
	kfree(d->fw_upload);
	return 0;
}

static const struct of_device_id dashmcu_of_match[] = {
	{ .compatible = "oneplus,dashmcu" },
	{ },
};
MODULE_DEVICE_TABLE(of, dashmcu_of_match);

static const struct i2c_device_id dashmcu_id[] = {
	{ "dashmcu", 0 },
	{ },
};
MODULE_DEVICE_TABLE(i2c, dashmcu_id);

static struct i2c_driver dashmcu_driver = {
	.driver = {
		.name = "dashmcu",
		.of_match_table = dashmcu_of_match,
	},
	.probe = dashmcu_probe,
	.remove = dashmcu_remove,
	.id_table = dashmcu_id,
};

module_i2c_driver(dashmcu_driver);

MODULE_DESCRIPTION("OnePlus DASH charge controller driver");
MODULE_LICENSE("GPL v2");
