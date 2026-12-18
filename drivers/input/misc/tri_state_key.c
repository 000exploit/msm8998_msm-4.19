// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus tri-state (alert slider) key driver.
 */
#include <linux/gpio.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/switch.h>
#include <linux/workqueue.h>

#define DRV_NAME	"tri-state-key"

enum tri_mode {
	MODE_UNKNOWN = 0,
	MODE_MUTE,
	MODE_DO_NOT_DISTURB,
	MODE_NORMAL,
};

struct tri_state_key {
	struct device *dev;
	struct switch_dev sdev;
	int gpio[3];
	int irq[3];
	bool wake_enabled[3];
	int retries;
	struct delayed_work work;
};

static int tri_state_key_read(struct tri_state_key *tsk)
{
	int k0 = gpio_get_value_cansleep(tsk->gpio[0]);
	int k1 = gpio_get_value_cansleep(tsk->gpio[1]);
	int k2 = gpio_get_value_cansleep(tsk->gpio[2]);

	if (k0 < 0 || k1 < 0 || k2 < 0)
		return -EINVAL;
	if ((!k0 + !k1 + !k2) != 1)
		return -EAGAIN;
	if (!k0)
		return MODE_MUTE;
	if (!k1)
		return MODE_DO_NOT_DISTURB;
	return MODE_NORMAL;
}

static void tri_state_key_work(struct work_struct *work)
{
	struct tri_state_key *tsk = container_of(to_delayed_work(work),
						 struct tri_state_key, work);
	int mode = tri_state_key_read(tsk);

	if (mode < 0) {
		if (++tsk->retries <= 10)
			mod_delayed_work(system_wq, &tsk->work,
					 msecs_to_jiffies(50));
		return;
	}
	tsk->retries = 0;
	switch_set_state(&tsk->sdev, mode);
}

static irqreturn_t tri_state_key_irq(int irq, void *data)
{
	struct tri_state_key *tsk = data;

	mod_delayed_work(system_wq, &tsk->work, msecs_to_jiffies(50));
	return IRQ_HANDLED;
}

static int tri_state_key_probe(struct platform_device *pdev)
{
	static const char * const gpio_names[3] = {
		"tristate,gpio_key1", "tristate,gpio_key2",
		"tristate,gpio_key3"
	};
	static const char * const irq_names[3] = {
		"tristate-key1", "tristate-key2", "tristate-key3"
	};
	struct device *dev = &pdev->dev;
	struct tri_state_key *tsk;
	struct pinctrl *pinctrl;
	struct pinctrl_state *active;
	bool irq_requested[3] = { false };
	int i, ret;

	tsk = devm_kzalloc(dev, sizeof(*tsk), GFP_KERNEL);
	if (!tsk)
		return -ENOMEM;

	tsk->dev = dev;
	tsk->sdev.name = DRV_NAME;
	INIT_DELAYED_WORK(&tsk->work, tri_state_key_work);
	platform_set_drvdata(pdev, tsk);

	pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(pinctrl)) {
		dev_err(dev, "failed to get pinctrl: %ld\n", PTR_ERR(pinctrl));
		return PTR_ERR(pinctrl);
	}

	active = pinctrl_lookup_state(pinctrl, "pmx_tri_state_key_active");
	if (IS_ERR(active)) {
		dev_err(dev, "failed to lookup active pinctrl state: %ld\n",
			PTR_ERR(active));
		return PTR_ERR(active);
	}

	ret = pinctrl_select_state(pinctrl, active);
	if (ret) {
		dev_err(dev, "failed to select pinctrl state: %d\n", ret);
		return ret;
	}

	for (i = 0; i < 3; i++) {
		tsk->gpio[i] = of_get_named_gpio(dev->of_node,
						 gpio_names[i], 0);
		if (!gpio_is_valid(tsk->gpio[i])) {
			dev_err(dev, "invalid %s\n", gpio_names[i]);
			return -EINVAL;
		}

		ret = devm_gpio_request_one(dev, tsk->gpio[i], GPIOF_IN,
					    irq_names[i]);
		if (ret) {
			dev_err(dev, "failed to request %s: %d\n",
				gpio_names[i], ret);
			return ret;
		}

		tsk->irq[i] = gpio_to_irq(tsk->gpio[i]);
		if (tsk->irq[i] < 0)
			return tsk->irq[i];
	}

	ret = switch_dev_register(&tsk->sdev);
	if (ret) {
		dev_err(dev, "failed to register switch: %d\n", ret);
		return ret;
	}

	for (i = 0; i < 3; i++) {
		ret = devm_request_irq(dev, tsk->irq[i], tri_state_key_irq,
				       IRQF_TRIGGER_RISING |
				       IRQF_TRIGGER_FALLING,
				       irq_names[i], tsk);
		if (ret) {
			dev_err(dev, "failed to request irq: %d\n", ret);
			goto err_irq;
		}
		irq_requested[i] = true;

		if (!enable_irq_wake(tsk->irq[i]))
			tsk->wake_enabled[i] = true;
		else
			dev_dbg(dev, "wakeup not supported for irq %d\n",
				tsk->irq[i]);
	}

	schedule_delayed_work(&tsk->work, msecs_to_jiffies(200));

	return 0;

err_irq:
	for (i = 0; i < 3; i++) {
		if (irq_requested[i])
			disable_irq(tsk->irq[i]);
		if (tsk->wake_enabled[i]) {
			disable_irq_wake(tsk->irq[i]);
			tsk->wake_enabled[i] = false;
		}
	}
	cancel_delayed_work_sync(&tsk->work);
	switch_dev_unregister(&tsk->sdev);
	return ret;
}

static int tri_state_key_remove(struct platform_device *pdev)
{
	struct tri_state_key *tsk = platform_get_drvdata(pdev);
	int i;

	for (i = 0; i < 3; i++) {
		disable_irq(tsk->irq[i]);
		if (tsk->wake_enabled[i]) {
			disable_irq_wake(tsk->irq[i]);
			tsk->wake_enabled[i] = false;
		}
	}
	cancel_delayed_work_sync(&tsk->work);
	switch_dev_unregister(&tsk->sdev);

	return 0;
}

static const struct of_device_id tri_state_key_of_match[] = {
	{ .compatible = "oneplus,tri-state-key" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, tri_state_key_of_match);

static struct platform_driver tri_state_key_driver = {
	.probe = tri_state_key_probe,
	.remove = tri_state_key_remove,
	.driver = {
		.name = DRV_NAME,
		.of_match_table = tri_state_key_of_match,
	},
};
module_platform_driver(tri_state_key_driver);

MODULE_DESCRIPTION("OnePlus tri-state key driver");
MODULE_LICENSE("GPL v2");
