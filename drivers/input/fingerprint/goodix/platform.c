// SPDX-License-Identifier: GPL-2.0
/*
 * platform independent driver interface
 *
 * Copyright (c) 2017 Goodix
 */
#include <linux/delay.h>
#include <linux/workqueue.h>
#include <linux/of_gpio.h>
#include <linux/gpio.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>

#include "gf_spi.h"

int gf_pinctrl_init(struct gf_dev *gf_dev)
{
	struct device *dev = &gf_dev->spi->dev;
	int ret;

	gf_dev->gf_pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR_OR_NULL(gf_dev->gf_pinctrl)) {
		dev_err(dev, "target does not use pinctrl\n");
		ret = PTR_ERR(gf_dev->gf_pinctrl);
		goto err;
	}

	gf_dev->gpio_state_enable =
		pinctrl_lookup_state(gf_dev->gf_pinctrl, "fp_en_init");
	if (IS_ERR_OR_NULL(gf_dev->gpio_state_enable)) {
		dev_err(dev, "cannot get fp_en_init state\n");
		ret = PTR_ERR(gf_dev->gpio_state_enable);
		goto err;
	}

	gf_dev->gpio_state_disable =
		pinctrl_lookup_state(gf_dev->gf_pinctrl, "fp_dis_init");
	if (IS_ERR_OR_NULL(gf_dev->gpio_state_disable)) {
		dev_err(dev, "cannot get fp_dis_init state\n");
		ret = PTR_ERR(gf_dev->gpio_state_disable);
		goto err;
	}

	return 0;
err:
	gf_dev->gf_pinctrl = NULL;
	gf_dev->gpio_state_enable = NULL;
	gf_dev->gpio_state_disable = NULL;
	return ret;
}

int gf_parse_dts(struct gf_dev *gf_dev)
{
	struct device *dev = &gf_dev->spi->dev;
	int r;

	gf_dev->reset_gpio = of_get_named_gpio(dev->of_node,
					       "fp-gpio-reset", 0);
	if (!gpio_is_valid(gf_dev->reset_gpio)) {
		dev_err(dev, "reset GPIO is invalid: %d\n",
			gf_dev->reset_gpio);
		return -EINVAL;
	}

	r = gpio_request(gf_dev->reset_gpio, "goodix_reset");
	if (r) {
		dev_err(dev, "failed to request reset GPIO: %d\n", r);
		return r;
	}
	gpio_direction_output(gf_dev->reset_gpio, 1);

	gf_dev->irq_gpio = of_get_named_gpio(dev->of_node,
					     "fp-gpio-irq", 0);
	if (!gpio_is_valid(gf_dev->irq_gpio)) {
		dev_err(dev, "IRQ GPIO is invalid: %d\n", gf_dev->irq_gpio);
		gpio_free(gf_dev->reset_gpio);
		return -EINVAL;
	}

	r = gpio_request(gf_dev->irq_gpio, "goodix_irq");
	if (r) {
		dev_err(dev, "failed to request IRQ GPIO: %d\n", r);
		gpio_free(gf_dev->reset_gpio);
		return r;
	}
	gpio_direction_input(gf_dev->irq_gpio);

	if (of_property_read_bool(dev->of_node, "oem,dumpling")) {
		gf_dev->project_version = 0x02;
		gf_dev->enable_gpio = of_get_named_gpio(dev->of_node,
							"fp-gpio-enable", 0);
		if (gpio_is_valid(gf_dev->enable_gpio)) {
			r = devm_gpio_request(dev, gf_dev->enable_gpio,
					      "goodix_en");
			if (r) {
				dev_err(dev, "failed to request enable GPIO %d: %d\n",
					gf_dev->enable_gpio, r);
				gf_cleanup(gf_dev);
				return r;
			}
		} else {
			dev_dbg(dev, "no enable GPIO, using pinctrl only\n");
		}
	} else {
		gf_dev->project_version = 0x01;
	}

	dev_dbg(dev, "irq=%d reset=%d enable=%d project=%d\n",
		gf_dev->irq_gpio, gf_dev->reset_gpio, gf_dev->enable_gpio,
		gf_dev->project_version);
	return 0;
}

void gf_cleanup(struct gf_dev *gf_dev)
{
	if (gpio_is_valid(gf_dev->irq_gpio)) {
		gpio_free(gf_dev->irq_gpio);
		gf_dev->irq_gpio = -EINVAL;
	}
	if (gpio_is_valid(gf_dev->reset_gpio)) {
		gpio_free(gf_dev->reset_gpio);
		gf_dev->reset_gpio = -EINVAL;
	}
}

int gf_power_on(struct gf_dev *gf_dev)
{
	msleep(10);
	dev_dbg(&gf_dev->spi->dev, "power on\n");
	return 0;
}

int gf_power_off(struct gf_dev *gf_dev)
{
	dev_dbg(&gf_dev->spi->dev, "power off\n");
	return 0;
}

int gf_hw_reset(struct gf_dev *gf_dev, unsigned int delay_ms)
{
	if (!gf_dev) {
		pr_err("input buffer is NULL\n");
		return -EINVAL;
	}

	gpio_direction_output(gf_dev->reset_gpio, 1);
	gpio_set_value(gf_dev->reset_gpio, 0);
	mdelay(3);
	gpio_set_value(gf_dev->reset_gpio, 1);
	mdelay(delay_ms);
	return 0;
}

int gf_irq_num(struct gf_dev *gf_dev)
{
	if (!gf_dev) {
		pr_err("input buffer is NULL\n");
		return -EINVAL;
	}
	return gpio_to_irq(gf_dev->irq_gpio);
}
