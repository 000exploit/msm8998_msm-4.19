// SPDX-License-Identifier: GPL-2.0
/*
 * OnePlus fingerprint sensor ID detector (FPC vs Goodix and model)
 */

#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>

#include "fingerprint_detect.h"

int fp_version;
EXPORT_SYMBOL_GPL(fp_version);

static int fingerprint_detect_request_named_gpio(
		struct fingerprint_detect_data *fp_detect,
		const char *label, int *gpio)
{
	struct device *dev = fp_detect->dev;
	struct device_node *np = dev->of_node;
	int rc;

	rc = of_get_named_gpio(np, label, 0);
	if (rc < 0) {
		dev_err(dev, "failed to get '%s': %d\n", label, rc);
		*gpio = rc;
		return rc;
	}
	*gpio = rc;

	rc = devm_gpio_request(dev, *gpio, label);
	if (rc) {
		dev_err(dev, "failed to request gpio %d: %d\n", *gpio, rc);
		return rc;
	}

	dev_dbg(dev, "%s - gpio: %d\n", label, *gpio);
	return 0;
}

static ssize_t sensor_version_show(struct device *device,
				   struct device_attribute *attribute,
				   char *buffer)
{
	struct fingerprint_detect_data *fp_detect = dev_get_drvdata(device);

	return scnprintf(buffer, PAGE_SIZE, "%i\n", fp_detect->sensor_version);
}

static DEVICE_ATTR_RO(sensor_version);

static struct attribute *attributes[] = {
	&dev_attr_sensor_version.attr,
	NULL
};

static const struct attribute_group attribute_group = {
	.attrs = attributes,
};

static int fp_pinctrl_init(struct fingerprint_detect_data *fp_dev)
{
	struct device *dev = fp_dev->dev;
	int ret;

	fp_dev->fp_pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR_OR_NULL(fp_dev->fp_pinctrl)) {
		dev_err(dev, "target does not use pinctrl\n");
		ret = PTR_ERR(fp_dev->fp_pinctrl);
		goto err;
	}

	fp_dev->fp_enable =
		pinctrl_lookup_state(fp_dev->fp_pinctrl, "fp_enable");
	if (IS_ERR_OR_NULL(fp_dev->fp_enable)) {
		dev_err(dev, "cannot get fp_enable state\n");
		ret = PTR_ERR(fp_dev->fp_enable);
		goto err;
	}

	ret = pinctrl_select_state(fp_dev->fp_pinctrl, fp_dev->fp_enable);
	if (ret) {
		dev_err(dev, "cannot set fp_enable pins: %d\n", ret);
		goto err;
	}

	fp_dev->id_state_init =
		pinctrl_lookup_state(fp_dev->fp_pinctrl, "fp_id_init");
	if (IS_ERR_OR_NULL(fp_dev->id_state_init)) {
		dev_err(dev, "cannot get fp_id_init state\n");
		ret = PTR_ERR(fp_dev->id_state_init);
		goto err;
	}

	ret = pinctrl_select_state(fp_dev->fp_pinctrl, fp_dev->id_state_init);
	if (ret) {
		dev_err(dev, "cannot set fp_id_init pins: %d\n", ret);
		goto err;
	}

	return 0;

err:
	fp_dev->fp_pinctrl = NULL;
	fp_dev->id_state_init = NULL;
	fp_dev->fp_enable = NULL;
	return ret;
}

static int fingerprint_detect_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct fingerprint_detect_data *fp_detect;
	int id0, id1, id2;
	int rc;

	fp_detect = devm_kzalloc(dev, sizeof(*fp_detect), GFP_KERNEL);
	if (!fp_detect)
		return -ENOMEM;

	fp_detect->dev = dev;
	dev_set_drvdata(dev, fp_detect);

	if (!np) {
		dev_err(dev, "no of node found\n");
		return -EINVAL;
	}

	if (of_property_read_bool(np, "oem,dumpling"))
		fp_detect->project_version = 0x02;
	else
		fp_detect->project_version = 0x01;

	rc = fp_pinctrl_init(fp_detect);
	if (rc)
		return rc;

	rc = fingerprint_detect_request_named_gpio(fp_detect, "fp-gpio-id0",
						   &fp_detect->id0_gpio);
	if (rc)
		return rc;

	rc = fingerprint_detect_request_named_gpio(fp_detect, "fp-gpio-id1",
						   &fp_detect->id1_gpio);
	if (rc)
		return rc;

	rc = fingerprint_detect_request_named_gpio(fp_detect, "fp-gpio-id2",
						   &fp_detect->id2_gpio);
	if (rc)
		return rc;

	/*
	 * ID0(GPIO39) ID1(GPIO41) ID2(GPIO63)
	 *
	 * fpc1245
	 *   O-film  1 1 1
	 *   Primax  1 0 0
	 *   truly   0 0 1
	 *
	 * fpc1263
	 *   O-film  1 1 0
	 *   Primax  0 0 0
	 *   truly   0 1 1
	 *
	 * fpc/Goodix
	 *   qtech   0 1 0
	 *   Goodix  1 0 1
	 */
	id0 = gpio_get_value(fp_detect->id0_gpio);
	id1 = gpio_get_value(fp_detect->id1_gpio);
	id2 = gpio_get_value(fp_detect->id2_gpio);

	if (id0 && id1 && id2) {
		fp_detect->sensor_version = 0x01;
	} else if (id0 && !id1 && !id2) {
		fp_detect->sensor_version = 0x01;
	} else if (!id0 && !id1 && id2) {
		fp_detect->sensor_version = 0x01;
	} else if (id0 && id1 && !id2) {
		fp_detect->sensor_version =
			(0x02 == fp_detect->project_version) ? 0x03 : 0x02;
	} else if (!id0 && !id1 && !id2) {
		fp_detect->sensor_version = 0x02;
	} else if (!id0 && id1 && id2) {
		fp_detect->sensor_version =
			(0x02 == fp_detect->project_version) ? 0x03 : 0x02;
	} else if (!id0 && id1 && !id2) {
		fp_detect->sensor_version = 0x02;
	} else if (id0 && !id1 && id2) {
		fp_detect->sensor_version = 0x03;
	} else {
		fp_detect->sensor_version = 0;
	}

	rc = sysfs_create_group(&dev->kobj, &attribute_group);
	if (rc) {
		dev_err(dev, "could not create sysfs\n");
		return rc;
	}

	fp_version = fp_detect->sensor_version;
	dev_info(dev, "fingerprint IDs %d%d%d -> sensor version 0x%02x\n",
		 id0, id1, id2, fp_detect->sensor_version);
	return 0;
}

static const struct of_device_id fingerprint_detect_of_match[] = {
	{ .compatible = "oneplus,fpdetect", },
	{}
};
MODULE_DEVICE_TABLE(of, fingerprint_detect_of_match);

static struct platform_driver fingerprint_detect_driver = {
	.driver = {
		.name		= "fingerprint_detect",
		.of_match_table = fingerprint_detect_of_match,
	},
	.probe = fingerprint_detect_probe,
};
module_platform_driver(fingerprint_detect_driver);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("yale liu");
MODULE_DESCRIPTION("Fingerprint detect device driver.");
