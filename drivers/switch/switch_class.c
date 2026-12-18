// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2008 Google, Inc.
 */
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/switch.h>

static struct class *switch_class;
static atomic_t device_count;

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct switch_dev *sdev = dev_get_drvdata(dev);

	if (!sdev)
		return -ENODEV;

	if (sdev->print_state) {
		int ret = sdev->print_state(sdev, buf);

		if (ret >= 0)
			return ret;
	}
	return sprintf(buf, "%d\n", sdev->state);
}

static ssize_t name_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct switch_dev *sdev = dev_get_drvdata(dev);

	if (!sdev)
		return -ENODEV;

	if (sdev->print_name) {
		int ret = sdev->print_name(sdev, buf);

		if (ret >= 0)
			return ret;
	}
	return sprintf(buf, "%s\n", sdev->name);
}

static DEVICE_ATTR_RO(state);
static DEVICE_ATTR_RO(name);

void switch_set_state(struct switch_dev *sdev, int state)
{
	char name_buf[120];
	char state_buf[120];
	char *prop_buf;
	char *envp[3];
	int env_offset = 0;
	int length;

	if (sdev->state == state)
		return;

	sdev->state = state;
	prop_buf = (char *)get_zeroed_page(GFP_KERNEL);
	if (!prop_buf) {
		kobject_uevent(&sdev->dev->kobj, KOBJ_CHANGE);
		return;
	}

	length = name_show(sdev->dev, NULL, prop_buf);
	if (length > 0) {
		if (prop_buf[length - 1] == '\n')
			prop_buf[length - 1] = '\0';
		snprintf(name_buf, sizeof(name_buf), "SWITCH_NAME=%s",
			 prop_buf);
		envp[env_offset++] = name_buf;
	}

	length = state_show(sdev->dev, NULL, prop_buf);
	if (length > 0) {
		if (prop_buf[length - 1] == '\n')
			prop_buf[length - 1] = '\0';
		snprintf(state_buf, sizeof(state_buf), "SWITCH_STATE=%s",
			 prop_buf);
		envp[env_offset++] = state_buf;
	}
	envp[env_offset] = NULL;
	kobject_uevent_env(&sdev->dev->kobj, KOBJ_CHANGE, envp);
	free_page((unsigned long)prop_buf);
}
EXPORT_SYMBOL_GPL(switch_set_state);

static int create_switch_class(void)
{
	if (!switch_class) {
		switch_class = class_create(THIS_MODULE, "switch");
		if (IS_ERR(switch_class))
			return PTR_ERR(switch_class);
		atomic_set(&device_count, 0);
	}
	return 0;
}

int switch_dev_register(struct switch_dev *sdev)
{
	int ret;

	ret = create_switch_class();
	if (ret < 0)
		return ret;

	sdev->index = atomic_inc_return(&device_count);
	sdev->state = 0;
	sdev->dev = device_create(switch_class, NULL,
				  MKDEV(0, sdev->index), sdev, sdev->name);
	if (IS_ERR(sdev->dev)) {
		ret = PTR_ERR(sdev->dev);
		sdev->dev = NULL;
		return ret;
	}

	ret = device_create_file(sdev->dev, &dev_attr_state);
	if (ret < 0)
		goto err_state;

	ret = device_create_file(sdev->dev, &dev_attr_name);
	if (ret < 0)
		goto err_name;

	return 0;

err_name:
	device_remove_file(sdev->dev, &dev_attr_state);
err_state:
	device_destroy(switch_class, MKDEV(0, sdev->index));
	sdev->dev = NULL;
	return ret;
}
EXPORT_SYMBOL_GPL(switch_dev_register);

void switch_dev_unregister(struct switch_dev *sdev)
{
	if (!sdev->dev)
		return;
	dev_set_drvdata(sdev->dev, NULL);
	device_remove_file(sdev->dev, &dev_attr_name);
	device_remove_file(sdev->dev, &dev_attr_state);
	device_destroy(switch_class, MKDEV(0, sdev->index));
	sdev->dev = NULL;
}
EXPORT_SYMBOL_GPL(switch_dev_unregister);

static int __init switch_class_init(void)
{
	return create_switch_class();
}

static void __exit switch_class_exit(void)
{
	class_destroy(switch_class);
}

module_init(switch_class_init);
module_exit(switch_class_exit);

MODULE_DESCRIPTION("Switch class driver");
MODULE_LICENSE("GPL v2");
