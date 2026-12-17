/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SWITCH_H__
#define __LINUX_SWITCH_H__

#include <linux/types.h>

struct device;

struct switch_dev {
	const char	*name;
	struct device	*dev;
	int		index;
	int		state;

	ssize_t	(*print_name)(struct switch_dev *sdev, char *buf);
	ssize_t	(*print_state)(struct switch_dev *sdev, char *buf);
};

int switch_dev_register(struct switch_dev *sdev);
void switch_dev_unregister(struct switch_dev *sdev);
void switch_set_state(struct switch_dev *sdev, int state);

static inline int switch_get_state(struct switch_dev *sdev)
{
	return sdev->state;
}

#endif /* __LINUX_SWITCH_H__ */
