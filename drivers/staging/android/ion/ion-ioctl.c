// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2011 Google, Inc.
 */

#include <linux/compat.h>
#include <linux/kernel.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/syscalls.h>
#include <linux/uaccess.h>

#include "ion.h"
#include "ion_system_secure_heap.h"

union ion_ioctl_arg {
	struct ion_allocation_data allocation;
	struct ion_heap_query query;
	struct ion_prefetch_data prefetch_data;
};

struct ion_legacy_allocation_data {
	__u64 len;
	__u64 align;
	__u32 heap_id_mask;
	__u32 flags;
	__u32 handle;
};

struct ion_compat_legacy_allocation_data {
	__u32 len;
	__u32 align;
	__u32 heap_id_mask;
	__u32 flags;
	__s32 handle;
};

struct ion_legacy_fd_data {
	__u32 handle;
	__s32 fd;
};

struct ion_legacy_handle_data {
	__u32 handle;
};

struct ion_legacy_custom_data {
	__u32 cmd;
	__u32 pad;
	__u64 arg;
};

struct ion_compat_custom_data {
	__u32 cmd;
	__u32 arg;
};

#define ION_LEGACY_IOC_CUSTOM \
	_IOWR(ION_IOC_MAGIC, 6, struct ion_legacy_custom_data)
#define ION_COMPAT_LEGACY_IOC_CUSTOM \
	_IOWR(ION_IOC_MAGIC, 6, struct ion_compat_custom_data)

struct ion_compat_flush_data {
	__s32 handle;
	__s32 fd;
	__u32 vaddr;
	__u32 offset;
	__u32 length;
};

#define ION_COMPAT_LEGACY_IOC_CLEAN_CACHES \
	_IOWR(ION_IOC_MSM_MAGIC, 0, struct ion_compat_flush_data)
#define ION_COMPAT_LEGACY_IOC_INV_CACHES \
	_IOWR(ION_IOC_MSM_MAGIC, 1, struct ion_compat_flush_data)
#define ION_COMPAT_LEGACY_IOC_CLEAN_INV_CACHES \
	_IOWR(ION_IOC_MSM_MAGIC, 2, struct ion_compat_flush_data)

#define ION_LEGACY_IOC_ALLOC \
	_IOWR(ION_IOC_MAGIC, 0, struct ion_legacy_allocation_data)
#define ION_COMPAT_LEGACY_IOC_ALLOC \
	_IOWR(ION_IOC_MAGIC, 0, struct ion_compat_legacy_allocation_data)
#define ION_LEGACY_IOC_FREE \
	_IOWR(ION_IOC_MAGIC, 1, struct ion_legacy_handle_data)
#define ION_LEGACY_IOC_MAP \
	_IOWR(ION_IOC_MAGIC, 2, struct ion_legacy_fd_data)
#define ION_LEGACY_IOC_SHARE \
	_IOWR(ION_IOC_MAGIC, 4, struct ion_legacy_fd_data)
#define ION_LEGACY_IOC_IMPORT \
	_IOWR(ION_IOC_MAGIC, 5, struct ion_legacy_fd_data)
#define ION_LEGACY_IOC_SYNC \
	_IOWR(ION_IOC_MAGIC, 7, struct ion_legacy_fd_data)

struct ion_legacy_client {
	struct mutex lock;
	struct idr handles;
};

int ion_client_open(struct inode *inode, struct file *file)
{
	struct ion_legacy_client *client;

	client = kzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		return -ENOMEM;

	mutex_init(&client->lock);
	idr_init(&client->handles);
	file->private_data = client;
	return 0;
}

int ion_client_release(struct inode *inode, struct file *file)
{
	struct ion_legacy_client *client = file->private_data;
	struct dma_buf *dmabuf;
	int id;

	if (!client)
		return 0;

	idr_for_each_entry(&client->handles, dmabuf, id)
		dma_buf_put(dmabuf);
	idr_destroy(&client->handles);
	kfree(client);
	return 0;
}

static int ion_legacy_add_handle(struct ion_legacy_client *client,
				 struct dma_buf *dmabuf, __u32 *handle)
{
	int id;

	mutex_lock(&client->lock);
	id = idr_alloc(&client->handles, dmabuf, 1, 0, GFP_KERNEL);
	mutex_unlock(&client->lock);
	if (id < 0)
		return id;

	*handle = id;
	return 0;
}

static void ion_legacy_remove_handle(struct ion_legacy_client *client,
				     __u32 handle)
{
	mutex_lock(&client->lock);
	idr_remove(&client->handles, handle);
	mutex_unlock(&client->lock);
}

static long ion_legacy_cache_op(struct ion_legacy_client *client, int op,
				s32 handle, s32 fd, u32 offset, u32 length)
{
	struct dma_buf *dmabuf = NULL;
	int ret = 0;

	if (handle > 0) {
		mutex_lock(&client->lock);
		dmabuf = idr_find(&client->handles, handle);
		if (dmabuf)
			get_dma_buf(dmabuf);
		mutex_unlock(&client->lock);
	} else if (fd >= 0) {
		dmabuf = dma_buf_get(fd);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);
	}

	if (!dmabuf)
		return -EINVAL;

	/*
	 * The legacy MSM flush ioctl is used by gralloc to synchronize the
	 * whole buffer; target ION partial range sync only supports a single
	 * sg segment, so use the full-buffer dma-buf cache operations.
	 */
	switch (op) {
	case 0:	/* ION_IOC_CLEAN_CACHES */
		ret = dma_buf_end_cpu_access(dmabuf, DMA_TO_DEVICE);
		break;
	case 1:	/* ION_IOC_INV_CACHES */
		ret = dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE);
		break;
	case 2:	/* ION_IOC_CLEAN_INV_CACHES */
		ret = dma_buf_begin_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
		if (!ret)
			ret = dma_buf_end_cpu_access(dmabuf,
						     DMA_BIDIRECTIONAL);
		break;
	default:
		ret = -EINVAL;
		break;
	}
	dma_buf_put(dmabuf);
	return ret;
}

static long ion_legacy_ioctl(struct file *filp, unsigned int cmd,
			     unsigned long arg)
{
	struct ion_legacy_client *client = filp->private_data;
	struct ion_legacy_allocation_data alloc;
	struct ion_legacy_handle_data handle_data;
	struct ion_legacy_fd_data fd_data;
	struct dma_buf *dmabuf;
	int ret, fd;

	if (!client)
		return -EINVAL;

	switch (cmd) {
	case ION_LEGACY_IOC_ALLOC:
		if (copy_from_user(&alloc, (void __user *)arg, sizeof(alloc)))
			return -EFAULT;

		dmabuf = ion_alloc_dmabuf(alloc.len, alloc.heap_id_mask,
					  alloc.flags);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);

		ret = ion_legacy_add_handle(client, dmabuf, &alloc.handle);
		if (ret) {
			dma_buf_put(dmabuf);
			return ret;
		}

		if (copy_to_user((void __user *)arg, &alloc, sizeof(alloc))) {
			ion_legacy_remove_handle(client, alloc.handle);
			dma_buf_put(dmabuf);
			return -EFAULT;
		}
		return 0;

	case ION_COMPAT_LEGACY_IOC_ALLOC:
	{
		struct ion_compat_legacy_allocation_data alloc32;
		__u32 handle;

		if (copy_from_user(&alloc32, (void __user *)arg,
				   sizeof(alloc32)))
			return -EFAULT;

		dmabuf = ion_alloc_dmabuf(alloc32.len, alloc32.heap_id_mask,
					  alloc32.flags);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);

		ret = ion_legacy_add_handle(client, dmabuf, &handle);
		if (ret) {
			dma_buf_put(dmabuf);
			return ret;
		}
		alloc32.handle = handle;

		if (copy_to_user((void __user *)arg, &alloc32,
				 sizeof(alloc32))) {
			ion_legacy_remove_handle(client, handle);
			dma_buf_put(dmabuf);
			return -EFAULT;
		}
		return 0;
	}

	case ION_LEGACY_IOC_FREE:
		if (copy_from_user(&handle_data, (void __user *)arg,
				   sizeof(handle_data)))
			return -EFAULT;

		mutex_lock(&client->lock);
		dmabuf = idr_remove(&client->handles, handle_data.handle);
		mutex_unlock(&client->lock);
		if (!dmabuf)
			return -EINVAL;

		dma_buf_put(dmabuf);
		return 0;

	case ION_LEGACY_IOC_MAP:
	case ION_LEGACY_IOC_SHARE:
		if (copy_from_user(&fd_data, (void __user *)arg, sizeof(fd_data)))
			return -EFAULT;

		mutex_lock(&client->lock);
		dmabuf = idr_find(&client->handles, fd_data.handle);
		if (dmabuf)
			get_dma_buf(dmabuf);
		mutex_unlock(&client->lock);
		if (!dmabuf)
			return -EINVAL;

		fd = dma_buf_fd(dmabuf, O_CLOEXEC);
		if (fd < 0) {
			dma_buf_put(dmabuf);
			return fd;
		}

		fd_data.fd = fd;
		if (copy_to_user((void __user *)arg, &fd_data, sizeof(fd_data))) {
			ksys_close(fd);
			return -EFAULT;
		}
		return 0;

	case ION_LEGACY_IOC_IMPORT:
		if (copy_from_user(&fd_data, (void __user *)arg, sizeof(fd_data)))
			return -EFAULT;

		dmabuf = dma_buf_get(fd_data.fd);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);

		ret = ion_legacy_add_handle(client, dmabuf, &fd_data.handle);
		if (ret) {
			dma_buf_put(dmabuf);
			return ret;
		}

		if (copy_to_user((void __user *)arg, &fd_data, sizeof(fd_data))) {
			ion_legacy_remove_handle(client, fd_data.handle);
			dma_buf_put(dmabuf);
			return -EFAULT;
		}
		return 0;

	case ION_LEGACY_IOC_SYNC:
		return 0;

	case ION_LEGACY_IOC_CUSTOM:
	{
		struct ion_legacy_custom_data custom;

		if (copy_from_user(&custom, (void __user *)arg,
				   sizeof(custom)))
			return -EFAULT;
		return ion_legacy_ioctl(filp, custom.cmd, custom.arg);
	}

	case ION_COMPAT_LEGACY_IOC_CUSTOM:
	{
		struct ion_compat_custom_data custom32;

		if (copy_from_user(&custom32, (void __user *)arg,
				   sizeof(custom32)))
			return -EFAULT;
		return ion_legacy_ioctl(filp, custom32.cmd,
					(unsigned long)compat_ptr(custom32.arg));
	}

	case ION_IOC_CLEAN_CACHES:
	case ION_IOC_INV_CACHES:
	case ION_IOC_CLEAN_INV_CACHES:
	{
		struct ion_flush_data flush;

		if (copy_from_user(&flush, (void __user *)arg,
				   sizeof(flush)))
			return -EFAULT;
		return ion_legacy_cache_op(client,
					   _IOC_NR(cmd) -
					   _IOC_NR(ION_IOC_CLEAN_CACHES),
					   flush.handle, flush.fd,
					   flush.offset, flush.length);
	}

	case ION_COMPAT_LEGACY_IOC_CLEAN_CACHES:
	case ION_COMPAT_LEGACY_IOC_INV_CACHES:
	case ION_COMPAT_LEGACY_IOC_CLEAN_INV_CACHES:
	{
		struct ion_compat_flush_data flush32;

		if (copy_from_user(&flush32, (void __user *)arg,
				   sizeof(flush32)))
			return -EFAULT;
		return ion_legacy_cache_op(client,
					   _IOC_NR(cmd) -
					   _IOC_NR(ION_COMPAT_LEGACY_IOC_CLEAN_CACHES),
					   flush32.handle, flush32.fd,
					   flush32.offset, flush32.length);
	}

	default:
		return -ENOTTY;
	}
}

static bool ion_legacy_cmd(unsigned int cmd)
{
	switch (cmd) {
	case ION_LEGACY_IOC_ALLOC:
	case ION_COMPAT_LEGACY_IOC_ALLOC:
	case ION_LEGACY_IOC_FREE:
	case ION_LEGACY_IOC_MAP:
	case ION_LEGACY_IOC_SHARE:
	case ION_LEGACY_IOC_IMPORT:
	case ION_LEGACY_IOC_SYNC:
	case ION_LEGACY_IOC_CUSTOM:
	case ION_COMPAT_LEGACY_IOC_CUSTOM:
	case ION_IOC_CLEAN_CACHES:
	case ION_IOC_INV_CACHES:
	case ION_IOC_CLEAN_INV_CACHES:
	case ION_COMPAT_LEGACY_IOC_CLEAN_CACHES:
	case ION_COMPAT_LEGACY_IOC_INV_CACHES:
	case ION_COMPAT_LEGACY_IOC_CLEAN_INV_CACHES:
		return true;
	default:
		return false;
	}
}

static int validate_ioctl_arg(unsigned int cmd, union ion_ioctl_arg *arg)
{
	switch (cmd) {
	case ION_IOC_HEAP_QUERY:
		if (arg->query.reserved0 ||
		    arg->query.reserved1 ||
		    arg->query.reserved2)
			return -EINVAL;
		break;
	default:
		break;
	}

	return 0;
}

/* fix up the cases where the ioctl direction bits are incorrect */
static unsigned int ion_ioctl_dir(unsigned int cmd)
{
	switch (cmd) {
	default:
		return _IOC_DIR(cmd);
	}
}

long ion_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	int ret = 0;
	unsigned int dir;
	union ion_ioctl_arg data;

	if (ion_legacy_cmd(cmd))
		return ion_legacy_ioctl(filp, cmd, arg);

	dir = ion_ioctl_dir(cmd);

	if (_IOC_SIZE(cmd) > sizeof(data))
		return -EINVAL;

	/*
	 * The copy_from_user is unconditional here for both read and write
	 * to do the validate. If there is no write for the ioctl, the
	 * buffer is cleared
	 */
	if (copy_from_user(&data, (void __user *)arg, _IOC_SIZE(cmd)))
		return -EFAULT;

	ret = validate_ioctl_arg(cmd, &data);
	if (ret) {
		pr_warn_once("%s: ioctl validate failed\n", __func__);
		return ret;
	}

	if (!(dir & _IOC_WRITE))
		memset(&data, 0, sizeof(data));

	switch (cmd) {
	case ION_IOC_ALLOC:
	{
		int fd;

		fd = ion_alloc_fd(data.allocation.len,
				  data.allocation.heap_id_mask,
				  data.allocation.flags);
		if (fd < 0)
			return fd;

		data.allocation.fd = fd;

		break;
	}
	case ION_IOC_HEAP_QUERY:
		ret = ion_query_heaps(&data.query);
		break;
	case ION_IOC_PREFETCH:
	{
		int ret;

		ret = ion_walk_heaps(data.prefetch_data.heap_id,
				     (enum ion_heap_type)
				     ION_HEAP_TYPE_SYSTEM_SECURE,
				     (void *)&data.prefetch_data,
				     ion_system_secure_heap_prefetch);
		if (ret)
			return ret;
		break;
	}
	case ION_IOC_DRAIN:
	{
		int ret;

		ret = ion_walk_heaps(data.prefetch_data.heap_id,
				     (enum ion_heap_type)
				     ION_HEAP_TYPE_SYSTEM_SECURE,
				     (void *)&data.prefetch_data,
				     ion_system_secure_heap_drain);

		if (ret)
			return ret;
		break;
	}
	default:
		return -ENOTTY;
	}

	if (dir & _IOC_READ) {
		if (copy_to_user((void __user *)arg, &data, _IOC_SIZE(cmd)))
			return -EFAULT;
	}
	return ret;
}
