// SPDX-License-Identifier: GPL-2.0
/*
 * devourer_sdio — SDIO pass-through shim for userspace drivers.
 *
 * Claims the SDIO functions named in its id table, enables them, and exposes
 * one misc device per function (/dev/devourer_sdio<N>) carrying CMD52, CMD53
 * and the card interrupt. See devourer_sdio_uapi.h for the ABI and for why
 * the interrupt needs a quench write.
 *
 * One opener at a time: a second open gets -EBUSY, the same exclusivity a
 * claimed USB interface gives.
 */
#include <linux/fs.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/mmc/card.h>
#include <linux/mmc/host.h>
#include <linux/mmc/sdio_func.h>
#include <linux/mmc/sdio_ids.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include "devourer_sdio_uapi.h"

/*
 * Lifetime: the state outlives the SDIO function. Unbinding the driver or
 * pulling the card does not revoke a file descriptor that is already open, so
 * the probe holds one reference and every open file another, and the memory
 * goes when the last of them does. After remove, `gone` is set and `func` is
 * never touched again; both are read under `lock`.
 */
struct dvr_sdio_dev {
	struct kref ref;
	struct sdio_func *func;
	struct miscdevice misc;
	char name[24];
	unsigned long open_bit;
	struct mutex lock;            /* serialises ioctls + bounce buffer */
	u8 *bounce;                   /* DMA-able CMD53 buffer */
	bool gone;                    /* function removed under an opener */

	struct dvr_sdio_irq_cfg irq_cfg;
	bool irq_claimed;
	wait_queue_head_t irq_wq;
	u64 irq_count;
	u64 irq_seen;
};

static void dvr_sdio_free(struct kref *ref)
{
	struct dvr_sdio_dev *d = container_of(ref, struct dvr_sdio_dev, ref);

	kfree(d->bounce);
	kfree(d);
}

static void dvr_sdio_irq(struct sdio_func *func)
{
	struct dvr_sdio_dev *d = sdio_get_drvdata(func);
	int i, err;

	/* Host is claimed by the SDIO irq thread here. */
	for (i = 0; i < d->irq_cfg.len; i++)
		sdio_writeb(func, d->irq_cfg.val[i], d->irq_cfg.addr + i, &err);
	d->irq_count++;
	wake_up_interruptible(&d->irq_wq);
}

static int dvr_sdio_irq_detach(struct dvr_sdio_dev *d)
{
	int err = 0;

	if (d->irq_claimed) {
		sdio_claim_host(d->func);
		err = sdio_release_irq(d->func);
		sdio_release_host(d->func);
		d->irq_claimed = false;
	}
	return err;
}

static long dvr_sdio_cmd52(struct dvr_sdio_dev *d, void __user *argp)
{
	struct dvr_sdio_cmd52 c;
	int err = 0;

	if (copy_from_user(&c, argp, sizeof(c)))
		return -EFAULT;
	if (c.fn != 0 && c.fn != d->func->num)
		return -EINVAL;

	sdio_claim_host(d->func);
	if (c.fn == 0) {
		if (c.write)
			sdio_f0_writeb(d->func, c.val, c.addr, &err);
		else
			c.val = sdio_f0_readb(d->func, c.addr, &err);
	} else {
		if (c.write)
			sdio_writeb(d->func, c.val, c.addr, &err);
		else
			c.val = sdio_readb(d->func, c.addr, &err);
	}
	sdio_release_host(d->func);
	if (err)
		return err;
	if (!c.write && copy_to_user(argp, &c, sizeof(c)))
		return -EFAULT;
	return 0;
}

static long dvr_sdio_cmd53(struct dvr_sdio_dev *d, void __user *argp)
{
	struct dvr_sdio_cmd53 c;
	void __user *ubuf;
	int err;

	if (copy_from_user(&c, argp, sizeof(c)))
		return -EFAULT;
	if (c.len == 0 || c.len > DVR_SDIO_MAX_XFER)
		return -EINVAL;
	ubuf = u64_to_user_ptr(c.buf);

	if (c.flags & DVR_SDIO_F_WRITE) {
		if (copy_from_user(d->bounce, ubuf, c.len))
			return -EFAULT;
		sdio_claim_host(d->func);
		if (c.flags & DVR_SDIO_F_FIXED)
			err = sdio_writesb(d->func, c.addr, d->bounce, c.len);
		else
			err = sdio_memcpy_toio(d->func, c.addr, d->bounce,
					       c.len);
		sdio_release_host(d->func);
		return err;
	}

	sdio_claim_host(d->func);
	if (c.flags & DVR_SDIO_F_FIXED)
		err = sdio_readsb(d->func, d->bounce, c.addr, c.len);
	else
		err = sdio_memcpy_fromio(d->func, d->bounce, c.addr, c.len);
	sdio_release_host(d->func);
	if (err)
		return err;
	if (copy_to_user(ubuf, d->bounce, c.len))
		return -EFAULT;
	return 0;
}

static long dvr_sdio_irq_cfg(struct dvr_sdio_dev *d, void __user *argp)
{
	struct dvr_sdio_irq_cfg cfg;
	int err;

	if (copy_from_user(&cfg, argp, sizeof(cfg)))
		return -EFAULT;
	if (cfg.len > sizeof(cfg.val))
		return -EINVAL;

	err = dvr_sdio_irq_detach(d);
	if (err || cfg.len == 0)
		return err;

	d->irq_cfg = cfg;
	d->irq_seen = d->irq_count;
	sdio_claim_host(d->func);
	err = sdio_claim_irq(d->func, dvr_sdio_irq);
	sdio_release_host(d->func);
	if (!err)
		d->irq_claimed = true;
	return err;
}

static long dvr_sdio_ioctl(struct file *file, unsigned int cmd,
			   unsigned long arg)
{
	struct dvr_sdio_dev *d =
		container_of(file->private_data, struct dvr_sdio_dev, misc);
	void __user *argp = (void __user *)arg;
	long ret;

	/* The interrupt wait must not hold the ioctl lock: register and FIFO
	 * traffic from other threads has to keep flowing while one sleeps. */
	if (cmd == DVR_SDIO_IOC_IRQ_WAIT) {
		struct dvr_sdio_irq_wait w;

		if (copy_from_user(&w, argp, sizeof(w)))
			return -EFAULT;
		ret = wait_event_interruptible_timeout(
			d->irq_wq, d->irq_count != d->irq_seen || d->gone,
			msecs_to_jiffies(w.timeout_ms));
		if (ret < 0)
			return ret;
		if (d->gone)
			return -ENODEV;
		w.fired = d->irq_count != d->irq_seen;
		w.count = d->irq_count;
		d->irq_seen = w.count;
		if (copy_to_user(argp, &w, sizeof(w)))
			return -EFAULT;
		return 0;
	}

	mutex_lock(&d->lock);
	if (d->gone) {
		ret = -ENODEV;
		goto out;
	}
	switch (cmd) {
	case DVR_SDIO_IOC_INFO: {
		struct dvr_sdio_info info = {
			.abi_version = DVR_SDIO_ABI_VERSION,
			.vendor = d->func->vendor,
			.device = d->func->device,
			.func_num = d->func->num,
			.cur_blksize = d->func->cur_blksize,
			.max_blksize = d->func->max_blksize,
			.clock_hz = d->func->card->host->ios.clock,
			.timing = d->func->card->host->ios.timing,
		};
		ret = copy_to_user(argp, &info, sizeof(info)) ? -EFAULT : 0;
		break;
	}
	case DVR_SDIO_IOC_CMD52:
		ret = dvr_sdio_cmd52(d, argp);
		break;
	case DVR_SDIO_IOC_CMD53:
		ret = dvr_sdio_cmd53(d, argp);
		break;
	case DVR_SDIO_IOC_IRQ_CFG:
		ret = dvr_sdio_irq_cfg(d, argp);
		break;
	case DVR_SDIO_IOC_SET_BLKSIZE: {
		u32 blksz;

		if (copy_from_user(&blksz, argp, sizeof(blksz))) {
			ret = -EFAULT;
			break;
		}
		sdio_claim_host(d->func);
		ret = sdio_set_block_size(d->func, blksz);
		sdio_release_host(d->func);
		break;
	}
	default:
		ret = -ENOTTY;
	}
out:
	mutex_unlock(&d->lock);
	return ret;
}

static int dvr_sdio_open(struct inode *inode, struct file *file)
{
	struct dvr_sdio_dev *d =
		container_of(file->private_data, struct dvr_sdio_dev, misc);

	/* misc_open() calls this under the misc mutex that misc_deregister()
	 * takes, and remove deregisters before it drops the probe reference, so
	 * `d` is alive here. */
	if (test_and_set_bit(0, &d->open_bit))
		return -EBUSY;
	kref_get(&d->ref);
	return 0;
}

static int dvr_sdio_release(struct inode *inode, struct file *file)
{
	struct dvr_sdio_dev *d =
		container_of(file->private_data, struct dvr_sdio_dev, misc);

	mutex_lock(&d->lock);
	if (!d->gone)
		dvr_sdio_irq_detach(d);
	mutex_unlock(&d->lock);
	clear_bit(0, &d->open_bit);
	kref_put(&d->ref, dvr_sdio_free);
	return 0;
}

static const struct file_operations dvr_sdio_fops = {
	.owner = THIS_MODULE,
	.open = dvr_sdio_open,
	.release = dvr_sdio_release,
	.unlocked_ioctl = dvr_sdio_ioctl,
	.compat_ioctl = dvr_sdio_ioctl,
};

static int dvr_sdio_probe(struct sdio_func *func,
			  const struct sdio_device_id *id)
{
	struct dvr_sdio_dev *d;
	int err;

	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	kref_init(&d->ref);
	d->bounce = kmalloc(DVR_SDIO_MAX_XFER, GFP_KERNEL);
	if (!d->bounce) {
		err = -ENOMEM;
		goto err_put;
	}
	d->func = func;
	mutex_init(&d->lock);
	init_waitqueue_head(&d->irq_wq);
	sdio_set_drvdata(func, d);

	sdio_claim_host(func);
	err = sdio_enable_func(func);
	if (!err)
		err = sdio_set_block_size(func, 512);
	sdio_release_host(func);
	if (err) {
		dev_err(&func->dev, "enable/blocksize failed: %d\n", err);
		goto err_put;
	}

	snprintf(d->name, sizeof(d->name), "devourer_sdio%u",
		 func->card->host->index);
	d->misc.minor = MISC_DYNAMIC_MINOR;
	d->misc.name = d->name;
	d->misc.fops = &dvr_sdio_fops;
	d->misc.parent = &func->dev;
	err = misc_register(&d->misc);
	if (err) {
		sdio_claim_host(func);
		sdio_disable_func(func);
		sdio_release_host(func);
		goto err_put;
	}
	dev_info(&func->dev, "%04x:%04x fn%u as /dev/%s (blk %u, %u Hz)\n",
		 func->vendor, func->device, func->num, d->name,
		 func->cur_blksize, func->card->host->ios.clock);
	return 0;

err_put:
	sdio_set_drvdata(func, NULL);
	kref_put(&d->ref, dvr_sdio_free);
	return err;
}

static void dvr_sdio_remove(struct sdio_func *func)
{
	struct dvr_sdio_dev *d = sdio_get_drvdata(func);

	misc_deregister(&d->misc);
	mutex_lock(&d->lock);
	dvr_sdio_irq_detach(d);
	d->gone = true;
	mutex_unlock(&d->lock);
	wake_up_interruptible(&d->irq_wq);

	sdio_claim_host(func);
	sdio_disable_func(func);
	sdio_release_host(func);
	sdio_set_drvdata(func, NULL);
	kref_put(&d->ref, dvr_sdio_free);
}

static const struct sdio_device_id dvr_sdio_ids[] = {
	{ SDIO_DEVICE(0x024c, 0xb733) }, /* Realtek RTL8733BS */
	{ SDIO_DEVICE(0x024c, 0xc821) }, /* Realtek RTL8821CS */
	{ }
};
MODULE_DEVICE_TABLE(sdio, dvr_sdio_ids);

static struct sdio_driver dvr_sdio_driver = {
	.name = "devourer_sdio",
	.id_table = dvr_sdio_ids,
	.probe = dvr_sdio_probe,
	.remove = dvr_sdio_remove,
};
module_sdio_driver(dvr_sdio_driver);

MODULE_DESCRIPTION("SDIO pass-through for the devourer userspace Wi-Fi driver");
MODULE_LICENSE("GPL");
