// SPDX-License-Identifier: GPL-2.0
/*
 * Clean-room compatibility SPI driver for ICM-42688-P IMU exposing
 * /dev/imu_icm42688 with the stock userspace ioctl ABI (0x80206901).
 *
 * Targets Linux 6.1.x (D-Robotics X5 / Yuka Mini 2).
 */

#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/spi/spi.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <asm/byteorder.h>

#define IMU_CLASS_NAME		"imu_dev"
#define IMU_NODE_NAME		"imu_icm42688"
#define IMU_SPI_MAX_HZ		10000000U
#define IMU_WHO_AM_I_REG	0x75
#define IMU_WHO_AM_I_VAL	0x47
#define IMU_BURST_START_REG	0x1d
#define IMU_SPI_READ_FLAG	0x80
#define IMU_BURST_LEN		14
#define IMU_MAX_BUSY_TICKS	20

typedef int (*agilex_imu_trigger_fn)(u64 tick);
extern int agilex_register_imu_trigger(agilex_imu_trigger_fn fn);
extern void agilex_unregister_imu_trigger(agilex_imu_trigger_fn fn);

struct agilex_imu_sample {
	s16 temp;
	s16 accel[3];
	s16 gyro[3];
	u16 reserved0;
	u64 trigger_tick;
	u32 seq;
	u32 reserved1;
} __packed;

#define AGILEX_IMU_IOC_MAGIC	'i'
#define AGILEX_IMU_GET_SAMPLE	_IOR(AGILEX_IMU_IOC_MAGIC, 1, struct agilex_imu_sample) /* 0x80206901 */

struct icm42688_reg_pair {
	u8 reg;
	u8 val;
};

/*
 * Exact 14-entry register initialization sequence observed in stock 2.3.30.39:
 *   Bank 1: 0x0c=0x01, 0x0d=0x01, 0x0e=0xf0
 *   Bank 2: 0x03=0x02, 0x04=0x01, 0x05=0xf0
 *   Bank 0: PWR_MGMT0=0x0f (LN gyro+accel), GYRO_CONFIG0=0x46 (+/-500 dps, 1 kHz),
 *           ACCEL_CONFIG0=0x26 (+/-8 g, 1 kHz), INT_CONFIG=0x03, INT_SOURCE0=0x08
 */
static const struct icm42688_reg_pair icm42688_init_seq[] = {
	{ 0x76, 0x01 },
	{ 0x0c, 0x01 },
	{ 0x0d, 0x01 },
	{ 0x0e, 0xf0 },
	{ 0x76, 0x02 },
	{ 0x03, 0x02 },
	{ 0x04, 0x01 },
	{ 0x05, 0xf0 },
	{ 0x76, 0x00 },
	{ 0x4e, 0x0f },
	{ 0x4f, 0x46 },
	{ 0x50, 0x26 },
	{ 0x14, 0x03 },
	{ 0x65, 0x08 },
};

/*
 * Use REGCACHE_NONE instead of stock REGCACHE_RBTREE to avoid cross-bank
 * aliasing on registers 0x03..0x0e after writing REG_BANK_SEL (0x76).
 * devm_regmap_init_spi() applies SPI read_flag_mask = 0x80 via regmap_spi bus.
 */
static const struct regmap_config imu_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
	.cache_type = REGCACHE_NONE,
};

struct agilex_imu_dev {
	struct spi_device *spi;
	struct regmap *regmap;
	dev_t devno;
	struct cdev cdev;
	struct class *class;
	struct device *device;
	struct spi_transfer xfers[2];
	struct spi_message msg;
	u8 tx_cmd;
	u8 rx_buf[IMU_BURST_LEN];
	bool xfer_idle;
	u8 busy_count;
	u64 pending_tick;
	spinlock_t lock;
	wait_queue_head_t usr_wq;
	int data_ready;
	struct agilex_imu_sample sample;
};

static struct agilex_imu_dev *g_imu_dev;
static DEFINE_SPINLOCK(g_imu_ptr_lock);

static void imu_spi_complete(void *context)
{
	struct agilex_imu_dev *idev = context;
	const __be16 *raw = (const __be16 *)idev->rx_buf;
	unsigned long flags;

	spin_lock_irqsave(&idev->lock, flags);
	if (idev->msg.status == 0) {
		idev->sample.temp = (s16)be16_to_cpu(raw[0]);
		idev->sample.accel[0] = (s16)be16_to_cpu(raw[1]);
		idev->sample.accel[1] = (s16)be16_to_cpu(raw[2]);
		idev->sample.accel[2] = (s16)be16_to_cpu(raw[3]);
		idev->sample.gyro[0] = (s16)be16_to_cpu(raw[4]);
		idev->sample.gyro[1] = (s16)be16_to_cpu(raw[5]);
		idev->sample.gyro[2] = (s16)be16_to_cpu(raw[6]);
		idev->sample.reserved0 = 0;
		idev->sample.trigger_tick = idev->pending_tick;
		idev->sample.seq++;
		idev->sample.reserved1 = 0;
		idev->data_ready = 1;
	}
	idev->xfer_idle = true;
	spin_unlock_irqrestore(&idev->lock, flags);

	if (idev->msg.status == 0)
		wake_up_interruptible(&idev->usr_wq);
}

int icm42688_spi_async(u64 tick)
{
	struct agilex_imu_dev *idev;
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&g_imu_ptr_lock, flags);
	idev = g_imu_dev;
	if (!idev) {
		spin_unlock_irqrestore(&g_imu_ptr_lock, flags);
		return -ENODEV;
	}

	spin_lock(&idev->lock);
	if (!idev->xfer_idle) {
		idev->busy_count++;
		if (idev->busy_count > IMU_MAX_BUSY_TICKS) {
			pr_warn_ratelimited("agilex_icm42688: SPI busy timeout, forcing retry\n");
			idev->busy_count = 0;
			idev->xfer_idle = true;
		} else {
			spin_unlock(&idev->lock);
			spin_unlock_irqrestore(&g_imu_ptr_lock, flags);
			return -EBUSY;
		}
	}

	idev->xfer_idle = false;
	idev->busy_count = 0;
	idev->pending_tick = tick;
	spin_unlock(&idev->lock);

	ret = spi_async(idev->spi, &idev->msg);
	if (ret) {
		spin_lock(&idev->lock);
		idev->xfer_idle = true;
		spin_unlock(&idev->lock);
	}
	spin_unlock_irqrestore(&g_imu_ptr_lock, flags);

	return ret;
}
EXPORT_SYMBOL_GPL(icm42688_spi_async);

static int imu_open(struct inode *inode, struct file *file)
{
	struct agilex_imu_dev *idev = container_of(inode->i_cdev,
						   struct agilex_imu_dev, cdev);

	file->private_data = idev;
	return 0;
}

static int imu_release(struct inode *inode, struct file *file)
{
	file->private_data = NULL;
	return 0;
}

static long imu_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct agilex_imu_dev *idev = file->private_data;
	struct agilex_imu_sample out;
	unsigned long flags;
	int ret;

	if (cmd != AGILEX_IMU_GET_SAMPLE)
		return -ENOTTY;

	ret = wait_event_interruptible(idev->usr_wq,
				       READ_ONCE(idev->data_ready) != 0);
	if (ret)
		return ret;

	spin_lock_irqsave(&idev->lock, flags);
	idev->data_ready = 0;
	out = idev->sample;
	spin_unlock_irqrestore(&idev->lock, flags);

	if (copy_to_user((void __user *)arg, &out, sizeof(out)))
		return -EFAULT;

	return 0;
}

static const struct file_operations imu_fops = {
	.owner = THIS_MODULE,
	.open = imu_open,
	.release = imu_release,
	.unlocked_ioctl = imu_ioctl,
};

static int imu_hw_init(struct agilex_imu_dev *idev)
{
	unsigned int who = 0;
	size_t i;
	int ret;

	ret = regmap_read(idev->regmap, IMU_WHO_AM_I_REG, &who);
	if (ret) {
		dev_err(&idev->spi->dev, "failed to read WHO_AM_I: %d\n", ret);
		return ret;
	}

	if (who != IMU_WHO_AM_I_VAL) {
		dev_err(&idev->spi->dev,
			"unexpected WHO_AM_I: 0x%02x (expected 0x%02x)\n",
			who, IMU_WHO_AM_I_VAL);
		return -ENODEV;
	}

	for (i = 0; i < ARRAY_SIZE(icm42688_init_seq); i++) {
		ret = regmap_write(idev->regmap,
				   icm42688_init_seq[i].reg,
				   icm42688_init_seq[i].val);
		if (ret) {
			dev_err(&idev->spi->dev,
				"init write failed at idx %zu (0x%02x=0x%02x): %d\n",
				i, icm42688_init_seq[i].reg,
				icm42688_init_seq[i].val, ret);
			return ret;
		}
	}

	dev_info(&idev->spi->dev, "ICM-42688 initialized (WHO_AM_I=0x%02x)\n", who);
	return 0;
}

static int imu_dev_probe(struct spi_device *spi)
{
	struct agilex_imu_dev *idev;
	unsigned long flags;
	int ret;

	spi->max_speed_hz = IMU_SPI_MAX_HZ;
	spi->bits_per_word = 8;
	spi->mode = SPI_MODE_0;

	ret = spi_setup(spi);
	if (ret) {
		dev_err(&spi->dev, "spi_setup failed: %d\n", ret);
		return ret;
	}

	idev = devm_kzalloc(&spi->dev, sizeof(*idev), GFP_KERNEL);
	if (!idev)
		return -ENOMEM;

	idev->spi = spi;
	spin_lock_init(&idev->lock);
	init_waitqueue_head(&idev->usr_wq);
	idev->xfer_idle = true;
	idev->tx_cmd = IMU_BURST_START_REG | IMU_SPI_READ_FLAG; /* 0x9d */

	idev->regmap = devm_regmap_init_spi(spi, &imu_regmap_config);
	if (IS_ERR(idev->regmap)) {
		ret = PTR_ERR(idev->regmap);
		dev_err(&spi->dev, "regmap init failed: %d\n", ret);
		return ret;
	}

	pm_runtime_get_noresume(&spi->controller->dev);

	ret = imu_hw_init(idev);
	if (ret)
		goto err_pm_put;

	spi_message_init(&idev->msg);
	idev->xfers[0].tx_buf = &idev->tx_cmd;
	idev->xfers[0].len = 1;
	idev->xfers[1].rx_buf = idev->rx_buf;
	idev->xfers[1].len = IMU_BURST_LEN;
	spi_message_add_tail(&idev->xfers[0], &idev->msg);
	spi_message_add_tail(&idev->xfers[1], &idev->msg);
	idev->msg.complete = imu_spi_complete;
	idev->msg.context = idev;

	ret = alloc_chrdev_region(&idev->devno, 0, 1, IMU_NODE_NAME);
	if (ret) {
		dev_err(&spi->dev, "alloc_chrdev_region failed: %d\n", ret);
		goto err_pm_put;
	}

	cdev_init(&idev->cdev, &imu_fops);
	idev->cdev.owner = THIS_MODULE;
	ret = cdev_add(&idev->cdev, idev->devno, 1);
	if (ret) {
		dev_err(&spi->dev, "cdev_add failed: %d\n", ret);
		goto err_unreg_chrdev;
	}

	idev->class = class_create(THIS_MODULE, IMU_CLASS_NAME);
	if (IS_ERR(idev->class)) {
		ret = PTR_ERR(idev->class);
		dev_err(&spi->dev, "class_create failed: %d\n", ret);
		goto err_cdev_del;
	}

	idev->device = device_create(idev->class, &spi->dev, idev->devno,
				     idev, IMU_NODE_NAME);
	if (IS_ERR(idev->device)) {
		ret = PTR_ERR(idev->device);
		dev_err(&spi->dev, "device_create failed: %d\n", ret);
		goto err_class_destroy;
	}

	spi_set_drvdata(spi, idev);

	spin_lock_irqsave(&g_imu_ptr_lock, flags);
	g_imu_dev = idev;
	spin_unlock_irqrestore(&g_imu_ptr_lock, flags);

	agilex_register_imu_trigger(icm42688_spi_async);

	return 0;

err_class_destroy:
	class_destroy(idev->class);
err_cdev_del:
	cdev_del(&idev->cdev);
err_unreg_chrdev:
	unregister_chrdev_region(idev->devno, 1);
err_pm_put:
	pm_runtime_put_noidle(&spi->controller->dev);
	return ret;
}

static void imu_dev_remove(struct spi_device *spi)
{
	struct agilex_imu_dev *idev = spi_get_drvdata(spi);
	unsigned long flags;

	agilex_unregister_imu_trigger(icm42688_spi_async);

	spin_lock_irqsave(&g_imu_ptr_lock, flags);
	if (g_imu_dev == idev)
		g_imu_dev = NULL;
	spin_unlock_irqrestore(&g_imu_ptr_lock, flags);

	device_destroy(idev->class, idev->devno);
	class_destroy(idev->class);
	cdev_del(&idev->cdev);
	unregister_chrdev_region(idev->devno, 1);
	pm_runtime_put_noidle(&spi->controller->dev);
}

static const struct of_device_id imu_of_match[] = {
	{ .compatible = "icm42688" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imu_of_match);

static struct spi_driver imu_regmap_spi_driver = {
	.driver = {
		.name = "imu-sensor",
		.of_match_table = imu_of_match,
	},
	.probe = imu_dev_probe,
	.remove = imu_dev_remove,
};

module_spi_driver(imu_regmap_spi_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("LibreMotion contributors");
MODULE_DESCRIPTION("AgileX ICM-42688 SPI compatibility driver (/dev/imu_icm42688)");
