// SPDX-License-Identifier: GPL-2.0
/*
 * Clean-room compatibility driver for AgileX high-resolution timer
 * (/proc/agilex_timer) and event/shared-memory character device (/dev/efd0).
 *
 * Targets Linux 6.1.x (D-Robotics X5 / Yuka Mini 2).
 */

#include <linux/cdev.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/eventfd.h>
#include <linux/fs.h>
#include <linux/gpio.h>
#include <linux/hrtimer.h>
#include <linux/ioctl.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/proc_fs.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>

#define EFD_DEV_NAME		"efd"
#define EFD_CLASS_NAME		"efd"
#define EFD_NODE_NAME		"efd0"
#define PROC_TIMER_NAME		"agilex_timer"

#define AGILEX_DEFAULT_FREQ_HZ		1000ULL
#define AGILEX_MIN_FREQ_HZ		1ULL
#define AGILEX_MAX_FREQ_HZ		1000ULL
#define AGILEX_MAX_PULSE_US		500
#define AGILEX_DEFAULT_PULSE_US		160
#define AGILEX_DEFAULT_VISION_PERIOD	100
#define AGILEX_DEFAULT_PPS_PERIOD	5000
#define AGILEX_DEFAULT_LIDAR_PPS_PERIOD	1000
#define AGILEX_DEFAULT_LIDAR_PPS_HIGH	50
#define AGILEX_DEFAULT_IMU_PERIOD	5

#define AGILEX_FSYNC_GPIO_DEFAULT	347
#define AGILEX_FSYNC2_GPIO_DEFAULT	349
#define AGILEX_PPS_GPIO_DEFAULT		421
#define AGILEX_LIDAR_PPS_GPIO_DEFAULT	422

#define EFD_MAGIC		'x'
#define EFD_RESET		_IO(EFD_MAGIC, 1)		/* 0x00007801 */
#define EFD_READ		_IOR(EFD_MAGIC, 2, int)		/* 0x80047802 */
#define EFD_WRITE		_IOW(EFD_MAGIC, 3, int)		/* 0x40047803 */
#define EFD_NOTIFICATION	_IOW(EFD_MAGIC, 4, int)		/* 0x40047804 */
#define AGILEX_TIMER_SET_PARA	_IOW(EFD_MAGIC, 6, int)		/* 0x40047806 */
#define AGILEX_TIMER_GET_PARA	_IOW(EFD_MAGIC, 7, int)		/* 0x40047807 (copies 24B to user) */
#define AGILEX_VISION_SET_PARA	_IOW(EFD_MAGIC, 8, int)		/* 0x40047808 */
#define AGILEX_VISION_SYNC	_IOW(EFD_MAGIC, 9, int)		/* 0x40047809 */

struct agilex_shm_page {
	u64 tick;
	u64 vision_trigger_tick;
	u64 pps_trigger_tick;
	s64 ktime_ns;
	u64 lidar_pps_trigger_tick;
};

struct agilex_timer_para {
	u64 freq_hz;
	u64 tick;
	u64 vision_trigger_tick;
};

struct agilex_vision_para {
	s64 gpio_num;
	s64 pulse_us;
	s64 period_ticks;
};

struct agilex_vsensor_state {
	int fsync_gpio_num;
	int fsync2_gpio_num;
	int pps_gpio_num;
	int lidar_pps_gpio_num;
	bool fsync_held;
	bool fsync2_held;
	bool pps_held;
	bool lidar_pps_held;
	int trigger_pulse_us;
	int vision_period_ticks;
	int pps_period_ticks;
	int lidar_pps_period_ticks;
	int imu_period_ticks;
	s64 gpio_req_times;
	s64 gpio_req_err;
	s64 vision_trigger_count;
	s64 pps_req_times;
	s64 pps_req_errs;
	s64 vision_phase;
	s64 vision_sync_tick;
	u8 pps_state;
};

typedef int (*agilex_imu_trigger_fn)(u64 tick);

static DEFINE_SPINLOCK(agilex_state_lock);
static DEFINE_SPINLOCK(efd_ctx_lock);

static struct hrtimer agilex_hrtimer;
static ktime_t agilex_period;
static u64 agilex_freq_hz = AGILEX_DEFAULT_FREQ_HZ;
static struct page *agilex_shm_pg;
static struct agilex_shm_page *agilex_shm;
static struct proc_dir_entry *agilex_proc_entry;
static agilex_imu_trigger_fn agilex_imu_cb;

static struct agilex_vsensor_state vsensor = {
	.fsync_gpio_num = AGILEX_FSYNC_GPIO_DEFAULT,
	.fsync2_gpio_num = AGILEX_FSYNC2_GPIO_DEFAULT,
	.pps_gpio_num = AGILEX_PPS_GPIO_DEFAULT,
	.lidar_pps_gpio_num = AGILEX_LIDAR_PPS_GPIO_DEFAULT,
	.trigger_pulse_us = AGILEX_DEFAULT_PULSE_US,
	.vision_period_ticks = AGILEX_DEFAULT_VISION_PERIOD,
	.pps_period_ticks = AGILEX_DEFAULT_PPS_PERIOD,
	.lidar_pps_period_ticks = AGILEX_DEFAULT_LIDAR_PPS_PERIOD,
	.imu_period_ticks = AGILEX_DEFAULT_IMU_PERIOD,
	.vision_sync_tick = S64_MAX,
	.pps_state = 1,
};

static dev_t efd_devno;
static struct cdev efd_cdev;
static struct class *efd_class;
static struct device *efd_device;
static int efd_val;
static struct eventfd_ctx *efd_eve_ctx;

static bool enable_gpios;
module_param(enable_gpios, bool, 0444);
MODULE_PARM_DESC(enable_gpios, "Request stock GPIO lines for camera/PPS sync (default: false)");

static void agilex_try_request_gpio(int gpio, const char *label, bool *held,
				    s64 *req_times, s64 *req_errs, int init_val)
{
	int ret;

	if (!enable_gpios || !gpio_is_valid(gpio) || *held)
		return;

	if (req_times)
		(*req_times)++;

	ret = gpio_request_one(gpio,
			       init_val ? GPIOF_OUT_INIT_HIGH : GPIOF_OUT_INIT_LOW,
			       label);
	if (ret) {
		if (req_errs)
			(*req_errs)++;
		pr_warn("agilex_efd: failed to request GPIO %d (%s): %d\n",
			gpio, label, ret);
		return;
	}

	*held = true;
}

static void agilex_release_gpio(int gpio, bool *held)
{
	if (*held && gpio_is_valid(gpio)) {
		gpio_free(gpio);
		*held = false;
	}
}

struct page *agilex_shm_get_page(void)
{
	return agilex_shm_pg;
}
EXPORT_SYMBOL_GPL(agilex_shm_get_page);

u64 agilex_timer_get_trigger_tick(void)
{
	if (!agilex_shm)
		return 0;

	return READ_ONCE(agilex_shm->vision_trigger_tick);
}
EXPORT_SYMBOL_GPL(agilex_timer_get_trigger_tick);

int agilex_register_imu_trigger(agilex_imu_trigger_fn fn)
{
	unsigned long flags;

	spin_lock_irqsave(&agilex_state_lock, flags);
	agilex_imu_cb = fn;
	spin_unlock_irqrestore(&agilex_state_lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(agilex_register_imu_trigger);

void agilex_unregister_imu_trigger(agilex_imu_trigger_fn fn)
{
	unsigned long flags;

	spin_lock_irqsave(&agilex_state_lock, flags);
	if (agilex_imu_cb == fn)
		agilex_imu_cb = NULL;
	spin_unlock_irqrestore(&agilex_state_lock, flags);
}
EXPORT_SYMBOL_GPL(agilex_unregister_imu_trigger);

void agilex_dev_notify(void)
{
	unsigned long flags;

	spin_lock_irqsave(&efd_ctx_lock, flags);
	if (efd_eve_ctx)
		eventfd_signal(efd_eve_ctx, 1);
	spin_unlock_irqrestore(&efd_ctx_lock, flags);
}
EXPORT_SYMBOL_GPL(agilex_dev_notify);

static void agilex_vision_trigger(u64 tick)
{
	int pulse_us;
	bool do_fsync;
	bool do_fsync2;

	if (vsensor.vision_period_ticks <= 0)
		return;

	if ((s64)tick < vsensor.vision_sync_tick && vsensor.vision_sync_tick != S64_MAX)
		return;

	if (vsensor.vision_sync_tick == S64_MAX) {
		if ((tick % (u64)vsensor.vision_period_ticks) != 0)
			return;
	} else {
		u64 phase = (u64)vsensor.vision_phase;
		if (((tick + phase) % (u64)vsensor.vision_period_ticks) != 0)
			return;
	}

	WRITE_ONCE(agilex_shm->vision_trigger_tick, tick);
	vsensor.vision_trigger_count++;

	do_fsync = vsensor.fsync_held;
	do_fsync2 = vsensor.fsync2_held;
	pulse_us = min_t(int, vsensor.trigger_pulse_us, AGILEX_MAX_PULSE_US);

	if (do_fsync || do_fsync2) {
		if (do_fsync)
			gpio_set_value(vsensor.fsync_gpio_num, 0);
		if (do_fsync2)
			gpio_set_value(vsensor.fsync2_gpio_num, 0);
		if (pulse_us > 0)
			udelay(pulse_us);
		if (do_fsync)
			gpio_set_value(vsensor.fsync_gpio_num, 1);
		if (do_fsync2)
			gpio_set_value(vsensor.fsync2_gpio_num, 1);
	}
}

static enum hrtimer_restart agilex_hrtimer_handler(struct hrtimer *timer)
{
	unsigned long flags;
	u64 tick;
	u64 lidar_mod;

	spin_lock_irqsave(&agilex_state_lock, flags);

	tick = agilex_shm->tick + 1;
	WRITE_ONCE(agilex_shm->tick, tick);
	WRITE_ONCE(agilex_shm->ktime_ns, ktime_to_ns(ktime_get()));

	hrtimer_forward_now(timer, agilex_period);

	agilex_vision_trigger(tick);

	if (vsensor.pps_period_ticks > 0 &&
	    (tick % (u64)vsensor.pps_period_ticks) == 0) {
		vsensor.pps_state = !vsensor.pps_state;
		WRITE_ONCE(agilex_shm->pps_trigger_tick, tick);
		if (vsensor.pps_held)
			gpio_set_value(vsensor.pps_gpio_num, vsensor.pps_state);
	}

	if (vsensor.lidar_pps_period_ticks > 0) {
		lidar_mod = tick % (u64)vsensor.lidar_pps_period_ticks;
		if (lidar_mod == 0) {
			WRITE_ONCE(agilex_shm->lidar_pps_trigger_tick, tick);
			if (vsensor.lidar_pps_held)
				gpio_set_value(vsensor.lidar_pps_gpio_num, 1);
		} else if (lidar_mod == AGILEX_DEFAULT_LIDAR_PPS_HIGH) {
			if (vsensor.lidar_pps_held)
				gpio_set_value(vsensor.lidar_pps_gpio_num, 0);
		}
	}

	if (vsensor.imu_period_ticks > 0 &&
	    (tick % (u64)vsensor.imu_period_ticks) == 0) {
		if (agilex_imu_cb)
			agilex_imu_cb(tick);
		agilex_dev_notify();
	}

	spin_unlock_irqrestore(&agilex_state_lock, flags);

	return HRTIMER_RESTART;
}

static int agilex_hrtimer_reset(u64 freq_hz)
{
	unsigned long flags;

	if (freq_hz < AGILEX_MIN_FREQ_HZ || freq_hz > AGILEX_MAX_FREQ_HZ)
		return -EINVAL;

	hrtimer_cancel(&agilex_hrtimer);

	spin_lock_irqsave(&agilex_state_lock, flags);
	agilex_freq_hz = freq_hz;
	agilex_period = ktime_set(0, div64_u64(NSEC_PER_SEC, freq_hz));
	memset(agilex_shm, 0, sizeof(*agilex_shm));
	vsensor.vision_sync_tick = S64_MAX;
	vsensor.vision_phase = 0;
	spin_unlock_irqrestore(&agilex_state_lock, flags);

	hrtimer_start(&agilex_hrtimer, agilex_period, HRTIMER_MODE_REL_PINNED);
	return 0;
}

int agilex_timer_set_para(u64 freq_hz)
{
	return agilex_hrtimer_reset(freq_hz);
}
EXPORT_SYMBOL_GPL(agilex_timer_set_para);

void agilex_timer_get_para(struct agilex_timer_para *para)
{
	unsigned long flags;

	if (!para || !agilex_shm)
		return;

	spin_lock_irqsave(&agilex_state_lock, flags);
	para->freq_hz = agilex_freq_hz;
	para->tick = agilex_shm->tick;
	para->vision_trigger_tick = agilex_shm->vision_trigger_tick;
	spin_unlock_irqrestore(&agilex_state_lock, flags);
}
EXPORT_SYMBOL_GPL(agilex_timer_get_para);

int agilex_vision_set_para(int gpio_num, int pulse_us, int period_ticks)
{
	unsigned long flags;
	bool need_rebind = false;
	int old_gpio;
	bool old_held;

	spin_lock_irqsave(&agilex_state_lock, flags);
	if (gpio_num > 0 && gpio_num != vsensor.fsync_gpio_num) {
		old_gpio = vsensor.fsync_gpio_num;
		old_held = vsensor.fsync_held;
		vsensor.fsync_held = false;
		vsensor.fsync_gpio_num = gpio_num;
		need_rebind = true;
	} else {
		old_gpio = -1;
		old_held = false;
	}

	if (pulse_us > 0)
		vsensor.trigger_pulse_us = min_t(int, pulse_us, AGILEX_MAX_PULSE_US);
	if (period_ticks > 0)
		vsensor.vision_period_ticks = period_ticks;
	spin_unlock_irqrestore(&agilex_state_lock, flags);

	if (need_rebind) {
		if (old_held && gpio_is_valid(old_gpio))
			gpio_free(old_gpio);
		agilex_try_request_gpio(gpio_num, "GPIO_SOC_STATUS",
					&vsensor.fsync_held,
					&vsensor.gpio_req_times,
					&vsensor.gpio_req_err, 1);
	}

	return 0;
}
EXPORT_SYMBOL_GPL(agilex_vision_set_para);

int agilex_vision_sync(int offset_ticks)
{
	unsigned long flags;
	u64 sync_tick;
	u64 cur_tick;
	s64 period;

	spin_lock_irqsave(&agilex_state_lock, flags);
	period = vsensor.vision_period_ticks;
	if (period <= 0) {
		spin_unlock_irqrestore(&agilex_state_lock, flags);
		return -EINVAL;
	}

	cur_tick = agilex_shm->tick;
	sync_tick = (offset_ticks >= 0) ?
		cur_tick + (u64)offset_ticks :
		(cur_tick > (u64)(-offset_ticks) ? cur_tick - (u64)(-offset_ticks) : 0);

	vsensor.vision_sync_tick = (s64)sync_tick;
	vsensor.vision_phase = period - (s64)(sync_tick % (u64)period);
	if (vsensor.vision_phase == period)
		vsensor.vision_phase = 0;

	if (offset_ticks == 0)
		agilex_vision_trigger(cur_tick);

	spin_unlock_irqrestore(&agilex_state_lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(agilex_vision_sync);

static ssize_t agilex_proc_read(struct file *file, char __user *buf,
				size_t count, loff_t *ppos)
{
	char out[128];
	unsigned long flags;
	int len;

	spin_lock_irqsave(&agilex_state_lock, flags);
	len = snprintf(out, sizeof(out),
		       "agilex_tick:(%llu,%llu,%llu),jiffes:%lld,vision:(%d,%d,%lld,%lld,%lld,%d)\n",
		       agilex_shm->tick,
		       agilex_freq_hz,
		       agilex_shm->vision_trigger_tick,
		       (long long)jiffies_64,
		       vsensor.fsync_gpio_num,
		       vsensor.trigger_pulse_us,
		       vsensor.gpio_req_times,
		       vsensor.gpio_req_err,
		       vsensor.vision_trigger_count,
		       vsensor.vision_period_ticks);
	spin_unlock_irqrestore(&agilex_state_lock, flags);

	return simple_read_from_buffer(buf, count, ppos, out, len);
}

static ssize_t agilex_proc_write(struct file *file, const char __user *buf,
				 size_t count, loff_t *ppos)
{
	char kbuf[33];
	long long freq;
	int ret;

	if (count == 0 || count > 32)
		return -EINVAL;

	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;
	kbuf[count] = '\0';

	ret = kstrtoll(kbuf, 10, &freq);
	if (ret)
		return ret;

	if (freq < (long long)AGILEX_MIN_FREQ_HZ ||
	    freq > (long long)AGILEX_MAX_FREQ_HZ)
		return -EINVAL;

	ret = agilex_hrtimer_reset((u64)freq);
	if (ret)
		return ret;

	agilex_vision_sync(0);
	return count;
}

static const struct proc_ops agilex_proc_ops = {
	.proc_read = agilex_proc_read,
	.proc_write = agilex_proc_write,
	.proc_lseek = default_llseek,
};

static int efd_open(struct inode *inode, struct file *file)
{
	if (iminor(inode) != 0)
		return -ENODEV;

	return 0;
}

static int efd_release(struct inode *inode, struct file *file)
{
	return 0;
}

static long efd_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct eventfd_ctx *old_ctx = NULL;
	struct eventfd_ctx *new_ctx;
	void __user *uarg = (void __user *)arg;

	switch (cmd) {
	case EFD_RESET:
		efd_val = 0;
		return 0;

	case EFD_READ:
		if (copy_to_user(uarg, &efd_val, sizeof(efd_val)))
			return -EFAULT;
		return 0;

	case EFD_WRITE:
		if (copy_from_user(&efd_val, uarg, sizeof(efd_val)))
			return -EFAULT;
		return 0;

	case EFD_NOTIFICATION: {
		int fd;
		unsigned long flags;

		if (copy_from_user(&fd, uarg, sizeof(fd)))
			return -EFAULT;

		new_ctx = eventfd_ctx_fdget(fd);
		if (IS_ERR(new_ctx))
			return PTR_ERR(new_ctx);

		spin_lock_irqsave(&efd_ctx_lock, flags);
		old_ctx = efd_eve_ctx;
		efd_eve_ctx = new_ctx;
		spin_unlock_irqrestore(&efd_ctx_lock, flags);

		if (old_ctx)
			eventfd_ctx_put(old_ctx);
		return 0;
	}

	case AGILEX_TIMER_SET_PARA: {
		/*
		 * Stock kernel copied 24B but only consumed the first u64 freq;
		 * userspace imu passes a 16B stack buffer. Copy only sizeof(u64)
		 * to avoid reading past the caller buffer.
		 */
		u64 freq_hz = 0;

		if (copy_from_user(&freq_hz, uarg, sizeof(freq_hz)))
			return -EFAULT;
		return agilex_timer_set_para(freq_hz);
	}

	case AGILEX_TIMER_GET_PARA: {
		/*
		 * Stock ABI quirk: cmd 0x40047807 encodes _IOW('x', 7, int) even
		 * though it copies 24 bytes back to userspace.
		 */
		struct agilex_timer_para para = { 0 };

		agilex_timer_get_para(&para);
		if (copy_to_user(uarg, &para, sizeof(para)))
			return -EFAULT;
		return 0;
	}

	case AGILEX_VISION_SET_PARA: {
		struct agilex_vision_para para;

		if (copy_from_user(&para, uarg, sizeof(para)))
			return -EFAULT;
		return agilex_vision_set_para((int)para.gpio_num,
					      (int)para.pulse_us,
					      (int)para.period_ticks);
	}

	case AGILEX_VISION_SYNC:
		return agilex_vision_sync((int)arg);

	default:
		return -EINVAL;
	}
}

static int agilex_dev_mmap(struct file *file, struct vm_area_struct *vma)
{
	unsigned long size = vma->vm_end - vma->vm_start;

	if (vma->vm_pgoff != 0)
		return -EINVAL;

	if (size == 0 || size > PAGE_SIZE)
		return -EFAULT;

	if (!agilex_shm_pg)
		return -ENXIO;

	return remap_pfn_range(vma, vma->vm_start, page_to_pfn(agilex_shm_pg),
			       size, vma->vm_page_prot);
}

static const struct file_operations efd_fops = {
	.owner = THIS_MODULE,
	.open = efd_open,
	.release = efd_release,
	.unlocked_ioctl = efd_ioctl,
	.mmap = agilex_dev_mmap,
};

static int __init agilex_efd_init(void)
{
	int ret;

	agilex_shm_pg = alloc_page(GFP_KERNEL | __GFP_ZERO);
	if (!agilex_shm_pg)
		return -ENOMEM;

	agilex_shm = page_address(agilex_shm_pg);
	agilex_period = ktime_set(0, div64_u64(NSEC_PER_SEC, agilex_freq_hz));

	agilex_try_request_gpio(vsensor.fsync_gpio_num, "GPIO_FSYNC",
				&vsensor.fsync_held, &vsensor.gpio_req_times,
				&vsensor.gpio_req_err, 1);
	agilex_try_request_gpio(vsensor.fsync2_gpio_num, "GPIO_FSYNC2",
				&vsensor.fsync2_held, NULL, NULL, 1);
	agilex_try_request_gpio(vsensor.pps_gpio_num, "GPIO_PPS",
				&vsensor.pps_held, &vsensor.pps_req_times,
				&vsensor.pps_req_errs, 1);
	agilex_try_request_gpio(vsensor.lidar_pps_gpio_num, "LIDAR_PPS",
				&vsensor.lidar_pps_held, NULL, NULL, 0);

	agilex_proc_entry = proc_create(PROC_TIMER_NAME, 0660, NULL,
					&agilex_proc_ops);
	if (!agilex_proc_entry) {
		ret = -ENOMEM;
		goto err_free_gpios;
	}

	ret = alloc_chrdev_region(&efd_devno, 0, 1, EFD_DEV_NAME);
	if (ret)
		goto err_remove_proc;

	cdev_init(&efd_cdev, &efd_fops);
	efd_cdev.owner = THIS_MODULE;
	ret = cdev_add(&efd_cdev, efd_devno, 1);
	if (ret)
		goto err_unreg_chrdev;

	efd_class = class_create(THIS_MODULE, EFD_CLASS_NAME);
	if (IS_ERR(efd_class)) {
		ret = PTR_ERR(efd_class);
		goto err_cdev_del;
	}

	efd_device = device_create(efd_class, NULL, efd_devno, NULL,
				   EFD_NODE_NAME);
	if (IS_ERR(efd_device)) {
		ret = PTR_ERR(efd_device);
		goto err_class_destroy;
	}

	hrtimer_init(&agilex_hrtimer, CLOCK_MONOTONIC, HRTIMER_MODE_REL_PINNED);
	agilex_hrtimer.function = agilex_hrtimer_handler;
	hrtimer_start(&agilex_hrtimer, agilex_period, HRTIMER_MODE_REL_PINNED);

	pr_info("agilex_efd: initialized /proc/%s and /dev/%s (freq=%llu Hz, enable_gpios=%d)\n",
		PROC_TIMER_NAME, EFD_NODE_NAME, agilex_freq_hz, enable_gpios);
	return 0;

err_class_destroy:
	class_destroy(efd_class);
err_cdev_del:
	cdev_del(&efd_cdev);
err_unreg_chrdev:
	unregister_chrdev_region(efd_devno, 1);
err_remove_proc:
	proc_remove(agilex_proc_entry);
err_free_gpios:
	agilex_release_gpio(vsensor.lidar_pps_gpio_num, &vsensor.lidar_pps_held);
	agilex_release_gpio(vsensor.pps_gpio_num, &vsensor.pps_held);
	agilex_release_gpio(vsensor.fsync2_gpio_num, &vsensor.fsync2_held);
	agilex_release_gpio(vsensor.fsync_gpio_num, &vsensor.fsync_held);
	__free_page(agilex_shm_pg);
	agilex_shm_pg = NULL;
	agilex_shm = NULL;
	return ret;
}

static void __exit agilex_efd_exit(void)
{
	struct eventfd_ctx *old_ctx;
	unsigned long flags;

	hrtimer_cancel(&agilex_hrtimer);

	device_destroy(efd_class, efd_devno);
	class_destroy(efd_class);
	cdev_del(&efd_cdev);
	unregister_chrdev_region(efd_devno, 1);
	proc_remove(agilex_proc_entry);

	spin_lock_irqsave(&efd_ctx_lock, flags);
	old_ctx = efd_eve_ctx;
	efd_eve_ctx = NULL;
	spin_unlock_irqrestore(&efd_ctx_lock, flags);
	if (old_ctx)
		eventfd_ctx_put(old_ctx);

	agilex_release_gpio(vsensor.lidar_pps_gpio_num, &vsensor.lidar_pps_held);
	agilex_release_gpio(vsensor.pps_gpio_num, &vsensor.pps_held);
	agilex_release_gpio(vsensor.fsync2_gpio_num, &vsensor.fsync2_held);
	agilex_release_gpio(vsensor.fsync_gpio_num, &vsensor.fsync_held);

	__free_page(agilex_shm_pg);
	agilex_shm_pg = NULL;
	agilex_shm = NULL;
}

module_init(agilex_efd_init);
module_exit(agilex_efd_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("libreMotion contributors");
MODULE_DESCRIPTION("AgileX hrtimer, shared-memory mmap, and /dev/efd0 compatibility driver");
