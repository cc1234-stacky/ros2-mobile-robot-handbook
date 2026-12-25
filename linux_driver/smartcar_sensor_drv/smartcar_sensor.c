// SPDX-License-Identifier: Dual MIT/GPL
/*
 * SmartCar Carrier V2.0 - Embedded Linux Platform & Character Device Driver Demo
 *
 * Features:
 *   - Platform driver binding via Device Tree ("smartcar,carrier-sensor-v2");
 *     opt-in auto_register_pdev=1 for non-DT x86 / CI / QEMU smoke tests.
 *   - Character device /dev/smartcar_sensor with kfifo ring buffer, spinlock,
 *     wait_queue_head_t, kref lifetime safety, blocking read(), O_NONBLOCK,
 *     poll()/EPOLLIN, and ioctl().
 *   - Periodic hrtimer SIMULATED sampler (1..200 Hz, default 50 Hz) generating
 *     synthetic distance/IR/battery telemetry with fault injection (not reading
 *     physical HC-SR04/ADC/SPI hardware registers).
 *   - Sysfs attributes: sample_rate_hz, estop_latched, stats.
 */

#include <linux/atomic.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/hrtimer.h>
#include <linux/kfifo.h>
#include <linux/kref.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/version.h>
#include <linux/wait.h>

#include "smartcar_sensor_uapi.h"

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 15, 0) && defined(SMARTCAR_FORCE_HRTIMER_SETUP_CHECK)
/* CI compile-verification shim matching upstream Linux >= 6.15 hrtimer_setup() signature. */
static inline void hrtimer_setup(struct hrtimer *timer,
                                 enum hrtimer_restart (*function)(struct hrtimer *),
                                 clockid_t clock_id, enum hrtimer_mode mode)
{
    hrtimer_init(timer, clock_id, mode);
    timer->function = function;
}
#endif

#define SMARTCAR_FIFO_DEPTH          64
#define SMARTCAR_ESTOP_TRIP_MM       180U
#define SMARTCAR_ESTOP_TRIP_MIN_MM   50U
#define SMARTCAR_ESTOP_TRIP_MAX_MM   1000U

static bool auto_register_pdev = false;
module_param(auto_register_pdev, bool, 0444);
MODULE_PARM_DESC(auto_register_pdev, "Opt-in: auto-register a virtual platform_device on non-DT hosts (default false)");

struct smartcar_drv {
    struct kref refcount;
    dev_t devt;
    struct cdev cdev;
    struct class *cls;
    struct device *dev;

    struct hrtimer timer;
    ktime_t period;
    uint32_t sample_rate_hz;
    uint32_t estop_threshold_mm;
    const char *label;

    struct mutex io_mutex; /* Serializes timer reconfiguration vs remove() */
    spinlock_t lock;
    DECLARE_KFIFO(fifo, struct smartcar_sample, SMARTCAR_FIFO_DEPTH);
    wait_queue_head_t wq;

    uint32_t seq;
    uint32_t total_produced;
    uint32_t total_dropped;
    int32_t  sim_dist_mm;
    int32_t  sim_dir;
    bool     estop_latched;
    bool     fault_injected;
    bool     removed;
};

static struct platform_device *g_auto_pdev;
static atomic_t g_active_devs = ATOMIC_INIT(0);

static void smartcar_drv_release(struct kref *kref)
{
    struct smartcar_drv *drv = container_of(kref, struct smartcar_drv, refcount);
    kfree(drv);
}

static enum hrtimer_restart smartcar_hrtimer_cb(struct hrtimer *t)
{
    struct smartcar_drv *drv = container_of(t, struct smartcar_drv, timer);
    struct smartcar_sample s;
    unsigned long flags;
    int32_t dist;

    spin_lock_irqsave(&drv->lock, flags);
    if (drv->removed) {
        spin_unlock_irqrestore(&drv->lock, flags);
        return HRTIMER_NORESTART;
    }

    if (drv->fault_injected) {
        dist = 120;
    } else {
        drv->sim_dist_mm += drv->sim_dir * 15;
        if (drv->sim_dist_mm <= 160)
            drv->sim_dir = 1;
        else if (drv->sim_dist_mm >= 1200)
            drv->sim_dir = -1;
        dist = drv->sim_dist_mm;
    }

    if (dist >= 0 && (uint32_t)dist <= drv->estop_threshold_mm)
        drv->estop_latched = true;

    s.timestamp_ns = ktime_get_ns();
    s.dist_mm = dist;
    s.ir_mask = (uint8_t)((drv->seq & 0x03U) == 0U ? 0x06U : 0x0CU);
    s.fault_flags = (drv->estop_latched ? SMARTCAR_FAULT_ESTOP : 0U) |
                    (drv->fault_injected ? SMARTCAR_FAULT_INJECTED : 0U);
    s.vbat_mv = 7420U;
    s.seq = drv->seq++;
    s.reserved = 0U;

    if (!kfifo_put(&drv->fifo, s))
        drv->total_dropped++;
    drv->total_produced++;

    spin_unlock_irqrestore(&drv->lock, flags);
    wake_up_interruptible(&drv->wq);

    hrtimer_forward_now(t, drv->period);
    return HRTIMER_RESTART;
}

static int smartcar_set_rate(struct smartcar_drv *drv, uint32_t rate_hz)
{
    unsigned long flags;
    ktime_t new_period;

    if (rate_hz < 1U || rate_hz > 200U)
        return -EINVAL;

    new_period = ktime_set(0, 1000000000UL / rate_hz);
    mutex_lock(&drv->io_mutex);
    if (READ_ONCE(drv->removed)) {
        mutex_unlock(&drv->io_mutex);
        return -ENODEV;
    }
    spin_lock_irqsave(&drv->lock, flags);
    drv->sample_rate_hz = rate_hz;
    drv->period = new_period;
    spin_unlock_irqrestore(&drv->lock, flags);

    hrtimer_cancel(&drv->timer);
    hrtimer_start(&drv->timer, new_period, HRTIMER_MODE_REL);
    mutex_unlock(&drv->io_mutex);
    return 0;
}

static int smartcar_open(struct inode *inode, struct file *filp)
{
    struct smartcar_drv *drv = container_of(inode->i_cdev, struct smartcar_drv, cdev);
    unsigned long flags;

    spin_lock_irqsave(&drv->lock, flags);
    if (drv->removed) {
        spin_unlock_irqrestore(&drv->lock, flags);
        return -ENODEV;
    }
    kref_get(&drv->refcount);
    spin_unlock_irqrestore(&drv->lock, flags);

    filp->private_data = drv;
    return 0;
}

static int smartcar_release(struct inode *inode, struct file *filp)
{
    struct smartcar_drv *drv = filp->private_data;

    (void)inode;
    if (drv)
        kref_put(&drv->refcount, smartcar_drv_release);
    return 0;
}

static ssize_t smartcar_read(struct file *filp, char __user *buf, size_t count, loff_t *ppos)
{
    struct smartcar_drv *drv = filp->private_data;
    struct smartcar_sample s;
    unsigned long flags;
    bool removed;
    int got;

    (void)ppos;
    if (count < sizeof(s))
        return -EINVAL;

    for (;;) {
        spin_lock_irqsave(&drv->lock, flags);
        got = kfifo_get(&drv->fifo, &s);
        removed = drv->removed;
        spin_unlock_irqrestore(&drv->lock, flags);
        if (got)
            break;
        if (removed)
            return -ENODEV;

        if (filp->f_flags & O_NONBLOCK)
            return -EAGAIN;

        if (wait_event_interruptible(drv->wq,
                !kfifo_is_empty(&drv->fifo) || READ_ONCE(drv->removed)))
            return -ERESTARTSYS;
    }

    if (copy_to_user(buf, &s, sizeof(s)))
        return -EFAULT;
    return (ssize_t)sizeof(s);
}

static __poll_t smartcar_poll(struct file *filp, poll_table *wait)
{
    struct smartcar_drv *drv = filp->private_data;
    __poll_t mask = 0;

    poll_wait(filp, &drv->wq, wait);
    if (READ_ONCE(drv->removed))
        return EPOLLHUP | EPOLLERR;
    if (!kfifo_is_empty(&drv->fifo))
        mask |= EPOLLIN | EPOLLRDNORM;
    return mask;
}

static long smartcar_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    struct smartcar_drv *drv = filp->private_data;
    unsigned long flags;

    if (READ_ONCE(drv->removed))
        return -ENODEV;

    switch (cmd) {
    case SMARTCAR_IOC_SET_RATE: {
        uint32_t rate_hz = 0;
        if (copy_from_user(&rate_hz, (void __user *)arg, sizeof(rate_hz)))
            return -EFAULT;
        return smartcar_set_rate(drv, rate_hz);
    }
    case SMARTCAR_IOC_GET_STATS: {
        struct smartcar_stats st;
        spin_lock_irqsave(&drv->lock, flags);
        st.sample_rate_hz = drv->sample_rate_hz;
        st.total_produced = drv->total_produced;
        st.total_dropped = drv->total_dropped;
        st.estop_latched = drv->estop_latched ? 1U : 0U;
        spin_unlock_irqrestore(&drv->lock, flags);
        if (copy_to_user((void __user *)arg, &st, sizeof(st)))
            return -EFAULT;
        return 0;
    }
    case SMARTCAR_IOC_INJECT_FAULT: {
        int32_t enable = 0;
        if (copy_from_user(&enable, (void __user *)arg, sizeof(enable)))
            return -EFAULT;
        spin_lock_irqsave(&drv->lock, flags);
        drv->fault_injected = (enable != 0);
        spin_unlock_irqrestore(&drv->lock, flags);
        return 0;
    }
    case SMARTCAR_IOC_RESET_ESTOP:
        spin_lock_irqsave(&drv->lock, flags);
        drv->estop_latched = false;
        drv->fault_injected = false;
        drv->sim_dist_mm = 600;
        spin_unlock_irqrestore(&drv->lock, flags);
        return 0;
    default:
        return -ENOTTY;
    }
}

static const struct file_operations smartcar_fops = {
    .owner          = THIS_MODULE,
    .open           = smartcar_open,
    .release        = smartcar_release,
    .read           = smartcar_read,
    .poll           = smartcar_poll,
    .unlocked_ioctl = smartcar_ioctl,
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 12, 0)
    .llseek         = no_llseek,
#endif
};

static ssize_t sample_rate_hz_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct smartcar_drv *drv = dev_get_drvdata(dev);
    unsigned long flags;
    uint32_t rate_hz;

    (void)attr;
    spin_lock_irqsave(&drv->lock, flags);
    rate_hz = drv->sample_rate_hz;
    spin_unlock_irqrestore(&drv->lock, flags);
    return sysfs_emit(buf, "%u\n", rate_hz);
}

static ssize_t sample_rate_hz_store(struct device *dev, struct device_attribute *attr,
                                    const char *buf, size_t count)
{
    struct smartcar_drv *drv = dev_get_drvdata(dev);
    unsigned int val = 0;
    int ret;

    (void)attr;
    ret = kstrtouint(buf, 10, &val);
    if (ret)
        return ret;
    ret = smartcar_set_rate(drv, val);
    return ret ? ret : (ssize_t)count;
}
static DEVICE_ATTR_RW(sample_rate_hz);

static ssize_t estop_latched_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct smartcar_drv *drv = dev_get_drvdata(dev);
    unsigned long flags;
    bool estop;

    (void)attr;
    spin_lock_irqsave(&drv->lock, flags);
    estop = drv->estop_latched;
    spin_unlock_irqrestore(&drv->lock, flags);
    return sysfs_emit(buf, "%d\n", estop ? 1 : 0);
}
static DEVICE_ATTR_RO(estop_latched);

static ssize_t stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct smartcar_drv *drv = dev_get_drvdata(dev);
    unsigned long flags;
    uint32_t rate_hz;
    uint32_t produced;
    uint32_t dropped;
    bool estop;

    (void)attr;
    spin_lock_irqsave(&drv->lock, flags);
    rate_hz = drv->sample_rate_hz;
    produced = drv->total_produced;
    dropped = drv->total_dropped;
    estop = drv->estop_latched;
    spin_unlock_irqrestore(&drv->lock, flags);
    return sysfs_emit(buf, "rate=%u produced=%u dropped=%u estop=%d\n",
                      rate_hz, produced, dropped, estop ? 1 : 0);
}
static DEVICE_ATTR_RO(stats);

static struct attribute *smartcar_attrs[] = {
    &dev_attr_sample_rate_hz.attr,
    &dev_attr_estop_latched.attr,
    &dev_attr_stats.attr,
    NULL,
};
ATTRIBUTE_GROUPS(smartcar);

static int smartcar_probe(struct platform_device *pdev)
{
    struct smartcar_drv *drv;
    u32 dt_rate = 50U;
    u32 dt_estop_mm = SMARTCAR_ESTOP_TRIP_MM;
    const char *dt_label = SMARTCAR_DEV_NAME;
    int ret;

    /* Single /dev/smartcar_sensor instance: reject duplicate probes (e.g. DT + auto_register). */
    if (atomic_cmpxchg(&g_active_devs, 0, 1) != 0)
        return -EBUSY;

    /* Use kzalloc + kref (not devm_kzalloc) so open file descriptors cannot UAF after remove(). */
    drv = kzalloc(sizeof(*drv), GFP_KERNEL);
    if (!drv) {
        atomic_set(&g_active_devs, 0);
        return -ENOMEM;
    }

    kref_init(&drv->refcount);
    mutex_init(&drv->io_mutex);
    spin_lock_init(&drv->lock);
    INIT_KFIFO(drv->fifo);
    init_waitqueue_head(&drv->wq);

    if (pdev->dev.of_node) {
        of_property_read_u32(pdev->dev.of_node, "sample-rate-hz", &dt_rate);
        of_property_read_u32(pdev->dev.of_node, "estop-threshold-mm", &dt_estop_mm);
        of_property_read_string(pdev->dev.of_node, "label", &dt_label);
    }
    if (dt_rate < 1U || dt_rate > 200U)
        dt_rate = 50U;
    if (dt_estop_mm < SMARTCAR_ESTOP_TRIP_MIN_MM || dt_estop_mm > SMARTCAR_ESTOP_TRIP_MAX_MM)
        dt_estop_mm = SMARTCAR_ESTOP_TRIP_MM;

    drv->sample_rate_hz = dt_rate;
    drv->estop_threshold_mm = dt_estop_mm;
    drv->label = dt_label;
    drv->period = ktime_set(0, 1000000000UL / dt_rate);
    drv->sim_dist_mm = 600;
    drv->sim_dir = -1;
    drv->removed = false;

    ret = alloc_chrdev_region(&drv->devt, 0, 1, SMARTCAR_DEV_NAME);
    if (ret)
        goto err_free_drv;

    cdev_init(&drv->cdev, &smartcar_fops);
    drv->cdev.owner = THIS_MODULE;
    ret = cdev_add(&drv->cdev, drv->devt, 1);
    if (ret)
        goto err_unreg_chrdev;

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 4, 0)
    drv->cls = class_create(SMARTCAR_DEV_NAME);
#else
    drv->cls = class_create(THIS_MODULE, SMARTCAR_DEV_NAME);
#endif
    if (IS_ERR(drv->cls)) {
        ret = PTR_ERR(drv->cls);
        goto err_cdev_del;
    }

    drv->dev = device_create_with_groups(drv->cls, &pdev->dev, drv->devt, drv,
                                         smartcar_groups, SMARTCAR_DEV_NAME);
    if (IS_ERR(drv->dev)) {
        ret = PTR_ERR(drv->dev);
        goto err_class_destroy;
    }

    platform_set_drvdata(pdev, drv);

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 15, 0) || defined(SMARTCAR_FORCE_HRTIMER_SETUP_CHECK)
    hrtimer_setup(&drv->timer, smartcar_hrtimer_cb, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
#else
    hrtimer_init(&drv->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
    drv->timer.function = smartcar_hrtimer_cb;
#endif
    hrtimer_start(&drv->timer, drv->period, HRTIMER_MODE_REL);

    dev_info(&pdev->dev, "smartcar_sensor ready (/dev/%s label=%s @ %u Hz, estop<=%u mm, simulated sampler)\n",
             SMARTCAR_DEV_NAME, drv->label, drv->sample_rate_hz, drv->estop_threshold_mm);
    return 0;

err_class_destroy:
    class_destroy(drv->cls);
err_cdev_del:
    cdev_del(&drv->cdev);
err_unreg_chrdev:
    unregister_chrdev_region(drv->devt, 1);
err_free_drv:
    kfree(drv);
    atomic_set(&g_active_devs, 0);
    return ret;
}

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 11, 0)
static void smartcar_remove(struct platform_device *pdev)
#else
static int smartcar_remove(struct platform_device *pdev)
#endif
{
    struct smartcar_drv *drv = platform_get_drvdata(pdev);
    unsigned long flags;

    /* Serialize against set_rate() so hrtimer cannot be restarted after cancel. */
    mutex_lock(&drv->io_mutex);
    spin_lock_irqsave(&drv->lock, flags);
    drv->removed = true;
    spin_unlock_irqrestore(&drv->lock, flags);
    hrtimer_cancel(&drv->timer);
    mutex_unlock(&drv->io_mutex);

    wake_up_interruptible_all(&drv->wq);

    device_destroy(drv->cls, drv->devt);
    class_destroy(drv->cls);
    cdev_del(&drv->cdev);
    unregister_chrdev_region(drv->devt, 1);
    atomic_set(&g_active_devs, 0);
    dev_info(&pdev->dev, "smartcar_sensor removed\n");

    /* Drop driver reference; drv is freed once all open file descriptors close. */
    kref_put(&drv->refcount, smartcar_drv_release);
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 11, 0)
    return 0;
#endif
}

static const struct of_device_id smartcar_of_match[] = {
    { .compatible = "smartcar,carrier-sensor-v2" },
    { /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, smartcar_of_match);

static struct platform_driver smartcar_pdrv = {
    .probe  = smartcar_probe,
    .remove = smartcar_remove,
    .driver = {
        .name           = SMARTCAR_DEV_NAME,
        .of_match_table = smartcar_of_match,
    },
};

static int __init smartcar_init(void)
{
    int ret = platform_driver_register(&smartcar_pdrv);
    if (ret)
        return ret;

    if (auto_register_pdev) {
        g_auto_pdev = platform_device_register_simple(SMARTCAR_DEV_NAME, -1, NULL, 0);
        if (IS_ERR(g_auto_pdev)) {
            ret = PTR_ERR(g_auto_pdev);
            g_auto_pdev = NULL;
            platform_driver_unregister(&smartcar_pdrv);
            return ret;
        }
    }
    return 0;
}

static void __exit smartcar_exit(void)
{
    if (g_auto_pdev)
        platform_device_unregister(g_auto_pdev);
    platform_driver_unregister(&smartcar_pdrv);
}

module_init(smartcar_init);
module_exit(smartcar_exit);

MODULE_LICENSE("Dual MIT/GPL");
MODULE_AUTHOR("SmartCar Engineering Lab");
MODULE_DESCRIPTION("SmartCar V2.0 char device driver with kfifo, poll, ioctl, sysfs and DT binding");
