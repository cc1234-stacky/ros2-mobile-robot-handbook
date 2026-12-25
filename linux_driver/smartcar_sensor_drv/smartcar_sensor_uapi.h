#ifndef SMARTCAR_SENSOR_UAPI_H
#define SMARTCAR_SENSOR_UAPI_H

#ifdef __KERNEL__
#include <linux/ioctl.h>
#include <linux/types.h>
#else
#include <stdint.h>
#ifndef _WIN32
#include <sys/ioctl.h>
#else
/* Minimal _IO/_IOR/_IOW placeholders for Windows UAPI layout self-test */
#define _IOC_NRBITS    8
#define _IOC_TYPEBITS  8
#define _IOC_SIZEBITS  14
#define _IOC_NRSHIFT   0
#define _IOC_TYPESHIFT 8
#define _IOC_SIZESHIFT 16
#define _IOC_DIRSHIFT  30
#define _IOC(dir, type, nr, size) \
    (((dir) << _IOC_DIRSHIFT) | ((type) << _IOC_TYPESHIFT) | \
     ((nr) << _IOC_NRSHIFT) | ((size) << _IOC_SIZESHIFT))
#define _IO(type, nr)          _IOC(0U, (type), (nr), 0U)
#define _IOR(type, nr, size)   _IOC(2U, (type), (nr), (sizeof(size)))
#define _IOW(type, nr, size)   _IOC(1U, (type), (nr), (sizeof(size)))
#endif
#endif

#define SMARTCAR_DEV_NAME       "smartcar_sensor"
#define SMARTCAR_IOC_MAGIC      'S'

#define SMARTCAR_FAULT_ESTOP    (1U << 0)
#define SMARTCAR_FAULT_INJECTED (1U << 1)

/* Fixed-size 24-byte sample record with explicit 4-byte tail pad so sizeof()
 * and field offsets are identical across 32-bit (incl. i386) and 64-bit ABIs
 * with zero implicit compiler padding holes. */
struct smartcar_sample {
    uint64_t timestamp_ns;
    int32_t  dist_mm;       /* -1 = no echo / invalid */
    uint8_t  ir_mask;       /* 4-bit mask */
    uint8_t  fault_flags;
    uint16_t vbat_mv;
    uint32_t seq;
    uint32_t reserved;      /* Explicit zero-initialized tail pad */
};

struct smartcar_stats {
    uint32_t sample_rate_hz;
    uint32_t total_produced;
    uint32_t total_dropped;
    uint32_t estop_latched;
};

#define SMARTCAR_IOC_SET_RATE     _IOW(SMARTCAR_IOC_MAGIC, 1, uint32_t)
#define SMARTCAR_IOC_GET_STATS    _IOR(SMARTCAR_IOC_MAGIC, 2, struct smartcar_stats)
#define SMARTCAR_IOC_INJECT_FAULT _IOW(SMARTCAR_IOC_MAGIC, 3, int32_t)
#define SMARTCAR_IOC_RESET_ESTOP  _IO(SMARTCAR_IOC_MAGIC, 4)

#endif /* SMARTCAR_SENSOR_UAPI_H */
