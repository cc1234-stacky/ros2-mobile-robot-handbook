#include "smartcar_sensor_uapi.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(struct smartcar_sample) == 24u, "smartcar_sample must be 24 bytes");
_Static_assert(sizeof(struct smartcar_stats) == 16u, "smartcar_stats must be 16 bytes");
#endif

#ifndef _WIN32
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#endif

static int selftest_uapi(void) {
    struct smartcar_sample s;
    struct smartcar_stats st;
    int fail = 0;

    memset(&s, 0, sizeof(s));
    memset(&st, 0, sizeof(st));

    if (sizeof(struct smartcar_sample) != 24u) {
        fprintf(stderr, "FAIL: sizeof(smartcar_sample)=%u expected 24\n",
                (unsigned)sizeof(struct smartcar_sample));
        fail++;
    }
    if (offsetof(struct smartcar_sample, timestamp_ns) != 0u ||
        offsetof(struct smartcar_sample, dist_mm) != 8u ||
        offsetof(struct smartcar_sample, ir_mask) != 12u ||
        offsetof(struct smartcar_sample, fault_flags) != 13u ||
        offsetof(struct smartcar_sample, vbat_mv) != 14u ||
        offsetof(struct smartcar_sample, seq) != 16u ||
        offsetof(struct smartcar_sample, reserved) != 20u) {
        fprintf(stderr, "FAIL: smartcar_sample field offsets mismatch\n");
        fail++;
    }
    if (sizeof(struct smartcar_stats) != 16u) {
        fprintf(stderr, "FAIL: sizeof(smartcar_stats)=%u expected 16\n",
                (unsigned)sizeof(struct smartcar_stats));
        fail++;
    }
    if (SMARTCAR_IOC_SET_RATE == SMARTCAR_IOC_GET_STATS ||
        SMARTCAR_IOC_INJECT_FAULT == SMARTCAR_IOC_RESET_ESTOP) {
        fprintf(stderr, "FAIL: ioctl numbers collide\n");
        fail++;
    }

    if (fail == 0) {
        printf("[UAPI SELF-TEST] PASS: sizeof(sample)=%u, sizeof(stats)=%u, ioctls distinct\n",
               (unsigned)sizeof(struct smartcar_sample),
               (unsigned)sizeof(struct smartcar_stats));
    }
    return fail ? 1 : 0;
}

int main(int argc, char **argv) {
    if (argc > 1 && strcmp(argv[1], "--selftest-uapi") == 0) {
        return selftest_uapi();
    }

#ifdef _WIN32
    printf("Userspace /dev/%s polling requires Linux. Run with --selftest-uapi on Windows.\n",
           SMARTCAR_DEV_NAME);
    return 0;
#else
    const char *dev_path = "/dev/" SMARTCAR_DEV_NAME;
    int fd = open(dev_path, O_RDONLY | O_NONBLOCK);
    struct smartcar_stats st;
    struct smartcar_sample sample;
    struct pollfd pfd;
    uint32_t new_rate = 100U;
    int32_t inject = 1;
    ssize_t n;
    int ret;

    if (fd < 0) {
        perror("open");
        return 1;
    }

    if (ioctl(fd, SMARTCAR_IOC_SET_RATE, &new_rate) != 0) {
        perror("ioctl SET_RATE");
        close(fd);
        return 1;
    }
    if (ioctl(fd, SMARTCAR_IOC_INJECT_FAULT, &inject) != 0) {
        perror("ioctl INJECT_FAULT");
        close(fd);
        return 1;
    }

    pfd.fd = fd;
    pfd.events = POLLIN;
    ret = poll(&pfd, 1, 1000);
    if (ret <= 0) {
        fprintf(stderr, "poll timeout or error: %d\n", ret);
        close(fd);
        return 1;
    }

    n = read(fd, &sample, sizeof(sample));
    if (n != (ssize_t)sizeof(sample)) {
        fprintf(stderr, "short read: %ld\n", (long)n);
        close(fd);
        return 1;
    }
    printf("Sample seq=%u dist=%d mm ir=0x%X fault=0x%X vbat=%u mV\n",
           sample.seq, sample.dist_mm, sample.ir_mask, sample.fault_flags, sample.vbat_mv);

    if (ioctl(fd, SMARTCAR_IOC_GET_STATS, &st) == 0) {
        printf("Stats rate=%u Hz produced=%u dropped=%u estop=%u\n",
               st.sample_rate_hz, st.total_produced, st.total_dropped, st.estop_latched);
    }

    (void)ioctl(fd, SMARTCAR_IOC_RESET_ESTOP);
    close(fd);
    return 0;
#endif
}
