# SmartCar Embedded Linux Character Device Driver & Device Tree Overlay

Kernel-standards Linux platform + character device driver (`Dual MIT/GPL`) demonstrating:
- `of_match_table` Device Tree binding (`compatible = "smartcar,carrier-sensor-v2"`, reading `sample-rate-hz`, `estop-threshold-mm`, and `label`) + opt-in `auto_register_pdev=1` (default `0`/`false` to avoid duplicate probe on DT boards) for x86/QEMU smoke testing.
- `/dev/smartcar_sensor` backed by `kfifo`, `spinlock_t` (including locked `sysfs` snapshots), `wait_queue_head_t`, `kref` lifetime management (safe against UAF while fds remain open during `remove`), blocking `read()`, `O_NONBLOCK`, `poll()`/`EPOLLIN`, and `ioctl()`.
- `hrtimer` periodic **simulated** sampling (1–200 Hz, default 50 Hz; synthetic distance sweep + simulated IR/vbat + fault injection — does **not** yet read physical HC-SR04/ADC/SPI hardware registers) with Linux `>= 6.15` `hrtimer_setup()` compatibility (compile-checked in CI via `KCFLAGS="-DSMARTCAR_FORCE_HRTIMER_SETUP_CHECK"`).
- `sysfs` device attributes: `sample_rate_hz`, `estop_latched`, `stats` (all spinlock-protected).
- Explicit tail-padded 24-byte `struct smartcar_sample` (`uint32_t reserved` zero-initialized before `copy_to_user`) so 32-bit (incl. i386) and 64-bit ABIs match with zero implicit padding holes.
- Companion Device Tree Overlay (`smartcar-carrier-v2.dts`) including SPI `mcp2515` CAN controller (`can0`).

## Build & Verify (Ubuntu / Linux)

```bash
# Compile kernel module (.ko), Device Tree Overlay (.dtbo), and userspace tool
make all dtbo test-app

# Inspect module metadata
modinfo smartcar_sensor.ko

# Compile-check Linux >= 6.15 hrtimer_setup() branch on older kernel headers
make clean && make KCFLAGS="-DSMARTCAR_FORCE_HRTIMER_SETUP_CHECK" all

# Load on non-DT test Linux host / QEMU (pass auto_register_pdev=1 explicitly)
sudo insmod smartcar_sensor.ko auto_register_pdev=1
./test_smartcar_dev
cat /sys/class/smartcar_sensor/smartcar_sensor/stats
sudo rmmod smartcar_sensor
```

## UAPI Self-Test (Cross-platform, incl. Windows MSVC/MinGW)

```bash
gcc -std=c11 -Wall -Wextra -Werror -o test_smartcar_dev test_smartcar_dev.c
./test_smartcar_dev --selftest-uapi
```
