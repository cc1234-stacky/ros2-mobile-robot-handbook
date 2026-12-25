# SmartCar Embedded Linux Character Device Driver & Device Tree Overlay

Kernel-standards Linux platform + character device driver demonstrating:
- `of_match_table` Device Tree binding (`compatible = "smartcar,carrier-sensor-v2"`) + opt-in `auto_register_pdev=1` (default `0`/`false` to avoid duplicate probe on DT boards) for x86/QEMU smoke testing.
- `/dev/smartcar_sensor` backed by `kfifo`, `spinlock_t`, `wait_queue_head_t`, `kref` lifetime management (safe against UAF while fds remain open during `remove`), blocking `read()`, `O_NONBLOCK`, `poll()`/`EPOLLIN`, and `ioctl()`.
- `hrtimer` periodic **simulated** sampling (1–200 Hz, default 50 Hz; synthetic distance sweep + simulated IR/vbat + fault injection — does **not** yet read physical HC-SR04/ADC/SPI registers) with Linux `>= 6.15` `hrtimer_setup()` compatibility.
- `sysfs` device attributes: `sample_rate_hz`, `estop_latched`, `stats`.
- Companion Device Tree Overlay (`smartcar-carrier-v2.dts`) including SPI `mcp2515` CAN controller (`can0`).

## Build & Verify (Ubuntu / Linux)

```bash
# Compile kernel module (.ko), Device Tree Overlay (.dtbo), and userspace tool
make all dtbo test-app

# Inspect module metadata
modinfo smartcar_sensor.ko

# Load on non-DT test Linux host / QEMU (pass auto_register_pdev=1 explicitly)
sudo insmod smartcar_sensor.ko auto_register_pdev=1
./test_smartcar_dev
cat /sys/class/smartcar_sensor/smartcar_sensor/stats
sudo rmmod smartcar_sensor
```

## UAPI Self-Test (Cross-platform, incl. Windows MinGW)

```bash
gcc -std=c11 -Wall -Wextra -Werror -o test_smartcar_dev test_smartcar_dev.c
./test_smartcar_dev --selftest-uapi
```
