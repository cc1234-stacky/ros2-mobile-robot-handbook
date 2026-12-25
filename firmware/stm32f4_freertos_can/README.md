# STM32F407 + FreeRTOS + bxCAN Chassis Controller (`V2.0`)

Portable C11 control/safety/CAN core paired with a self-contained STM32F407VGT6 register-level BSP and FreeRTOS V11.1.0 multi-task architecture (zero proprietary HAL lock-in so CI cross-compiles cleanly with `arm-none-eabi-gcc`).

## Architecture

- `dbc/smartcar_v2.dbc` — CAN 2.0A (500 kbps) database (`0x101 CMD_VEL`, `0x201 SENS_TELEMETRY`, `0x202 WHEEL_ODOM`, `0x301 DIAG_HEARTBEAT`).
- `core/` — Hardware-agnostic C11 modules (compiles identically on host PC and Cortex-M4F):
  - `crc8.c`: CRC-8/SAE-J1850 (`poly=0x1D, init=0xFF, xorout=0xFF`, `"123456789" -> 0x4B`).
  - `can_protocol.c`: Little-endian pack/unpack, bounds clamping, alive-counter modulo-16 checker.
  - `pid.c`: Discrete PID with conditional-integration anti-windup and derivative low-pass filter.
  - `safety_fsm.c`: 5-sample ultrasonic median filter, latched E-stop (`<= 180 mm`, clears after 3 samples `>= 220 mm` or safe-gated `CMD_FLAG_ESTOP_CLEAR`; reverse allowed while healthy, clamped to `[-0.08, 0] m/s` & `ang = 0` when `invalid_streak >= 3`), `500 ms` communication watchdog & alive-counter fault stop, `CMD_FLAG_ENABLE` drive gate, `< 6.6 V` battery undervoltage latch, and invalid-sensor degradation (`>= 3` sets `SMARTCAR_FAULT_SENSOR_FAULT` with symmetric `|lin| <= 0.08 m/s` & `ang = 0` in `FSM_CREEP`; `>= 20` sets `SMARTCAR_FAULT_SENSOR_STOP` and enters dedicated `FSM_SENSOR_STOP` for full all-direction stop overriding `ESTOP` reverse escape). Also provides `smartcar_ultrasonic_pulse_to_mm()` to distinguish HC-SR04 open-space out-of-range pulses (`[25, 42] ms -> 4000 mm`) from true sensor/wiring faults (`-1 mm`).
- `target_stm32f4/` — STM32F407VGT6 BSP & FreeRTOS tasks:
  - `Task_Control` (50 Hz, priority 5; forces `bsp_motor_set_pwm(0, 0)` and resets PID on mutex timeout), `Task_CAN` (queue-driven + 50 Hz TX, priority 4), `Task_Sensor` (~16.7 Hz / 60 ms period, 45 ms echo wait to capture HC-SR04 ~38 ms open-space out-of-range pulses without false sensor-fault stops, priority 3), `Task_Diag` (2 Hz heartbeat + stack high-water mark, priority 1).
  - `CAN1_RX0_IRQHandler` & `TIM2_IRQHandler` strictly use `FromISR` queues + `portYIELD_FROM_ISR`.
  - `IWDG` (~500 ms hardware watchdog) kicked only by the control loop.

## Build & Verify

```bash
# Host C11 unit tests (no STM32 board required)
cmake -S . -B build_host -DBUILD_HOST_TESTS=ON
cmake --build build_host
ctest --test-dir build_host --output-on-failure

# Dump golden CAN vectors for Python SIL parity verification
./build_host/test_firmware_core --dump-vectors

# Cortex-M4F ELF cross-compile (requires arm-none-eabi-gcc + FreeRTOS-Kernel V11.1.0)
cmake -S . -B build_arm -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake \
      -DFREERTOS_KERNEL_PATH=/path/to/FreeRTOS-Kernel
cmake --build build_arm
```

## Validation Status

- **Verified (Local Host)**: Portable C11 core unit tests (`test_firmware_core`, 58/58 assertions passing with `-std=c11 -Wall -Wextra -Werror`).
- **Pending CI / Hardware Verification**: Cortex-M4F ELF cross-compilation (`arm-none-eabi-gcc` + FreeRTOS-Kernel V11.1.0, configured in CI `stm32-firmware` job — **not yet verified on this host**), on-board STM32F407 flashing, real CAN transceiver/bus oscilloscope check, and encoder CPR calibration.
