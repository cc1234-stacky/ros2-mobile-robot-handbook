# 11. V2.0 工程进阶：STM32F407 + FreeRTOS + bxCAN、Linux 字符驱动与 Pytest SIL 自动化测试

本文记录 `ros2-mobile-robot-handbook` 为补齐**嵌入式进阶（RTOS + STM32 + CAN + Embedded Linux 驱动）**与**测试自动化（pytest + python-can + pyserial 虚拟总线 SIL）**而新增的三个子模块，以及每个模块**当前已验证范围与待实机/CI 验证边界**。

---

## 1. STM32F407 + FreeRTOS + bxCAN 固件（`firmware/stm32f4_freertos_can/`）

- **DBC 协议**：[`dbc/smartcar_v2.dbc`](../firmware/stm32f4_freertos_can/dbc/smartcar_v2.dbc)（CAN 2.0A, 500 kbps）
  - `0x101 CMD_VEL`（Host → MCU，含 SAE-J1850 CRC-8 与 modulo-16 `alive_counter`）
  - `0x201 SENS_TELEMETRY`（MCU → Host @ 50 Hz，含 `-1 mm` 无回波标记、`fault_flags` 故障位含独立 `bit5=SMARTCAR_FAULT_SENSOR_STOP` 区分蠕行与全停、电池电压与 CRC-8）
  - `0x202 WHEEL_ODOM`（MCU → Host @ 50 Hz，编码器轮速与 PWM 千分比；**注**：当前固件中编码器轮速换算系数 `ticks_to_mps = 0.001f` 为**待标定占位值**，需按实车编码器 CPR、减速比与轮胎周长标定后再用于真实里程计/闭环调速）
  - `0x301 DIAG_HEARTBEAT`（MCU → Host @ 2 Hz，FSM 状态含独立 `FSM_SENSOR_STOP=6`、bxCAN TEC/REC、FreeRTOS 最小栈余量与堆余量）
- **可移植 C11 核心（`core/`）**：`crc8.c`、`can_protocol.c`、`pid.c`、`safety_fsm.c`（5 帧中值滤波、180 mm 锁存急停/220 mm×3 帧迟滞解锁或安全距离门控 `CMD_FLAG_ESTOP_CLEAR`/急停期间超声正常时允许倒车、500 ms 通信看门狗与 `alive_counter` 故障停机、`CMD_FLAG_ENABLE` 使能门控、6.6 V 欠压保护、连续无效超声 `>=3` 帧置位 `SMARTCAR_FAULT_SENSOR_FAULT` 并对称限速 `±0.08 m/s` 且 `ang=0`（急停锁存下倒车同样受限于 `-0.08 m/s` 且 `ang=0`）、`>=20` 帧进入独立 `FSM_SENSOR_STOP` 状态并置位 `SMARTCAR_FAULT_SENSOR_STOP` 执行全方向停机且优先级高于 `ESTOP`，使 50 Hz `0x201` 与 2 Hz `0x301` 遥测均可明确区分蠕行与全停；并提供 `smartcar_ultrasonic_pulse_to_mm()` 区分超量程无回波与传感器故障）。
- **STM32F407VGT6 目标层（`target_stm32f4/`）**：自研无私有 HAL 依赖的寄存器级 BSP（168 MHz 时钟含 HSE/PLL/SWS 有界超时与 HSI 回退、TIM1 20 kHz PWM 含 `EGR.UG` 立即加载预装载寄存器、TIM2 输入捕获超声含 `EGR.UG`、TIM3/4 编码器含 `CC1S/CC2S` 与 `EGR.UG`、ADC1 `ADCPRE=/4` + `VREFINT_CAL` 校准 + EOC 超时保护、bxCAN1 500 kbps 滤波器同时掩码 `StdID + IDE + RTR` 拒绝远程帧且含 INRQ 有界超时与 TX 邮箱互斥保护、IWDG 500 ms 看门狗按 RM0090 轮询 `PVU`/`RVU` 同步后重载）+ 4 个 FreeRTOS 任务与 `FromISR` 队列中断。其中 `Task_Control` 抢锁超时强制 `bsp_motor_set_pwm(0, 0)` 并复位 PID（编码器轮速换算 `ticks_to_mps = 0.001f` 当前为待标定占位系数，尚未按具体电机编码器 CPR/轮径实测标定）；`Task_Sensor` 按 60 ms 周期（45 ms 回波等待）触发 HC-SR04，将 `25~42 ms`（约 38 ms 空旷无回波脉宽）映射为保守安全距离 `4000 mm`，仅将无回波边沿超时、断线或异常脉宽（`<=100 us` / `>42 ms`）判定为 `-1 mm` 传感器故障，避免空旷场地误停。
- **无回波 `4000 mm` 映射的盲区风险与安全边界**：将 HC-SR04 `25~42 ms`（约 38 ms）超时脉宽映射为 `4000 mm` 是在“避免空旷场地误停”与“故障保守性”之间的工程折中，**存在明确的物理漏检盲区风险**——当真实障碍物为**大倾角光滑表面/镜面反射**（入射角超出约 `15°` 导致声波偏离接收探头）、**强吸音软材质**（绒布、海绵、窗帘等）、**近场 `< ~2 cm` 贴脸盲区**、**细杆/悬空障碍物**（位于波束锥角外），或换能器性能劣化仍持续输出约 `38 ms` 超时高电平时，硬件同样会输出无回波脉宽而被误判为“前方 `4000 mm` 畅通”，从而绕过 `>= 3` 帧限速与 `>= 20` 帧 `FSM_SENSOR_STOP` 停机保护。因此，该映射**不可作为单一避障安全保障**；实车部署必须叠加单目视觉/ToF 激光或机械碰撞微动开关等异构冗余传感，并在目标场地对典型材质与入射角完成实测标定。
- **主机验证**：`gcc -std=c11 -Wall -Wextra -Werror` 编译通过，`test_firmware_core` **58/58 断言通过**；Cortex-M4F 交叉编译已配置在 CI `stm32-firmware` job 中，**本地与云端交叉编译结果待验证**。

---

## 2. 嵌入式 Linux 字符设备驱动与设备树覆盖（`linux_driver/smartcar_sensor_drv/`）

- **字符设备**：`/dev/smartcar_sensor`，采用 `Dual MIT/GPL` 内核模块许可，包含 `kfifo` 环形缓冲、`spinlock_t`（含 `sysfs` `sample_rate_hz`/`estop_latched`/`stats` 读取加锁快照）、`wait_queue_head_t`、`kref` 生命周期防 `remove` UAF、阻塞/非阻塞 `read()`、`poll()`/`EPOLLIN`、`ioctl()`（`SET_RATE`/`GET_STATS`/`INJECT_FAULT`/`RESET_ESTOP`）；读取设备树 `sample-rate-hz`、`estop-threshold-mm` 与 `label` 属性；兼容 Linux `>= 6.15` 的 `hrtimer_setup()`（CI 通过 `SMARTCAR_FORCE_HRTIMER_SETUP_CHECK` 编译校验该分支）；`auto_register_pdev` 默认关闭（`false`）并带单实例防重复 `probe` 保护。
- **采样数据源说明（模拟采样）**：当前 `hrtimer` 回调产生的是**软件模拟周期遥测数据**（三角波距离扫描 + 模拟红外/电池电压 + 故障注入），用于演示 Linux 字符驱动、缓冲队列、`poll`/`ioctl`/`sysfs` 与设备树匹配框架，**尚未对接真实物理 HC-SR04 / ADC / SPI 硬件寄存器**。
- **设备树**：[`smartcar-carrier-v2.dts`](../linux_driver/smartcar_sensor_drv/smartcar-carrier-v2.dts)（`compatible = "smartcar,carrier-sensor-v2"` + 配套 SPI0 `mcp2515` `can0` 节点）。
- **跨平台 UAPI 自检**：`test_smartcar_dev --selftest-uapi` 含 C11 `_Static_assert` 校验 `sizeof(struct smartcar_sample) == 24`（末尾含显式 `uint32_t reserved` 零填充，确保 32/64 位 ABI 无隐式空洞与栈信息泄漏）、`sizeof(struct smartcar_stats) == 16` 及字段偏移与 `ioctl` 编号无冲突。

---

## 3. Pytest + `python-can` + `pyserial` SIL 虚拟总线自动化框架（`tests/hil_protocol/`）

> **口径说明**：当前框架运行于 `python-can` `interface="virtual"` 与 `pyserial` `loop://` 虚拟回环之上，属于 **SIL（Software-in-the-Loop，软件在环/协议虚拟总线测试）**，不等价于接入真实收发器与线束的物理台架 HIL（目录名 `tests/hil_protocol/` 保留以便后续无缝切换真实 SocketCAN/USB-CAN 后端）。

- **虚拟 ECU（`virtual_ecu.py`）**：基于 `python-can` `interface="virtual"` 实现标称 50 Hz 遥测与 2 Hz 心跳（与 `conftest.py` `diag_hz=2.0` 对齐）、CRC-8/Alive Counter 故障停机、`CMD` flags（`ENABLE`/`ESTOP_CLEAR`）、500 ms 看门狗、180 mm 锁存急停、6.6 V 欠压与超声连续失效保护。其中周期调度采用动态 `recv` 超时 + 绝对时间表补偿以消除累积漂移，但受宿主机非 RTOS 线程调度与 Windows/Linux 定时器粒度抖动影响，实测平均遥测频率约 **48–50 Hz**（单帧间隔仍存在 OS 调度抖动，不等价于 STM32 FreeRTOS 硬实时周期；SIL 场景测试采用状态/计数条件轮询而非脆弱的固定休眠步数）。
- **协议一致性（`test_c_python_parity.py`）**：CI 显式编译 C11 `test_firmware_core --dump-vectors` 与 Python `can_codec.py` 对比（不再静默跳过），确保四帧字节级一致。
- **串口回环（`test_uart_pyserial.py`）**：使用 `pyserial` `loop://` 验证半包/粘包重组、垃圾前缀重同步、XOR 损坏拒绝、NaN/Inf 零速保护与 p99 延迟。
- **运行命令（覆盖率仅统计被测模块，排除 `test_*.py` / `conftest.py`）**：
  ```bash
  pip install -r requirements-hil.txt
  python -m pytest tests/hil_protocol -v \
    --html=reports/hil_report.html --self-contained-html \
    --junitxml=reports/junit.xml \
    --cov=tests.hil_protocol.can_codec --cov=tests.hil_protocol.virtual_ecu \
    --cov-report=xml:reports/coverage.xml --cov-report=term-missing
  ```

---

## 4. 诚实校验口径表（Verified vs Pending Hardware）

| 模块 | 当前已验证 | 待实机/CI 环境验证 |
| :--- | :--- | :--- |
| STM32F407 C11 Core | Windows MinGW GCC `-Wall -Wextra -Werror` **58/58** 单测通过 | **Cortex-M4F 交叉编译 ELF（CI `stm32-firmware` 待验证）**；STM32F407 开发板烧录、编码器轮速 `ticks_to_mps`（当前 `0.001f` 占位）实机标定与真实 CAN 收发器示波器波形 |
| Linux 字符驱动 + DTS | Windows MinGW UAPI 布局自检 PASS（注：驱动内为 `hrtimer` 模拟采样） | CI `linux-driver` 编译 `.ko` / `.dtbo`；真实 Linux 板卡/QEMU `insmod auto_register_pdev=1` 与 `poll()`/`rmmod` 压测 |
| Pytest SIL (虚拟 CAN/UART) | 本地 Python 3.12 实跑 **28/28 PASS**（仅统计被测模块覆盖率 **95%**，含 C/Python 实时二进制 parity，生成 HTML/JUnit/XML） | 接入真实 USB-CAN 盒与下位机进行物理台架 HIL |
| Qt 6 OpenGL 3.3 + OpenCV C++ | 代码与 `tst_host`（含 `show()` 触发 GL 生命周期）/`tst_vision` QTest 已接入 `CMakeLists.txt` 与 CI | CI `qt-host` 编译运行；Windows/Linux 本地 GUI 实机联调与录屏 |
