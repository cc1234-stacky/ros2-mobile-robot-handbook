# SmartCar Ground Station (Qt 6 host)

A standalone Qt 6 Widgets ground station for the SmartCar. It talks to the
MCU directly over the same UART protocol as the ROS 2 bridge — it is
**not** part of the colcon package and does not need ROS 2 installed.

```
 MCU firmware (.ino) ──$SENS 20Hz──► SerialWorker (QThread + QSerialPort)
        ▲                                  │ queued signal/slot
        └──────────$VEL────────── MainWindow (UI thread: render only)
                                     ├─ SceneMapView   QGraphicsView obstacle/IR
                                     ├─ TelemetryPlot  QPainter scrolling curve
                                     └─ CsvRecorder    record / replay CSV
```

## Protocol (three implementations, one definition)

| Frame | Direction | Format |
|---|---|---|
| `$SENS` | MCU → host, 20 Hz | `$SENS,<dist_cm>,<ir_4bit_mask>,<XX>\n` |
| `$VEL` | host → MCU | `$VEL,<lin_mps:.3f>,<ang_radps:.3f>,<XX>\n` |

`<XX>` is the byte-wise XOR of the payload, two uppercase hex digits.
`dist_cm = -1.0` means "no echo / invalid" and is shown as a gap, never as
a clear path. `tests/tst_protocol.cpp` reuses the exact 7 vectors from
`src/serial_bridge_node.py --self-test`, so firmware, ROS 2 bridge and this
host cannot silently drift apart.

## Build & test

```bash
# Ubuntu: sudo apt install qt6-base-dev qt6-serialport-dev libopencv-dev libgl1-mesa-dri libegl1 cmake g++
cd host_qt/smartcar_gcs   # from the repository root; there is no CMakeLists.txt at the root
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DSMARTCAR_REQUIRE_OPENCV=ON
cmake --build build -j
QT_QPA_PLATFORM=offscreen ctest --test-dir build --output-on-failure
./build/smartcar_gcs
```

## V0.2 Tabs: 3D OpenGL 3.3 Core & C++ OpenCV Vision Lab

- **3D OpenGL (`GlViewport`)**: Modern OpenGL 3.3 Core Profile (`QOpenGLWidget` + GLSL 330 core shaders, VAO/VBO, orbit/zoom camera) rendering the ground grid, SmartCar chassis, 4 IR indicator cubes, and live dynamic ultrasonic obstacle wall colored by safety band (`<= 0.18 m` red, `<= 0.40 m` amber, `> 0.40 m` green).
- **OpenCV Vision Lab (`VisionPanel` / `VisionProcessor`)**: Built automatically when OpenCV (`core`, `imgproc`, `imgcodecs`) is detected (pass `-DSMARTCAR_REQUIRE_OPENCV=ON` to enforce). Runs trapezoidal ROI → Gaussian blur → Fixed/Otsu/Adaptive threshold → morphological open → Canny edges → contour centroid fitting → `matchTemplate` target detection, with `tst_vision` QTest covering synthetic frames.

## No hardware? Use the fake MCU

```bash
socat -d -d pty,raw,echo=0,link=/tmp/vcar0 pty,raw,echo=0,link=/tmp/vcar1
python3 tools/fake_mcu.py /tmp/vcar0     # simulated obstacle + IR sweep
./build/smartcar_gcs                     # type /tmp/vcar1 in Port box @ 115200
```

The port selector is editable: choose a detected port from the dropdown
or type a custom device path (such as `/tmp/vcar1`). Or record a CSV
once (Record CSV button) and replay it any time (Replay CSV) — replay
feeds the identical UI path as live telemetry.

## Design choices worth knowing

- **Threading**: `SerialWorker` is moved to its own `QThread`
  (`moveToThread`, not a `QThread` subclass) so `QSerialPort::readyRead`
  runs on that thread's event loop. The UI thread never touches the port;
  telemetry crosses via queued connections (`SensTelemetry` is a registered
  metatype). Shutdown sends `$VEL,0,0`, flushes pending bytes with
  `waitForBytesWritten` before closing the port, then `quit()` + `wait()`
  — no "Destroyed while thread is still running".
- **Framing**: `readyRead` chunks are fed to a capped (4 KiB)
  `FrameSplitter`; half frames reassemble, glued frames split on `\n`,
  overflow drops the oldest partial data and resynchronises. Rejected
  frames are counted in the status bar instead of being silently eaten.
- **Fail-safe**: NaN/Inf drive commands encode as zero velocity, exactly
  like the Python bridge; the firmware's 500 ms watchdog and latched
  e-stop still apply — this host only sends `$VEL` teleop, it does not
  tune PID and cannot override the e-stop. While connected, the current
  slider command is resent at 20 Hz so the watchdog does not brake the
  car half a second after the slider is released; STOP zeroes both
  sliders atomically with `QSignalBlocker` (no transient non-zero
  steering frame) and holds `0,0`; disconnect sends an explicit `0,0`
  and flushes it before closing; dead-link errors (`ResourceError`,
  `ReadError`, `WriteError`) queue a safe close.
- **Rendering**: the plot redraws per sample over a 15 s ring buffer;
  invalid samples break the polyline. Threshold lines at 0.40 m / 0.18 m
  mirror the firmware buzzer bands.

## Status

Protocol layer, `SerialWorker`, and UI build and pass QTest in CI
(`qt-host` job: `tst_protocol` protocol vectors, `tst_host` editable
port resolution, `stopCar()` signal-blocking, `SceneMapView` bounds,
and Linux pty `$SENS` RX / `$VEL` TX / flush-on-close / peer-close
coverage). The fake-MCU script and CSV record/replay path have not yet
been automated in CI, and **on-car validation (real USB-serial link,
demo GIF) is still TODO** — nothing here claims otherwise.
