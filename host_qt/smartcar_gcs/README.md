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
# Ubuntu: sudo apt install qt6-base-dev libqt6serialport6-dev cmake g++
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
QT_QPA_PLATFORM=offscreen ctest --test-dir build --output-on-failure
./build/smartcar_gcs
```

## No hardware? Use the fake MCU

```bash
socat -d -d pty,raw,echo=0,link=/tmp/vcar0 pty,raw,echo=0,link=/tmp/vcar1
python3 tools/fake_mcu.py /tmp/vcar0     # simulated obstacle + IR sweep
./build/smartcar_gcs                     # connect to /tmp/vcar1 @ 115200
```

Or record a CSV once (Record CSV button) and replay it any time
(Replay CSV) — replay feeds the identical UI path as live telemetry.

## Design choices worth knowing

- **Threading**: `SerialWorker` is moved to its own `QThread`
  (`moveToThread`, not a `QThread` subclass) so `QSerialPort::readyRead`
  runs on that thread's event loop. The UI thread never touches the port;
  telemetry crosses via queued connections (`SensTelemetry` is a registered
  metatype). Shutdown sends `$VEL,0,0`, closes the port, then
  `quit()` + `wait()` — no "Destroyed while thread is still running".
- **Framing**: `readyRead` chunks are fed to a capped (4 KiB)
  `FrameSplitter`; half frames reassemble, glued frames split on `\n`,
  overflow drops the oldest partial data and resynchronises. Rejected
  frames are counted in the status bar instead of being silently eaten.
- **Fail-safe**: NaN/Inf drive commands encode as zero velocity, exactly
  like the Python bridge; the firmware's 500 ms watchdog and latched
  e-stop still apply — this host only sends `$VEL` teleop, it does not
  tune PID and cannot override the e-stop.
- **Rendering**: the plot redraws per sample but only walks a 15 s ring
  buffer; invalid samples break the polyline. Threshold lines at 0.40 m /
  0.18 m mirror the firmware buzzer bands.

## Status

Protocol layer and UI build and pass QTest in CI (`qt-host` job).
Verified so far without the physical car: protocol vectors, fake-MCU
frame generation, CSV record/replay path. On-car validation (real
USB-serial link, demo GIF) is still TODO — nothing here claims otherwise.
