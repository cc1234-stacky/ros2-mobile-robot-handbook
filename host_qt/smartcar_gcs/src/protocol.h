#pragma once

#include <QByteArray>
#include <QMetaType>
#include <QString>
#include <QtGlobal>

// Wire protocol shared by three implementations that must stay byte-identical:
//   firmware/sensor_serial_bridge/sensor_serial_bridge.ino  (MCU)
//   src/serial_bridge_node.py                                (ROS 2 bridge)
//   host_qt/smartcar_gcs/src/protocol.cpp                    (this Qt host)
//
// Telemetry (MCU -> host, 20 Hz):  $SENS,<dist_cm>,<ir_4bit_mask>,<XX>\n
//   dist_cm = -1.0 means "no echo / invalid", never a clear path.
// Command   (host -> MCU):         $VEL,<lin_mps:.3f>,<ang_radps:.3f>,<XX>\n
// <XX> is the byte-wise XOR of the payload between '$' and the last ',',
// printed as exactly two uppercase hex digits.

struct SensTelemetry {
    double distanceM = -1.0;  // -1.0 when the ultrasonic reading is invalid
    int irMask = 0;           // 4-bit line-sensor mask, bit3 = leftmost
    bool rangeValid() const { return distanceM >= 0.0; }
};
Q_DECLARE_METATYPE(SensTelemetry)

namespace protocol {

quint8 xorChecksum(const QByteArray &payload);

// Parse one $SENS line (with or without trailing \r\n).
// Returns false on any corruption: bad framing, bad checksum, out-of-range
// distance, malformed mask. Mirrors parse_sens_frame() in the Python bridge.
bool parseSensFrame(const QByteArray &line, SensTelemetry *out);

// Encode a $VEL command. Non-finite inputs fail safe to zero velocity;
// finite inputs are clamped to lin [-1, 1] m/s, ang [-3, 3] rad/s,
// matching encode_vel_frame() in the Python bridge.
QByteArray encodeVelFrame(double linearXMps, double angularZRadps);

// Build a valid $SENS frame (used by tests and the fake-MCU tooling checks).
QByteArray makeSensFrame(double distCm, const QString &irMaskStr);

// Incremental line splitter for a byte stream: feed() arbitrary chunks
// (half frames, several frames glued together), take complete lines out.
// The internal buffer is capped; on overflow the oldest partial data is
// dropped and counted, so a noisy link can never grow memory unbounded.
class FrameSplitter {
public:
    static constexpr int kMaxBufferBytes = 4096;

    void feed(const QByteArray &chunk);
    bool nextLine(QByteArray *line);  // false when no complete line buffered
    int droppedBytes() const { return dropped_; }
    void clear();

private:
    QByteArray buffer_;
    int dropped_ = 0;
};

}  // namespace protocol
