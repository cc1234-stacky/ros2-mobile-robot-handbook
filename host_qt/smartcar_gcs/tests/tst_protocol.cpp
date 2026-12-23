#include <QtTest>

#include <cmath>
#include <limits>

#include "protocol.h"

// The first seven cases are the same vectors as run_self_test() in
// src/serial_bridge_node.py, so the Qt host, the ROS 2 bridge and the
// firmware are all pinned to one protocol definition. The rest cover
// stream-level behaviour only a serial reader sees: half frames, glued
// frames and buffer overflow.
class TestProtocol : public QObject {
    Q_OBJECT

private slots:
    // Case 1: valid nominal frame
    void validSensFrame()
    {
        SensTelemetry t;
        QVERIFY(protocol::parseSensFrame(protocol::makeSensFrame(36.4, "0110"), &t));
        QVERIFY(qAbs(t.distanceM - 0.364) < 1e-9);
        QCOMPARE(t.irMask, 0b0110);
        QVERIFY(t.rangeValid());
    }

    // Case 2: corrupted XOR checksum must be rejected
    void corruptedChecksum()
    {
        SensTelemetry t;
        QVERIFY(!protocol::parseSensFrame("$SENS,36.4,0110,FF\n", &t));
    }

    // Case 3: truncated / malformed framing must be rejected
    void truncatedFrame()
    {
        SensTelemetry t;
        QVERIFY(!protocol::parseSensFrame("$SENS,24.8,01", &t));
        QVERIFY(!protocol::parseSensFrame("", &t));
        QVERIFY(!protocol::parseSensFrame("garbage\n", &t));
    }

    // Case 4: out-of-range distance spike rejected
    void outOfBoundsSpike()
    {
        SensTelemetry t;
        QVERIFY(!protocol::parseSensFrame(protocol::makeSensFrame(999.9, "0110"), &t));
        QVERIFY(!protocol::parseSensFrame(protocol::makeSensFrame(-5.0, "0110"), &t));
    }

    // Case 5: firmware invalid-range marker parses as invalid, not 4 m
    void invalidRangeMarker()
    {
        SensTelemetry t;
        QVERIFY(protocol::parseSensFrame(protocol::makeSensFrame(-1.0, "0110"), &t));
        QVERIFY(!t.rangeValid());
        QCOMPARE(t.distanceM, -1.0);
    }

    // Case 6: $VEL encode, byte-identical to the Python bridge output
    void velEncode()
    {
        QCOMPARE(protocol::encodeVelFrame(0.250, -0.450),
                 QByteArray("$VEL,0.250,-0.450,74\n"));
        // Clamping matches encode_vel_frame(): lin [-1,1], ang [-3,3]
        QVERIFY(protocol::encodeVelFrame(5.0, -9.0).startsWith("$VEL,1.000,-3.000,"));
    }

    // Case 7: NaN/Inf must fail safe to zero velocity
    void velNonFiniteFailSafe()
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();
        QVERIFY(protocol::encodeVelFrame(nan, 0.0).startsWith("$VEL,0.000,0.000,"));
        QVERIFY(protocol::encodeVelFrame(inf, -0.5).startsWith("$VEL,0.000,0.000,"));
        QVERIFY(protocol::encodeVelFrame(0.2, -inf).startsWith("$VEL,0.000,0.000,"));
    }

    // Stream: a frame split across two reads must reassemble
    void splitterHalfFrame()
    {
        protocol::FrameSplitter sp;
        const QByteArray frame = protocol::makeSensFrame(36.4, "0110");
        sp.feed(frame.left(7));
        QByteArray line;
        QVERIFY(!sp.nextLine(&line));
        sp.feed(frame.mid(7));
        QVERIFY(sp.nextLine(&line));
        SensTelemetry t;
        QVERIFY(protocol::parseSensFrame(line, &t));
        QCOMPARE(t.irMask, 0b0110);
    }

    // Stream: several frames glued in one read come out one by one,
    // and a garbage line between them is skipped by the parser.
    void splitterGluedFrames()
    {
        protocol::FrameSplitter sp;
        sp.feed(protocol::makeSensFrame(10.0, "0001") + "noise\r\n"
                + protocol::makeSensFrame(20.0, "1000"));
        QByteArray line;
        SensTelemetry t;
        QVERIFY(sp.nextLine(&line));
        QVERIFY(protocol::parseSensFrame(line, &t));
        QCOMPARE(t.irMask, 0b0001);
        QVERIFY(sp.nextLine(&line));
        QVERIFY(!protocol::parseSensFrame(line, &t));  // noise line
        QVERIFY(sp.nextLine(&line));
        QVERIFY(protocol::parseSensFrame(line, &t));
        QCOMPARE(t.irMask, 0b1000);
        QVERIFY(!sp.nextLine(&line));
    }

    // Stream: buffer is capped, oldest partial data dropped and counted
    void splitterOverflowCap()
    {
        protocol::FrameSplitter sp;
        sp.feed(QByteArray(protocol::FrameSplitter::kMaxBufferBytes + 500, 'x'));
        QCOMPARE(sp.droppedBytes(), 500);
        // After the cap, a fresh valid frame still resynchronises on '\n'
        sp.feed("\n" + protocol::makeSensFrame(36.4, "0110"));
        QByteArray line;
        SensTelemetry t;
        bool gotValid = false;
        while (sp.nextLine(&line)) {
            if (protocol::parseSensFrame(line, &t))
                gotValid = true;
        }
        QVERIFY(gotValid);
    }

    // Mask must be exactly 4 binary digits
    void badMask()
    {
        SensTelemetry t;
        QVERIFY(!protocol::parseSensFrame(protocol::makeSensFrame(36.4, "011"), &t));
        QVERIFY(!protocol::parseSensFrame(protocol::makeSensFrame(36.4, "0120"), &t));
    }
};

QTEST_APPLESS_MAIN(TestProtocol)
#include "tst_protocol.moc"
