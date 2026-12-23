#include "protocol.h"

#include <QList>

#include <cmath>

namespace protocol {

quint8 xorChecksum(const QByteArray &payload)
{
    quint8 crc = 0;
    for (char c : payload)
        crc ^= static_cast<quint8>(c);
    return crc;
}

bool parseSensFrame(const QByteArray &line, SensTelemetry *out)
{
    const QByteArray raw = line.trimmed();
    if (!raw.startsWith("$SENS,") || raw.count(',') != 3)
        return false;

    const int lastComma = raw.lastIndexOf(',');
    const QByteArray payload = raw.mid(1, lastComma - 1);  // strip leading '$'
    const QByteArray recvHex = raw.mid(lastComma + 1);
    if (recvHex.size() != 2)
        return false;
    bool ok = false;
    const int expected = recvHex.toInt(&ok, 16);
    if (!ok || xorChecksum(payload) != static_cast<quint8>(expected))
        return false;

    const QList<QByteArray> parts = payload.split(',');
    if (parts.size() != 3 || parts[0] != "SENS")
        return false;

    const QByteArray &maskStr = parts[2];
    if (maskStr.size() != 4)
        return false;
    int irMask = 0;
    for (char c : maskStr) {
        if (c != '0' && c != '1')
            return false;
        irMask = (irMask << 1) | (c - '0');
    }

    const double distCm = parts[1].toDouble(&ok);
    if (!ok || !std::isfinite(distCm))
        return false;
    // -1.0 is the firmware's explicit "no echo / invalid" marker; anything
    // else outside [0, 500] cm is corruption and rejected.
    if (distCm != -1.0 && (distCm < 0.0 || distCm > 500.0))
        return false;

    if (out) {
        // Python bridge rounds dist_cm/100 to 4 decimals; dist_cm carries
        // one decimal on the wire, so the plain division matches it.
        out->distanceM = (distCm == -1.0) ? -1.0 : distCm / 100.0;
        out->irMask = irMask;
    }
    return true;
}

QByteArray encodeVelFrame(double linearXMps, double angularZRadps)
{
    double lin = 0.0;
    double ang = 0.0;
    if (std::isfinite(linearXMps) && std::isfinite(angularZRadps)) {
        lin = qBound(-1.0, linearXMps, 1.0);
        ang = qBound(-3.0, angularZRadps, 3.0);
    }
    const QByteArray payload =
        QStringLiteral("VEL,%1,%2")
            .arg(lin, 0, 'f', 3)
            .arg(ang, 0, 'f', 3)
            .toLatin1();
    return '$' + payload + ','
        + QStringLiteral("%1").arg(xorChecksum(payload), 2, 16, QLatin1Char('0'))
              .toUpper()
              .toLatin1()
        + '\n';
}

QByteArray makeSensFrame(double distCm, const QString &irMaskStr)
{
    const QByteArray payload =
        QStringLiteral("SENS,%1,%2").arg(distCm, 0, 'f', 1).arg(irMaskStr).toLatin1();
    return '$' + payload + ','
        + QStringLiteral("%1").arg(xorChecksum(payload), 2, 16, QLatin1Char('0'))
              .toUpper()
              .toLatin1()
        + '\n';
}

void FrameSplitter::feed(const QByteArray &chunk)
{
    buffer_ += chunk;
    if (buffer_.size() > kMaxBufferBytes) {
        // Keep only the tail: a partial frame older than the cap can never
        // become valid, and the next '\n' resynchronises the stream.
        const int excess = buffer_.size() - kMaxBufferBytes;
        buffer_.remove(0, excess);
        dropped_ += excess;
    }
}

bool FrameSplitter::nextLine(QByteArray *line)
{
    const int nl = buffer_.indexOf('\n');
    if (nl < 0)
        return false;
    *line = buffer_.left(nl + 1);
    buffer_.remove(0, nl + 1);
    return true;
}

void FrameSplitter::clear()
{
    buffer_.clear();
    dropped_ = 0;
}

}  // namespace protocol
