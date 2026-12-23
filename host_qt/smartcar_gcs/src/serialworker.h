#pragma once

#include <QObject>
#include <QString>

#include "protocol.h"

class QSerialPort;

// Owns the QSerialPort. Lives in a worker QThread (moveToThread), so all
// slots below run in that thread and the UI thread never touches the port.
// Telemetry crosses back to the UI via queued signal/slot connections.
class SerialWorker : public QObject {
    Q_OBJECT
public:
    explicit SerialWorker(QObject *parent = nullptr);
    ~SerialWorker() override;

public slots:
    void openPort(const QString &portName, int baudRate);
    void closePort();
    void flushAndClosePort(int flushTimeoutMs = 150);
    void sendVel(double linearXMps, double angularZRadps);

signals:
    void telemetryReceived(const SensTelemetry &frame);
    void frameRejected();  // a complete line that failed protocol checks
    void portOpened(const QString &portName);
    void portClosed();
    void portError(const QString &message);

private slots:
    void onReadyRead();
    void onErrorOccurred();

private:
    // Disconnect, close and deleteLater() the current port and null port_.
    // Safe to call from the port's own errorOccurred slot (no synchronous
    // delete of the signal sender).
    void discardPort();

    QSerialPort *port_ = nullptr;
    // Bumped on every discard so a queued close (ResourceError path) can
    // tell whether it still refers to the current port.
    int portGeneration_ = 0;
    protocol::FrameSplitter splitter_;
};
