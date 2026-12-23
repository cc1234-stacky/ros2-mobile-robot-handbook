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
    QSerialPort *port_ = nullptr;
    protocol::FrameSplitter splitter_;
};
