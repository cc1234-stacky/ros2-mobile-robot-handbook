#include "serialworker.h"

#include <QElapsedTimer>
#include <QMetaObject>
#include <QSerialPort>

SerialWorker::SerialWorker(QObject *parent)
    : QObject(parent)
{
}

SerialWorker::~SerialWorker()
{
    closePort();
}

void SerialWorker::openPort(const QString &portName, int baudRate)
{
    closePort();
    // Created here, in the worker thread, so its thread affinity is right.
    port_ = new QSerialPort(this);
    port_->setPortName(portName);
    port_->setBaudRate(baudRate);
    port_->setDataBits(QSerialPort::Data8);
    port_->setParity(QSerialPort::NoParity);
    port_->setStopBits(QSerialPort::OneStop);
    port_->setFlowControl(QSerialPort::NoFlowControl);
    splitter_.clear();
    if (!port_->open(QIODevice::ReadWrite)) {
        const QString message =
            tr("Cannot open %1: %2").arg(portName, port_->errorString());
        // Signals are connected only after a successful open (below), so
        // a synchronous errorOccurred from inside open() cannot re-enter
        // onErrorOccurred, double-report the failure, or queue a close
        // for a port that never opened. Cleanup is still deleteLater()
        // via discardPort(), never an inline delete.
        discardPort();
        emit portError(message);
        return;
    }
    connect(port_, &QSerialPort::readyRead, this, &SerialWorker::onReadyRead);
    connect(port_, &QSerialPort::errorOccurred, this, &SerialWorker::onErrorOccurred);
    emit portOpened(portName);
}

void SerialWorker::closePort()
{
    if (!port_)
        return;
    discardPort();
    emit portClosed();
}

void SerialWorker::flushAndClosePort(int flushTimeoutMs)
{
    if (!port_)
        return;
    if (port_->isOpen() && flushTimeoutMs > 0) {
        QElapsedTimer timer;
        timer.start();
        while (port_ && port_->isOpen() && port_->bytesToWrite() > 0) {
            const int remaining = flushTimeoutMs - static_cast<int>(timer.elapsed());
            if (remaining <= 0)
                break;
            if (!port_->waitForBytesWritten(remaining))
                break;
        }
    }
    closePort();
}

void SerialWorker::discardPort()
{
    if (!port_)
        return;
    ++portGeneration_;  // invalidate any queued close for this port
    QSerialPort *port = port_;
    port_ = nullptr;
    // Never `delete port` here: closePort() can be reached from the port's
    // own errorOccurred signal, and destroying the sender inside
    // QMetaObject::activate() is a use-after-free. Disconnect + close now,
    // let the event loop delete it via deleteLater().
    disconnect(port, nullptr, this, nullptr);
    if (port->isOpen())
        port->close();
    port->deleteLater();
}

void SerialWorker::sendVel(double linearXMps, double angularZRadps)
{
    if (!port_ || !port_->isOpen())
        return;
    port_->write(protocol::encodeVelFrame(linearXMps, angularZRadps));
}

void SerialWorker::onReadyRead()
{
    if (!port_)
        return;
    splitter_.feed(port_->readAll());
    QByteArray line;
    while (splitter_.nextLine(&line)) {
        SensTelemetry frame;
        if (protocol::parseSensFrame(line, &frame))
            emit telemetryReceived(frame);
        else if (!line.trimmed().isEmpty())
            emit frameRejected();
    }
}

void SerialWorker::onErrorOccurred()
{
    if (!port_ || port_->error() == QSerialPort::NoError)
        return;
    const QString message = port_->errorString();
    // ResourceError usually means the USB cable was pulled; a pty/peer
    // disappearing surfaces as ReadError or WriteError instead. Either way
    // the link is dead: close so the UI can offer a clean reconnect instead
    // of a half-open port. Queue the close instead of running it inside the
    // port's own signal emission, and tag it with the port generation so a
    // stale queued close cannot tear down a port reopened in the meantime.
    if (port_->error() == QSerialPort::ResourceError
        || port_->error() == QSerialPort::ReadError
        || port_->error() == QSerialPort::WriteError) {
        const int generation = portGeneration_;
        QMetaObject::invokeMethod(
            this,
            [this, generation] {
                if (generation == portGeneration_)
                    closePort();
            },
            Qt::QueuedConnection);
    }
    emit portError(message);
}
