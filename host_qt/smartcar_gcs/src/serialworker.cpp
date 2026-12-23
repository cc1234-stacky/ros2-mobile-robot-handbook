#include "serialworker.h"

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
    connect(port_, &QSerialPort::readyRead, this, &SerialWorker::onReadyRead);
    connect(port_, &QSerialPort::errorOccurred, this, &SerialWorker::onErrorOccurred);
    splitter_.clear();
    if (!port_->open(QIODevice::ReadWrite)) {
        emit portError(tr("Cannot open %1: %2").arg(portName, port_->errorString()));
        delete port_;
        port_ = nullptr;
        return;
    }
    emit portOpened(portName);
}

void SerialWorker::closePort()
{
    if (!port_)
        return;
    if (port_->isOpen())
        port_->close();
    delete port_;
    port_ = nullptr;
    emit portClosed();
}

void SerialWorker::sendVel(double linearXMps, double angularZRadps)
{
    if (!port_ || !port_->isOpen())
        return;
    port_->write(protocol::encodeVelFrame(linearXMps, angularZRadps));
}

void SerialWorker::onReadyRead()
{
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
    // ResourceError usually means the USB cable was pulled; close so the
    // UI can offer a clean reconnect instead of a half-open port.
    if (port_->error() == QSerialPort::ResourceError)
        closePort();
    emit portError(message);
}
