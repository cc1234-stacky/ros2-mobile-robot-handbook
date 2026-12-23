#include "mainwindow.h"

#include <QComboBox>
#include <QDockWidget>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QLabel>
#include <QMenuBar>
#include <QMessageBox>
#include <QPushButton>
#include <QSerialPortInfo>
#include <QSlider>
#include <QStatusBar>
#include <QTimer>
#include <QToolBar>
#include <QVBoxLayout>

#include "csvrecorder.h"
#include "scenemapview.h"
#include "serialworker.h"
#include "telemetryplot.h"

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
{
    setWindowTitle(tr("SmartCar Ground Station"));
    resize(900, 640);
    qRegisterMetaType<SensTelemetry>("SensTelemetry");

    // --- worker thread -------------------------------------------------
    worker_ = new SerialWorker;
    worker_->moveToThread(&workerThread_);
    connect(&workerThread_, &QThread::finished, worker_, &QObject::deleteLater);
    connect(worker_, &SerialWorker::telemetryReceived, this, &MainWindow::onTelemetry);
    connect(worker_, &SerialWorker::frameRejected, this, &MainWindow::onFrameRejected);
    connect(worker_, &SerialWorker::portOpened, this, [this](const QString &name) {
        connected_ = true;
        setConnectedUi(true);
        // Start the 20 Hz $VEL resend (firmware 500 ms watchdog). Sliders
        // were zeroed on the previous disconnect, so this begins by
        // sending 0,0 until the user actually moves a slider.
        if (velTimer_)
            velTimer_->start();
        statusBar()->showMessage(tr("Connected to %1").arg(name), 3000);
    });
    connect(worker_, &SerialWorker::portClosed, this, [this] {
        connected_ = false;
        if (velTimer_)
            velTimer_->stop();
        // Zero the sliders so a reconnect cannot resurrect a stale speed
        // command. connected_ is already false, so this sends nothing.
        linearSlider_->setValue(0);
        angularSlider_->setValue(0);
        setConnectedUi(false);
    });
    connect(worker_, &SerialWorker::portError, this, [this](const QString &message) {
        statusBar()->showMessage(tr("Serial error: %1").arg(message), 5000);
    });
    workerThread_.start();

    recorder_ = new CsvRecorder(this);
    connect(recorder_, &CsvRecorder::replayFrame, this, &MainWindow::onTelemetry);
    connect(recorder_, &CsvRecorder::replayFinished, this, [this] {
        statusBar()->showMessage(tr("Replay finished"), 3000);
    });
    connect(recorder_, &CsvRecorder::error, this, [this](const QString &message) {
        QMessageBox::warning(this, tr("CSV"), message);
    });

    // --- toolbar: port / baud / connect / record / replay --------------
    auto *toolbar = addToolBar(tr("Connection"));
    portBox_ = new QComboBox;
    portBox_->setMinimumWidth(160);
    baudBox_ = new QComboBox;
    for (int baud : {9600, 57600, 115200, 230400})
        baudBox_->addItem(QString::number(baud), baud);
    baudBox_->setCurrentText("115200");
    connectButton_ = new QPushButton(tr("Connect"));
    auto *refreshButton = new QPushButton(tr("Refresh ports"));
    recordButton_ = new QPushButton(tr("Record CSV"));
    recordButton_->setCheckable(true);
    auto *replayButton = new QPushButton(tr("Replay CSV"));
    toolbar->addWidget(new QLabel(tr(" Port: ")));
    toolbar->addWidget(portBox_);
    toolbar->addWidget(refreshButton);
    toolbar->addWidget(new QLabel(tr(" Baud: ")));
    toolbar->addWidget(baudBox_);
    toolbar->addWidget(connectButton_);
    toolbar->addSeparator();
    toolbar->addWidget(recordButton_);
    toolbar->addWidget(replayButton);
    connect(refreshButton, &QPushButton::clicked, this, &MainWindow::refreshPorts);
    connect(connectButton_, &QPushButton::clicked, this, &MainWindow::toggleConnection);
    connect(recordButton_, &QPushButton::toggled, this, &MainWindow::toggleRecording);
    connect(replayButton, &QPushButton::clicked, this, &MainWindow::startReplay);
    refreshPorts();

    // --- centre: scene + drive controls --------------------------------
    sceneView_ = new SceneMapView;
    auto *driveBox = new QWidget;
    auto *driveLayout = new QVBoxLayout(driveBox);
    linearSlider_ = new QSlider(Qt::Horizontal);
    linearSlider_->setRange(-100, 100);   // cm/s -> m/s
    angularSlider_ = new QSlider(Qt::Horizontal);
    angularSlider_->setRange(-300, 300);  // centi-rad/s
    velLabel_ = new QLabel(tr("cmd_vel: 0.00 m/s, 0.00 rad/s"));
    auto *stopButton = new QPushButton(tr("STOP"));
    driveLayout->addWidget(new QLabel(tr("Linear (m/s)")));
    driveLayout->addWidget(linearSlider_);
    driveLayout->addWidget(new QLabel(tr("Angular (rad/s)")));
    driveLayout->addWidget(angularSlider_);
    driveLayout->addWidget(velLabel_);
    driveLayout->addWidget(stopButton);
    driveLayout->addStretch();
    connect(linearSlider_, &QSlider::valueChanged, this, &MainWindow::sendVelFromSliders);
    connect(angularSlider_, &QSlider::valueChanged, this, &MainWindow::sendVelFromSliders);
    connect(stopButton, &QPushButton::clicked, this, &MainWindow::stopCar);

    auto *centre = new QWidget;
    auto *centreLayout = new QHBoxLayout(centre);
    centreLayout->addWidget(sceneView_, 1);
    centreLayout->addWidget(driveBox);
    setCentralWidget(centre);

    // --- dock: telemetry plot ------------------------------------------
    plot_ = new TelemetryPlot;
    auto *dock = new QDockWidget(tr("Telemetry"), this);
    dock->setWidget(plot_);
    addDockWidget(Qt::BottomDockWidgetArea, dock);

    // --- menu + status bar ---------------------------------------------
    auto *fileMenu = menuBar()->addMenu(tr("&File"));
    fileMenu->addAction(tr("Replay CSV..."), this, &MainWindow::startReplay);
    fileMenu->addAction(tr("Quit"), this, &QWidget::close);

    statusLabel_ = new QLabel(tr("disconnected"));
    statusBar()->addPermanentWidget(statusLabel_);
    statusTimer_ = new QTimer(this);
    statusTimer_->setInterval(1000);
    connect(statusTimer_, &QTimer::timeout, this, &MainWindow::refreshStatusBar);
    statusTimer_->start();

    // $VEL keepalive: resend the current slider command at 20 Hz while
    // connected (same rate as the ROS pid node's /cmd_vel), well inside
    // the firmware's 500 ms watchdog. Started/stopped with the port;
    // sendVelFromSliders() also re-checks connected_, so it can never
    // transmit while disconnected. After STOP the sliders sit at 0 and
    // this keeps resending 0,0, holding the car stopped.
    velTimer_ = new QTimer(this);
    velTimer_->setInterval(50);
    connect(velTimer_, &QTimer::timeout, this, &MainWindow::sendVelFromSliders);

    setConnectedUi(false);
}

MainWindow::~MainWindow()
{
    if (velTimer_)
        velTimer_->stop();
    // Stop the car before the link goes away, then shut the worker thread
    // down cleanly (quit + wait avoids "Destroyed while thread is running").
    if (connected_)
        QMetaObject::invokeMethod(worker_, "sendVel", Qt::BlockingQueuedConnection,
                                  Q_ARG(double, 0.0), Q_ARG(double, 0.0));
    QMetaObject::invokeMethod(worker_, "closePort", Qt::BlockingQueuedConnection);
    workerThread_.quit();
    workerThread_.wait();
}

void MainWindow::refreshPorts()
{
    const QString current = portBox_->currentData().toString();
    portBox_->clear();
    for (const QSerialPortInfo &info : QSerialPortInfo::availablePorts()) {
        portBox_->addItem(QStringLiteral("%1 (%2)").arg(info.portName(), info.description()),
                          info.portName());
    }
    const int idx = portBox_->findData(current);
    if (idx >= 0)
        portBox_->setCurrentIndex(idx);
    if (portBox_->count() == 0)
        portBox_->addItem(tr("(no serial ports)"), QString());
}

void MainWindow::toggleConnection()
{
    if (connected_) {
        // Stop resending first, then send one explicit 0,0 (stopCar) ahead
        // of the queued close, so the car is stopped before the link drops
        // rather than relying on the firmware watchdog.
        velTimer_->stop();
        stopCar();
        QMetaObject::invokeMethod(worker_, "closePort", Qt::QueuedConnection);
        return;
    }
    const QString portName = portBox_->currentData().toString();
    if (portName.isEmpty()) {
        QMessageBox::information(this, tr("Connect"),
                                 tr("No serial port selected. Plug in the car "
                                    "(or a virtual port pair) and refresh."));
        return;
    }
    QMetaObject::invokeMethod(worker_, "openPort", Qt::QueuedConnection,
                              Q_ARG(QString, portName),
                              Q_ARG(int, baudBox_->currentData().toInt()));
}

void MainWindow::setConnectedUi(bool connected)
{
    connectButton_->setText(connected ? tr("Disconnect") : tr("Connect"));
    portBox_->setEnabled(!connected);
    baudBox_->setEnabled(!connected);
    linearSlider_->setEnabled(connected);
    angularSlider_->setEnabled(connected);
}

void MainWindow::onTelemetry(const SensTelemetry &frame)
{
    latest_ = frame;
    hasLatest_ = true;
    ++framesThisSecond_;
    sceneView_->setTelemetry(frame.distanceM, frame.irMask);
    plot_->appendSample(frame.distanceM);
    if (recorder_->isRecording())
        recorder_->record(frame);
}

void MainWindow::onFrameRejected()
{
    ++rejectedCount_;
}

void MainWindow::sendVelFromSliders()
{
    const double lin = linearSlider_->value() / 100.0;
    const double ang = angularSlider_->value() / 100.0;
    velLabel_->setText(tr("cmd_vel: %1 m/s, %2 rad/s").arg(lin, 0, 'f', 2).arg(ang, 0, 'f', 2));
    if (connected_)
        QMetaObject::invokeMethod(worker_, "sendVel", Qt::QueuedConnection,
                                  Q_ARG(double, lin), Q_ARG(double, ang));
}

void MainWindow::stopCar()
{
    linearSlider_->setValue(0);
    angularSlider_->setValue(0);
    if (connected_)
        QMetaObject::invokeMethod(worker_, "sendVel", Qt::QueuedConnection,
                                  Q_ARG(double, 0.0), Q_ARG(double, 0.0));
}

void MainWindow::toggleRecording(bool on)
{
    if (!on) {
        recorder_->stopRecording();
        recordButton_->setText(tr("Record CSV"));
        return;
    }
    const QString path = QFileDialog::getSaveFileName(this, tr("Record telemetry CSV"),
                                                      "telemetry.csv", tr("CSV (*.csv)"));
    if (path.isEmpty() || !recorder_->startRecording(path)) {
        recordButton_->setChecked(false);
        return;
    }
    recordButton_->setText(tr("Stop recording"));
}

void MainWindow::startReplay()
{
    const QString path = QFileDialog::getOpenFileName(this, tr("Replay telemetry CSV"),
                                                      QString(), tr("CSV (*.csv)"));
    if (!path.isEmpty())
        recorder_->startReplay(path);
}

void MainWindow::refreshStatusBar()
{
    frameRate_ = framesThisSecond_;
    framesThisSecond_ = 0;
    const QString range = !hasLatest_ ? tr("-")
                          : latest_.rangeValid()
                              ? tr("%1 m").arg(latest_.distanceM, 0, 'f', 2)
                              : tr("invalid");
    statusLabel_->setText(tr("%1 | %2 fps | rejected frames: %3 | range: %4")
                              .arg(connected_ ? tr("connected") : tr("disconnected"))
                              .arg(frameRate_)
                              .arg(rejectedCount_)
                              .arg(range));
}
