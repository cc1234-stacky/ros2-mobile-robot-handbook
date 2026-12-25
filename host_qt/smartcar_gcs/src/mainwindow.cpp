#include "mainwindow.h"

#include <QComboBox>
#include <QDockWidget>
#include <QFileDialog>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMenuBar>
#include <QMessageBox>
#include <QPushButton>
#include <QSerialPortInfo>
#include <QSignalBlocker>
#include <QSlider>
#include <QStatusBar>
#include <QStyle>
#include <QTabWidget>
#include <QTimer>
#include <QToolBar>
#include <QVBoxLayout>

#include "csvrecorder.h"
#include "glviewport.h"
#include "scenemapview.h"
#include "serialworker.h"
#include "telemetryplot.h"
#ifdef SMARTCAR_HAS_OPENCV
#include "visionpanel.h"
#endif

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
{
    setWindowTitle(tr("SmartCar Ground Station"));
    resize(960, 680);
    qRegisterMetaType<SensTelemetry>("SensTelemetry");
    setStyleSheet(QStringLiteral(
        "QMainWindow { background-color: #f1f5f9; }"
        "QToolBar { background-color: #ffffff; border-bottom: 1px solid #cbd5e1;"
        "  spacing: 6px; padding: 6px 10px; }"
        "QGroupBox { background-color: #ffffff; border: 1px solid #cbd5e1;"
        "  border-radius: 8px; margin-top: 12px; padding: 14px 12px 12px 12px;"
        "  font-weight: 600; color: #0f172a; }"
        "QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 6px; }"
        "QGraphicsView#sceneView { background-color: #f8fafc; border: 1px solid #cbd5e1;"
        "  border-radius: 8px; }"
        "QComboBox { background-color: #ffffff; border: 1px solid #cbd5e1;"
        "  border-radius: 6px; padding: 4px 8px; color: #0f172a; min-height: 24px; }"
        "QComboBox:focus { border-color: #2563eb; }"
        "QComboBox:disabled { background-color: #f1f5f9; color: #64748b; }"
        "QPushButton { background-color: #ffffff; border: 1px solid #cbd5e1;"
        "  border-radius: 6px; padding: 5px 12px; color: #1e293b; font-weight: 500; }"
        "QPushButton:hover { background-color: #f8fafc; border-color: #94a3b8; }"
        "QPushButton:pressed { background-color: #e2e8f0; }"
        "QPushButton:disabled { background-color: #f1f5f9; color: #94a3b8; border-color: #e2e8f0; }"
        "QPushButton#connectButton { background-color: #2563eb; border-color: #1d4ed8;"
        "  color: #ffffff; font-weight: 600; }"
        "QPushButton#connectButton:hover { background-color: #1d4ed8; }"
        "QPushButton#connectButton[connected=\"true\"] { background-color: #475569;"
        "  border-color: #334155; }"
        "QPushButton#connectButton[connected=\"true\"]:hover { background-color: #334155; }"
        "QPushButton#recordButton:checked { background-color: #fef2f2;"
        "  border-color: #dc2626; color: #b91c1c; font-weight: 600; }"
        "QPushButton#stopButton { background-color: #dc2626; border-color: #b91c1c;"
        "  color: #ffffff; font-weight: 700; font-size: 13px; padding: 10px 14px; }"
        "QPushButton#stopButton:hover { background-color: #b91c1c; }"
        "QPushButton#stopButton:pressed { background-color: #991b1b; }"
        "QPushButton#stopButton:disabled { background-color: #fca5a5;"
        "  border-color: #f87171; color: #ffffff; }"
        "QLabel#velReadout { background-color: #f8fafc; border: 1px solid #e2e8f0;"
        "  border-radius: 6px; padding: 8px 10px; color: #0f172a;"
        "  font-family: Consolas, \"Liberation Mono\", monospace; font-size: 12px; }"
        "QLabel#fieldCaption { color: #475569; font-weight: 600; }"
        "QSlider::groove:horizontal { height: 6px; background: #e2e8f0; border-radius: 3px; }"
        "QSlider::handle:horizontal { background: #2563eb; border: 2px solid #ffffff;"
        "  width: 16px; height: 16px; margin: -6px 0; border-radius: 9px; }"
        "QSlider::handle:horizontal:disabled { background: #94a3b8; }"
        "QDockWidget { color: #0f172a; font-weight: 600; }"
        "QDockWidget::title { background: #ffffff; border-top: 1px solid #cbd5e1;"
        "  border-bottom: 1px solid #e2e8f0; padding: 6px 10px; }"
        "QStatusBar { background-color: #ffffff; border-top: 1px solid #cbd5e1; color: #334155; }"
        "QLabel#statusReadout { color: #334155; padding: 2px 8px;"
        "  font-family: Consolas, \"Liberation Mono\", monospace; font-size: 11px; }"
    ));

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
        // Zero the sliders with signals blocked so a reconnect cannot
        // resurrect a stale speed command and no intermediate valueChanged
        // fires while resetting.
        {
            const QSignalBlocker blockLin(linearSlider_);
            const QSignalBlocker blockAng(angularSlider_);
            linearSlider_->setValue(0);
            angularSlider_->setValue(0);
        }
        updateVelLabel(0.0, 0.0);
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
    toolbar->setMovable(false);
    portBox_ = new QComboBox;
    portBox_->setObjectName(QStringLiteral("portBox"));
    portBox_->setEditable(true);
    portBox_->setInsertPolicy(QComboBox::NoInsert);
    portBox_->setMinimumWidth(210);
    if (portBox_->lineEdit())
        portBox_->lineEdit()->setPlaceholderText(tr("/dev/ttyUSB0 or /tmp/vcar1"));
    baudBox_ = new QComboBox;
    for (int baud : {9600, 57600, 115200, 230400})
        baudBox_->addItem(QString::number(baud), baud);
    baudBox_->setCurrentText("115200");
    connectButton_ = new QPushButton(tr("Connect"));
    connectButton_->setObjectName(QStringLiteral("connectButton"));
    refreshButton_ = new QPushButton(tr("Refresh ports"));
    recordButton_ = new QPushButton(tr("Record CSV"));
    recordButton_->setObjectName(QStringLiteral("recordButton"));
    recordButton_->setCheckable(true);
    auto *replayButton = new QPushButton(tr("Replay CSV"));
    toolbar->addWidget(new QLabel(tr(" Port: ")));
    toolbar->addWidget(portBox_);
    toolbar->addWidget(refreshButton_);
    toolbar->addWidget(new QLabel(tr(" Baud: ")));
    toolbar->addWidget(baudBox_);
    toolbar->addWidget(connectButton_);
    toolbar->addSeparator();
    toolbar->addWidget(recordButton_);
    toolbar->addWidget(replayButton);
    connect(refreshButton_, &QPushButton::clicked, this, &MainWindow::refreshPorts);
    connect(connectButton_, &QPushButton::clicked, this, &MainWindow::toggleConnection);
    connect(recordButton_, &QPushButton::toggled, this, &MainWindow::toggleRecording);
    connect(replayButton, &QPushButton::clicked, this, &MainWindow::startReplay);
    refreshPorts();

    // --- centre: scene + drive controls --------------------------------
    sceneView_ = new SceneMapView;
    sceneView_->setObjectName(QStringLiteral("sceneView"));
    auto *driveBox = new QGroupBox(tr("Teleop Drive ($VEL @ 20 Hz)"));
    driveBox->setMinimumWidth(260);
    auto *driveLayout = new QVBoxLayout(driveBox);
    driveLayout->setSpacing(10);
    linearSlider_ = new QSlider(Qt::Horizontal);
    linearSlider_->setObjectName(QStringLiteral("linearSlider"));
    linearSlider_->setRange(-100, 100);   // cm/s -> m/s
    angularSlider_ = new QSlider(Qt::Horizontal);
    angularSlider_->setObjectName(QStringLiteral("angularSlider"));
    angularSlider_->setRange(-300, 300);  // centi-rad/s
    velLabel_ = new QLabel;
    velLabel_->setObjectName(QStringLiteral("velReadout"));
    velLabel_->setAlignment(Qt::AlignCenter);
    updateVelLabel(0.0, 0.0);
    stopButton_ = new QPushButton(tr("STOP"));
    stopButton_->setObjectName(QStringLiteral("stopButton"));
    auto *linCaption = new QLabel(tr("Linear velocity (m/s)"));
    linCaption->setObjectName(QStringLiteral("fieldCaption"));
    auto *angCaption = new QLabel(tr("Angular velocity (rad/s)"));
    angCaption->setObjectName(QStringLiteral("fieldCaption"));
    driveLayout->addWidget(linCaption);
    driveLayout->addWidget(linearSlider_);
    driveLayout->addWidget(angCaption);
    driveLayout->addWidget(angularSlider_);
    driveLayout->addSpacing(4);
    driveLayout->addWidget(velLabel_);
    driveLayout->addSpacing(6);
    driveLayout->addWidget(stopButton_);
    driveLayout->addStretch();
    connect(linearSlider_, &QSlider::valueChanged, this, &MainWindow::sendVelFromSliders);
    connect(angularSlider_, &QSlider::valueChanged, this, &MainWindow::sendVelFromSliders);
    connect(stopButton_, &QPushButton::clicked, this, &MainWindow::stopCar);

    auto *centre = new QWidget;
    auto *viewTabs = new QTabWidget;
    viewTabs->setObjectName(QStringLiteral("viewTabs"));
    viewTabs->addTab(sceneView_, tr("2D Scene"));
    glViewport_ = new GlViewport;
    viewTabs->addTab(glViewport_, tr("3D OpenGL"));
#ifdef SMARTCAR_HAS_OPENCV
    visionPanel_ = new VisionPanel;
    viewTabs->addTab(visionPanel_, tr("OpenCV Vision Lab"));
#endif

    auto *centreLayout = new QHBoxLayout(centre);
    centreLayout->setContentsMargins(12, 12, 12, 8);
    centreLayout->setSpacing(12);
    centreLayout->addWidget(viewTabs, 1);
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
    statusLabel_->setObjectName(QStringLiteral("statusReadout"));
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
    // Stop the car and flush the $VEL,0,0 frame before the link goes away,
    // then shut the worker thread down cleanly (quit + wait avoids
    // "Destroyed while thread is running").
    if (connected_) {
        QMetaObject::invokeMethod(worker_, "sendVel", Qt::BlockingQueuedConnection,
                                  Q_ARG(double, 0.0), Q_ARG(double, 0.0));
        QMetaObject::invokeMethod(worker_, "flushAndClosePort",
                                  Qt::BlockingQueuedConnection);
    } else {
        QMetaObject::invokeMethod(worker_, "closePort", Qt::BlockingQueuedConnection);
    }
    workerThread_.quit();
    workerThread_.wait();
}

QString MainWindow::selectedPortName() const
{
    const int idx = portBox_->currentIndex();
    if (idx >= 0 && portBox_->currentText() == portBox_->itemText(idx)) {
        const QString data = portBox_->currentData().toString().trimmed();
        if (!data.isEmpty())
            return data;
    }
    return portBox_->currentText().trimmed();
}

void MainWindow::refreshPorts()
{
    const QString previous = selectedPortName();
    portBox_->clear();
    for (const QSerialPortInfo &info : QSerialPortInfo::availablePorts()) {
        const QString label = info.description().isEmpty()
            ? info.portName()
            : QStringLiteral("%1 (%2)").arg(info.portName(), info.description());
        portBox_->addItem(label, info.portName());
    }
    const int idx = previous.isEmpty() ? -1 : portBox_->findData(previous);
    if (idx >= 0) {
        portBox_->setCurrentIndex(idx);
    } else if (!previous.isEmpty()) {
        // Preserve a custom path (e.g. /tmp/vcar1) typed before refresh.
        portBox_->setCurrentIndex(-1);
        portBox_->setEditText(previous);
    } else if (portBox_->count() == 0) {
        portBox_->setEditText(QString());
    }
}

void MainWindow::toggleConnection()
{
    if (connected_) {
        // Stop resending first, send one explicit 0,0 (stopCar) and flush
        // it with waitForBytesWritten before closing, so the car receives
        // the stop frame instead of waiting on the firmware watchdog.
        velTimer_->stop();
        stopCar();
        QMetaObject::invokeMethod(worker_, "flushAndClosePort", Qt::QueuedConnection);
        return;
    }
    const QString portName = selectedPortName();
    if (portName.isEmpty()) {
        QMessageBox::information(this, tr("Connect"),
                                 tr("No serial port selected. Plug in the car, "
                                    "refresh, or type a custom device path "
                                    "(e.g. /tmp/vcar1)."));
        return;
    }
    QMetaObject::invokeMethod(worker_, "openPort", Qt::QueuedConnection,
                              Q_ARG(QString, portName),
                              Q_ARG(int, baudBox_->currentData().toInt()));
}

void MainWindow::setConnectedUi(bool connected)
{
    connectButton_->setText(connected ? tr("Disconnect") : tr("Connect"));
    connectButton_->setProperty("connected", connected);
    connectButton_->style()->unpolish(connectButton_);
    connectButton_->style()->polish(connectButton_);
    portBox_->setEnabled(!connected);
    refreshButton_->setEnabled(!connected);
    baudBox_->setEnabled(!connected);
    linearSlider_->setEnabled(connected);
    angularSlider_->setEnabled(connected);
    stopButton_->setEnabled(connected);
}

void MainWindow::updateVelLabel(double lin, double ang)
{
    velLabel_->setText(tr("cmd_vel: %1 m/s, %2 rad/s")
                           .arg(lin, 0, 'f', 2)
                           .arg(ang, 0, 'f', 2));
}

void MainWindow::onTelemetry(const SensTelemetry &frame)
{
    latest_ = frame;
    hasLatest_ = true;
    ++framesThisSecond_;
    sceneView_->setTelemetry(frame.distanceM, frame.irMask);
    if (glViewport_)
        glViewport_->setTelemetry(frame.distanceM, frame.irMask);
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
    updateVelLabel(lin, ang);
    if (connected_)
        QMetaObject::invokeMethod(worker_, "sendVel", Qt::QueuedConnection,
                                  Q_ARG(double, lin), Q_ARG(double, ang));
}

void MainWindow::stopCar()
{
    // Block slider valueChanged signals while zeroing both axes so setting
    // linear=0 cannot emit an intermediate (0.0, old_angular) $VEL frame.
    {
        const QSignalBlocker blockLin(linearSlider_);
        const QSignalBlocker blockAng(angularSlider_);
        linearSlider_->setValue(0);
        angularSlider_->setValue(0);
    }
    updateVelLabel(0.0, 0.0);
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
