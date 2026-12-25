#pragma once

#include <QMainWindow>
#include <QThread>

#include "protocol.h"

class QComboBox;
class QLabel;
class QPushButton;
class QSlider;
class QTimer;
class CsvRecorder;
class GlViewport;
class SceneMapView;
class SerialWorker;
class TelemetryPlot;
class VisionPanel;

// QMainWindow shell: connection toolbar on top, QGraphicsView scene in the
// centre, QPainter telemetry plot in a dock, status bar with frame rate and
// rejected-frame count. All serial I/O happens in SerialWorker's thread;
// this window only renders incoming telemetry frames.
class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

    // Resolves the port to open: prefers currentData() when an enumerated
    // dropdown item is selected, falling back to trimmed currentText() for
    // custom device paths (e.g. socat /tmp/vcar1).
    QString selectedPortName() const;

public slots:
    void stopCar();

private slots:
    void refreshPorts();
    void toggleConnection();
    void onTelemetry(const SensTelemetry &frame);
    void onFrameRejected();
    void sendVelFromSliders();
    void toggleRecording(bool on);
    void startReplay();
    void refreshStatusBar();

private:
    void setConnectedUi(bool connected);
    void updateVelLabel(double lin, double ang);

    QThread workerThread_;
    SerialWorker *worker_ = nullptr;
    CsvRecorder *recorder_ = nullptr;

    QComboBox *portBox_ = nullptr;
    QComboBox *baudBox_ = nullptr;
    QPushButton *refreshButton_ = nullptr;
    QPushButton *connectButton_ = nullptr;
    QPushButton *recordButton_ = nullptr;
    QPushButton *stopButton_ = nullptr;
    QSlider *linearSlider_ = nullptr;
    QSlider *angularSlider_ = nullptr;
    QLabel *velLabel_ = nullptr;
    QLabel *statusLabel_ = nullptr;
    SceneMapView *sceneView_ = nullptr;
    GlViewport *glViewport_ = nullptr;
    VisionPanel *visionPanel_ = nullptr;
    TelemetryPlot *plot_ = nullptr;
    QTimer *statusTimer_ = nullptr;
    // 20 Hz $VEL resend while connected: the firmware brakes after
    // 500 ms without a valid $VEL frame (watchdog), so a single frame on
    // slider release would stop the car half a second later.
    QTimer *velTimer_ = nullptr;

    bool connected_ = false;
    SensTelemetry latest_;
    bool hasLatest_ = false;
    int framesThisSecond_ = 0;
    int frameRate_ = 0;
    int rejectedCount_ = 0;
};
