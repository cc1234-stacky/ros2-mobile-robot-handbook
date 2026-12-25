#include <QtTest>

#include <QComboBox>
#include <QGraphicsItem>
#include <QGraphicsRectItem>
#include <QGraphicsScene>
#include <QGraphicsSimpleTextItem>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QTabWidget>
#include <QTimer>

#ifdef Q_OS_LINUX
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#endif

#include "glviewport.h"
#include "mainwindow.h"
#include "protocol.h"
#include "scenemapview.h"
#include "serialworker.h"

// Host-level regression tests (run offscreen, no car attached):
//  - SerialWorker open-failure / close paths must be safe and repeatable
//    (the ResourceError path used to delete the QSerialPort inside its
//    own errorOccurred signal; cleanup is now queued + deleteLater()).
//  - MainWindow must carry the 20 Hz $VEL resend timer the firmware's
//    500 ms watchdog requires, and it must be stopped while disconnected
//    so nothing is transmitted without a link.
class TestHost : public QObject {
    Q_OBJECT

private slots:
    void serialWorkerOpenFailureIsSafeAndRepeatable()
    {
        SerialWorker worker;
        QSignalSpy errorSpy(&worker, &SerialWorker::portError);
        QSignalSpy openedSpy(&worker, &SerialWorker::portOpened);

        worker.openPort(QStringLiteral("/dev/smartcar-no-such-port"), 115200);
        QCOMPARE(errorSpy.count(), 1);
        QCOMPARE(openedSpy.count(), 0);

        // Flush deleteLater()/queued closes, then exercise the no-port
        // paths: none of these may crash or emit portOpened.
        QCoreApplication::processEvents();
        worker.closePort();
        worker.sendVel(0.5, 0.0);
        QCoreApplication::processEvents();

        // A second failed open behaves the same (no stale port state).
        worker.openPort(QStringLiteral("/dev/smartcar-no-such-port"), 115200);
        QCOMPARE(errorSpy.count(), 2);
        QCOMPARE(openedSpy.count(), 0);
        QCoreApplication::processEvents();
    }

    void serialWorkerCloseWithoutOpenIsNoop()
    {
        SerialWorker worker;
        QSignalSpy closedSpy(&worker, &SerialWorker::portClosed);
        worker.closePort();
        worker.closePort();
        QCOMPARE(closedSpy.count(), 0);
    }

#ifdef Q_OS_LINUX
    void serialWorkerPtyOpenSendVelAndPeerClose()
    {
        // Real open/send/close over a pty pair (review P2-1/P2-7).
        // Closing the master end makes the slave report an error; the
        // worker must surface portError and close via its queued path
        // *before* any manual closePort() call, without crashing (no
        // delete-in-signal), and must stay reusable afterwards.
        const int master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        QVERIFY(master >= 0);
        QVERIFY(::grantpt(master) == 0);
        QVERIFY(::unlockpt(master) == 0);
        const QString slave = QString::fromLocal8Bit(::ptsname(master));
        QVERIFY(!slave.isEmpty());

        SerialWorker worker;
        QSignalSpy openedSpy(&worker, &SerialWorker::portOpened);
        QSignalSpy closedSpy(&worker, &SerialWorker::portClosed);
        QSignalSpy errorSpy(&worker, &SerialWorker::portError);
        worker.openPort(slave, 115200);
        QCOMPARE(openedSpy.count(), 1);

        worker.sendVel(0.5, 0.0);
        // Non-blocking read with a bounded wait: a missing frame must
        // fail the test, not hang CI on a blocking fd.
        QByteArray received;
        for (int i = 0; i < 50 && !received.contains("$VEL"); ++i) {
            QCoreApplication::processEvents();
            pollfd pfd{master, POLLIN, 0};
            if (::poll(&pfd, 1, 20) > 0 && (pfd.revents & POLLIN)) {
                char buf[64] = {};
                const ssize_t n = ::read(master, buf, sizeof(buf));
                if (n > 0)
                    received.append(buf, int(n));
            }
        }
        QVERIFY(received.contains("$VEL"));

        // Peer disappears: errorOccurred -> queued close. Assert both
        // signals arrive on their own, before any manual closePort().
        ::close(master);
        QTRY_VERIFY_WITH_TIMEOUT(errorSpy.count() >= 1, 3000);
        QTRY_VERIFY_WITH_TIMEOUT(closedSpy.count() >= 1, 3000);
        QCoreApplication::processEvents();

        // Reusable: a fresh pty open/send/close cycle still works, including
        // flushAndClosePort() delivering a stop frame before closing.
        const int master2 = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        QVERIFY(master2 >= 0);
        QVERIFY(::grantpt(master2) == 0);
        QVERIFY(::unlockpt(master2) == 0);
        const QString slave2 = QString::fromLocal8Bit(::ptsname(master2));
        worker.openPort(slave2, 115200);
        QCOMPARE(openedSpy.count(), 2);
        worker.sendVel(0.0, 0.0);
        worker.flushAndClosePort(200);
        QCOMPARE(closedSpy.count(), 2);

        QByteArray stopBytes;
        for (int i = 0; i < 30 && !stopBytes.contains("$VEL,0.000,0.000,"); ++i) {
            pollfd pfd{master2, POLLIN, 0};
            if (::poll(&pfd, 1, 10) > 0 && (pfd.revents & POLLIN)) {
                char buf[64] = {};
                const ssize_t n = ::read(master2, buf, sizeof(buf));
                if (n > 0)
                    stopBytes.append(buf, int(n));
            }
        }
        QVERIFY(stopBytes.contains("$VEL,0.000,0.000,"));
        ::close(master2);
        QCoreApplication::processEvents();
    }

    void serialWorkerPtyReceivesSensAndRejectsCorrupt()
    {
        // P2: exercise live readyRead -> FrameSplitter -> parseSensFrame
        // over a real pty pair (split frame, corrupt checksum, invalid range).
        qRegisterMetaType<SensTelemetry>("SensTelemetry");
        const int master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        QVERIFY(master >= 0);
        QVERIFY(::grantpt(master) == 0);
        QVERIFY(::unlockpt(master) == 0);
        const QString slave = QString::fromLocal8Bit(::ptsname(master));
        QVERIFY(!slave.isEmpty());

        SerialWorker worker;
        QSignalSpy openedSpy(&worker, &SerialWorker::portOpened);
        QSignalSpy rxSpy(&worker, &SerialWorker::telemetryReceived);
        QSignalSpy rejSpy(&worker, &SerialWorker::frameRejected);
        worker.openPort(slave, 115200);
        QCOMPARE(openedSpy.count(), 1);

        const QByteArray f1 = protocol::makeSensFrame(36.4, QStringLiteral("0110"));
        const QByteArray bad = "$SENS,36.4,0110,FF\n";
        const QByteArray f2 = protocol::makeSensFrame(-1.0, QStringLiteral("1001"));

        // Send f1 split across two writes to exercise incremental framing.
        QVERIFY(::write(master, f1.constData(), 7) == 7);
        QCoreApplication::processEvents();
        const QByteArray rest = f1.mid(7) + bad + f2;
        QVERIFY(::write(master, rest.constData(), size_t(rest.size())) == rest.size());

        QTRY_COMPARE_WITH_TIMEOUT(rxSpy.count(), 2, 3000);
        QTRY_COMPARE_WITH_TIMEOUT(rejSpy.count(), 1, 3000);

        const auto t1 = rxSpy.at(0).at(0).value<SensTelemetry>();
        QVERIFY(qAbs(t1.distanceM - 0.364) < 1e-6);
        QCOMPARE(t1.irMask, 0b0110);

        const auto t2 = rxSpy.at(1).at(0).value<SensTelemetry>();
        QVERIFY(!t2.rangeValid());
        QCOMPARE(t2.irMask, 0b1001);

        worker.closePort();
        ::close(master);
        QCoreApplication::processEvents();
    }

    void mainWindowPtyStopCarSendsOnlyZeroFrame()
    {
        // P1-1 + P1-2 end-to-end on pty: connect via editable portBox custom
        // path, set non-zero linear & angular sliders, invoke stopCar(),
        // verify NO intermediate (0.000, non-zero-ang) frame is sent, and
        // disconnect flushes the stop frame cleanly.
        const int master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        QVERIFY(master >= 0);
        QVERIFY(::grantpt(master) == 0);
        QVERIFY(::unlockpt(master) == 0);
        const QString slave = QString::fromLocal8Bit(::ptsname(master));
        QVERIFY(!slave.isEmpty());

        MainWindow window;
        auto *portBox = window.findChild<QComboBox *>(QStringLiteral("portBox"));
        QVERIFY(portBox != nullptr);
        QVERIFY(portBox->isEditable());
        portBox->setEditText(slave);
        QCOMPARE(window.selectedPortName(), slave);

        auto *connectBtn = window.findChild<QPushButton *>(QStringLiteral("connectButton"));
        QVERIFY(connectBtn != nullptr);
        connectBtn->click();

        auto *linSlider = window.findChild<QSlider *>(QStringLiteral("linearSlider"));
        auto *angSlider = window.findChild<QSlider *>(QStringLiteral("angularSlider"));
        QVERIFY(linSlider != nullptr && angSlider != nullptr);
        QTRY_VERIFY_WITH_TIMEOUT(linSlider->isEnabled(), 3000);

        // Set non-zero drive state, drain any initial keepalive bytes, then STOP.
        {
            const QSignalBlocker b1(linSlider);
            const QSignalBlocker b2(angSlider);
            linSlider->setValue(50);
            angSlider->setValue(180);
        }
        // Drain pending bytes before stopCar()
        for (int i = 0; i < 5; ++i) {
            QCoreApplication::processEvents();
            char drain[256];
            while (::read(master, drain, sizeof(drain)) > 0) {}
        }

        window.stopCar();
        // Disconnect right after stopCar() to test flush-before-close too.
        connectBtn->click();
        QTRY_VERIFY_WITH_TIMEOUT(!linSlider->isEnabled(), 3000);

        QByteArray wire;
        for (int i = 0; i < 40; ++i) {
            pollfd pfd{master, POLLIN, 0};
            if (::poll(&pfd, 1, 10) > 0 && (pfd.revents & POLLIN)) {
                char buf[256] = {};
                const ssize_t n = ::read(master, buf, sizeof(buf));
                if (n > 0)
                    wire.append(buf, int(n));
            }
        }
        QVERIFY(wire.contains("$VEL,0.000,0.000,"));
        // Must NEVER have emitted an intermediate zero-linear, non-zero-angular frame.
        QVERIFY(!wire.contains("$VEL,0.000,1.800,"));
        ::close(master);
    }
#endif

    void portBoxEditableAndCustomPathFallback()
    {
        MainWindow window;
        auto *portBox = window.findChild<QComboBox *>(QStringLiteral("portBox"));
        QVERIFY(portBox != nullptr);
        QVERIFY(portBox->isEditable());

        // Enumerated item selected: prefers currentData() over display label.
        portBox->clear();
        portBox->addItem(QStringLiteral("ttyUSB0 (USB Serial)"), QStringLiteral("ttyUSB0"));
        portBox->setCurrentIndex(0);
        QCOMPARE(window.selectedPortName(), QStringLiteral("ttyUSB0"));

        // Custom path typed while enumerated item exists: falls back to currentText().
        portBox->setEditText(QStringLiteral(" /tmp/vcar1 "));
        QCOMPARE(window.selectedPortName(), QStringLiteral("/tmp/vcar1"));

        // Custom path typed when no ports exist.
        portBox->clear();
        portBox->setEditText(QStringLiteral("/tmp/vcar1"));
        QCOMPARE(window.selectedPortName(), QStringLiteral("/tmp/vcar1"));

        // Empty text returns empty string.
        portBox->setEditText(QStringLiteral("   "));
        QVERIFY(window.selectedPortName().isEmpty());
    }

    void stopCarUsesSignalBlockerWithoutIntermediateSteering()
    {
        MainWindow window;
        auto *linSlider = window.findChild<QSlider *>(QStringLiteral("linearSlider"));
        auto *angSlider = window.findChild<QSlider *>(QStringLiteral("angularSlider"));
        QVERIFY(linSlider != nullptr && angSlider != nullptr);

        linSlider->setValue(60);
        angSlider->setValue(200);

        QSignalSpy linSpy(linSlider, &QSlider::valueChanged);
        QSignalSpy angSpy(angSlider, &QSlider::valueChanged);
        window.stopCar();

        QCOMPARE(linSlider->value(), 0);
        QCOMPARE(angSlider->value(), 0);
        // QSignalBlocker suppresses valueChanged so linear=0 never fires
        // sendVelFromSliders() while angular is still non-zero.
        QCOMPARE(linSpy.count(), 0);
        QCOMPARE(angSpy.count(), 0);
    }

    void sceneMapViewLabelsWithinBoundsAndNoOverlap()
    {
        SceneMapView view;
        QGraphicsScene *scene = view.scene();
        QVERIFY(scene != nullptr);
        const QRectF bounds = scene->sceneRect();

        QGraphicsSimpleTextItem *distLabel = nullptr;
        QGraphicsSimpleTextItem *irLabel = nullptr;
        QGraphicsRectItem *obstacleBar = nullptr;
        for (QGraphicsItem *item : scene->items()) {
            if (auto *txt = dynamic_cast<QGraphicsSimpleTextItem *>(item)) {
                if (txt->text() == QStringLiteral("no data"))
                    distLabel = txt;
                else if (txt->text() == QStringLiteral("IR line sensors"))
                    irLabel = txt;
            } else if (auto *rect = dynamic_cast<QGraphicsRectItem *>(item)) {
                if (!rect->isVisible())
                    obstacleBar = rect;
            }
        }
        QVERIFY(distLabel != nullptr);
        QVERIFY(irLabel != nullptr);
        QVERIFY(obstacleBar != nullptr);
        QVERIFY(bounds.contains(irLabel->sceneBoundingRect()));

        for (double dist : {2.0, 1.5, 0.40, 0.18, 0.0, -1.0}) {
            view.setTelemetry(dist, 0b0110);
            const QRectF distRect = distLabel->sceneBoundingRect();
            QVERIFY2(bounds.contains(distRect),
                     qPrintable(QStringLiteral("distanceLabel out of bounds at %1 m").arg(dist)));
            QVERIFY(bounds.contains(irLabel->sceneBoundingRect()));
            if (obstacleBar->isVisible()) {
                const QRectF barRect = obstacleBar->sceneBoundingRect();
                QVERIFY(bounds.contains(barRect));
                QVERIFY2(!distRect.intersects(barRect),
                         qPrintable(QStringLiteral("distanceLabel overlaps obstacleBar at %1 m").arg(dist)));
            }
        }
    }

    void velResendTimerExistsAndIsStoppedWhileDisconnected()
    {
        MainWindow window;
        QTimer *velTimer = nullptr;
        for (QTimer *timer : window.findChildren<QTimer *>()) {
            if (timer->interval() == 50)  // 20 Hz, inside the 500 ms watchdog
                velTimer = timer;
        }
        QVERIFY(velTimer != nullptr);
        QVERIFY(!velTimer->isActive());

        // Drive sliders start disabled and zeroed: no stale command to resend.
        auto *linSlider = window.findChild<QSlider *>(QStringLiteral("linearSlider"));
        auto *angSlider = window.findChild<QSlider *>(QStringLiteral("angularSlider"));
        QVERIFY(linSlider != nullptr && angSlider != nullptr);
        for (QSlider *slider : {linSlider, angSlider}) {
            QVERIFY(!slider->isEnabled());
            QCOMPARE(slider->value(), 0);
        }
    }

    void glViewportTracksTelemetryWithoutCrash()
    {
        MainWindow window;
        auto *tabs = window.findChild<QTabWidget *>(QStringLiteral("viewTabs"));
        auto *gl = window.findChild<GlViewport *>(QStringLiteral("glViewport"));
        QVERIFY(tabs != nullptr);
        QVERIFY(gl != nullptr);

        // Select the 3D OpenGL tab and show() the window so Qt creates the
        // backing surface and triggers initializeGL() / resizeGL() / paintGL().
        tabs->setCurrentWidget(gl);
        window.show();
        (void)QTest::qWaitForWindowExposed(&window, 2000);
        QCoreApplication::processEvents();

        const bool hasValidGl = (gl->context() != nullptr && gl->context()->isValid());

        gl->setTelemetry(0.32, 0b1001);
        if (hasValidGl)
            gl->repaint();
        QCoreApplication::processEvents();
        QVERIFY(qAbs(gl->lastDistanceM() - 0.32) < 1e-6);
        QCOMPARE(gl->lastIrMask(), 0b1001);

        gl->setTelemetry(0.12, 0b0110);
        if (hasValidGl)
            gl->repaint();
        QCoreApplication::processEvents();

        gl->setTelemetry(-1.0, 0b0000);
        if (hasValidGl)
            gl->repaint();
        QCoreApplication::processEvents();
        QVERIFY(gl->lastDistanceM() < 0.0);

        if (!hasValidGl) {
            window.close();
            QCoreApplication::processEvents();
            QSKIP("No valid OpenGL 3.3 Core context on current QPA platform (e.g. offscreen); skipping GL readiness assertion");
        }
        QVERIFY(gl->isGlReady());
        window.close();
        QCoreApplication::processEvents();
    }
};

QTEST_MAIN(TestHost)
#include "tst_host.moc"
