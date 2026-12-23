#include <QtTest>

#include <QSlider>
#include <QTimer>

#include "mainwindow.h"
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

        // Sliders start disabled and zeroed: no stale command to resend.
        const auto sliders = window.findChildren<QSlider *>();
        QCOMPARE(sliders.size(), 2);
        for (QSlider *slider : sliders) {
            QVERIFY(!slider->isEnabled());
            QCOMPARE(slider->value(), 0);
        }
    }
};

QTEST_MAIN(TestHost)
#include "tst_host.moc"
