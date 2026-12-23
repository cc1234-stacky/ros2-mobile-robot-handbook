#include <QtTest>

#include <QSlider>
#include <QTimer>

#ifdef Q_OS_LINUX
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#endif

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

        // Reusable: a fresh pty open/send/close cycle still works.
        const int master2 = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        QVERIFY(master2 >= 0);
        QVERIFY(::grantpt(master2) == 0);
        QVERIFY(::unlockpt(master2) == 0);
        const QString slave2 = QString::fromLocal8Bit(::ptsname(master2));
        worker.openPort(slave2, 115200);
        QCOMPARE(openedSpy.count(), 2);
        worker.closePort();
        QCOMPARE(closedSpy.count(), 2);
        ::close(master2);
        QCoreApplication::processEvents();
    }
#endif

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
