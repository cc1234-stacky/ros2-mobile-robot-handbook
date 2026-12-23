#pragma once

#include <QFile>
#include <QObject>
#include <QString>
#include <QTextStream>
#include <QTimer>
#include <QVector>

#include "protocol.h"

// Records telemetry to CSV (t_ms,distance_m,ir_mask) and replays a CSV
// back through the same signal the serial worker uses, so the whole UI
// can be demoed and tested with no hardware attached.
class CsvRecorder : public QObject {
    Q_OBJECT
public:
    explicit CsvRecorder(QObject *parent = nullptr);
    ~CsvRecorder() override;

    bool startRecording(const QString &path);
    void stopRecording();
    bool isRecording() const { return file_.isOpen(); }
    void record(const SensTelemetry &frame);

    bool startReplay(const QString &path);
    void stopReplay();
    bool isReplaying() const { return replayTimer_.isActive(); }

signals:
    void replayFrame(const SensTelemetry &frame);
    void replayFinished();
    void error(const QString &message);

private:
    QFile file_;
    QTextStream stream_;
    qint64 recordStartMs_ = 0;

    struct ReplayRow {
        qint64 tMs;
        SensTelemetry frame;
    };
    QVector<ReplayRow> replayRows_;
    int replayIndex_ = 0;
    qint64 replayStartMs_ = 0;
    QTimer replayTimer_;
};
