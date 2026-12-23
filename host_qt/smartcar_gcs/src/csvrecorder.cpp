#include "csvrecorder.h"

#include <QDateTime>

CsvRecorder::CsvRecorder(QObject *parent)
    : QObject(parent)
{
    replayTimer_.setInterval(10);
    connect(&replayTimer_, &QTimer::timeout, this, [this] {
        const qint64 elapsed = QDateTime::currentMSecsSinceEpoch() - replayStartMs_;
        while (replayIndex_ < replayRows_.size()
               && replayRows_[replayIndex_].tMs <= elapsed) {
            emit replayFrame(replayRows_[replayIndex_].frame);
            ++replayIndex_;
        }
        if (replayIndex_ >= replayRows_.size()) {
            stopReplay();
            emit replayFinished();
        }
    });
}

CsvRecorder::~CsvRecorder()
{
    stopRecording();
}

bool CsvRecorder::startRecording(const QString &path)
{
    stopRecording();
    file_.setFileName(path);
    if (!file_.open(QIODevice::WriteOnly | QIODevice::Text)) {
        emit error(tr("Cannot open %1 for writing").arg(path));
        return false;
    }
    stream_.setDevice(&file_);
    stream_ << "t_ms,distance_m,ir_mask\n";
    recordStartMs_ = QDateTime::currentMSecsSinceEpoch();
    return true;
}

void CsvRecorder::stopRecording()
{
    if (file_.isOpen()) {
        stream_.flush();
        file_.close();
    }
}

void CsvRecorder::record(const SensTelemetry &frame)
{
    if (!file_.isOpen())
        return;
    stream_ << (QDateTime::currentMSecsSinceEpoch() - recordStartMs_) << ','
            << QString::number(frame.distanceM, 'f', 3) << ',' << frame.irMask << '\n';
}

bool CsvRecorder::startReplay(const QString &path)
{
    stopReplay();
    QFile in(path);
    if (!in.open(QIODevice::ReadOnly | QIODevice::Text)) {
        emit error(tr("Cannot open %1 for replay").arg(path));
        return false;
    }
    replayRows_.clear();
    QTextStream ts(&in);
    const QString header = ts.readLine();
    if (!header.startsWith("t_ms")) {
        emit error(tr("%1 is not a smartcar_gcs telemetry CSV").arg(path));
        return false;
    }
    while (!ts.atEnd()) {
        const QStringList cols = ts.readLine().split(',');
        if (cols.size() != 3)
            continue;
        bool okT = false, okDist = false, okMask = false;
        ReplayRow row;
        row.tMs = cols[0].trimmed().toLongLong(&okT);
        row.frame.distanceM = cols[1].trimmed().toDouble(&okDist);
        row.frame.irMask = cols[2].trimmed().toInt(&okMask);
        if (!okT || !okDist || !okMask)
            continue;
        replayRows_.push_back(row);
    }
    if (replayRows_.isEmpty()) {
        emit error(tr("%1 contains no telemetry rows").arg(path));
        return false;
    }
    replayIndex_ = 0;
    replayStartMs_ = QDateTime::currentMSecsSinceEpoch();
    replayTimer_.start();
    return true;
}

void CsvRecorder::stopReplay()
{
    replayTimer_.stop();
}
