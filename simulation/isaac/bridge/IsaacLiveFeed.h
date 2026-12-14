#pragma once

#include "avm/Types.h"
#include <QDir>
#include <QFile>
#include <memory>

class IsaacLiveFeed {
  public:
    IsaacLiveFeed(const QString &directory, const QByteArray &calibration);
    enum class Result { SessionStarted, Fresh, Unchanged, Unavailable, Closed };
    struct Frame {
        avm::Frames rgb;
        avm::VehicleSignals telemetry;
        std::uint64_t frameId = 0;
        double exposureSeconds = 0;
    };
    struct Surface {
        int slot = -1, pitch = 0, width = 0, height = 0;
        QByteArray handle;
        std::shared_ptr<QFile> guard;
    };
    const Surface &surface() const { return m_surface; }
    qint64 sourceUs() const { return m_sourceUs; }
    unsigned epoch() const { return m_epoch; }
    Result poll(Frame &frame, QString &status);

  private:
    QDir m_directory;
    QString m_rig, m_session;
    qint64 m_sequence = 0;
    qint64 m_timeOriginMs = 0, m_sourceUs = 0;
    unsigned m_epoch = 0;
    Surface m_surface;
};
