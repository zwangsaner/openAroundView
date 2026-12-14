#include "IsaacLiveFeed.h"

#include <QCryptographicHash>
#include <QDateTime>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTemporaryDir>
#include <QtEndian>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool condition, const char *message) {
    if (!condition)
        throw std::runtime_error(message);
}

void writeBundle(const QString &path, const QString &rig, const QString &session, int seq,
                 qint64 timeMs, double time, double speed = 4.0) {
    const QJsonArray stamp{seq, 30};
    QJsonObject metadata{{"session", session}, {"seq", seq}, {"rig", rig}, {"width", 640}, {"height", 480},
                         {"timeMs", double(timeMs)}, {"ref", QJsonArray{stamp, stamp, stamp, stamp}},
                         {"gear", "R"}, {"speedKmh", speed}, {"steering", 12}, {"turn", 1},
                         {"epoch", seq / 20}, {"sonar", QJsonArray{.8, 1.2}}};
    if (time >= 0)
        metadata["time"] = time;
    const QByteArray header = QJsonDocument(metadata).toJson(QJsonDocument::Compact);
    const quint32 size = qToLittleEndian(quint32(header.size()));
    static const QByteArray pixels(640 * 480 * 12, '\x40');
    QFile file(path);
    check(file.open(QIODevice::WriteOnly), "create live bundle");
    check(file.write("OSVLIVE1", 8) == 8 && file.write(reinterpret_cast<const char *>(&size), 4) == 4 &&
              file.write(header) == header.size() && file.write(pixels) == pixels.size(),
          "write full live bundle");
}
} // namespace

int main() {
    try {
        using Result = IsaacLiveFeed::Result;
        QTemporaryDir directory;
        check(directory.isValid(), "create live fixture directory");
        const QByteArray bytes("vehicle calibration");
        const QString rig = QCryptographicHash::hash(bytes, QCryptographicHash::Sha256).toHex();
        const auto bundle = directory.filePath("latest.rgb");
        IsaacLiveFeed feed(directory.path(), bytes);
        IsaacLiveFeed::Frame frame;
        QString status;
        check(feed.poll(frame, status) == Result::Unavailable, "cannot start before first bundle");

        const auto now = QDateTime::currentMSecsSinceEpoch();
        writeBundle(bundle, rig, "tokyo", 18, now, 4.25);
        check(feed.poll(frame, status) == Result::SessionStarted && frame.exposureSeconds == 4.25 && frame.telemetry.gear.value == avm::Gear::Reverse &&
                  frame.frameId == 18 && frame.rgb[0].type() == CV_8UC3,
              "a late subscriber uses the recorded session time");
        check(frame.telemetry.sonarM.size() == 2 &&
                  frame.telemetry.sonarM[0].seconds == frame.exposureSeconds,
              "the bridge delivers timestamped ranges");
        check(feed.poll(frame, status) == Result::Unchanged, "polling twice does not repeat the exposure");
        writeBundle(bundle, rig, "tokyo", 19, now - 3000, 4.5);
        check(feed.poll(frame, status) == Result::Unavailable, "expired data clears the input");
        writeBundle(bundle, rig, "tokyo", 20, now, 7.25);
        check(feed.poll(frame, status) == Result::Fresh && frame.exposureSeconds == 7.25,
              "recovering the same session preserves telemetry time and identity");
        check(feed.epoch() == 1, "a new route epoch is forwarded within the current session");

        writeBundle(bundle, rig, "another-run", 1, now - 120, -1);
        check(feed.poll(frame, status) == Result::SessionStarted && frame.exposureSeconds == 0,
              "session restart re-anchors old packets with no elapsed time field");
        writeBundle(bundle, rig, "another-run", 2, now, -1, -5);
        check(feed.poll(frame, status) == Result::Fresh && std::abs(frame.exposureSeconds - .12) < 1e-6 && !frame.telemetry.at(frame.exposureSeconds, .5).valid,
              "legacy time advances while invalid vehicle data cannot request reverse");

        QFile stop(directory.filePath("stop"));
        check(stop.open(QIODevice::WriteOnly) && feed.poll(frame, status) == Result::Closed,
              "stream closure wins over any cached packet");
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
