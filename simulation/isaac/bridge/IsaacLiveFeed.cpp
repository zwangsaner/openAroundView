#include "IsaacLiveFeed.h"
#include <QCryptographicHash>
#include <QDateTime>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QtEndian>
#ifdef __linux__
#include <sys/file.h>
#endif

IsaacLiveFeed::IsaacLiveFeed(const QString &directory, const QByteArray &calibration)
    : m_directory(directory), m_rig(QCryptographicHash::hash(calibration, QCryptographicHash::Sha256).toHex()) {}

IsaacLiveFeed::Result IsaacLiveFeed::poll(Frame &frame, QString &status) {
    if (m_directory.exists("stop"))
        return Result::Closed;
    QFile file(m_directory.filePath("latest.rgb"));
    if (!file.open(QIODevice::ReadOnly)) {
        status = "等待 Isaac Sim 四路画面";
        QFile startup(m_directory.filePath("startup"));
        if (startup.open(QIODevice::ReadOnly)) {
            const QByteArray phase = startup.readAll();
            if (phase == "kit")
                status = "正在启动 Isaac Sim";
            else if (phase == "scene")
                status = "正在加载街景";
            else if (phase == "sensors")
                status = "正在预热 RTX 四路相机";
        }
        return Result::Unavailable;
    }
    // One descriptor holds the same inode across a concurrent publisher rename.
    const auto prefix = file.read(12);
    status = "鱼眼帧数据不完整";
    if (prefix.size() != 12 || !prefix.startsWith("OSVLIVE1"))
        return Result::Unavailable;
    const quint32 length = qFromLittleEndian<quint32>(prefix.constData() + 8);
    if (!length || length > 4096)
        return Result::Unavailable;
    const auto meta = QJsonDocument::fromJson(file.read(length)).object();
    const auto timeMs = qint64(meta.value("timeMs").toDouble());
    const auto age = QDateTime::currentMSecsSinceEpoch() - timeMs;
    if (age < 0 || age > 2000) {
        status = "实时信号中断";
        return Result::Unavailable;
    }
    if (meta.value("rig").toString() != m_rig) {
        status = "相机标定与环视映射不匹配";
        return Result::Unavailable;
    }
    const QString session = meta.value("session").toString();
    const qint64 seq = qint64(meta.value("seq").toDouble());
    const int w = meta.value("width").toInt(), h = meta.value("height").toInt();
    const auto refs = meta.value("ref").toArray();
    const auto stamp = refs.size() == 4 ? refs[0].toArray() : QJsonArray{};
    const bool validShape = w >= 128 && h >= 128 && w <= 4096 && h <= 4096 && !(w % 2 || h % 2);
    const bool gpu = meta.contains("gpuSlot");
    if (session.isEmpty() || seq < 1 || !validShape ||
        file.bytesAvailable() != (gpu ? 0 : qint64(w) * h * 12) || stamp.size() != 2 || stamp[0].toDouble() <= 0 ||
        stamp[1].toDouble() <= 0)
        return Result::Unavailable;
    for (const auto &ref : refs) {
        if (ref.toArray() != stamp) {
            status = "等待四路相机同步";
            return Result::Unavailable;
        }
    }
    const int epoch = meta.value("epoch").toInt(meta.contains("epoch") ? -1 : 0);
    if (epoch < 0)
        return Result::Unavailable;
    const bool newSession = session != m_session;
    if (!newSession && seq <= m_sequence)
        return Result::Unchanged;
    Frame next;
    const qint64 origin = newSession ? timeMs : m_timeOriginMs;
    const double time = meta.value("time").toDouble((timeMs - origin) / 1000.0);
    next.frameId = std::uint64_t(seq);
    next.exposureSeconds = time;
    auto &input = next.telemetry;
    const QString gear = meta.value("gear").toString();
    if (gear.size() == 1)
        input.gear = {avm::Gear(gear.at(0).toLatin1()), time};
    if (meta.value("speedKmh").isDouble())
        input.speedKmh = {float(meta.value("speedKmh").toDouble()), time};
    if (meta.value("steering").isDouble())
        input.frontWheelDeg = {float(meta.value("steering").toDouble()), time};
    if (meta.value("turn").isDouble())
        input.indicator = {avm::Indicator(meta.value("turn").toInt()), time};
    if (meta.value("avmButton").isBool())
        input.avmButton = {meta.value("avmButton").toBool(), time};
    const auto sonar = meta.value("sonar").toArray(), blind = meta.value("blind").toArray();
    for (const auto &distance : sonar)
        input.sonarM.emplace_back(float(distance.toDouble(-1)), time);
    if (blind.size() == 2)
        for (int i = 0; i < 2; ++i)
            input.blindM[i] = {float(blind[i].toDouble(-1)), time};
    Surface surface;
    if (gpu) {
#ifdef __linux__
        surface.slot = meta.value("gpuSlot").toInt(-1);
        surface.width = w;
        surface.height = h;
        surface.pitch = meta.value("pitch").toInt();
        const auto hex = meta.value("gpuHandle").toString().toLatin1();
        surface.handle = QByteArray::fromHex(hex);
        if (surface.slot < 0 || surface.slot > 2 || surface.pitch != ((w + 255) / 256) * 256 ||
            surface.handle.size() != 64 || surface.handle.toHex() != hex)
            return Result::Unavailable;
        surface.guard = std::make_shared<QFile>(m_directory.filePath(QString("slot%1.lock").arg(surface.slot)));
        if (!surface.guard->open(QIODevice::ReadOnly))
            return Result::Unavailable;
        if (flock(surface.guard->handle(), LOCK_SH | LOCK_NB))
            return Result::Unchanged;
        // The publisher can wrap the ring between open(latest) and flock.
        const auto tag = surface.guard->read(8);
        if (tag.size() != 8 || qFromLittleEndian<quint64>(tag.constData()) != quint64(seq))
            return Result::Unchanged;
#else
        return Result::Unavailable;
#endif
    } else {
        for (auto &image : next.rgb) {
            image.create(h, w, CV_8UC3);
            const qint64 bytes = qint64(w) * h * 3;
            if (file.read(reinterpret_cast<char *>(image.data), bytes) != bytes)
                return Result::Unavailable;
        }
    }
    m_surface = std::move(surface);
    m_sourceUs = qint64(meta.value("sourceUs").toDouble());
    m_epoch = unsigned(epoch);
    m_session = session;
    m_sequence = seq;
    m_timeOriginMs = origin;
    frame = std::move(next);
    return newSession ? Result::SessionStarted : Result::Fresh;
}
