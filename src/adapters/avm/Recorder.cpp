#include "Recorder.h"
#include "VideoCanvas.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <dirent.h>
#include <fcntl.h>
#include <stdexcept>
#include <utility>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <unistd.h>

namespace avm {
namespace {
constexpr uint64_t writeReserve = 4 * 1024 * 1024;

cv::Mat recorderFrame(const Frames &frames, const Vehicle &vehicle, double time) {
    cv::Mat out(720, 1280, CV_8UC3);
    for (int i = 0; i < 4; ++i) {
        cv::Rect bounds((i % 2) * 640, (i / 2) * 360, 640, 360);
        out(bounds).setTo(cv::Scalar());
        canvas::fit(frames[i], out, bounds);
        canvas::text(out, sideName(i), bounds.tl() + cv::Point(10, 25));
    }
    char clock[48];
    std::snprintf(clock, sizeof(clock), "   %.3f s", time);
    canvas::text(out, canvas::speedLabel(vehicle) + clock, {12, 708}, .75);
    return out;
}

uint64_t bytes(const std::string &path) {
    struct stat st {};
    return lstat(path.c_str(), &st) == 0 && S_ISREG(st.st_mode) ? uint64_t(st.st_size) : 0;
}
bool ownedSegment(const std::string &name) {
    const std::string prefix = "osv-dvr-";
    if (name.compare(0, prefix.size(), prefix) != 0)
        return false;
    size_t first = prefix.size();
    for (int field = 0; field < 3; ++field) {
        const size_t end = name.find_first_not_of("0123456789", first);
        if (end == first || end == std::string::npos)
            return false;
        if (field == 2)
            return name.compare(end, std::string::npos, ".avi") == 0 ||
                   name.compare(end, std::string::npos, ".partial.avi") == 0;
        if (name[end] != '-')
            return false;
        first = end + 1;
    }
    return false;
}
} // namespace

bool isFinishedRecording(const std::string &name) {
    return ownedSegment(name) && name.find(".partial.avi") == std::string::npos;
}

Recorder::Recorder(const std::string &dir, double fps, double seconds, uint64_t cap)
    : m_dir(dir), m_fps(fps), m_duration(seconds), m_capacity(cap), m_retainedBytes(cap) {
    if (!std::isfinite(fps) || fps <= 0 || !std::isfinite(seconds) || seconds <= 0 ||
        cap < 16 * 1024 * 1024 || cap > 32000000000ULL)
        throw std::invalid_argument("Invalid recording rate, segment or capacity");
    m_lock = open((dir + "/.osv-dvr.lock").c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (m_lock < 0 || flock(m_lock, LOCK_EX | LOCK_NB) < 0) {
        if (m_lock >= 0)
            close(m_lock);
        throw std::runtime_error("DVR directory unavailable or already in use: " + dir);
    }
}
Recorder::~Recorder() {
    try {
        finish();
    } catch (...) {
    }
    if (m_lock >= 0)
        close(m_lock);
}
void Recorder::makeRoom(uint64_t activeBytes, uint64_t reserve) {
    const auto availableSpace = [&] {
        struct statvfs fs {};
        if (statvfs(m_dir.c_str(), &fs) < 0)
            throw std::runtime_error("Cannot query DVR space");
        return uint64_t(fs.f_bavail) * fs.f_frsize;
    };
    auto free = availableSpace();
    const auto fits = [&] { return m_retainedBytes + activeBytes + reserve <= m_capacity && free >= reserve; };
    if (fits())
        return;

    DIR *directory = opendir(m_dir.c_str());
    if (!directory)
        throw std::runtime_error("Cannot inspect DVR storage");
    std::vector<std::pair<std::string, uint64_t>> files;
    m_retainedBytes = 0;
    while (auto *item = readdir(directory)) {
        std::string name = item->d_name;
        if (!ownedSegment(name))
            continue;
        const auto path = m_dir + "/" + name;
        if (path == m_partial)
            continue;
        const auto size = bytes(path);
        if (size)
            files.emplace_back(path, size);
        m_retainedBytes += size;
    }
    closedir(directory);
    if (fits())
        return;
    std::sort(files.begin(), files.end());
    for (const auto &file : files) {
        if (unlink(file.first.c_str()) != 0)
            throw std::runtime_error("Cannot rotate DVR recording");
        m_retainedBytes -= file.second;
        if (free < reserve)
            free = availableSpace();
        if (fits())
            return;
    }
    throw std::runtime_error("DVR storage is full");
}
void Recorder::closeSegment() {
    if (m_partial.empty())
        return;
    m_writer.release();
    const auto size = bytes(m_partial);
    if (size > m_capacity) {
        if (unlink(m_partial.c_str()) < 0)
            throw std::runtime_error("Cannot remove DVR segment exceeding capacity");
        m_partial.clear();
        throw std::runtime_error("DVR segment exceeds capacity");
    }
    makeRoom(size, 0);
    if (!size || rename(m_partial.c_str(), m_final.c_str()) < 0)
        throw std::runtime_error("Cannot finalize DVR recording");
    m_retainedBytes += size;
    m_partial.clear();
}
void Recorder::finish() {
    closeSegment();
    m_lastImage.release();
}
void Recorder::writeFrame(const cv::Mat &image) {
    // Keep a segment small enough to rotate on both FAT32 and smaller test volumes.
    auto active = bytes(m_partial);
    if (!m_partial.empty() && (!m_writer.isOpened() || (m_written - m_segmentFirst) / m_fps >= m_duration ||
        active >= std::min<uint64_t>(512ULL * 1024 * 1024, m_capacity / 2))) {
        closeSegment();
        active = 0;
    }
    // Include space for the encoder's buffered data and the AVI index.
    makeRoom(active, writeReserve);
    if (!m_writer.isOpened()) {
        const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        const auto base = m_dir + "/osv-dvr-" + std::to_string(us) + "-" + std::to_string(getpid()) + "-" +
                          std::to_string(m_count++);
        const auto partial = base + ".partial.avi";
        if (!m_writer.open(partial, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), m_fps, {1280, 720}))
            throw std::runtime_error("Cannot create DVR segment");
        m_partial = partial;
        m_final = base + ".avi";
        m_segmentFirst = m_written;
    }
    m_writer.write(image);
    ++m_written;
}
void Recorder::append(const Frames &raw, const Vehicle &v, double time) {
    if (!std::isfinite(time))
        throw std::invalid_argument("Invalid recording timestamp");
    if (m_lastImage.empty() || time < m_previousTime || time - m_previousTime > 1) {
        finish();
        m_since = time;
        m_written = 0;
    }
    // Keep real playback duration when a live camera delivers irregular samples.
    const auto index = std::llround((time - m_since) * m_fps);
    while (m_written < index)
        writeFrame(m_lastImage);
    m_previousTime = time;
    m_lastImage = recorderFrame(raw, v, time);
    if (m_written <= index)
        writeFrame(m_lastImage);
}
} // namespace avm
