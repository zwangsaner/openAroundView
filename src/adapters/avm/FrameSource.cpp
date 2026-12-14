#include "FrameSource.h"
#include <cstring>
#include "Nv12Capture.h"
#include "V4l2Device.h"

#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>

namespace avm {
namespace {
// Replay files are immutable while in use. Mapping avoids a 12 MB file-to-heap
// copy per four-camera exposure, and a frame can outlive rewind or its reader.
std::shared_ptr<void> mapRecording(const std::string &path, size_t bytes, std::uint64_t &count) {
    int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        throw std::runtime_error("Cannot open raw NV12 file: " + path);
    struct stat info{};
    if (fstat(fd, &info) || !S_ISREG(info.st_mode) || info.st_size <= 0 ||
        std::uint64_t(info.st_size) > SIZE_MAX || info.st_size % bytes) {
        close(fd);
        throw std::runtime_error("Expected complete frames in an NV12 file: " + path);
    }
    const auto length = size_t(info.st_size);
    void *data = mmap(nullptr, length, PROT_READ, MAP_PRIVATE, fd, 0);
    close(fd);
    if (data == MAP_FAILED)
        throw std::runtime_error("Cannot map NV12 file: " + path);
    count = length / bytes;
    return std::shared_ptr<void>(data, [length](void *p) { munmap(p, length); });
}

bool isDevicePath(const std::string &path) { return path.compare(0, 5, "/dev/") == 0; }
bool isStillImagePath(const std::string &path) {
    auto pos = path.find_last_of('.');
    if (pos == std::string::npos || path.find('%') != std::string::npos)
        return false;
    std::string ext = path.substr(pos);
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    return ext == ".png" || ext == ".jpg" || ext == ".jpeg" || ext == ".bmp" || ext == ".tif" ||
           ext == ".tiff";
}
} // namespace
bool FrameSource::usesDevices(const std::vector<std::string> &paths) {
    if (paths.empty())
        return false;
    if (paths.size() != 4)
        throw std::invalid_argument("Four camera inputs required in front, right, rear, left order");
    const bool devices = isDevicePath(paths.front());
    for (const auto &path : paths)
        if (isDevicePath(path) != devices)
            throw std::runtime_error("Use four cameras, four videos, or four still images");
    return devices;
}
std::vector<std::string> FrameSource::replayPaths(const std::string &directory, CameraFormat format) {
    std::vector<std::string> paths;
    for (auto camera : {"front", "right", "back", "left"})
        paths.push_back(directory + "/" + camera + (format == CameraFormat::Nv12 ? ".nv12" : ".avi"));
    return paths;
}

FrameSource::~FrameSource() = default;

FrameSource::FrameSource(const Rig &rig, const std::vector<std::string> &paths, const std::string &standard,
                         double fps, CameraFormat format, const CaptureAllocator &allocate)
    : m_format(format), m_overrideRate(fps > 0) {
    if (paths.empty())
        throw std::invalid_argument("Four camera inputs required");
    m_live = usesDevices(paths);
    if (format == CameraFormat::Nv12) {
        if (!fps)
            fps = 30;
        if (!std::isfinite(fps) || fps < 1 || fps > 240)
            throw std::invalid_argument("NV12 frame rate must be between 1 and 240");
        m_rate = fps;
        for (int i = 0; i < 4; ++i) {
            const auto size = m_sizes[i] = rig[i].size;
            if (size.width < 2 || size.width > 8192 || size.height < 2 || size.height > 8192 ||
                size.width % 2 || size.height % 2)
                throw std::invalid_argument("NV12 needs even calibrated dimensions");
            if (m_live) {
                m_devices[i].reset(new Nv12Capture(paths[i], standard, size, fps, allocate));
                const auto actual = m_devices[i]->fps();
                if (actual < 1 || actual > 240 || (i && std::abs(actual - m_rate) > .1))
                    throw std::runtime_error("Invalid or mismatched NV12 camera rates");
                m_rate = actual;
            } else {
                std::uint64_t count;
                m_raw[i] = mapRecording(paths[i], size_t(size.area()) * 3 / 2, count);
                if (i && count != m_count)
                    throw std::runtime_error("NV12 recordings have unequal frame counts");
                m_count = count;
            }
        }
        return;
    }
    const bool mjpegPackets = format == CameraFormat::Mjpeg;
    m_still = !m_live && isStillImagePath(paths[0]);
    if (mjpegPackets && m_still)
        throw std::invalid_argument("MJPEG passthrough needs video or V4L2 input");
    const int mjpeg = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
    for (int i = 0; i < 4; ++i) {
        if (!m_live && isStillImagePath(paths[i]) != m_still)
            throw std::runtime_error("Use four cameras, four videos, or four still images");
        if (m_still) {
            m_images[i] = cv::imread(paths[i]);
            if (m_images[i].empty())
                throw std::runtime_error("Cannot read image: " + paths[i]);
            continue;
        }
#ifdef __linux__
        if (m_live && standard != "auto") {
            int fd = open(paths[i].c_str(), O_RDWR | O_CLOEXEC);
            if (fd < 0)
                throw std::runtime_error("Cannot open " + paths[i]);
            try {
                v4l2::setStandard(fd, standard);
            } catch (...) {
                close(fd);
                throw;
            }
            close(fd);
        }
#endif
        if (!m_cap[i].open(paths[i], m_live ? cv::CAP_V4L2 : cv::CAP_ANY))
            throw std::runtime_error("Cannot open input: " + paths[i]);
        if (m_live) {
            // Select the compressed format first. Its available modes and
            // link bandwidth differ from those of a driver's raw default.
            if (mjpegPackets && m_cap[i].get(cv::CAP_PROP_FOURCC) != mjpeg)
                m_cap[i].set(cv::CAP_PROP_FOURCC, mjpeg);
            m_cap[i].set(cv::CAP_PROP_BUFFERSIZE, 1);
            m_cap[i].set(cv::CAP_PROP_FRAME_WIDTH, rig[i].size.width);
            m_cap[i].set(cv::CAP_PROP_FRAME_HEIGHT, rig[i].size.height);
            if (fps > 0)
                m_cap[i].set(cv::CAP_PROP_FPS, fps);
        }
        if (mjpegPackets) {
            if (m_live) {
                if (!m_cap[i].set(cv::CAP_PROP_CONVERT_RGB, 0) ||
                    m_cap[i].get(cv::CAP_PROP_FRAME_WIDTH) != rig[i].size.width ||
                    m_cap[i].get(cv::CAP_PROP_FRAME_HEIGHT) != rig[i].size.height)
                    throw std::runtime_error("V4L2 MJPEG mode differs from calibration: " + paths[i]);
            } else if (!m_cap[i].set(cv::CAP_PROP_FORMAT, -1))
                throw std::runtime_error("Input does not support original MJPEG packets");
            if (m_cap[i].get(cv::CAP_PROP_FOURCC) != mjpeg)
                throw std::runtime_error("MJPEG is unavailable on " + paths[i]);
        }
        const double actual = m_cap[i].get(cv::CAP_PROP_FPS);
        const bool useActual = m_live && mjpegPackets && std::isfinite(actual) && actual > 0;
        if (useActual && fps > 0 && std::abs(actual - fps) > .1)
            std::cerr << paths[i] << " negotiated " << actual << " FPS, requested " << fps << '\n';
        if (i == 0)
            m_rate = fps > 0 && !useActual ? fps : actual;
        if (i && (fps == 0 || useActual) && std::abs(actual - m_rate) > .1)
            throw std::runtime_error("Camera frame rates differ");
    }
    if (fps > 0 && m_still)
        m_rate = fps;
    if (!std::isfinite(m_rate) || m_rate < 1 || m_rate > 240)
        throw std::runtime_error("Camera FPS unavailable; specify --fps");
}
void FrameSource::rewind() {
    if (m_format != CameraFormat::Nv12 || m_live) {
        for (auto &camera : m_cap)
            if (!camera.set(cv::CAP_PROP_POS_FRAMES, 0))
                throw std::runtime_error("Camera recording cannot seek to its first frame");
    }
    m_frame = 0;
    m_start = -1;
}
bool FrameSource::readMjpeg(ImageSet &images, Frames &encoded) {
    if (m_format != CameraFormat::Mjpeg)
        throw std::logic_error("Enable MJPEG before reading compressed frames");
    ImageSet packets;
    if (!readFrames(packets))
        return false;
    images = ImageSet({}, packets.exposureSeconds, packets.frameId);
    encoded = std::move(packets.bgr);
    return true;
}

bool FrameSource::read(ImageSet &images) {
    if (m_format == CameraFormat::Mjpeg)
        throw std::logic_error("Use readMjpeg with original MJPEG packets");
    return readFrames(images);
}

std::uint64_t FrameSource::cacheNv12(const CaptureAllocator &allocate, std::uint64_t maxBytes) {
    if (m_live || m_format != CameraFormat::Nv12 || !allocate || !m_cached.empty() || m_frame)
        throw std::invalid_argument("Cache requires an unopened NV12 replay at frame zero");
    std::uint64_t bytes = 0;
    for (auto size : m_sizes)
        bytes += std::uint64_t(size.area()) * 3 / 2;
    if (!bytes || !m_count || m_count > maxBytes / bytes)
        throw std::invalid_argument("NV12 replay exceeds cache budget");
    std::vector<Nv12Frames> cache(m_count);
    for (int i = 0; i < 4; ++i) {
        const auto size = m_sizes[i];
        const size_t length = size_t(size.area()) * 3 / 2;
        auto *start = static_cast<const uchar *>(m_raw[i].get());
        for (auto &group : cache) {
            auto owner = allocate(length, size.width);
            if (!owner)
                throw std::bad_alloc();
            std::memcpy(owner.get(), start, length);
            group[i] = Nv12Image::fromPacked(cv::Mat(size.height * 3 / 2, size.width, CV_8U, owner.get()));
            group[i].owner = std::move(owner);
            start += length;
        }
    }
    m_cached.swap(cache);
    m_raw = {};
    return bytes * m_count;
}

bool FrameSource::readNv12Files(ImageSet &images) {
    if (m_frame >= m_count)
        return false;
    if (!m_cached.empty()) {
        images.nv12 = m_cached[m_frame];
        return true;
    }
    for (int i = 0; i < 4; ++i) {
        const auto size = m_sizes[i];
        auto *start = static_cast<uchar *>(m_raw[i].get()) + m_frame * (size_t(size.area()) * 3 / 2);
        auto &image = images.nv12[i];
        image = Nv12Image::fromPacked(cv::Mat(size.height + size.height / 2, size.width, CV_8U, start));
        image.owner = m_raw[i];
    }
    return true;
}

bool FrameSource::readFrames(ImageSet &images) {
    const bool nv12 = m_format == CameraFormat::Nv12;
    if (nv12)
        images = {};
    else
        images.nv12 = {};
    auto &frames = images.bgr;
    auto &time = images.exposureSeconds;
    images.frameId = m_frame;
    time = m_frame / m_rate;
    if (nv12 && !m_live) {
        if (!readNv12Files(images))
            return false;
    } else if (m_still)
        frames = m_images;
    else {
        std::array<double, 4> pts;
        if (!nv12) {
            int ready = 0;
            for (auto &cam : m_cap) {
                const bool grabbed = cam.grab();
                if (m_live && !grabbed)
                    throw std::runtime_error("A camera stream stopped delivering frames");
                ready += grabbed;
            }
            if (ready != 4) {
                if (ready != 0)
                    throw std::runtime_error("A camera stream ended before its peers");
                return false;
            }
        }
        const auto retrieve = [&](int i) {
            if (nv12) {
                images.nv12[i] = {}; // Requeue a stale buffer before waiting for its replacement.
                images.nv12[i] = m_devices[i]->read(pts[i]);
                return;
            }
            if (!m_cap[i].retrieve(frames[i]) || frames[i].empty())
                throw std::runtime_error("Camera frame could not be decoded");
            pts[i] = m_cap[i].get(cv::CAP_PROP_POS_MSEC);
        };
        for (int i = 0; i < 4; ++i)
            retrieve(i);
        const double toleranceMs = std::max(5., 500 / m_rate);
        // Up to six queued buffers per NV12 camera can predate stream startup.
        for (int attempts = m_live ? (nv12 ? 24 : 4) : 0;; --attempts) {
            const auto limits = std::minmax_element(pts.begin(), pts.end());
            const auto skewMs = *limits.second - *limits.first;
            if (!std::isfinite(skewMs) || skewMs <= toleranceMs)
                break;
            if (!attempts)
                throw std::runtime_error("Camera timestamps out of sync");
            const auto earliest = limits.first - pts.begin();
            if (!nv12 && !m_cap[earliest].grab())
                throw std::runtime_error("A camera stream stopped delivering frames");
            retrieve(earliest);
        }
        if (m_live) {
            const auto now = std::chrono::steady_clock::now().time_since_epoch();
            const double monotonic = std::chrono::duration<double>(now).count();
            const auto wall = std::chrono::system_clock::now().time_since_epoch();
            m_captureEpoch = std::chrono::duration<double>(wall).count();
            // V4L2 drivers normally timestamp buffers on the monotonic clock. Fall back
            // to the completed group arrival time if no usable device PTS is available.
            const double ptsSeconds = pts.front() / 1000;
            const double delay = monotonic - ptsSeconds;
            const double capture = delay >= 0 && delay < 2 ? ptsSeconds : monotonic;
            m_captureMonotonic = capture;
            m_captureEpoch -= monotonic - capture;
            if (m_frame == 0)
                m_start = capture;
            time = capture - m_start;
        } else if (!m_overrideRate) {
            if (m_frame == 0)
                m_start = pts.front();
            if (pts.front() > m_start)
                time = (pts.front() - m_start) / 1000;
        }
    }
    ++m_frame;
    return true;
}

} // namespace avm
