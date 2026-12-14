#include "VideoOutput.h"
#include "V4l2Device.h"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <vector>

#include <fcntl.h>
#include <unistd.h>
#ifdef __linux__
#include <sys/mman.h>
#include <poll.h>
#endif

namespace avm {
struct VideoOutput::Impl {
    int fd = -1;
    cv::Size size;
    unsigned stride = 0;
    bool uyvy = false, streaming = false;
    struct Slot {
        void *ptr;
        size_t bytes;
    };
    std::vector<Slot> slots;
    unsigned queued = 0;
    ~Impl() {
#ifdef __linux__
        if (streaming) {
            v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
            ioctl(fd, VIDIOC_STREAMOFF, &type);
        }
        for (const auto &s : slots)
            munmap(s.ptr, s.bytes);
#endif
        if (fd >= 0)
            close(fd);
    }
};
VideoOutput::~VideoOutput() = default;
VideoOutput::VideoOutput(const std::string &path, const std::string &standard, cv::Size size)
    : m_impl(new Impl) {
#ifdef __linux__
    auto &d = *m_impl;
    d.fd = open(path.c_str(), O_RDWR | O_CLOEXEC | O_NONBLOCK);
    if (d.fd < 0)
        throw std::runtime_error("Cannot open video output: " + path);
    v4l2_capability cap{};
    v4l2::checkedIoctl(d.fd, VIDIOC_QUERYCAP, &cap, "Query output");
    auto caps = cap.capabilities & V4L2_CAP_DEVICE_CAPS ? cap.device_caps : cap.capabilities;
    if (!(caps & V4L2_CAP_VIDEO_OUTPUT))
        throw std::runtime_error("Not a V4L2 video output");
    v4l2::setStandard(d.fd, standard);
    v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    auto &p = fmt.fmt.pix;
    p.width = size.width;
    p.height = size.height;
    p.pixelformat = V4L2_PIX_FMT_YUYV;
    p.field = V4L2_FIELD_ANY;
    v4l2::checkedIoctl(d.fd, VIDIOC_S_FMT, &fmt, "Set output format");
    if (p.pixelformat != V4L2_PIX_FMT_YUYV && p.pixelformat != V4L2_PIX_FMT_UYVY)
        throw std::runtime_error("Output must accept packed YUV422");
    d.size = {int(p.width), int(p.height)};
    d.stride = std::max(p.width * 2, p.bytesperline);
    d.uyvy = p.pixelformat == V4L2_PIX_FMT_UYVY;
    if (p.width % 2 || p.height % 2 || d.size.empty())
        throw std::runtime_error("Invalid YUV output size");
    if (!(caps & V4L2_CAP_READWRITE)) {
        v4l2_requestbuffers req{};
        req.type = fmt.type;
        req.memory = V4L2_MEMORY_MMAP;
        req.count = 3;
        v4l2::checkedIoctl(d.fd, VIDIOC_REQBUFS, &req, "Request output buffers");
        if (!req.count)
            throw std::runtime_error("No output buffers");
        for (unsigned i = 0; i < req.count; ++i) {
            v4l2_buffer b{};
            b.type = fmt.type;
            b.memory = req.memory;
            b.index = i;
            v4l2::checkedIoctl(d.fd, VIDIOC_QUERYBUF, &b, "Query output buffer");
            if (b.length < d.stride * p.height)
                throw std::runtime_error("Short output buffer");
            void *ptr = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, d.fd, b.m.offset);
            if (ptr == MAP_FAILED)
                throw std::runtime_error("Cannot map video output");
            d.slots.push_back({ptr, b.length});
        }
    }
#else
    (void)path;
    (void)standard;
    (void)size;
    throw std::runtime_error("V4L2 output requires Linux");
#endif
}
void VideoOutput::send(const cv::Mat &image) {
#ifdef __linux__
    auto &d = *m_impl;
    cv::Mat scaled, yuv;
    cv::resize(image, scaled, d.size);
    cv::cvtColor(scaled, yuv, cv::COLOR_BGR2YUV_I420);
    const auto *y = yuv.ptr<uchar>();
    const auto *u = y + d.size.area();
    const auto *v = u + d.size.area() / 4;
    std::vector<uchar> frame(d.stride * d.size.height);
    for (int row = 0; row < d.size.height; ++row)
        for (int x = 0; x < d.size.width; x += 2) {
            int i = row * d.size.width + x, j = (row / 2) * (d.size.width / 2) + x / 2;
            auto *out = frame.data() + row * d.stride + x * 2;
            out[d.uyvy ? 1 : 0] = y[i];
            out[d.uyvy ? 3 : 2] = y[i + 1];
            out[d.uyvy ? 0 : 1] = u[j];
            out[d.uyvy ? 2 : 3] = v[j];
        }
    if (d.slots.empty()) {
        pollfd event{d.fd, POLLOUT, 0};
        if (poll(&event, 1, 500) <= 0 || write(d.fd, frame.data(), frame.size()) != ssize_t(frame.size()))
            throw std::runtime_error("Video output frame write failed");
    } else {
        v4l2_buffer b{};
        b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        b.memory = V4L2_MEMORY_MMAP;
        if (d.queued < d.slots.size())
            b.index = d.queued++;
        else {
            pollfd event{d.fd, POLLOUT, 0};
            if (poll(&event, 1, 500) <= 0)
                throw std::runtime_error("Video output timed out");
            v4l2::checkedIoctl(d.fd, VIDIOC_DQBUF, &b, "Dequeue output");
        }
        std::memcpy(d.slots.at(b.index).ptr, frame.data(), frame.size());
        b.bytesused = frame.size();
        v4l2::checkedIoctl(d.fd, VIDIOC_QBUF, &b, "Queue output");
        if (!d.streaming) {
            auto type = b.type;
            v4l2::checkedIoctl(d.fd, VIDIOC_STREAMON, &type, "Start output");
            d.streaming = true;
        }
    }
#else
    (void)image;
#endif
}
} // namespace avm
