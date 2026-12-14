#include "Nv12Capture.h"
#include "V4l2Device.h"
#include <stdexcept>

#ifdef __linux__
#include <atomic>
#include <cmath>
#include <fcntl.h>
#include <poll.h>
#include <sys/mman.h>
#include <unistd.h>

namespace avm {
struct Nv12Capture::Stream {
    struct Buffer {
        void *data;
        size_t length;
        std::shared_ptr<void> owner;
    };
    int fd = -1;
    bool streaming = false;
    v4l2_memory memory = V4L2_MEMORY_MMAP;
    std::atomic<bool> failed{false};
    cv::Size size;
    size_t pitch = 0;
    std::vector<Buffer> buffers;

    ~Stream() {
        if (streaming) {
            auto type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            ioctl(fd, VIDIOC_STREAMOFF, &type);
        }
        if (memory == V4L2_MEMORY_MMAP)
            for (const auto &b : buffers)
                munmap(b.data, b.length);
        if (fd >= 0)
            close(fd);
    }

    void release(unsigned index) noexcept {
        v4l2_buffer b{};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = memory;
        b.index = index;
        if (memory == V4L2_MEMORY_USERPTR) {
            b.m.userptr = reinterpret_cast<unsigned long>(buffers[index].data);
            b.length = buffers[index].length;
        }
        int rc;
        do {
            rc = ioctl(fd, VIDIOC_QBUF, &b);
        } while (rc < 0 && errno == EINTR);
        if (rc < 0)
            failed = true;
    }
};

Nv12Capture::Nv12Capture(const std::string &path, const std::string &standard, cv::Size size, double fps,
                         const CaptureAllocator &allocate)
    : m_stream(std::make_shared<Stream>()), m_rate(fps) {
    auto &s = *m_stream;
    s.fd = open(path.c_str(), O_RDWR | O_CLOEXEC | O_NONBLOCK);
    if (s.fd < 0)
        throw std::runtime_error("Cannot open NV12 camera " + path);
    v4l2::setStandard(s.fd, standard);
    v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    auto &p = fmt.fmt.pix;
    p.width = size.width;
    p.height = size.height;
    p.pixelformat = V4L2_PIX_FMT_NV12;
    p.field = V4L2_FIELD_NONE;
    v4l2::checkedIoctl(s.fd, VIDIOC_S_FMT, &fmt, "Cannot select V4L2 NV12");
    if (p.pixelformat != V4L2_PIX_FMT_NV12 || int(p.width) != size.width || int(p.height) != size.height ||
        p.bytesperline < p.width || p.field != V4L2_FIELD_NONE)
        throw std::runtime_error("Camera needs progressive NV12 matching calibration: " + path);
    if (p.quantization == V4L2_QUANTIZATION_FULL_RANGE ||
        (p.quantization == V4L2_QUANTIZATION_DEFAULT && p.colorspace == V4L2_COLORSPACE_JPEG) ||
        (p.ycbcr_enc == V4L2_YCBCR_ENC_DEFAULT &&
         (p.colorspace == V4L2_COLORSPACE_REC709 || p.colorspace == V4L2_COLORSPACE_BT2020)) ||
        (p.ycbcr_enc != V4L2_YCBCR_ENC_DEFAULT && p.ycbcr_enc != V4L2_YCBCR_ENC_601))
        throw std::runtime_error("Camera needs BT.601 limited-range NV12: " + path);
    s.size = size;
    s.pitch = p.bytesperline;
    v4l2_streamparm parm{};
    parm.type = fmt.type;
    auto &capture = parm.parm.capture;
    if (ioctl(s.fd, VIDIOC_G_PARM, &parm) == 0 && (capture.capability & V4L2_CAP_TIMEPERFRAME)) {
        capture.timeperframe = {1000, unsigned(std::lround(fps * 1000))};
        v4l2::checkedIoctl(s.fd, VIDIOC_S_PARM, &parm, "Cannot request NV12 frame rate");
        if (capture.timeperframe.numerator)
            m_rate = double(capture.timeperframe.denominator) / capture.timeperframe.numerator;
    }
    v4l2_requestbuffers request{};
    request.count = 6;
    request.type = fmt.type;
    s.memory = allocate ? V4L2_MEMORY_USERPTR : V4L2_MEMORY_MMAP;
    request.memory = s.memory;
    v4l2::checkedIoctl(s.fd, VIDIOC_REQBUFS, &request, "Request NV12 capture buffers");
    if (request.count < 3)
        throw std::runtime_error("Need at least three V4L2 capture buffers");
    s.buffers.reserve(request.count);
    for (unsigned i = 0; i < request.count; ++i) {
        v4l2_buffer b{};
        b.type = request.type;
        b.memory = request.memory;
        b.index = i;
        if (allocate) {
            if (p.sizeimage < s.pitch * (size.height + size.height / 2))
                throw std::runtime_error("Short USERPTR image size");
            auto owner = allocate(p.sizeimage, s.pitch);
            if (!owner)
                throw std::runtime_error("Cannot allocate USERPTR camera buffer");
            s.buffers.push_back({owner.get(), p.sizeimage, owner});
        } else {
            v4l2::checkedIoctl(s.fd, VIDIOC_QUERYBUF, &b, "Query NV12 capture buffer");
            auto *data = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, s.fd, b.m.offset);
            if (data == MAP_FAILED)
                throw std::runtime_error("Cannot map NV12 buffer: " + path);
            s.buffers.push_back({data, b.length, {}});
        }
        s.release(i);
        if (s.failed)
            throw std::runtime_error("Cannot queue NV12 camera buffer: " + path);
    }
    v4l2::checkedIoctl(s.fd, VIDIOC_STREAMON, &fmt.type, "Start NV12 capture");
    s.streaming = true;
}

Nv12Image Nv12Capture::read(double &timestampMs) {
    auto &s = *m_stream;
    pollfd ready{s.fd, POLLIN, 0};
    int rc;
    do {
        rc = poll(&ready, 1, 1000);
    } while (rc < 0 && errno == EINTR);
    if (s.failed || rc <= 0 || !(ready.revents & POLLIN))
        throw std::runtime_error("NV12 capture stalled or disconnected");
    v4l2_buffer b{};
    b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    b.memory = s.memory;
    v4l2::checkedIoctl(s.fd, VIDIOC_DQBUF, &b, "Dequeue NV12 buffer");
    const auto &buffer = s.buffers.at(b.index);
    if (s.memory == V4L2_MEMORY_USERPTR &&
        (b.m.userptr != reinterpret_cast<unsigned long>(buffer.data) || b.length > buffer.length))
        throw std::runtime_error("V4L2 returned a different USERPTR buffer");
    auto stream = m_stream;
    const auto index = b.index;
    std::shared_ptr<void> lease(buffer.data, [stream, index](void *) { stream->release(index); });
    const int rows = s.size.height + s.size.height / 2;
    if (b.flags & V4L2_BUF_FLAG_ERROR || b.bytesused > buffer.length || s.pitch > b.bytesused / rows)
        throw std::runtime_error("Invalid or short V4L2 NV12 frame");
    timestampMs = 1000. * b.timestamp.tv_sec + .001 * b.timestamp.tv_usec;
    auto image = Nv12Image::fromPacked(cv::Mat(rows, s.size.width, CV_8U, buffer.data, s.pitch));
    image.owner = std::move(lease);
    return image;
}
} // namespace avm
#else
namespace avm {
Nv12Capture::Nv12Capture(const std::string &, const std::string &, cv::Size, double, const CaptureAllocator &) {
    throw std::runtime_error("V4L2 NV12 capture requires Linux");
}
Nv12Image Nv12Capture::read(double &) { throw std::runtime_error("V4L2 unavailable"); }
} // namespace avm
#endif
