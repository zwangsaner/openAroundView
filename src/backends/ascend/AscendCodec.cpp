#include "AscendCodec.h"
#include <unistd.h>
#include "Media.h"

#include <algorithm>
#include <climits>

namespace avm {
namespace {
using namespace dvpp;
constexpr int timeout = 1000;
hi_u32 alignUp(hi_u32 value, hi_u32 alignment) {
    return (value + alignment - 1) & ~(alignment - 1);
}

struct Vpc {
    hi_vpc_chn id = -1;
    Vpc() {
        hi_vpc_chn_attr attr{};
        check(hi_mpi_vpc_sys_create_chn(&id, &attr), "Create VPC color channel");
    }
    ~Vpc() {
        if (id >= 0)
            hi_mpi_vpc_destroy_chn(id);
    }
    void wait(hi_u32 task) {
        check(hi_mpi_vpc_get_process_result(id, task, timeout), "VPC color result");
    }
};

hi_vpc_pic_info bgrPic(Buffer &store, cv::Size size) {
    const hi_u32 w = size.width, h = size.height;
    const auto stride = alignUp(3 * w, 16), rows = alignUp(h, 2);
    return {store.reserve(stride * rows), stride * rows, w, h, stride, rows, HI_PIXEL_FORMAT_BGR_888};
}

hi_vpc_pic_info yuvPic(Buffer &store, cv::Size size) {
    const hi_u32 w = size.width, h = size.height;
    const auto stride = alignUp(w, 64), rows = alignUp(h, 16), bytes = stride * rows * 3 / 2;
    return {store.reserve(bytes), bytes, w, h, stride, rows, HI_PIXEL_FORMAT_YUV_SEMIPLANAR_420};
}

cv::Mat pixels(const hi_vpc_pic_info &p) {
    return cv::Mat(p.picture_height, p.picture_width, CV_8UC3, p.picture_address, p.picture_width_stride);
}
} // namespace

std::shared_ptr<void> AscendCapturePool::allocate(std::size_t bytes, std::size_t pitch) {
    const auto page = sysconf(_SC_PAGESIZE);
    if (page <= 0 || !bytes || bytes > 64 * 1024 * 1024 || !pitch || pitch % 64)
        throw std::runtime_error("Unsupported DVPP camera allocation or pitch");
    void *base = nullptr;
    dvpp::check(hi_mpi_dvpp_malloc(0, &base, bytes + page - 1), "Allocate DVPP camera memory");
    std::shared_ptr<void> storage(base, [](void *p) { hi_mpi_dvpp_free(p); });
    const auto start = reinterpret_cast<std::uintptr_t>(base);
    auto *address = reinterpret_cast<void *>(((start + page - 1) / page) * page);
    std::shared_ptr<void> aligned(storage, address);
    m_entries[address] = {aligned, bytes, pitch};
    return aligned;
}
bool AscendCapturePool::owns(const Nv12Image &image) const {
    const auto it = m_entries.find(image.y.data);
    if (it == m_entries.end() || it->second.allocation.expired())
        return false;
    const auto &entry = it->second;
    return image.owner && image.y.step == entry.pitch && image.uv.step == entry.pitch &&
           entry.bytes >= entry.pitch * (image.y.rows + image.uv.rows) &&
           image.uv.data == image.y.data + entry.pitch * image.y.rows;
}

struct AscendImages::Storage {
    Buffer input;
    std::size_t length = 0;
    std::array<Buffer, 4> bgr;
    Frames views;
    Nv12Frames staged;
    bool borrowed = false;
};
AscendImages::AscendImages() : m_storage(new Storage) {}
AscendImages::~AscendImages() = default;
unsigned char *AscendImages::reserve(std::size_t bytes) {
    if (!bytes || bytes > UINT_MAX)
        throw std::invalid_argument("Invalid camera buffer capacity");
    m_storage->staged = {};
    m_storage->borrowed = false;
    m_storage->length = bytes;
    return static_cast<unsigned char *>(m_storage->input.reserve(bytes));
}
const Nv12Frames &AscendImages::borrow(const Nv12Frames &source, const AscendCapturePool &pool) {
    for (const auto &image : source) {
        image.validate();
        if (!pool.owns(image))
            throw std::invalid_argument("Expected a leased NV12 capture from the DVPP pool");
    }
    m_storage->borrowed = true;
    m_storage->staged = source;
    return m_storage->staged;
}
void AscendImages::releaseCapture() {
    if (m_storage->borrowed) {
        m_storage->staged = {};
        m_storage->borrowed = false;
    }
}
const Nv12Frames &AscendImages::prepareNv12(const Rig &rig, bool padded) {
    size_t bytes = 0;
    for (const auto &camera : rig) {
        const auto size = camera.size;
        if (size.empty() || size.width > 4096 || size.height > 4096 || (size.width | size.height) & 1)
            throw std::invalid_argument("Unsupported video input size");
        bytes += alignUp(size.width, 64) * (padded ? alignUp(size.height, 16) : size.height) * 3 / 2;
    }
    auto *ptr = reserve(bytes);
    auto &frames = m_storage->staged;
    for (int i = 0; i < 4; ++i) {
        const auto size = rig[i].size;
        const int rows = padded ? alignUp(size.height, 16) : size.height;
        const auto pitch = alignUp(size.width, 64);
        frames[i] = {cv::Mat(size, CV_8U, ptr, pitch),
                     cv::Mat(size / 2, CV_8UC2, ptr + pitch * rows, pitch), {}};
        ptr += pitch * rows * 3 / 2;
    }
    return frames;
}

const Nv12Frames &AscendImages::stage(const Nv12Frames &source) {
    Rig rig;
    for (int i = 0; i < 4; ++i) {
        source[i].validate();
        rig[i].size = source[i].y.size();
    }
    auto &frames = prepareNv12(rig, true);
    cv::parallel_for_(cv::Range(0, 4), [&](const cv::Range &range) {
        for (int i = range.start; i < range.end; ++i) {
            source[i].y.copyTo(frames[i].y);
            source[i].uv.copyTo(frames[i].uv);
        }
    });
    return frames;
}

bool AscendImages::contains(const cv::Mat &frame) const {
    for (const auto &image : m_storage->views)
        if (frame.data == image.data && frame.size() == image.size() && frame.step == image.step)
            return true;
    return false;
}

struct AscendDecoder::Impl {
    Device device;
    std::array<Buffer, 4> yuv;
    std::array<hi_vpc_pic_info, 4> sources;
    std::array<cv::Size, 4> size, target;
    Vpc vpc;
    bool narrow = false;
    hi_vdec_chn id = -1;
    hi_u64 seq = 0;
    Impl(const Rig &in, const Rig &out) {
        for (int i = 0; i < 4; ++i) {
            size[i] = in[i].size;
            target[i] = out[i].size;
        }
    }
    void selectRange(bool limited) {
        if (narrow == limited)
            return;
        check(hi_mpi_sys_set_chn_csc_matrix(HI_ID_VPC, vpc.id,
                  limited ? HI_CSC_MATRIX_BT601_NARROW : HI_CSC_MATRIX_BT601_WIDE, nullptr), "VPC BT.601 range");
        narrow = limited;
    }
    void startJpeg() {
        if (id >= 0)
            return;
        hi_vdec_chn_attr attr{};
        attr.type = HI_PT_JPEG;
        attr.mode = HI_VDEC_SEND_MODE_FRAME;
        for (int i = 0; i < 4; ++i) {
            sources[i] = yuvPic(yuv[i], size[i]);
            attr.pic_width = std::max(attr.pic_width, sources[i].picture_width);
            attr.pic_height = std::max(attr.pic_height, sources[i].picture_height);
        }
        for (int channel = 0; channel < 128; ++channel) {
            const auto rc = hi_mpi_vdec_create_chn(channel, &attr);
            if (hi_u32(rc) == HI_ERR_VDEC_EXIST)
                continue;
            check(rc, "Create JPEGD channel");
            id = channel;
            break;
        }
        if (id < 0)
            throw std::runtime_error("No free JPEGD channel");
        const int status = hi_mpi_vdec_start_recv_stream(id);
        if (status) {
            hi_mpi_vdec_destroy_chn(id);
            id = -1;
            check(status, "Start JPEGD");
        }
    }
    hi_u32 convert(const hi_vpc_pic_info &src, Buffer &buffer, int i, cv::Mat &view) {
        auto dst = bgrPic(buffer, target[i]);
        hi_u32 task{};
        if (src.picture_width == dst.picture_width && src.picture_height == dst.picture_height)
            check(hi_mpi_vpc_convert_color(vpc.id, &src, &dst, &task, timeout), "VPC NV12 to BGR");
        else
            check(hi_mpi_vpc_resize(vpc.id, &src, &dst, 0, 0, 0, &task, timeout), "VPC resize to BGR");
        view = pixels(dst);
        return task;
    }
    ~Impl() {
        if (id < 0)
            return;
        hi_mpi_vdec_stop_recv_stream(id);
        hi_mpi_vdec_destroy_chn(id);
    }
};

AscendDecoder::AscendDecoder(const Rig &input, const Rig &output) {
    dvpp::initialize();
    m.reset(new Impl(input, output));
}
AscendDecoder::~AscendDecoder() = default;

void AscendDecoder::decode(AscendImages &slot, const Frames &jpeg, Frames &output) {
    auto &buffers = *slot.m_storage;
    const auto start = reinterpret_cast<uintptr_t>(buffers.input.data());
    m->selectRange(false);
    m->startJpeg();
    const hi_u64 base = m->seq;
    // Queue the whole exposure. While JPEGD is decoding the next camera, VPC
    // can already transform the preceding NV12 buffer into the output slot.
    for (int i = 0; i < 4; ++i) {
        const auto &src = m->sources[i];
        const auto &data = jpeg[i];
        const auto offset = reinterpret_cast<uintptr_t>(data.data) - start;
        if (data.empty() || !data.isContinuous() || data.type() != CV_8U || offset >= buffers.length ||
            data.total() > buffers.length - offset)
            throw std::invalid_argument("JPEGD needs a view of the slot bitstream");
        hi_vdec_stream input{};
        input.end_of_frame = input.need_display = HI_TRUE;
        input.pts = ++m->seq;
        input.len = data.total();
        input.addr = data.data;
        hi_vdec_pic_info pic{};
        pic.width = src.picture_width;
        pic.height = src.picture_height;
        pic.width_stride = src.picture_width_stride;
        pic.height_stride = src.picture_height_stride;
        pic.pixel_format = src.picture_format;
        pic.vir_addr = reinterpret_cast<hi_u64>(src.picture_address);
        pic.buffer_size = src.picture_buffer_size;
        check(hi_mpi_vdec_send_stream(m->id, &input, &pic, timeout), "JPEGD submit");
    }
    std::array<hi_u32, 4> tasks{};
    for (int i = 0; i < 4; ++i) {
        hi_video_frame_info frame{};
        hi_vdec_supplement_info info{};
        hi_vdec_stream stream{};
        check(hi_mpi_vdec_get_frame(m->id, &frame, &info, &stream, timeout), "JPEGD receive");
        const auto &src = m->sources[i];
        const auto &v = frame.v_frame;
        const bool valid = !v.frame_flag && stream.pts == base + i + 1 &&
            v.virt_addr[0] == src.picture_address && v.width == src.picture_width && v.height == src.picture_height &&
            v.width_stride[0] == src.picture_width_stride && v.height_stride[0] == src.picture_height_stride &&
            v.pixel_format == src.picture_format;
        // These are caller-owned buffers, not VDEC's internal pool.
        check(hi_mpi_vdec_release_frame(m->id, &frame), "JPEGD release");
        if (!valid)
            throw std::runtime_error("JPEGD returned an invalid or out-of-order picture");
        tasks[i] = m->convert(src, buffers.bgr[i], i, buffers.views[i]);
    }
    for (auto task : tasks)
        m->vpc.wait(task);
    output = buffers.views;
}

unsigned AscendDecoder::convertNv12(AscendImages &slot, const Nv12Frames &images, Frames &output) {
    auto &buffers = *slot.m_storage;
    const auto base = reinterpret_cast<uintptr_t>(buffers.input.data());
    std::array<hi_vpc_pic_info, 4> pictures{};
    unsigned direct = 0;
    for (int i = 0; i < 4; ++i) {
        const auto &image = images[i];
        image.validate();
        if (image.y.size() != m->size[i])
            throw std::invalid_argument("NV12 size differs from input calibration");
        const hi_u32 w = image.y.cols, h = image.y.rows;
        const size_t stride = image.y.step;
        const auto offset = reinterpret_cast<uintptr_t>(image.y.data) - base;
        const auto &staged = buffers.staged[i];
        const bool leased = buffers.borrowed && image.y.data == staged.y.data &&
                            image.uv.data == staged.uv.data && stride == staged.y.step && image.y.size() == staged.y.size();
        const hi_u32 rows = !leased && image.y.data == staged.y.data ?
            hi_u32((staged.uv.data - staged.y.data) / stride) : h;
        const bool internal = offset < buffers.length && stride <= (buffers.length - offset) / (rows + rows / 2);
        // Only hand VPC an in-bounds pair from this slot or a validated capture lease.
        if ((leased || internal) && stride % 16 == 0 && image.uv.step == stride &&
            image.uv.data == image.y.data + stride * rows) {
            pictures[i] = {image.y.data, hi_u32(stride * (rows + rows / 2)), w, h,
                           hi_u32(stride), rows, HI_PIXEL_FORMAT_YUV_SEMIPLANAR_420};
            ++direct;
        } else {
            auto &pic = pictures[i] = yuvPic(m->yuv[i], image.y.size());
            const auto pitch = pic.picture_width_stride;
            auto *ptr = static_cast<uchar *>(pic.picture_address);
            image.y.copyTo(cv::Mat(h, w, CV_8U, ptr, pitch));
            image.uv.copyTo(cv::Mat(h / 2, w / 2, CV_8UC2, ptr + pitch * pic.picture_height_stride, pitch));
        }
    }
    m->selectRange(true);
    std::array<hi_u32, 4> tasks{};
    for (int i = 0; i < 4; ++i)
        tasks[i] = m->convert(pictures[i], buffers.bgr[i], i, buffers.views[i]);
    for (auto task : tasks)
        m->vpc.wait(task);
    output = buffers.views;
    return direct;
}

namespace {
struct VencChannel {
    hi_venc_chn id = -1;
    cv::Size size;
    void close() {
        if (id >= 0) {
            hi_mpi_venc_stop_chn(id);
            hi_mpi_venc_destroy_chn(id);
            id = -1;
        }
    }
    ~VencChannel() { close(); }
    void start(const hi_venc_chn_attr &config) {
        for (int channel = 0; channel < 128; ++channel) {
            const auto rc = hi_mpi_venc_create_chn(channel, &config);
            if (hi_u32(rc) == HI_ERR_VENC_EXIST)
                continue;
            check(rc, "Create VENC channel");
            id = channel;
            break;
        }
        if (id < 0)
            throw std::runtime_error("No free VENC channel");
        if (config.venc_attr.type == HI_PT_H264) {
            hi_venc_h264_vui vui{};
            check(hi_mpi_venc_get_h264_vui(id, &vui), "Read H.264 VUI");
            auto &signal = vui.vui_video_signal;
            signal.video_signal_type_present_flag = 1;
            signal.video_full_range_flag = 0;
            signal.colour_description_present_flag = 1;
            signal.colour_primaries = signal.transfer_characteristics = signal.matrix_coefficients = 6;
            check(hi_mpi_venc_set_h264_vui(id, &vui), "Set H.264 BT.601 limited range");
        }
        hi_venc_start_param start{-1};
        check(hi_mpi_venc_start_chn(id, &start), "Start VENC");
    }
    void receive(std::vector<uchar> &bytes, hi_u64 expectedPts = 0, int side = 0,
                 const std::function<void(int, const PacketView *, size_t)> &ready = {}) {
        hi_venc_pack packs[16]{};
        hi_venc_stream stream{};
        stream.pack = packs;
        stream.pack_cnt = 16;
        check(hi_mpi_venc_get_stream(id, &stream, timeout), "VENC receive");
        try {
            bytes.clear();
            PacketView views[16];
            if (!stream.pack_cnt || stream.pack_cnt > 16)
                throw std::runtime_error("Invalid VENC packet count");
            for (unsigned i = 0; i < stream.pack_cnt; ++i) {
                const auto &pack = packs[i];
                if (!pack.addr || pack.offset >= pack.len)
                    throw std::runtime_error("Invalid VENC packet");
                if (expectedPts && pack.pts != expectedPts)
                    throw std::runtime_error("VENC PTS mismatch: " + std::to_string(pack.pts) +
                                             " expected " + std::to_string(expectedPts));
                if (ready)
                    views[i] = {pack.addr + pack.offset, pack.len - pack.offset};
                else
                    bytes.insert(bytes.end(), pack.addr + pack.offset, pack.addr + pack.len);
            }
            if (ready)
                ready(side, views, stream.pack_cnt);
        } catch (...) {
            hi_mpi_venc_release_stream(id, &stream);
            throw;
        }
        check(hi_mpi_venc_release_stream(id, &stream), "VENC release");
    }
};

void submitNv12(hi_venc_chn id, const Nv12Image &image, hi_u64 pts) {
    hi_video_frame_info frame{};
    auto &v = frame.v_frame;
    v.width = image.y.cols;
    v.height = image.y.rows;
    v.pixel_format = HI_PIXEL_FORMAT_YUV_SEMIPLANAR_420;
    v.width_stride[0] = image.y.step;
    v.height_stride[0] = (image.uv.data - image.y.data) / image.y.step;
    v.virt_addr[0] = image.y.data;
    v.virt_addr[1] = image.uv.data;
    v.field = HI_VIDEO_FIELD_FRAME;
    v.width_stride[1] = v.width_stride[0];
    v.height_stride[1] = v.height_stride[0] / 2;
    frame.mod_id = HI_ID_VENC;
    v.time_ref = hi_u32(pts * 2);
    v.pts = pts;
    const auto rc = hi_mpi_venc_send_frame(id, &frame, timeout);
    if (rc)
        throw std::runtime_error("VENC submit channel=" + std::to_string(id) + " pts=" +
                                 std::to_string(pts) + " failed " + std::to_string(rc));
}
} // namespace

struct AscendVideoEncoder::Impl {
    Device device;
    std::array<VencChannel, 4> channels;
    Impl(const Rig &input, unsigned fps, unsigned kbps) {
        for (int i = 0; i < 4; ++i) {
            const auto size = input[i].size;
            hi_venc_chn_attr config{};
            auto &attr = config.venc_attr;
            attr.type = HI_PT_H264;
            attr.max_pic_width = attr.pic_width = size.width;
            attr.max_pic_height = attr.pic_height = size.height;
            attr.buf_size = alignUp(size.area() * 2, 4096);
            attr.profile = 1; // Main profile, no B-frames or display reordering.
            attr.is_by_frame = HI_TRUE;
            config.gop_attr.gop_mode = HI_VENC_GOP_MODE_NORMAL_P;
            config.gop_attr.normal_p.ip_qp_delta = 2;
            config.rc_attr.rc_mode = HI_VENC_RC_MODE_H264_CBR;
            auto &rc = config.rc_attr.h264_cbr;
            rc.gop = fps;
            rc.stats_time = 1;
            rc.src_frame_rate = rc.dst_frame_rate = fps;
            rc.bit_rate = kbps;
            channels[i].size = size;
            channels[i].start(config);
        }
    }
};

AscendVideoEncoder::AscendVideoEncoder(const Rig &input, unsigned fps, unsigned kbps) {
    dvpp::initialize();
    m.reset(new Impl(input, fps, kbps));
}
AscendVideoEncoder::~AscendVideoEncoder() = default;
void AscendVideoEncoder::encode(const AscendImages &slot, std::uint64_t frameId,
                                std::array<std::vector<uchar>, 4> &packets,
                                const std::function<void(int, const PacketView *, size_t)> &ready) {
    const auto &images = slot.m_storage->staged;
    for (int i = 0; i < 4; ++i)
        if (images[i].y.size() != m->channels[i].size || images[i].y.empty())
            throw std::invalid_argument("VENC needs a staged camera group matching the rig");
    for (int i = 0; i < 4; ++i)
        submitNv12(m->channels[i].id, images[i], frameId + 1);
    for (int i = 0; i < 4; ++i)
        m->channels[i].receive(packets[i], frameId + 1, i, ready);
}

struct AscendEncoder::Impl {
    Device device;
    Buffer rgb, nv12;
    Vpc vpc;
    VencChannel channel;
    void prepare(cv::Size shape) {
        if (channel.id >= 0 && channel.size == shape)
            return;
        channel.close();
        channel.size = shape;
        hi_venc_chn_attr config{};
        auto &attr = config.venc_attr;
        attr.type = HI_PT_JPEG;
        attr.max_pic_width = attr.pic_width = shape.width;
        attr.max_pic_height = attr.pic_height = shape.height;
        attr.buf_size = alignUp(shape.area() * 3 + 4096, 64);
        attr.is_by_frame = HI_TRUE;
        channel.start(config);
        const auto id = channel.id;
        hi_venc_jpeg_param quality{};
        check(hi_mpi_venc_get_jpeg_param(id, &quality), "Read JPEGE settings");
        quality.qfactor = 90;
        check(hi_mpi_venc_set_jpeg_param(id, &quality), "Set JPEGE quality");
    }
};

AscendEncoder::AscendEncoder() {
    dvpp::initialize();
    m.reset(new Impl);
}
AscendEncoder::~AscendEncoder() = default;

void AscendEncoder::encode(const cv::Mat &image, std::vector<uchar> &jpeg) {
    if (image.type() != CV_8UC3 || image.cols < 32 || image.rows < 32 || image.cols > 4096 ||
        image.rows > 4096 || image.cols % 2 || image.rows % 2)
        throw std::invalid_argument("Invalid JPEGE color layer");
    m->prepare(image.size());
    auto src = bgrPic(m->rgb, image.size());
    auto dst = yuvPic(m->nv12, image.size());
    image.copyTo(pixels(src));
    hi_u32 task = 0;
    check(hi_mpi_vpc_convert_color_to_yuv420(m->vpc.id, &src, &dst, &task, timeout), "VPC BGR to NV12");
    m->vpc.wait(task);
    auto *ptr = static_cast<uchar *>(dst.picture_address);
    const auto pitch = dst.picture_width_stride;
    Nv12Image planes{cv::Mat(image.size(), CV_8U, ptr, pitch),
                     cv::Mat(image.size() / 2, CV_8UC2, ptr + pitch * dst.picture_height_stride, pitch), {}};
    submitNv12(m->channel.id, planes, 0);
    m->channel.receive(jpeg);
}
} // namespace avm
