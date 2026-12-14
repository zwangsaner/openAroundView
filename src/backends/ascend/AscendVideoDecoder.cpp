#include "AscendCodec.h"
#include "Media.h"
#include <algorithm>

namespace avm {
namespace {
using namespace dvpp;
constexpr int timeout = 1000;

struct Decoder {
    hi_vdec_chn channel = -1;
    Buffer bitstream;
    hi_u32 length = 0;
    bool started = false;

    void open(cv::Size size) {
        hi_vdec_chn_attr attr{};
        attr.type = HI_PT_H264;
        attr.mode = HI_VDEC_SEND_MODE_FRAME;
        attr.pic_width = size.width;
        attr.pic_height = size.height;
        attr.stream_buf_size = std::max(2 * 1024 * 1024, size.area() * 2);
        hi_pic_buf_attr picture{};
        picture.width = size.width;
        picture.height = size.height;
        picture.bit_width = HI_DATA_BIT_WIDTH_8;
        picture.pixel_format = HI_PIXEL_FORMAT_YUV_SEMIPLANAR_420;
        picture.compress_mode = HI_COMPRESS_MODE_NONE;
        attr.frame_buf_size = hi_vdec_get_pic_buf_size(attr.type, &picture);
        attr.frame_buf_cnt = 8;
        attr.video_attr.ref_frame_num = 4;
        attr.video_attr.temporal_mvp_en = HI_TRUE;
        attr.video_attr.tmv_buf_size = hi_vdec_get_tmv_buf_size(attr.type, size.width, size.height);
        for (int i = 0; i < 128; ++i) {
            auto rc = hi_mpi_vdec_create_chn(i, &attr);
            if (hi_u32(rc) == HI_ERR_VDEC_EXIST)
                continue;
            check(rc, "Create AVC decoder");
            channel = i;
            break;
        }
        if (channel < 0)
            throw std::runtime_error("No free AVC decoder");
        hi_vdec_chn_param params{};
        check(hi_mpi_vdec_get_chn_param(channel, &params), "Read VDEC parameters");
        // CANN accepts the default IPB mode. NVENC disables B pictures at the source.
        params.video_param.out_order = HI_VIDEO_OUT_ORDER_DEC;
        params.display_frame_num = 0;
        check(hi_mpi_vdec_set_chn_param(channel, &params), "Set low-latency VDEC parameters");
        check(hi_mpi_vdec_start_recv_stream(channel), "Start AVC decoder");
        started = true;
    }
    ~Decoder() {
        if (started)
            hi_mpi_vdec_stop_recv_stream(channel);
        if (channel >= 0)
            hi_mpi_vdec_destroy_chn(channel);
    }
};
} // namespace

struct AscendVideoDecoder::Impl {
    Device device;
    std::array<Decoder, 4> channels;
};

AscendVideoDecoder::AscendVideoDecoder(const Rig &rig) {
    dvpp::initialize();
    m.reset(new Impl);
    for (int i = 0; i < 4; ++i)
        m->channels[i].open(rig[i].size);
}
AscendVideoDecoder::~AscendVideoDecoder() = default;

unsigned char *AscendVideoDecoder::reserve(unsigned side, std::size_t bytes) {
    if (bytes <= 4 || bytes > 8 * 1024 * 1024)
        throw std::invalid_argument("Invalid AVC access unit size");
    auto &decoder = m->channels.at(side);
    decoder.length = bytes;
    return static_cast<uchar *>(decoder.bitstream.reserve(decoder.length));
}

void AscendVideoDecoder::submit(unsigned side, std::uint64_t id, const Nv12Image &dst) {
    auto &decoder = m->channels.at(side);
    hi_vdec_stream input{};
    input.end_of_frame = input.need_display = HI_TRUE;
    input.pts = id;
    input.len = decoder.length;
    auto *p = input.addr = static_cast<uchar *>(decoder.bitstream.data());
    if (!p || input.len <= 4 || p[0] || p[1] || (p[2] != 1 && (p[2] || p[3] != 1)))
        throw std::runtime_error("Missing AVC Annex B prefix");
    hi_vdec_pic_info pic{};
    pic.width = dst.y.cols;
    pic.height = dst.y.rows;
    pic.width_stride = dst.y.step;
    pic.height_stride = (dst.uv.data - dst.y.data) / dst.y.step;
    pic.pixel_format = HI_PIXEL_FORMAT_YUV_SEMIPLANAR_420;
    pic.vir_addr = reinterpret_cast<hi_u64>(dst.y.data);
    pic.buffer_size = pic.width_stride * pic.height_stride * 3 / 2;
    check(hi_mpi_vdec_send_stream(decoder.channel, &input, &pic, timeout), "Submit AVC access unit");
}

void AscendVideoDecoder::finish(std::uint64_t id, const Nv12Frames &destinations) {
    for (int i = 0; i < 4; ++i) {
        const auto channel = m->channels[i].channel;
        hi_video_frame_info frame{};
        hi_vdec_supplement_info supplement{};
        hi_vdec_stream input{};
        check(hi_mpi_vdec_get_frame(channel, &frame, &supplement, &input, timeout), "Receive AVC frame");
        const auto &v = frame.v_frame;
        const auto &dst = destinations[i];
        const bool valid = !v.frame_flag && input.pts == id && v.virt_addr[0] == dst.y.data &&
            v.pixel_format == HI_PIXEL_FORMAT_YUV_SEMIPLANAR_420 && v.width == unsigned(dst.y.cols) &&
            v.height == unsigned(dst.y.rows) && v.width_stride[0] == dst.y.step &&
            v.height_stride[0] == (dst.uv.data - dst.y.data) / dst.y.step;
        check(hi_mpi_vdec_release_frame(channel, &frame), "Release AVC frame");
        if (!valid)
            throw std::runtime_error("Invalid VDEC frame, camera=" + std::to_string(i) +
                " flags=" + std::to_string(v.frame_flag) + " pts=" + std::to_string(input.pts) +
                " shape=" + std::to_string(v.width) + "x" + std::to_string(v.height) +
                " stride=" + std::to_string(v.width_stride[0]) + "x" + std::to_string(v.height_stride[0]));
    }
}
} // namespace avm
