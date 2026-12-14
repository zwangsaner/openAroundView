#include "BoardClient.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#ifdef OSV_VIDEO_NVDEC
#  include <cuda.h>
#  include <opencv2/imgproc.hpp>
#endif
#ifdef OSV_VIDEO_FFMPEG
extern "C"
{
#  include <libavcodec/avcodec.h>
#  ifdef OSV_VIDEO_NVDEC
#    include <libavutil/hwcontext_cuda.h>
#  endif
#  include <libswscale/swscale.h>
}
#endif

namespace avm {
using wire::Kind;

struct BoardClient::Decoder
{
    explicit Decoder(int ordinal)
    {
        if (ordinal < 0)
            return;
#ifdef OSV_VIDEO_NVDEC
        AVBufferRef* ref = nullptr;
        if (av_hwdevice_ctx_create(&ref, AV_HWDEVICE_TYPE_CUDA, std::to_string(ordinal).c_str(), nullptr, 0) < 0)
            throw HardwareVideoError("NVDEC device creation failed");
        device.reset(ref, [](AVBufferRef* p) { av_buffer_unref(&p); });
#else
        throw HardwareVideoError("NVDEC requires a build with FFmpeg and CUDA");
#endif
    }
#ifdef OSV_VIDEO_FFMPEG
    std::shared_ptr<AVBufferRef> device;

    struct Camera
    {
        AVCodecContext* context = nullptr;
        AVPacket* packet = nullptr;
        AVFrame* frame = nullptr;
        SwsContext* scale = nullptr;

        ~Camera()
        {
            sws_freeContext(scale);
            av_frame_free(&frame);
            av_packet_free(&packet);
            avcodec_free_context(&context);
        }

        using Ref = std::shared_ptr<AVFrame>;

        static Ref hold(AVFrame* p)
        {
            if (!p)
                throw std::bad_alloc();
            return Ref(p, [](AVFrame* f) { av_frame_free(&f); });
        }
#  ifdef OSV_VIDEO_NVDEC
        static AVPixelFormat selectCuda(AVCodecContext*, const AVPixelFormat* formats)
        {
            for (; *formats != AV_PIX_FMT_NONE; ++formats)
                if (*formats == AV_PIX_FMT_CUDA)
                    return *formats;
            return AV_PIX_FMT_NONE;
        }

        void retainCuda(CudaNv12& image, cv::Size size)
        {
            auto* pool =
                frame->hw_frames_ctx ? reinterpret_cast<AVHWFramesContext*>(frame->hw_frames_ctx->data) : nullptr;
            if (!pool || pool->sw_format != AV_PIX_FMT_NV12 || !frame->data[0] || !frame->data[1]
                || frame->linesize[0] < size.width || frame->linesize[1] < size.width || (size.width & 1)
                || (size.height & 1))
                throw HardwareVideoError("Expected a pitched NV12 hardware frame");
            image.size = size;
            for (int i = 0; i < 2; ++i) {
                image.address[i] = reinterpret_cast<std::uintptr_t>(frame->data[i]);
                image.pitch[i] = frame->linesize[i];
            }
            auto view = hold(av_frame_clone(frame));
            image.downloadBgr = [view, size] {
                auto host = hold(av_frame_alloc());
                if (av_hwframe_transfer_data(host.get(), view.get(), 0) < 0 || host->format != AV_PIX_FMT_NV12)
                    throw HardwareVideoError("NVDEC readback for CPU consumer failed");
                cv::Mat bgr;
                cv::cvtColorTwoPlane(
                    cv::Mat(size, CV_8U, host->data[0], host->linesize[0]),
                    cv::Mat(size / 2, CV_8UC2, host->data[1], host->linesize[1]),
                    bgr,
                    cv::COLOR_YUV2BGR_NV12
                );
                return bgr;
            };
        }
#  endif
        void decode(
            const wire::Bytes& bytes,
            cv::Size size,
            std::int64_t id,
            cv::Mat& out,
            Planar420& planes,
            AVBufferRef* device,
            CudaNv12& gpu,
            wire::Channel* stream,
            int side
        )
        {
            if (!context) {
                auto* codec = avcodec_find_decoder(AV_CODEC_ID_H264);
                if (!codec)
                    throw std::runtime_error("Missing H.264 decoder");
                context = avcodec_alloc_context3(codec);
                packet = av_packet_alloc();
                frame = av_frame_alloc();
                if (!context || !packet || !frame)
                    throw std::bad_alloc();
                context->thread_count = 1; // Four cameras in parallel, no frame-thread delay.
                context->flags |= AV_CODEC_FLAG_LOW_DELAY;
                context->max_pixels = std::int64_t(size.width + 128) * (size.height + 128);
                context->err_recognition = AV_EF_EXPLODE;
#  ifdef OSV_VIDEO_NVDEC
                if (device) {
                    context->hw_device_ctx = av_buffer_ref(device);
                    if (!context->hw_device_ctx)
                        throw std::bad_alloc();
                    context->get_format = selectCuda;
                    // Two GL texture slots and the in-flight decode retain frames.
                    // Keep spare mapped surfaces and skip FFmpeg's staging copy
                    // on versions which can return the decoder's own NV12 memory.
                    context->extra_hw_frames = 4;
#    ifdef AV_HWACCEL_FLAG_UNSAFE_OUTPUT
                    context->hwaccel_flags |= AV_HWACCEL_FLAG_UNSAFE_OUTPUT;
#    endif
                }
#  endif
                if (avcodec_open2(context, codec, nullptr) < 0) {
                    if (device)
                        throw HardwareVideoError("Cannot initialize NVDEC H.264 decoder");
                    throw std::runtime_error("Cannot initialize H.264 decoder");
                }
            }
            av_packet_unref(packet);
            if (stream) {
                // recv() directly into FFmpeg-owned padded packet memory. AVBufferRef
                // still owns the original base when the transport tag is skipped.
                stream->receiveInto(
                    Kind::Camera,
                    [&](size_t n) {
                        if (n > wire::CameraTagSize + wire::MaxCameraBytes)
                            throw std::runtime_error("Oversized H.264 camera packet");
                        if (av_new_packet(packet, int(n)) < 0)
                            throw std::bad_alloc();
                        return packet->data;
                    },
                    2000
                );
                wire::checkCameraPacket(packet->data, packet->size, id, side);
                packet->data += wire::CameraTagSize;
                packet->size -= wire::CameraTagSize;
            } else {
                if (av_new_packet(packet, int(bytes.size())) < 0)
                    throw std::bad_alloc();
                std::copy(bytes.begin(), bytes.end(), packet->data);
            }
            packet->pts = packet->dts = id;
            const int sent = avcodec_send_packet(context, packet);
            const int received = sent < 0 ? sent : avcodec_receive_frame(context, frame);
            if (device
                && ((received < 0 && id == wire::PrimingId) || (received >= 0 && frame->format != AV_PIX_FMT_CUDA)))
                throw HardwareVideoError("Cannot decode H.264 into an NVDEC surface");
            if (received < 0 || frame->pts != id || frame->width != size.width || frame->height != size.height
                || frame->decode_error_flags || (frame->flags & AV_FRAME_FLAG_CORRUPT)
                || (!device && frame->format != AV_PIX_FMT_YUV420P && frame->format != AV_PIX_FMT_NV12
                    && frame->format != AV_PIX_FMT_YUVJ420P))
                throw std::runtime_error(
                    "Invalid H.264 camera frame, decode=" + std::to_string(received) + " id=" + std::to_string(id)
                    + " pts=" + std::to_string(frame->pts) + " format=" + std::to_string(frame->format)
                    + " size=" + std::to_string(frame->width) + "x" + std::to_string(frame->height)
                );
#  ifdef OSV_VIDEO_NVDEC
            if (device) {
                retainCuda(gpu, size);
                av_frame_unref(frame);
                return;
            }
#  endif
            // The board feeds limited-range NV12 directly into VENC. Some firmware
            // tags that unchanged luma as full-range in its H.264 VUI.
            const auto format =
                frame->format == AV_PIX_FMT_YUVJ420P ? AV_PIX_FMT_YUV420P : AVPixelFormat(frame->format);
            scale = sws_getCachedContext(
                scale,
                size.width,
                size.height,
                format,
                size.width,
                size.height,
                AV_PIX_FMT_BGR24,
                SWS_FAST_BILINEAR,
                nullptr,
                nullptr,
                nullptr
            );
            out.create(size, CV_8UC3);
            uint8_t* dst[] = {out.data, nullptr, nullptr, nullptr};
            int strides[] = {int(out.step), 0, 0, 0};
            if (!scale || sws_scale(scale, frame->data, frame->linesize, 0, size.height, dst, strides) != size.height)
                throw std::runtime_error("Cannot convert decoded video");
            // Single-camera views and recording still need BGR. For the surround
            // renderer also retain the original planes without a second pixel copy.
            if (format == AV_PIX_FMT_YUV420P && !(size.width % 2 || size.height % 2) && frame->linesize[0] >= size.width
                && frame->linesize[1] >= size.width / 2 && frame->linesize[2] >= size.width / 2) {
                auto view = hold(av_frame_clone(frame));
                planes.owner = view;
                const cv::Size half(size.width / 2, size.height / 2);
                planes.y = cv::Mat(size, CV_8UC1, view->data[0], view->linesize[0]);
                planes.u = cv::Mat(half, CV_8UC1, view->data[1], view->linesize[1]);
                planes.v = cv::Mat(half, CV_8UC1, view->data[2], view->linesize[2]);
            }
            av_frame_unref(frame);
        }
    };

    std::array<Camera, 4> cameras;
#endif

    void decode(wire::Video& video, const Rig& rig, BoardFrame& out, wire::Channel* stream)
    {
        auto& images = out.images.bgr;
        if (video.codec == wire::VideoCodec::Jpeg) {
            Frames packets;
            for (int i = 0; i < 4; ++i)
                packets[i] = cv::Mat(video.packets[i]);
            wire::decodeJpegs(packets, rig, images);
            return;
        }
#ifdef OSV_VIDEO_FFMPEG
#  ifdef OSV_VIDEO_NVDEC
        if (device) {
            auto* ctx = reinterpret_cast<AVHWDeviceContext*>(device->data);
            auto* cuda = static_cast<AVCUDADeviceContext*>(ctx->hwctx);
            out.gpu.context = std::shared_ptr<void>(device, cuda->cuda_ctx);
            out.gpu.stream = cuda->stream;
        }
#  endif
        const auto decodeRange = [&](const cv::Range& range) {
            for (int i = range.start; i < range.end; ++i)
                cameras[i].decode(
                    video.packets[i],
                    rig[i].size,
                    video.frameId,
                    images[i],
                    out.planes[i],
                    device.get(),
                    out.gpu.cameras[i],
                    stream,
                    i
                );
        };
        if (stream)
            decodeRange(cv::Range(0, 4)); // Decode while subsequent access units are still in flight.
        else
            cv::parallel_for_(cv::Range(0, 4), decodeRange);
#else
        throw std::runtime_error("Rebuild the head unit with libavcodec, libavutil and libswscale for H.264");
#endif
    }
};

BoardClient::AccessUnits BoardClient::accessUnits() const
{
    AccessUnits units{};
#ifdef OSV_VIDEO_FFMPEG
    if (!m_first && m_video.codec == wire::VideoCodec::H264) {
        for (int i = 0; i < 4; ++i) {
            const auto* packet = m_decoder->cameras[i].packet;
            if (packet && packet->size > 0)
                units[i] = {packet->data, static_cast<std::size_t>(packet->size)};
        }
    }
#endif
    return units;
}

BoardClient::BoardClient(const std::string& address, const CoreConfig& local, RenderLayers layers, int cudaDevice)
    : m_decoder(new Decoder(cudaDevice)),
      m_stream(wire::Channel::connectTo(address)),
      m_layers(layers),
      m_separate(cudaDevice >= 0)
{
    try {
        m_stream->send(Kind::Subscribe, wire::subscribe(layers, m_separate, true));
        m_stream->receive(Kind::Configure, m_data, 5000);
    } catch (const std::runtime_error& error) {
        // Legacy boards explicitly reject the extra subscription bit before capture.
        if (!layers.scene || std::string(error.what()) != "AVM service: Invalid AVM subscription")
            throw;
        m_sceneSupported = m_layers.scene = false;
        m_stream = wire::Channel::connectTo(address);
        m_stream->send(Kind::Subscribe, wire::subscribe(m_layers, m_separate, true));
        m_stream->receive(Kind::Configure, m_data, 5000);
    }
    m_config = wire::decodeConfig(m_data);
    auto expected = m_config;
    expected.cameras = local.cameras;
    expected.vehicle = local.vehicle;
    if (wire::encodeConfig(expected) != m_data)
        throw std::runtime_error("Board camera calibration or vehicle geometry differs from the head unit");

    syncClock();
    m_stream->receive(Kind::Ready, m_data, 15000);
    if (!m_data.empty()) {
        if (!m_separate || m_data != wire::Bytes{1})
            throw std::runtime_error("Invalid decoder initialization");
        wire::Video warm;
        warm.frameId = wire::PrimingId;
        BoardFrame frame;
        m_decoder->decode(warm, m_config.cameras, frame, m_stream.get());
        if (!frame.gpu)
            throw HardwareVideoError("NVDEC initialization did not produce hardware frames");
        m_priming = std::move(frame.gpu);
    }
}

BoardClient::~BoardClient() = default;

std::int64_t BoardClient::localClock(std::int64_t boardUs) const
{
    // Bound extrapolation if subsequent probes are delayed or unreliable.
    const auto elapsed = std::max<std::int64_t>(0, std::min<std::int64_t>(30000000, boardUs - m_anchor));
    return boardUs + m_offset + std::llround(m_rate * elapsed);
}

void BoardClient::syncClock()
{
    std::int64_t rtt = INT64_MAX, offset = 0, anchor = 0;
    for (int i = 0; i < wire::ClockSamples; ++i) {
        const auto begin = wire::monotonicUs();
        m_stream->send(Kind::Clock, {});
        m_stream->receive(Kind::Clock, m_data, 3000);
        const auto elapsed = wire::monotonicUs() - begin;
        const auto board = wire::decodeClock(m_data);
        if (elapsed < rtt) {
            rtt = elapsed;
            anchor = board;
            offset = begin + elapsed / 2 - board;
        }
    }
    m_probeSent = false;
    m_nextSync = wire::monotonicUs() + 15000000;
    if (m_anchor) {
        if (anchor <= m_anchor)
            throw std::runtime_error("Board monotonic clock regressed");
        if (rtt > 10000) {
            m_nextSync = wire::monotonicUs() + 2000000;
            return;
        }
        const double rate = double(offset - m_offset) / (anchor - m_anchor);
        // Bound the effect of network asymmetry on the inferred frequency.
        m_rate = .5 * (m_rate + std::max(-.0003, std::min(.0003, rate)));
    }
    m_anchor = anchor;
    m_rtt = rtt;
    m_offset = offset;
    ++m_updates;
}

bool BoardClient::next(BoardFrame& frame, RenderLayers layers, const VideoReady& ready)
{
    if (m_priming) {
        m_priming = {};
        m_stream->send(Kind::Ready, {});
        m_stream->receive(Kind::Ready, m_data, 15000);
        if (!m_data.empty())
            throw std::runtime_error("Invalid camera startup acknowledgment");
    }
    // Defer further layer changes until the board has acknowledged the
    // request in a video header. No Subscribe can interleave with the probes.
    if (m_video.resync)
        syncClock();
    const bool due = wire::monotonicUs() >= m_nextSync;
    layers.scene &= m_sceneSupported;
    if (!m_probeSent && (due || layers.scene != m_layers.scene || layers.wheels != m_layers.wheels || layers.underbody != m_layers.underbody)) {
        m_stream->send(Kind::Subscribe, wire::subscribe(layers, false, due));
        m_probeSent = due;
        m_layers = layers;
    }
    m_stream->receive(Kind::Video, m_data, m_first ? 5000 : 2000);
    if (m_data.empty())
        return false;
    const auto id = m_video.frameId;
    const auto time = m_video.exposureSeconds;
    const auto codec = m_video.codec;
    const auto epoch = m_video.epoch;
    wire::decodeVideo(m_data, m_config.cameras, m_video, m_separate);
    if (m_video.resync && !m_probeSent)
        throw std::runtime_error("Unsolicited clock update");
    if (!m_first && (m_video.frameId <= id || m_video.exposureSeconds <= time || codec != m_video.codec || m_video.epoch < epoch))
        throw std::runtime_error("Out-of-order camera group or codec change");

    BoardFrame decoded;
    decoded.images.frameId = m_video.frameId;
    decoded.images.exposureSeconds = m_video.exposureSeconds;
    decoded.captureUs = localClock(m_video.captureUs);
    decoded.epoch = m_video.epoch;
    decoded.sourceUs = m_video.sourceUs;
    const auto start = wire::monotonicUs();
    m_decoder->decode(m_video, m_config.cameras, decoded, m_separate ? m_stream.get() : nullptr);
    decoded.decodeMs = (wire::monotonicUs() - start) / 1000.;
    if (ready && decoded.gpu)
        ready(decoded.images.frameId, decoded.gpu);
    m_stream->receive(Kind::Result, m_data, 2000);
    decoded.result = wire::decodeResult(m_data, m_config.vehicle, decoded.images, m_video.layers);
    frame = std::move(decoded);
    m_first = false;
    return true;
}
} // namespace avm
