#include "IsaacLiveFeed.h"
#include "adapters/avm/RigCalibration.h"
#include "adapters/avm/VehicleConfig.h"
#include "adapters/transport/Channel.h"
#include <QCommandLineParser>
#include <QCoreApplication>
#include <QFile>
#include <QThread>
#include <opencv2/core.hpp>
#include <iostream>
#include <mutex>
#include <stdexcept>
extern "C" {
#include <libavcodec/avcodec.h>
#include <libswscale/swscale.h>
}

#ifdef OSV_VIDEO_NVDEC
#include "IpcSurfaces.h"
#endif

namespace {
using namespace avm;
using wire::Kind;

void check(int rc, const char *operation) {
    if (rc < 0) {
        char message[AV_ERROR_MAX_STRING_SIZE]{};
        av_strerror(rc, message, sizeof message);
        throw std::runtime_error(std::string(operation) + " failed: " + message);
    }
}

// One context per sensor. Direct RGB -> limited-range BT.601 NV12 conversion,
// with no BGR preview or software decoding on the simulator host.
struct Camera {
    SwsContext *convert = nullptr;
    AVCodecContext *encoder = nullptr;
    AVFrame *frame = nullptr;
    AVPacket *packet = nullptr;
    cv::Size size;
    wire::Bytes bytes;

    ~Camera() {
        av_packet_free(&packet);
        av_frame_free(&frame);
        avcodec_free_context(&encoder);
        sws_freeContext(convert);
    }
    void open(cv::Size shape, int fps, int kbps, bool h264, AVBufferRef *pool) {
        size = shape;
        if ((size.width | size.height) & 1)
            throw std::invalid_argument("Expected an even sensor resolution");
        if (!pool) {
            convert = sws_getContext(size.width, size.height, AV_PIX_FMT_RGB24, size.width, size.height,
                                     AV_PIX_FMT_NV12, SWS_FAST_BILINEAR, nullptr, nullptr, nullptr);
            if (!convert)
                throw std::runtime_error("Cannot create NV12 converter");
        }
        if (!h264) {
            bytes.resize(size.area() * 3 / 2);
            return;
        }
        const auto *codec = avcodec_find_encoder_by_name("h264_nvenc");
        if (!codec)
            throw std::runtime_error("FFmpeg has no h264_nvenc encoder");
        encoder = avcodec_alloc_context3(codec);
        frame = av_frame_alloc();
        packet = av_packet_alloc();
        if (!encoder || !frame || !packet)
            throw std::bad_alloc();
        encoder->width = frame->width = size.width;
        encoder->height = frame->height = size.height;
        encoder->pix_fmt = pool ? AV_PIX_FMT_CUDA : AV_PIX_FMT_NV12;
        frame->format = encoder->pix_fmt;
        if (pool) {
            encoder->hw_frames_ctx = av_buffer_ref(pool);
            frame->hw_frames_ctx = av_buffer_ref(pool);
            if (!encoder->hw_frames_ctx || !frame->hw_frames_ctx)
                throw std::bad_alloc();
        }
        encoder->time_base = {1, fps};
        encoder->framerate = {fps, 1};
        encoder->gop_size = fps;
        encoder->max_b_frames = 0;
        encoder->bit_rate = encoder->rc_max_rate = kbps * 1000;
        encoder->rc_buffer_size = 2 * kbps * 1000 / fps;
        encoder->color_range = AVCOL_RANGE_MPEG;
        encoder->colorspace = AVCOL_SPC_SMPTE170M;
        encoder->flags |= AV_CODEC_FLAG_LOW_DELAY;
        AVDictionary *opts = nullptr;
        av_dict_set(&opts, "preset", "p1", 0);
        av_dict_set(&opts, "tune", "ull", 0);
        av_dict_set(&opts, "profile", "main", 0);
        av_dict_set(&opts, "rc", "cbr", 0);
        av_dict_set(&opts, "zerolatency", "1", 0);
        av_dict_set(&opts, "delay", "0", 0);
        const int rc = avcodec_open2(encoder, codec, &opts);
        av_dict_free(&opts);
        check(rc, "Open H.264 NVENC");
        if (!pool)
            check(av_frame_get_buffer(frame, 64), "Allocate NV12 surface");
    }
    void fromDevice(const IsaacLiveFeed::Surface &view, std::uintptr_t base, int index, std::int64_t id) {
        if (view.width != size.width || view.height != size.height)
            throw std::runtime_error("Wrong IPC image shape");
        const size_t plane = size_t(view.pitch) * view.height;
        frame->data[0] = reinterpret_cast<uchar *>(base + index * plane * 3 / 2);
        frame->data[1] = frame->data[0] + plane;
        frame->linesize[0] = frame->linesize[1] = view.pitch;
        av_buffer_unref(&frame->buf[0]);
        // External storage. The producer must not overwrite this slot until
        // avcodec_receive_packet has returned the matching frame on every side.
        frame->buf[0] = av_buffer_create(frame->data[0], plane * 3 / 2, [](void *, uint8_t *) {},
                                         nullptr, AV_BUFFER_FLAG_READONLY);
        if (!frame->buf[0])
            throw std::bad_alloc();
        encode(id);
    }
    void fromRgb(const cv::Mat &rgb, std::int64_t id) {
        if (rgb.size() != size || rgb.type() != CV_8UC3)
            throw std::runtime_error("Simulator frame does not match sensor calibration");
        const uchar *in[] = {rgb.data, nullptr, nullptr, nullptr};
        const int pitch[] = {int(rgb.step), 0, 0, 0};
        uchar *out[4]{};
        int strides[] = {size.width, size.width, 0, 0};
        if (encoder)
            check(av_frame_make_writable(frame), "Acquire NV12 surface");
        else {
            out[0] = bytes.data();
            out[1] = out[0] + size.area();
        }
        if (sws_scale(convert, in, pitch, 0, size.height, encoder ? frame->data : out,
                      encoder ? frame->linesize : strides) != size.height)
            throw std::runtime_error("Incomplete RGB conversion");
        if (encoder)
            encode(id);
    }
    void encode(std::int64_t id) {
        av_packet_unref(packet); // Previous synchronous send has finished.
        frame->pts = id;
        check(avcodec_send_frame(encoder, frame), "Submit NVENC");
        check(avcodec_receive_packet(encoder, packet), "Receive low-delay NVENC");
        if (packet->pts != id || packet->size <= 4)
            throw std::runtime_error("Reordered NVENC frame");
    }
};

void send(QCommandLineParser &parser) {
    const auto codec = parser.value("uplink");
    const bool h264 = codec == "nvenc";
    const int fps = parser.value("fps").toInt(), kbps = parser.value("bitrate-kbps").toInt();
    bool ok;
    const auto limit = parser.value("frames").toUInt(&ok);
    if (!ok || fps < 1 || fps > 120 || kbps < 128 || kbps > 50000 || (!h264 && codec != "nv12"))
        throw std::invalid_argument("Invalid frame count, frame rate, bitrate or uplink");
    auto config = readVehicleConfig(parser.value("vehicle-config").toStdString()).core;
    QFile calibration(parser.value("calibration"));
    if (!calibration.open(QIODevice::ReadOnly))
        throw std::invalid_argument("Cannot read sensor calibration");
    const auto data = calibration.readAll();
    config.cameras = readRig(data.toStdString(), true);
    IsaacLiveFeed feed(parser.value("live-dir"), data);
    cv::setNumThreads(4);
    const bool gpu = parser.isSet("cuda-frames");
    if (gpu && !h264)
        throw std::invalid_argument("CUDA IPC requires NVENC");
#ifdef OSV_VIDEO_NVDEC
    IpcSurfaces surfaces;
    if (gpu)
        surfaces.open();
#else
    if (gpu)
        throw std::invalid_argument("Build with CUDA support to use --cuda-frames");
#endif
    std::array<Camera, 4> cameras;
    for (int i = 0; i < 4; ++i) {
        std::shared_ptr<AVBufferRef> pool;
#ifdef OSV_VIDEO_NVDEC
        if (gpu)
            pool.reset(surfaces.frames(config.cameras[i].size), [](AVBufferRef *p) { av_buffer_unref(&p); });
#endif
        cameras[i].open(config.cameras[i].size, fps, kbps, h264, pool.get());
    }
    auto stream = wire::Channel::connectTo(parser.value("target").toStdString());
    stream->send(Kind::Configure, wire::encodeConfig(config));
    stream->send(Kind::Subscribe, {uchar(h264), uchar(fps)});
    wire::Bytes response;
    stream->receive(Kind::Ready, response, 30000);
    if (!response.empty())
        throw std::runtime_error("Unexpected sensor handshake");

    std::uint64_t count = 0, bytes = 0, previous = 0, gaps = 0;
    std::int64_t first = 0, last = 0, preparation = 0, previousSource = 0;
    auto deadline = wire::monotonicUs() + 8000000;
    while (!limit || count < limit) {
        IsaacLiveFeed::Frame frame;
        QString status;
        const auto state = feed.poll(frame, status);
        if (state == IsaacLiveFeed::Result::Closed)
            break;
        if (state == IsaacLiveFeed::Result::Unavailable || state == IsaacLiveFeed::Result::Unchanged) {
            if (wire::monotonicUs() >= deadline)
                throw std::runtime_error("Timed out waiting for synchronized Isaac images: " + status.toStdString());
            QThread::usleep(gpu ? 150 : 500);
            continue;
        }
        if (count && state == IsaacLiveFeed::Result::SessionStarted)
            throw std::runtime_error("Simulator restarted, reconnect the board session");
        wire::SensorGroup group;
        group.frameId = frame.frameId;
        group.exposureSeconds = frame.exposureSeconds;
        group.telemetry = std::move(frame.telemetry);
        group.sourceUs = feed.sourceUs();
        group.epoch = feed.epoch();
        group.h264 = h264;
        const auto now = wire::monotonicUs();
        if (group.sourceUs <= previousSource || group.sourceUs > now || now - group.sourceUs > 2000000)
            throw std::runtime_error("Invalid or stale simulator timestamp");
        std::uintptr_t base = 0;
#ifdef OSV_VIDEO_NVDEC
        if (gpu)
            base = surfaces.map(feed.surface());
#endif
        stream->send(Kind::Sensor, wire::encodeSensor(group));
        // Send each consecutive ready prefix while the other NVENC channels
        // are still encoding. Only one worker writes the socket at a time.
        std::mutex dispatch;
        std::array<bool, 4> available{};
        unsigned next = 0;
        std::int64_t encoded = 0;
        cv::parallel_for_(cv::Range(0, 4), [&](const cv::Range &r) {
            for (int i = r.start; i < r.end; ++i) {
                if (base)
                    cameras[i].fromDevice(feed.surface(), base, i, group.frameId);
                else
                    cameras[i].fromRgb(frame.rgb[i], group.frameId);
                const auto completed = wire::monotonicUs();
                std::lock_guard<std::mutex> lock(dispatch);
                encoded = std::max(encoded, completed);
                available[i] = true;
                while (next < cameras.size() && available[next]) {
                    const auto &camera = cameras[next];
                    const PacketView view = h264 ? PacketView{camera.packet->data, size_t(camera.packet->size)}
                                                 : PacketView{camera.bytes.data(), camera.bytes.size()};
                    stream->sendCamera(group.frameId, next, &view, 1);
                    bytes += view.size;
                    ++next;
                }
            }
        });
        preparation += encoded - group.sourceUs;
        stream->receive(Kind::Ready, response, 4000);
        if (!response.empty())
            throw std::runtime_error("Unexpected sensor credit");
        last = wire::monotonicUs();
        if (!count)
            first = last;
        else
            gaps += group.frameId - previous - 1;
        previous = group.frameId;
        previousSource = group.sourceUs;
        ++count;
        deadline = last + 2500000;
        if (count == 1 || count % 60 == 0)
            std::cout << "HIL group=" << count << " source=" << previous << " gear="
                      << char(group.telemetry.gear.value) << " speed=" << group.telemetry.speedKmh.value
                      << " steering=" << group.telemetry.frontWheelDeg.value << std::endl;
    }
    stream->send(Kind::Sensor, {}); // Explicit, clean end of this sensor session.
    if (!count || (limit && count != limit))
        throw std::runtime_error("Incomplete HIL run");
    std::cout << "HIL uplink=" << codec.toStdString() << " cuda_ipc=" << gpu << " groups=" << count << " source_gaps=" << gaps
              << " bytes=" << bytes << " source_to_encoded_ms=" << preparation / (1000. * count);
    if (count > 1 && last > first)
        std::cout << " fps=" << (count - 1) * 1e6 / (last - first);
    std::cout << std::endl;
}
} // namespace

int main(int argc, char **argv) {
    QCoreApplication app(argc, argv);
    QCommandLineParser parser;
    parser.addHelpOption();
    parser.addOptions({{"live-dir", "Isaac Sim shared directory", "dir"},
                       {"cuda-frames", "Consume GPU NV12 surfaces from the local simulator"},
                       {"target", "Board sensor input IPv4:port", "endpoint"},
                       {"calibration", "Sensor calibration", "file"},
                       {"vehicle-config", "Vehicle profile", "file"},
                       {"frames", "Stop after N transmitted groups", "N", "0"},
                       {"fps", "Nominal sensor FPS", "N", "30"},
                       {"bitrate-kbps", "Per-camera NVENC bitrate", "N", "6000"},
                       {"uplink", "nvenc or raw nv12", "codec", "nvenc"}});
    parser.process(app);
    try {
        if (parser.value("live-dir").isEmpty() || parser.value("target").isEmpty())
            throw std::invalid_argument("Expected --live-dir and --target");
        send(parser);
    } catch (const std::exception &error) {
        std::cerr << "HIL sender: " << error.what() << std::endl;
        return 1;
    }
}
