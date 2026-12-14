#include "AvcArchive.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <opencv2/imgproc.hpp>
extern "C"
{
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libswscale/swscale.h>
}

namespace osv {
namespace {
namespace fs = std::filesystem;
constexpr AVRational ticks{1, 90000};

void check(int status, const char* op)
{
    if (status < 0)
        throw std::runtime_error(std::string("H.264 DVR: ") + op);
}

bool independent(const std::pair<const uint8_t*, size_t>& unit)
{
    auto [data, n] = unit;
    bool sps = false, pps = false, idr = false;
    for (size_t i = 3; i < n; i++) {
        if (data[i - 3] || data[i - 2] || data[i - 1] != 1)
            continue;
        int type = data[i] & 31;
        if (type == 7)
            sps = true;
        if (type == 8)
            pps = true;
        if (type == 5)
            idr = true;
    }
    return sps && pps && idr;
}

void reserve(const fs::path& dir)
{
    // Limit only the independent compressed archive, never unrelated files.
    std::vector<fs::path> segments;
    uint64_t used = 0;
    for (auto& entry : fs::directory_iterator(dir)) {
        if (!entry.is_symlink() && entry.is_regular_file() && AvcWriter::recognizes(entry.path().filename())) {
            used += entry.file_size();
            segments.push_back(entry.path());
        }
    }
    std::sort(segments.begin(), segments.end());
    constexpr uint64_t limit = 1024ull * 1024 * 1024, margin = 256ull * 1024 * 1024;
    for (const auto& path : segments) {
        if (used + margin <= limit && fs::space(dir).available > margin)
            break;
        used -= fs::file_size(path);
        fs::remove(path);
    }
    if (fs::space(dir).available <= margin)
        throw std::runtime_error("DVR storage full");
}
} // namespace

struct AvcWriter::Segment
{
    AVFormatContext* out = nullptr;
    std::string partial, final;
    double start = 0, last = -1;
    int64_t bytes = 0;

    ~Segment()
    {
        if (out) {
            if (out->pb)
                avio_closep(&out->pb);
            avformat_free_context(out);
        }
        if (!partial.empty()) {
            std::error_code ec;
            fs::remove(partial, ec);
        }
    }

    void open(const std::string& dir, double seconds, cv::Size size)
    {
        reserve(dir);
        auto id =
            std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::system_clock::now().time_since_epoch())
                .count();
        final = dir + "/osv-avc-" + std::to_string(id) + ".ts";
        partial = final + ".part";
        check(avformat_alloc_output_context2(&out, nullptr, "mpegts", partial.c_str()), "output format");
        for (int i = 0; i < 4; i++) {
            auto* stream = avformat_new_stream(out, nullptr);
            if (!stream)
                throw std::bad_alloc();
            stream->time_base = ticks;
            stream->codecpar->codec_type = AVMEDIA_TYPE_VIDEO;
            stream->codecpar->codec_id = AV_CODEC_ID_H264;
            stream->codecpar->width = size.width;
            stream->codecpar->height = size.height;
        }
        check(avio_open(&out->pb, partial.c_str(), AVIO_FLAG_WRITE), "open");
        check(avformat_write_header(out, nullptr), "header");
        start = seconds;
    }
};

AvcWriter::AvcWriter(std::string dir)
    : directory(std::move(dir))
{}

AvcWriter::~AvcWriter()
{
    try {
        finish();
    } catch (...) {}
}

bool AvcWriter::recognizes(const std::string& name)
{
    return name.size() == 27 && name.compare(0, 8, "osv-avc-") == 0 && name.find_first_not_of("0123456789", 8) == 24
           && name.substr(24) == ".ts";
}

bool AvcWriter::append(const avm::BoardClient::AccessUnits& units, double time, cv::Size size)
{
    const bool key = std::all_of(units.begin(), units.end(), independent);
    bool saved = false;
    if (active
        && (time <= active->last || (key && (time - active->start >= 60 || active->bytes > 192 * 1024 * 1024))
            || active->bytes > 245 * 1024 * 1024))
        saved = finish();
    if (!active) {
        if (!key)
            return saved;
        auto part = std::make_unique<Segment>();
        part->open(directory, time, size);
        active = std::move(part);
    }
    try {
        for (int i = 0; i < 4; i++) {
            const auto [data, n] = units[i];
            if (!data || !n || n > avm::wire::MaxCameraBytes)
                throw std::runtime_error("Missing H.264 camera packet");
            AVPacket packet{};
            packet.stream_index = i;
            packet.data = const_cast<uint8_t*>(data);
            packet.size = int(n);
            packet.pts = packet.dts = std::llround((time - active->start) * 90000);
            if (key)
                packet.flags = AV_PKT_FLAG_KEY;
            check(av_write_frame(active->out, &packet), "write");
            active->bytes += n;
        }
        active->last = time;
    } catch (...) {
        active.reset();
        throw;
    }
    return saved;
}

bool AvcWriter::finish()
{
    if (!active)
        return false;
    auto part = std::move(active);
    check(av_write_trailer(part->out), "trailer");
    check(avio_closep(&part->out->pb), "close");
    fs::rename(part->partial, part->final);
    return true;
}

// Decode only during parked playback. All four tracks must agree on PTS.
struct AvcPlayer::Reader
{
    AVFormatContext* in = nullptr;
    AVCodecContext* decoders[4]{};
    SwsContext* conversion[4]{};
    AVPacket* packet = av_packet_alloc();
    AVFrame* frame = av_frame_alloc();
    double last = -1, displayed = -1;

    ~Reader()
    {
        for (auto& decoder : decoders)
            avcodec_free_context(&decoder);
        for (auto* ctx : conversion)
            sws_freeContext(ctx);
        av_packet_free(&packet);
        av_frame_free(&frame);
        avformat_close_input(&in);
    }

    void open(const std::string& file)
    {
        check(avformat_open_input(&in, file.c_str(), av_find_input_format("mpegts"), nullptr), "read");
        check(avformat_find_stream_info(in, nullptr), "streams");
        if (in->nb_streams != 4 || in->duration <= 0)
            throw std::runtime_error("Invalid four-camera recording");
        for (unsigned i = 0; i < 4; ++i) {
            auto* p = in->streams[i]->codecpar;
            if (p->codec_id != AV_CODEC_ID_H264 || p->width <= 0 || p->height <= 0 || p->width > 8192
                || p->height > 8192)
                throw std::runtime_error("Invalid video track");
            auto* codec = avcodec_find_decoder(p->codec_id);
            auto*& decoder = decoders[i];
            decoder = avcodec_alloc_context3(codec);
            if (!decoder || !packet || !frame)
                throw std::bad_alloc();
            check(avcodec_parameters_to_context(decoder, p), "parameters");
            decoder->thread_count = 1;
            decoder->max_pixels = 8192 * 8192;
            check(avcodec_open2(decoder, codec, nullptr), "decoder");
        }
    }
};

AvcPlayer::AvcPlayer(const std::string& path)
    : video(new Reader)
{
    video->open(path);
}

AvcPlayer::~AvcPlayer() = default;

float AvcPlayer::duration() const
{
    return float(video->in->duration) / AV_TIME_BASE;
}

bool AvcPlayer::read(float position, avm::Frames& output)
{
    auto& v = *video;
    if (position >= v.last && (position - v.last < .001 || position - v.displayed < .015))
        return false;
    if (position < v.last) {
        // TS seeks need a common IDR on all tracks. Rewind to the aligned
        // segment boundary instead of publishing a partially decoded group.
        check(avio_seek(v.in->pb, 0, SEEK_SET) < 0 ? -1 : 0, "rewind");
        avformat_flush(v.in);
        for (auto* ctx : v.decoders)
            avcodec_flush_buffers(ctx);
        v.last = -1;
    }
    int mask = 0;
    int64_t stamp = AV_NOPTS_VALUE;
    while (av_read_frame(v.in, v.packet) >= 0) {
        const int i = v.packet->stream_index;
        if (i < 0 || i >= 4) {
            av_packet_unref(v.packet);
            continue;
        }
        auto* codec = v.decoders[i];
        auto sent = avcodec_send_packet(codec, v.packet);
        av_packet_unref(v.packet);
        check(sent, "packet");
        auto* frame = v.frame;
        const int received = avcodec_receive_frame(codec, frame);
        if (received == AVERROR(EAGAIN))
            continue;
        check(received, "decode");
        const auto time = av_rescale_q(frame->pts, v.in->streams[i]->time_base, ticks);
        const double seconds = double(time) / 90000. - double(v.in->start_time) / AV_TIME_BASE;
        if (seconds + .018 < position && seconds + .05 < duration())
            continue;
        if (stamp != time) {
            mask = 0;
            stamp = time;
        }
        auto*& ctx = v.conversion[i];
        ctx = sws_getCachedContext(
            ctx,
            frame->width,
            frame->height,
            AVPixelFormat(frame->format),
            640,
            360,
            AV_PIX_FMT_BGR24,
            SWS_BILINEAR,
            nullptr,
            nullptr,
            nullptr
        );
        output[i].create(360, 640, CV_8UC3);
        uint8_t* planes[] = {output[i].data, nullptr, nullptr, nullptr};
        int strides[] = {int(output[i].step), 0, 0, 0};
        if (!ctx || sws_scale(ctx, frame->data, frame->linesize, 0, frame->height, planes, strides) != 360)
            throw std::runtime_error("Video conversion failed");
        mask |= 1 << i;
        if (mask == 15) {
            v.last = position;
            v.displayed = seconds;
            return true;
        }
    }
    return false;
}
} // namespace osv
