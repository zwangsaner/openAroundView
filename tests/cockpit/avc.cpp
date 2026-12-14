#include <filesystem>
#include <iostream>

#include "runtime/AvcArchive.h"
extern "C"
{
#include <libavcodec/avcodec.h>
#include <libavutil/opt.h>
}
#define CHECK(x)                          \
    do {                                  \
        if (!(x))                         \
            throw std::runtime_error(#x); \
    } while (0)
int main()
try {
    const AVCodec* codec = avcodec_find_encoder_by_name("libx264");
    if (!codec)
        return 77;
    char path[] = "/tmp/osv-avc-test.XXXXXXXX";
    CHECK(mkdtemp(path));
    auto* ctx = avcodec_alloc_context3(codec);
    auto* frame = av_frame_alloc();
    auto* packet = av_packet_alloc();
    CHECK(ctx && frame && packet);
    frame->width = ctx->width = 320;
    frame->height = ctx->height = 180;
    ctx->time_base = {1, 30};
    ctx->gop_size = 15;
    ctx->max_b_frames = 0;
    frame->format = ctx->pix_fmt = AV_PIX_FMT_YUV420P;
    av_opt_set(ctx->priv_data, "tune", "zerolatency", 0);
    CHECK(avcodec_open2(ctx, codec, nullptr) == 0);
    CHECK(av_frame_get_buffer(frame, 32) == 0);
    osv::AvcWriter writer(path);
    for (int i = 0; i < 60; ++i) {
        CHECK(av_frame_make_writable(frame) == 0);
        for (int plane = 0; plane < 3; ++plane)
            std::memset(frame->data[plane], plane ? 128 : 24 + 3 * i, frame->linesize[plane] * (plane ? 90 : 180));
        frame->pts = i;
        CHECK(avcodec_send_frame(ctx, frame) == 0 && avcodec_receive_packet(ctx, packet) == 0);
        avm::BoardClient::AccessUnits units;
        units.fill({packet->data, size_t(packet->size)});
        writer.append(units, i / 30., {320, 180});
        av_packet_unref(packet);
    }
    av_packet_free(&packet);
    av_frame_free(&frame);
    avcodec_free_context(&ctx);
    CHECK(writer.finish());
    for (auto& file : std::filesystem::directory_iterator(path)) {
        CHECK(osv::AvcWriter::recognizes(file.path().filename()));
        osv::AvcPlayer film(file.path());
        CHECK(film.duration() > 1.8);
        avm::Frames frames;
        CHECK(film.read(0, frames));
        auto first = cv::mean(frames[0])[0];
        CHECK(film.read(1.72f, frames));
        for (auto& img : frames)
            CHECK(cv::mean(img)[0] > first + 100);
        CHECK(film.read(.05f, frames) && cv::mean(frames[2])[0] < first + 20);
    }
    std::filesystem::remove_all(path);
    return 0;
} catch (const std::exception& e) {
    std::cerr << "FAIL " << e.what() << std::endl;
    return 1;
}
