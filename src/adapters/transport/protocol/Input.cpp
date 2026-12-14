#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "Archive.h"

namespace avm {
namespace wire {
using detail::Archive;
using detail::cameraBytes;
using detail::checkJpeg;
using detail::decodeJpeg;
using detail::require;
using detail::transferSignals;

static void inputHeader(
    Archive& a,
    const ImageSet& images,
    VehicleSignals& telemetry,
    RenderLayers layers,
    bool jpeg,
    bool jpegLayers,
    bool nv12 = false
)
{
    auto id = images.frameId;
    auto time = images.exposureSeconds;
    std::uint8_t flags = (jpeg ? 1 : 0) | (jpegLayers ? 2 : 0) | (nv12 ? 4 : 0) | (layers.scene ? 8 : 0);
    a(id, time, layers.wheels, layers.underbody, flags);
    transferSignals(a, telemetry);
}

Bytes jpegHeader(
    const ImageSet& images,
    VehicleSignals telemetry,
    const Rig& analysis,
    RenderLayers layers,
    bool jpegLayers,
    const Frames& encoded
)
{
    Archive a;
    require(!images.isNv12(), "Cannot combine MJPEG and NV12");
    inputHeader(a, images, telemetry, layers, true, jpegLayers);
    size_t total = a.output.size() + encoded.size() * sizeof(std::uint32_t);
    for (size_t i = 0; i < encoded.size(); ++i) {
        const auto& packet = encoded[i];
        require(packet.total() <= MaxBytes - total, "MJPEG packet group too large");
        checkJpeg(packet, analysis[i].size);
        total += packet.total();
        std::uint32_t length = packet.total();
        a(length);
    }
    return std::move(a.output);
}

Nv12Frames prepareNv12(const ImageSet& images, const Rig& native, const Rig& analysis)
{
    require(images.isNv12(), "Expected NV12 inputs");
    Nv12Frames result;
    for (size_t i = 0; i < result.size(); ++i) {
        const auto& src = images.nv12[i];
        const auto shape = analysis[i].size;
        require(src.y.size() == native[i].size, "NV12 input differs from calibration");
        require(
            shape.width > 0 && shape.height > 0 && !(shape.width % 2 || shape.height % 2),
            "Choose an analysis width giving even NV12 dimensions"
        );
        if (shape == src.y.size()) {
            result[i].owner = src.owner;
            result[i].y = src.y.isContinuous() ? src.y : src.y.clone();
            result[i].uv = src.uv.isContinuous() ? src.uv : src.uv.clone();
        } else {
            cv::resize(src.y, result[i].y, shape, 0, 0, cv::INTER_AREA);
            cv::resize(src.uv, result[i].uv, shape / 2, 0, 0, cv::INTER_AREA);
        }
    }
    return result;
}

Bytes nv12Header(const ImageSet& images, VehicleSignals telemetry, RenderLayers layers, bool jpegLayers)
{
    Archive a;
    inputHeader(a, images, telemetry, layers, false, jpegLayers, true);
    a.alignNv12();
    return std::move(a.output);
}

Bytes encodeInput(
    const ImageSet& images,
    VehicleSignals telemetry,
    const Rig& native,
    const Rig& analysis,
    RenderLayers layers,
    bool jpeg,
    bool jpegLayers
)
{
    Archive a;
    if (images.isNv12()) {
        if (jpeg)
            return encodeInput(images.asBgr(), telemetry, native, analysis, layers, true, jpegLayers);
        auto frames = prepareNv12(images, native, analysis);
        a.output = nv12Header(images, telemetry, layers, jpegLayers);
        a.output.reserve(a.output.size() + cameraBytes(analysis) / 2);
        for (auto& frame : frames) {
            a.image(frame.y, frame.y.size(), CV_8U);
            a.image(frame.uv, frame.uv.size(), CV_8UC2);
        }
        return std::move(a.output);
    }
    const auto resized = [&](size_t i) {
        const auto& src = images.bgr[i];
        const auto expected = native[i].size;
        require(
            !src.empty() && src.type() == CV_8UC3
                && int64_t(src.cols) * expected.height == int64_t(src.rows) * expected.width,
            "Invalid BGR8 frame or calibration aspect ratio"
        );
        cv::Mat image = src;
        if (src.size() != analysis[i].size)
            cv::resize(src, image, analysis[i].size, 0, 0, cv::INTER_AREA);
        return image;
    };
    a.output.reserve((jpeg ? cameraBytes(analysis) / 8 : cameraBytes(analysis)) + 4096);
    inputHeader(a, images, telemetry, layers, jpeg, jpegLayers);
    if (jpeg) {
        std::array<Bytes, 4> encoded;
        cv::parallel_for_(cv::Range(0, 4), [&](const cv::Range& range) {
            for (int i = range.start; i < range.end; ++i)
                require(
                    cv::imencode(".jpg", resized(i), encoded[i], {cv::IMWRITE_JPEG_QUALITY, 90}),
                    "JPEG encode failed"
                );
        });
        for (auto& packet : encoded)
            a.compressed(packet);
    } else {
        for (size_t i = 0; i < images.bgr.size(); ++i) {
            auto image = resized(i);
            a.image(image, analysis[i].size, CV_8UC3);
        }
    }
    return std::move(a.output);
}

Input parseInput(unsigned char* data, size_t length, const Rig& analysis, Frames& jpeg)
{
    Archive a(data, length);
    Input frame;
    std::uint8_t flags = 0;
    a(frame.images.frameId, frame.images.exposureSeconds, frame.layers.wheels, frame.layers.underbody, flags);
    require(flags <= 15 && !((flags & 1) && (flags & 4)), "Invalid image flags");
    frame.layers.scene = flags & 8;
    frame.jpegLayers = flags & 2;
    transferSignals(a, frame.telemetry);
    if (flags & 4)
        a.alignNv12();
    jpeg = {};
    for (int i = 0; i < 4; ++i) {
        if (flags & 1) {
            jpeg[i] = a.jpegView();
            checkJpeg(jpeg[i], analysis[i].size);
        } else if (flags & 4)
            frame.images.nv12[i] = a.nv12View(analysis[i].size);
        else
            a.image(frame.images.bgr[i], analysis[i].size, CV_8UC3);
    }
    a.finish();
    return frame;
}

void decodeJpegs(const Frames& jpeg, const Rig& analysis, Frames& images)
{
    cv::parallel_for_(cv::Range(0, 4), [&](const cv::Range& range) {
        for (int i = range.start; i < range.end; ++i)
            images[i] = decodeJpeg(jpeg[i], analysis[i].size);
    });
}

Input decodeInput(const Bytes& bytes, const Rig& analysis)
{
    Frames jpeg;
    auto frame = parseInput(const_cast<uchar*>(bytes.data()), bytes.size(), analysis, jpeg);
    if (!jpeg[0].empty())
        decodeJpegs(jpeg, analysis, frame.images.bgr);
    if (frame.images.isNv12())
        frame.images = frame.images.asBgr(); // No borrowed views escape decodeInput.
    return frame;
}
} // namespace wire
} // namespace avm
