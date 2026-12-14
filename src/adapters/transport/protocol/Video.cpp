#include "Archive.h"

namespace avm {
namespace wire {
using detail::Archive;
using detail::checkJpeg;
using detail::require;

static void videoFields(Archive& a, Video& v, bool separate = false)
{
    a(v.frameId, v.exposureSeconds, v.captureUs, v.layers.wheels, v.layers.underbody);
    require(
        v.frameId < INT64_MAX && v.exposureSeconds >= 0 && v.captureUs > 0 && v.captureUs < INT64_MAX / 4,
        "Invalid camera group timestamp"
    );
    // Values 0/1 retain the original camera/replay wire representation.
    std::uint32_t format = unsigned(v.codec) | (v.sourceUs ? 2u : 0u) | (v.epoch ? 4u : 0u) | (v.resync ? 8u : 0u)
                           | (v.layers.scene ? 16u : 0u);
    a(format);
    require(format <= 31, "Invalid video format");
    v.layers.scene = format & 16;
    v.resync = format & 8;
    if (format & 4)
        a(v.epoch);
    else
        v.epoch = 0;
    v.codec = VideoCodec(format & 1);
    if (format & 2) {
        a(v.sourceUs);
        require(v.sourceUs > 0 && v.sourceUs < INT64_MAX / 4, "Invalid simulation clock");
    } else
        v.sourceUs = 0;
    if (separate && v.codec == VideoCodec::H264)
        return;
    for (auto& packet : v.packets) {
        a.compressed(packet, MaxCameraBytes);
        if (v.codec == VideoCodec::H264)
            require(
                packet.size() > 4 && !packet[0] && !packet[1] && (packet[2] == 1 || (!packet[2] && packet[3] == 1)),
                "Invalid H.264 Annex B prefix"
            );
    }
}

Bytes videoHeader(Video& video)
{
    Archive a;
    videoFields(a, video, true);
    return std::move(a.output);
}

Bytes cameraTag(std::uint64_t id, unsigned side)
{
    require(side < 4, "Invalid camera index");
    Archive a;
    std::uint32_t index = side;
    a(id, index);
    return std::move(a.output);
}

void checkCameraPacket(const std::uint8_t* data, size_t size, std::uint64_t id, unsigned side)
{
    require(size > CameraTagSize + 4 && size <= CameraTagSize + MaxCameraBytes, "Invalid camera packet size");
    Archive a(data, CameraTagSize);
    std::uint64_t frame;
    std::uint32_t index;
    a(frame, index);
    a.finish();
    require(frame == id && index == side && side < 4, "Mismatched H.264 frame or camera");
    data += CameraTagSize;
    require(!data[0] && !data[1] && (data[2] == 1 || (!data[2] && data[3] == 1)), "Invalid H.264 prefix");
}

Bytes encodeVideo(Video& video)
{
    Archive a;
    size_t bytes = 64;
    for (auto& p : video.packets)
        bytes += p.size();
    a.output.reserve(std::min(bytes, MaxBytes));
    videoFields(a, video);
    return std::move(a.output);
}

void decodeVideo(const Bytes& bytes, const Rig& rig, Video& video, bool separateCameras)
{
    Archive a(bytes);
    videoFields(a, video, separateCameras);
    a.finish();
    if (video.codec == VideoCodec::Jpeg)
        for (int i = 0; i < 4; ++i)
            checkJpeg(cv::Mat(video.packets[i]), rig[i].size);
}
} // namespace wire
} // namespace avm
