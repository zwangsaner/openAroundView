#pragma once

#include <functional>

#include "avm/Processor.h"

namespace avm {
namespace wire {
using Bytes = std::vector<std::uint8_t>;
enum class Kind : std::uint32_t
{
    Configure = 1,
    Ready,
    Input,
    Result,
    Error,
    Subscribe,
    Clock,
    Video,
    Camera,
    Sensor
};
constexpr std::size_t MaxBytes = 32 * 1024 * 1024;

// Board capture is a separate session. Video precedes its corresponding Result
// so the head unit can decode while the board is still running the algorithm.
constexpr int ClockSamples = 7;
enum class VideoCodec
{
    H264,
    Jpeg
};

struct Video
{
    std::uint64_t frameId = 0;
    double exposureSeconds = 0;
    std::int64_t captureUs = 0;
    std::int64_t sourceUs = 0; // Optional monotonic timestamp echoed to a co-located HIL display.
    std::uint32_t epoch = 0; // An input discontinuity, independent of continuous video PTS.
    bool resync = false; // Clock probes follow the paired result.
    VideoCodec codec = VideoCodec::H264;
    RenderLayers layers;
    std::array<Bytes, 4> packets;
};

std::int64_t monotonicUs();
Bytes encodeClock(std::int64_t us);
std::int64_t decodeClock(const Bytes& bytes);
Bytes subscribe(RenderLayers layers, bool separateCameras = false, bool sessionUpdates = false);
RenderLayers subscription(const Bytes& bytes, bool* separateCameras = nullptr, bool* sessionUpdates = nullptr);
// Negotiated H.264 sessions send the group header and then four access
// units as each VENC channel finishes. Each carries its own frame and side.
Bytes videoHeader(Video& video);
constexpr size_t CameraTagSize = 12, MaxCameraBytes = 8 * 1024 * 1024;
constexpr std::uint64_t PrimingId = INT64_MAX; // Outside valid Video frame IDs.
Bytes cameraTag(std::uint64_t id, unsigned side);
void checkCameraPacket(const std::uint8_t* data, size_t size, std::uint64_t id, unsigned side);
Bytes encodeVideo(Video& video);
void decodeVideo(const Bytes& bytes, const Rig& rig, Video& video, bool separateCameras = false);

// An independent simulator connection supplies synchronized exposures to
// the same board pipeline as V4L2. The display never receives these packets.
struct SensorGroup
{
    std::uint64_t frameId = 0;
    double exposureSeconds = 0;
    std::int64_t sourceUs = 0;
    std::uint32_t epoch = 0;
    bool h264 = false;
    VehicleSignals telemetry;
};

Bytes encodeSensor(SensorGroup group);
SensorGroup decodeSensor(const Bytes& bytes);

struct Input
{
    ImageSet images;
    VehicleSignals telemetry;
    RenderLayers layers;
    bool jpegLayers = false;
};

// The service only receives algorithm parameters, never local paths or device names.
CoreConfig analysisConfig(const CoreConfig& native, unsigned maxWidth);
Bytes encodeConfig(CoreConfig config);
CoreConfig decodeConfig(const Bytes& bytes);
Bytes encodeInput(
    const ImageSet& images,
    VehicleSignals telemetry,
    const Rig& native,
    const Rig& analysis,
    RenderLayers layers = {},
    bool jpeg = false,
    bool jpegLayers = false
);
// Only metadata and four little-endian lengths, interleaved by sendJpegs.
Bytes jpegHeader(
    const ImageSet& images,
    VehicleSignals telemetry,
    const Rig& analysis,
    RenderLayers layers,
    bool jpegLayers,
    const Frames& encoded
);
// Full-size contiguous NV12 planes are borrowed until sendNv12 returns.
// Scaling is applied independently to luma and interleaved chroma.
Nv12Frames prepareNv12(const ImageSet& images, const Rig& native, const Rig& analysis);
Bytes nv12Header(const ImageSet& images, VehicleSignals telemetry, RenderLayers layers, bool jpegLayers);
// JPEG and NV12 views alias the packet until the slot is recycled.
Input parseInput(unsigned char* data, std::size_t length, const Rig& analysis, Frames& jpeg);
void decodeJpegs(const Frames& jpeg, const Rig& analysis, Frames& images);
using EncodeColor = std::function<void(const cv::Mat&, Bytes&)>;
Input decodeInput(const Bytes& bytes, const Rig& analysis);
Bytes encodeResult(RenderFrame result, const EncodeColor& encoder = {});
RenderFrame
decodeResult(const Bytes& bytes, const VehicleGeometry& geometry, const ImageSet& expected, RenderLayers layers = {});
} // namespace wire
} // namespace avm
