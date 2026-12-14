#pragma once
#include "adapters/avm/CalibrationSession.h"
#include "adapters/transport/Channel.h"
#ifdef OSV_HAS_ASCEND
#  include "backends/ascend/AscendCodec.h"
#endif

namespace avm {
struct CaptureOptions
{
    CalibrationOptions online;
    std::vector<std::string> inputs;
    std::string sensors, replay, calibration, profile, telemetry, can, canMap;
    std::string memory = "auto";
    unsigned fps = 30, kbps = 4000, repeats = 1, frames = 0, replayCacheMiB = 0;
    bool unpaced = false, relayAvc = false, priorTerrain = false;

    bool enabled() const
    {
        return !inputs.empty() || !replay.empty() || !sensors.empty();
    }

    void validate() const;
};

struct ResultEncoder
{
    explicit ResultEncoder(bool hardware)
        : hardware(hardware)
    {}

    void compressColor(const cv::Mat& image, wire::Bytes& out, bool parkedPatch, const cv::Mat& mask = {});
    wire::Bytes encode(RenderFrame result, bool compressed, wire::Bytes preparedPatch = {});
    std::uint64_t encoded = 0, reused = 0;
    cv::Mat previousPatch, previousMask;
    wire::Bytes previousJpeg;
    bool hardware;
#ifdef OSV_HAS_ASCEND
    std::array<std::unique_ptr<AscendEncoder>, 2> encoders;
#endif
};

void serve(wire::Channel& channel, unsigned width, bool softwareCodec);
void streamBoard(
    wire::Channel& channel,
    unsigned width,
    bool softwareCodec,
    const CaptureOptions& options,
    wire::Channel* sensorListener = nullptr
);
} // namespace avm
