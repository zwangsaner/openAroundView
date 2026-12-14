#pragma once
#include "Channel.h"
#include "adapters/VideoPlanes.h"

namespace avm {
struct BoardFrame
{
    ImageSet images;
    VideoPlanes planes;
    GpuVideo gpu;
    RenderFrame result;
    std::int64_t captureUs = 0; // Estimated in receiver steady-clock coordinates.
    std::uint32_t epoch = 0;
    std::int64_t sourceUs = 0; // Simulator clock, valid on the simulator host only.
    double decodeMs = 0;
};

// A fresh connection also starts four fresh reference-picture histories.
// Only one thread at a time may call next(). A failed session must be replaced.
// GPU groups retain decoder surfaces. Keep only the currently displayed group
// while receiving the next one, and release views before resetting a session.
class BoardClient
{
public:
    // A nonnegative CUDA ordinal requires actual NVDEC output, with no CPU fallback.
    BoardClient(const std::string& address, const CoreConfig& local, RenderLayers layers, int cudaDevice = -1);
    ~BoardClient();

    // Optional synthetic IDRs for establishing the GPU resources. No source
    // frame has been acquired yet. next() acknowledges the startup barrier.
    const GpuVideo& primingVideo() const
    {
        return m_priming;
    }

    // Optional synchronous notice: queue a GPU upload while the paired Result
    // is still in flight. A client may display it only after next() succeeds.
    using VideoReady = std::function<void(std::uint64_t, const GpuVideo&)>;
    bool next(BoardFrame& frame, RenderLayers layers, const VideoReady& ready = {});

    // Valid after a successful next() until the next receive. The consumer
    // must finish using these borrowed Annex B access units before advancing.
    using AccessUnits = std::array<std::pair<const std::uint8_t*, std::size_t>, 4>;
    AccessUnits accessUnits() const;

    double clockRttMs() const
    {
        return m_rtt / 1000.;
    }

    unsigned clockUpdates() const { return m_updates; }
    double clockDriftPpm() const { return m_rate * 1e6; }

    wire::VideoCodec codec() const
    {
        return m_video.codec;
    }

private:
    void syncClock();
    std::int64_t localClock(std::int64_t boardUs) const;
    struct Decoder;
    std::unique_ptr<Decoder> m_decoder;
    std::unique_ptr<wire::Channel> m_stream;
    CoreConfig m_config;
    wire::Bytes m_data;
    wire::Video m_video;
    GpuVideo m_priming;
    RenderLayers m_layers;
    bool m_sceneSupported = true;
    std::int64_t m_offset = 0, m_rtt = INT64_MAX, m_anchor = 0, m_nextSync = 0;
    unsigned m_updates = 0;
    double m_rate = 0;
    bool m_probeSent = false;
    bool m_first = true, m_separate = false;
};
} // namespace avm
