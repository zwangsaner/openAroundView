#pragma once

#include "Assistance.h"
#include "FrameState.h"
#include "Projection.h"
#include <functional>

namespace avm {
enum class TerrainDetail { Standard, NearVehicle };

struct CoreConfig {
    Rig cameras;
    VehicleGeometry vehicle;
    ParkingGuideConfig guides;
    ParkingConfig parking;
    AssistanceConfig assistance;
    SceneMode sceneMode = SceneMode::Active;
    TerrainDetail terrainDetail = TerrainDetail::Standard;
    double maxSignalAgeSeconds = .5;
    unsigned balanceIntervalFrames = 10;
    // Trusted local storage only. Never read from a remote configuration.
    std::string projectionCacheDirectory;

    // Also used by profile loaders before calibration is available.
    void validateParameters() const;
};

struct FrameResult : FrameState {
    // Read-only views of reusable buffers. Clone before retaining across process() or reset().
    cv::Mat bird, coverage, terrain, terrainKnown;
};

// One instance per vehicle and capture session. Call reset() before restarting the clock.
class Processor {
  public:
    explicit Processor(const CoreConfig &config, std::shared_ptr<RemapBackend> backend = {});
    Processor(const Processor &) = delete;
    Processor &operator=(const Processor &) = delete;
    FrameResult process(const ImageSet &images, const VehicleSignals &telemetry);
    // Same state advance as process(). The bird grid is borrowed until the next call.
    RenderFrame processForDisplay(const ImageSet &images, const VehicleSignals &telemetry, RenderLayers layers = {});
    // Publish once as soon as the requested layers are ready. The callback
    // runs synchronously and must not re-enter this processor. All history
    // updates finish before the function returns, even for a metadata-only frame.
    // With priorTerrain, sample the existing atlas at the CURRENT pose before
    // committing this exposure's near-vehicle observations. Applies to BGR inputs.
    void publishForDisplay(const ImageSet &images, const VehicleSignals &telemetry, RenderLayers layers,
                           const std::function<void(RenderFrame)> &ready, bool priorTerrain = false);
    // Read-only projection of the historical atlas using this exposure's
    // signals. No image dependency. The caller must pair it with the same group.
    void priorTerrain(double time, const VehicleSignals &telemetry, cv::Mat &color, cv::Mat &known) const;
    void reset();
    // Between frames only. Prepare with the same vehicle and source sizes.
    // Receives the old projection for rollback. Invalidates borrowed images.
    void exchangeProjection(std::unique_ptr<Panorama> &prepared);

    // On-demand projections for clients displaying the most recent frame.
    Panorama &panorama() { return *m_panorama; }
    void terrainPatch(const cv::Rect &area, cv::Mat &image, cv::Mat &known) const {
        m_assistance.terrainPatch(area, image, known);
    }

  private:
    struct FramePlan;
    FrameResult advance(const ImageSet &images, const VehicleSignals &telemetry, const FramePlan &plan);
    void sampleTerrain(const Frames &frames);
    const CoreConfig m_config;
    std::unique_ptr<Panorama> m_panorama;
    Assistance m_assistance;
    ParkingSignals m_parking;
    std::vector<GuideSample> m_staticFront, m_staticRear;
    double m_lastTime = -1;
    std::uint64_t m_lastId = 0;
    TerrainObservation m_terrain;
};

} // namespace avm
