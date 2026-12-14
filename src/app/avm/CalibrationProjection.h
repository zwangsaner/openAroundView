#pragma once

#include "adapters/avm/CalibrationSession.h"
#include <chrono>
#include <future>

namespace avm {
// One CPU map build in flight, one saved survey for immediate rollback.
// The worker never touches a frame, processor, session or device backend.
class CalibrationProjection {
  public:
    CalibrationProjection(const CoreConfig &config, std::shared_ptr<RemapBackend> backend)
        : m_vehicle(config.vehicle), m_interval(config.balanceIntervalFrames),
          m_detail(config.terrainDetail), m_backend(backend) {}
    void observe(CalibrationSession &session, Processor &processor, const ImageSet &images,
                 const VehicleSignals &signals);
    void prepare(const CalibrationCandidate *candidate, View view);
    void waitForReplay(std::chrono::steady_clock::time_point deadline) const;
    void reset(Processor &processor);

  private:
    ProjectionState poll(const CalibrationCandidate *candidate);
    VehicleGeometry m_vehicle;
    unsigned m_interval;
    TerrainDetail m_detail;
    std::shared_ptr<RemapBackend> m_backend;
    std::future<std::unique_ptr<Panorama>> m_build;
    std::unique_ptr<Panorama> m_ready, m_survey;
    std::uint64_t m_revision = 0;
    enum class Job { Idle, Building, Ready, Failed };
    Job m_job = Job::Idle;
    std::array<cv::Size, 4> m_sizes{};
};
} // namespace avm
