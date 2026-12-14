#pragma once
#include "Types.h"

namespace avm {
// Keep the diagnostic map across a stop. Renderers retire its occluded cells
// separately, without changing the motion budget or vehicle pose.
constexpr double ParkedHistoryLimitSeconds = 30;
constexpr double ParkedFadeSeconds = 10;

struct TerrainObservation {
    cv::Rect area; // Bounds in the standard bird grid, including at higher sampling densities.
    int scale = 1;
    cv::Mat image, coverage;
};

struct AssistanceConfig {
    float laneSpeedKmh = 50;
    float movingMaxSpeedKmh = 12;
    float blindDistanceM = 6;
    double terrainHistorySeconds = 12; // Moving-time budget, slowed during creep to cover a full vehicle pass.
};

class SceneObservation;
class Assistance {
  public:
    explicit Assistance(float laneSpeed = 50.0f, const VehicleGeometry &geometry = {});
    Assistance(const AssistanceConfig &config, const VehicleGeometry &geometry);
    ~Assistance();
    Assistance(const Assistance &);
    Assistance &operator=(const Assistance &);
    Assistance(Assistance &&) noexcept;
    Assistance &operator=(Assistance &&) noexcept;
    void reset();
    Alerts update(const cv::Mat &ground, const cv::Mat &coverage, const Vehicle &v, double time,
                  const TerrainObservation *detail = nullptr, bool exportTerrain = true);
    const cv::Mat &terrain() const { return m_history; }
    const cv::Mat &knownTerrain() const { return m_known; }
    // The requested bounds use the standard bird grid. The returned pixels use the history density.
    void terrainPatch(const cv::Rect &area, cv::Mat &image, cv::Mat &known, bool forDisplay = false) const;
    VehiclePose pose() const;
    HistoryState historyState() const;
    double wheelAngle() const;

  private:
    friend class Processor;
    void invalidateProjection();
    Alerts assess(const cv::Mat &ground, const cv::Mat &coverage, const Vehicle &v, double time,
                  const TerrainObservation *detail, bool exportTerrain, bool deferDetail, SceneObservation scene);
    bool trackMotion(const Vehicle &v) const { return v.speed <= m_config.movingMaxSpeedKmh; }
    bool trackLane(const Vehicle &v) const { return v.valid && v.speed >= m_config.laneSpeedKmh && v.gear == 'D'; }
    cv::Mat sceneMotion(const Vehicle &v, double time) const;
    void finishObservation(const cv::Mat &bird, const cv::Mat &coverage, const TerrainObservation &detail,
                           const GroundScene &scene);
    void priorTerrain(const Vehicle &vehicle, double time, const cv::Mat &coverage,
                      const TerrainObservation &detail, cv::Mat &color, cv::Mat &known) const;

    struct State;
    std::unique_ptr<State> m_state;
    cv::Mat m_history, m_known;
    AssistanceConfig m_config;
    VehicleGeometry m_geometry;
};
} // namespace avm
