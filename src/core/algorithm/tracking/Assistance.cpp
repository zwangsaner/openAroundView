#include "avm/Assistance.h"

#include "../history/TerrainAtlas.h"
#include "../scene/GroundScene.h"
#include "LaneTracker.h"
#include "MotionDetector.h"
#include "Odometry.h"
#include "avm/FrameState.h"

namespace avm {
struct Assistance::State
{
    State(const VehicleGeometry& geometry, double budget)
        : atlas(geometry, budget),
          motion(geometry.grid)
    {}

    Odometry odometry;
    TerrainAtlas atlas;
    MotionDetector motion;
    LaneTracker lanes;
};

Assistance::Assistance(float laneSpeed, const VehicleGeometry& geometry)
    : Assistance(AssistanceConfig(), geometry)
{
    m_config.laneSpeedKmh = laneSpeed;
}

Assistance::Assistance(const AssistanceConfig& config, const VehicleGeometry& geometry)
    : m_state(new State(geometry, config.terrainHistorySeconds)),
      m_config(config),
      m_geometry(geometry)
{}

Assistance::~Assistance() = default;
Assistance::Assistance(Assistance&&) noexcept = default;
Assistance& Assistance::operator=(Assistance&&) noexcept = default;

Assistance::Assistance(const Assistance& other)
    : m_state(new State(*other.m_state)),
      m_history(other.m_history.clone()),
      m_known(other.m_known.clone()),
      m_config(other.m_config),
      m_geometry(other.m_geometry)
{
    m_state->motion.detach();
    m_state->atlas.detach();
}

Assistance& Assistance::operator=(const Assistance& other)
{
    if (this != &other)
        *this = Assistance(other);
    return *this;
}

void Assistance::reset()
{
    *this = Assistance(m_config, m_geometry);
}

VehiclePose Assistance::pose() const
{
    return m_state->odometry.pose();
}

HistoryState Assistance::historyState() const
{
    return m_state->atlas.historyState();
}

double Assistance::wheelAngle() const
{
    return m_state->odometry.wheelAngle();
}

void Assistance::invalidateProjection()
{
    m_state->atlas.invalidateProjection();
    m_state->motion = MotionDetector(m_geometry.grid);
    m_state->lanes = LaneTracker();
    m_history.release();
    m_known.release();
}

void Assistance::terrainPatch(const cv::Rect& area, cv::Mat& image, cv::Mat& known, bool forDisplay) const
{
    m_state->atlas.patch(area, image, known, forDisplay);
}

void Assistance::priorTerrain(
    const Vehicle& vehicle,
    double time,
    const cv::Mat& coverage,
    const TerrainObservation& detail,
    cv::Mat& color,
    cv::Mat& known
) const
{
    const auto& atlas = m_state->atlas;
    const auto sample = m_state->odometry.predict(vehicle, time, atlas.available(detail.scale), m_geometry);
    atlas.prior(sample, coverage, detail.scale, underbodyArea(m_geometry), color, known);
}

cv::Mat Assistance::sceneMotion(const Vehicle& v, double time) const
{
    if (!trackMotion(v) || !pose().valid)
        return {};
    const auto sample = m_state->odometry.predict(v, time, m_state->atlas.available(), m_geometry);
    return sample.continuous ? previousToCurrent(sample.motion, m_geometry.grid) : cv::Mat();
}

Alerts Assistance::update(
    const cv::Mat& ground,
    const cv::Mat& coverage,
    const Vehicle& v,
    double time,
    const TerrainObservation* detail,
    bool exportTerrain
)
{
    return assess(ground, coverage, v, time, detail, exportTerrain, false, {});
}

Alerts Assistance::assess(
    const cv::Mat& ground,
    const cv::Mat& coverage,
    const Vehicle& v,
    double time,
    const TerrainObservation* detail,
    bool exportTerrain,
    bool deferDetail,
    SceneObservation scene
)
{
    Alerts result;
    result.blindLeft = v.blind[0] >= 0 && v.blind[0] <= m_config.blindDistanceM;
    result.blindRight = v.blind[1] >= 0 && v.blind[1] <= m_config.blindDistanceM;

    auto& state = *m_state;
    const int scale = detail ? detail->scale : 1;
    const auto sample = state.odometry.predict(v, time, state.atlas.available(scale), m_geometry);
    state.odometry.commit(sample, m_geometry);
    state.atlas.advance(sample, scale, coverage);
    if (exportTerrain) {
        ground.copyTo(m_history);
        coverage.copyTo(m_known);
    }
    if (!sample.continuous)
        state.motion = MotionDetector(m_geometry.grid);

    // At high speed, only the next exposure needs the reference image.
    const bool track = trackMotion(v);
    cv::Mat moving;
    if (track || !deferDetail || !v.valid)
        state.motion.update(ground, coverage, sample.motion, track, result, scene.available() ? &moving : nullptr);
    else
        state.motion.defer();
    scene.recordMotion(moving);
    if (v.valid) {
        if (!detail)
            state.atlas.observe(ground, coverage, cv::Rect(0, 0, ground.cols, ground.rows), scene.excluded());
        else if (!deferDetail)
            state.atlas.observe(detail->image, detail->coverage, detail->area, scene.excluded());
        else
            state.atlas.alignTerrain(detail->area.size() * detail->scale, false);
        if (exportTerrain)
            state.atlas.fillFootprint(m_history, m_known);
    }
    result.lane = state.lanes.update(ground, v, time, sample.continuous ? sample.dt : 0, m_geometry, trackLane(v));
    return result;
}

void Assistance::finishObservation(
    const cv::Mat& bird,
    const cv::Mat& coverage,
    const TerrainObservation& detail,
    const GroundScene& scene
)
{
    m_state->motion.finish(bird, coverage);
    m_state->atlas.observe(detail.image, detail.coverage, detail.area, excludedGround(scene));
}
} // namespace avm
