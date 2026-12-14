#include <cmath>
#include <stdexcept>

#include "../scene/GroundScene.h"
#include "FramePlan.h"

namespace avm {
void CoreConfig::validateParameters() const
{
    validateVehicleGeometry(vehicle);
    if (sceneMode != SceneMode::Off && sceneMode != SceneMode::Observe && sceneMode != SceneMode::Active)
        throw std::invalid_argument("Invalid scene mode");
    const auto& g = guides;
    if (!(g.bumperGapM >= 0 && g.frontRangeM > g.bumperGapM && std::isfinite(g.frontRangeM)
          && g.rearMarkerM > g.bumperGapM && g.rearRangeM > g.rearMarkerM && std::isfinite(g.rearRangeM)
          && g.sideMarginM >= 0 && std::isfinite(g.sideMarginM) && g.lineWidthM > 0
          && g.lineWidthM < vehicle.bodyWidthM + 2 * g.sideMarginM))
        throw std::invalid_argument("Invalid guide distances or line width");
    const auto& p = parking;
    if (!(p.closeM > 0 && p.closeM < p.nearM && p.nearM <= p.maxRangeM && std::isfinite(p.maxRangeM)
          && p.obstacleEnterM > 0 && p.obstacleEnterM <= p.obstacleExitM && p.obstacleExitM <= p.maxRangeM
          && p.obstacleSpeedKmh >= 0 && p.obstacleSpeedKmh <= p.standbySpeedKmh && p.standbySpeedKmh <= 300))
        throw std::invalid_argument("Invalid parking thresholds");
    for (const auto& mount : p.sonar)
        if (mount.side < Front || mount.side > Left || !std::isfinite(mount.xM) || !std::isfinite(mount.yM)
            || !std::isfinite(mount.yawDeg))
            throw std::invalid_argument("Invalid sonar mounting position or camera");
    const auto& a = assistance;
    if (!(a.laneSpeedKmh > 0 && a.laneSpeedKmh <= 300 && a.movingMaxSpeedKmh >= 0 && a.movingMaxSpeedKmh <= 300
          && a.blindDistanceM >= 0 && std::isfinite(a.blindDistanceM) && a.terrainHistorySeconds > 0
          && std::isfinite(a.terrainHistorySeconds) && maxSignalAgeSeconds >= 0 && std::isfinite(maxSignalAgeSeconds)
          && balanceIntervalFrames > 0))
        throw std::invalid_argument("Invalid assistance, signal age or balance parameters");
}

namespace {
const CoreConfig& checked(const CoreConfig& config)
{
    config.validateParameters();
    validateRig(config.cameras);
    return config;
}
} // namespace

Processor::Processor(const CoreConfig& config, std::shared_ptr<RemapBackend> backend)
    : m_config(checked(config)),
      m_panorama(new Panorama(
          config.cameras,
          config.vehicle,
          config.balanceIntervalFrames,
          backend,
          config.projectionCacheDirectory
      )),
      m_assistance(config.assistance, config.vehicle),
      m_parking(config.parking, config.vehicle)
{
    Vehicle straight;
    straight.valid = true;
    m_staticFront = parkingTrack(straight, Guides::Static, Front, config.guides, config.vehicle);
    m_staticRear = parkingTrack(straight, Guides::Static, Rear, config.guides, config.vehicle);
    if (config.terrainDetail == TerrainDetail::NearVehicle) {
        m_panorama->prepareNear();
        m_terrain.area = m_panorama->nearArea();
        m_terrain.scale = 2;
    }
}

void Processor::sampleTerrain(const Frames& frames)
{
    m_panorama->sampleNear(frames, m_terrain.image, m_terrain.coverage);
}

FrameResult Processor::process(const ImageSet& images, const VehicleSignals& telemetry)
{
    return advance(images, telemetry, FramePlan());
}

FrameResult Processor::advance(const ImageSet& images, const VehicleSignals& telemetry, const FramePlan& plan)
{
    const double time = images.exposureSeconds;
    if (!std::isfinite(time) || time < 0 || time <= m_lastTime)
        throw std::invalid_argument("Exposure time must be finite, non-negative and strictly increasing");
    const auto color = images.asBgr();
    const auto& frames = color.bgr;
    const auto calibrated = calibrationSize(frames, m_panorama->rig());
    FrameResult result;
    result.grid = m_config.vehicle.grid;
    result.frameId = images.frameId;
    result.exposureSeconds = time;
    result.vehicle = telemetry.at(time, m_config.maxSignalAgeSeconds);
    const auto& v = result.vehicle;

    // A zero ID throughout denotes an unnumbered local stream.
    const bool ordered = (!images.frameId && !m_lastId) || images.frameId > m_lastId;
    const auto warp = m_config.sceneMode != SceneMode::Off && ordered ? m_assistance.sceneMotion(v, time) : cv::Mat();
    m_panorama->prepareFrame(calibrated, m_config.sceneMode, warp);
    if (plan.requiresBird(v, m_panorama->scene().invalid, m_assistance.trackMotion(v), m_assistance.trackLane(v))) {
        m_panorama->renderBird();
        result.bird = m_panorama->bird();
    }
    result.coverage = result.bird.empty() ? m_panorama->coverage() : m_panorama->frameCoverage();
    result.gains = m_panorama->gains();
    const bool detailed = !m_terrain.area.empty();
    if (detailed && v.valid && !plan.deferDetail)
        sampleTerrain(frames);
    result.alerts = m_assistance.assess(
        result.bird,
        result.coverage,
        v,
        time,
        detailed ? &m_terrain : nullptr,
        plan.exportTerrain,
        plan.deferDetail,
        m_panorama->observation()
    );
    result.scene = m_panorama->scene();
    result.history = m_assistance.historyState();
    if (plan.exportTerrain) {
        result.terrain = m_assistance.terrain();
        result.terrainKnown = m_assistance.knownTerrain();
    }
    result.pose = m_assistance.pose();
    result.wheelAngleRad = m_assistance.wheelAngle();
    result.parking = m_parking.update(v, telemetry.avmButton.fresh(time, m_config.maxSignalAgeSeconds));
    const float distance = result.parking.nearestM;
    result.alerts.proximity = distance >= 0 && distance < m_config.parking.nearM;
    if (v.valid && (v.gear == 'D' || v.gear == 'R') && result.parking.automatic.view.mode != Mode::Standby) {
        result.trackEnd = v.gear == 'R' ? Rear : Front;
        result.staticTrack = result.trackEnd == Rear ? m_staticRear : m_staticFront;
        result.dynamicTrack =
            v.steering == 0 ? result.staticTrack
                            : parkingTrack(v, Guides::Dynamic, result.trackEnd, m_config.guides, m_config.vehicle);
    }
    m_lastTime = time;
    m_lastId = images.frameId;
    return result;
}

RenderFrame Processor::processForDisplay(const ImageSet& images, const VehicleSignals& telemetry, RenderLayers layers)
{
    RenderFrame output;
    publishForDisplay(images, telemetry, layers, [&](RenderFrame frame) { output = std::move(frame); });
    return output;
}

void Processor::publishForDisplay(
    const ImageSet& images,
    const VehicleSignals& telemetry,
    RenderLayers layers,
    const std::function<void(RenderFrame)>& ready,
    bool priorTerrain
)
{
    const FramePlan plan(!m_terrain.area.empty(), !images.isNv12(), layers, priorTerrain);
    auto result = advance(images, telemetry, plan);
    const bool deferredBird = result.bird.empty();
    RenderFrame frame;
    if (layers.wheels)
        frame.bird = result.bird;
    static_cast<FrameState&>(frame) = std::move(result);
    if (layers.underbody) {
        frame.underbodyArea = underbodyArea(m_config.vehicle);
        m_assistance.terrainPatch(frame.underbodyArea, frame.underbody, frame.underbodyKnown, true);
    }
    frame.hasScene = layers.scene;
    if (!layers.scene)
        frame.scene = {};
    const bool observe = plan.deferDetail && frame.vehicle.valid;
    const auto finish = [&] {
        if (!observe)
            return;
        if (deferredBird)
            m_panorama->renderBird();
        sampleTerrain(images.bgr);
        m_assistance.finishObservation(m_panorama->bird(), m_panorama->frameCoverage(), m_terrain, m_panorama->scene());
    };
    try {
        ready(std::move(frame));
    } catch (...) {
        finish();
        throw;
    }
    finish();
}

void Processor::priorTerrain(double time, const VehicleSignals& telemetry, cv::Mat& color, cv::Mat& known) const
{
    if (!std::isfinite(time) || time < 0 || time <= m_lastTime || m_terrain.area.empty())
        throw std::invalid_argument("Prior terrain requires the next exposure and near-vehicle detail");
    const auto vehicle = telemetry.at(time, m_config.maxSignalAgeSeconds);
    m_assistance.priorTerrain(vehicle, time, m_panorama->coverage(), m_terrain, color, known);
}

void Processor::exchangeProjection(std::unique_ptr<Panorama>& prepared)
{
    if (!prepared)
        throw std::invalid_argument("Missing replacement panorama");
    prepared->validateReplacement(m_config.cameras, m_config.vehicle, m_config.balanceIntervalFrames);
    if (!m_terrain.area.empty())
        prepared->prepareNear(m_panorama->nearSizes());
    // A cached rollback projection must not pin capture buffers.
    m_panorama->releaseInputs();
    m_panorama.swap(prepared);
    m_panorama->resetBalance();
    m_terrain.coverage.release();
    m_assistance.invalidateProjection();
}

void Processor::reset()
{
    m_lastTime = -1;
    m_lastId = 0;
    m_panorama->resetBalance();
    m_assistance.reset();
    m_parking.reset();
}

} // namespace avm
