#include "Archive.h"

namespace avm {
namespace wire {
using detail::Archive;
using detail::require;

namespace detail {
size_t cameraBytes(const Rig& rig)
{
    size_t n = 0;
    for (const auto& lens : rig)
        n += size_t(lens.size.width) * lens.size.height * 3;
    require(n <= MaxBytes - 4096, "Camera data exceeds transport limit. Reduce analysis width.");
    return n;
}
} // namespace detail

using detail::cameraBytes;

namespace {
CameraCalibration& intrinsics(Lens& lens)
{
    return lens.unified ? static_cast<CameraCalibration&>(lens.mei) : static_cast<CameraCalibration&>(lens.equidistant);
}

void configuration(Archive& a, CoreConfig& config)
{
    for (auto& lens : config.cameras) {
        a(lens.unified, lens.size.width, lens.size.height, lens.heading);
        for (auto& v : lens.opticalToWorld.val)
            a(v);
        for (auto& v : lens.origin.val)
            a(v);
        auto& c = intrinsics(lens);
        c.image_width = lens.size.width;
        c.image_height = lens.size.height;
        a(c.fx, c.fy, c.cx, c.cy, c.xi, c.distortion1, c.distortion2, c.distortion3, c.distortion4, c.distortion5);
    }
    auto& v = config.vehicle;
    a(v.wheelbaseM, v.bodyWidthM, v.frontOverhangM, v.rearOverhangM, v.wheelRadiusM);
    auto& g = config.guides;
    a(g.frontRangeM, g.rearRangeM, g.bumperGapM, g.sideMarginM, g.lineWidthM, g.rearMarkerM);
    auto& p = config.parking;
    a(p.closeM, p.nearM, p.maxRangeM, p.obstacleEnterM, p.obstacleExitM, p.obstacleSpeedKmh, p.standbySpeedKmh);
    a.count(p.sonar, 128);
    for (auto& s : p.sonar) {
        a.choice(s.side, Left);
        a(s.xM, s.yM, s.yawDeg);
    }
    auto& d = config.assistance;
    a(d.laneSpeedKmh, d.movingMaxSpeedKmh, d.blindDistanceM, d.terrainHistorySeconds);
    a.choice(config.terrainDetail, TerrainDetail::NearVehicle);
    a(config.maxSignalAgeSeconds, config.balanceIntervalFrames);
    // Optional calibration trailer. Keep unmasked profiles byte-for-byte compatible.
    const bool masked = std::any_of(config.cameras.begin(), config.cameras.end(), [](const Lens& lens) {
        return !lens.groundBottom.empty();
    });
    const bool extended = !(v.grid == BirdGrid{}) || !(v.ground == GroundPolicy{}) || !v.outlineM.empty();
    if (a.reading() ? a.hasMore() : masked || extended || config.sceneMode != SceneMode::Active) {
        for (auto& lens : config.cameras) {
            a.count(lens.groundBottom, 8192);
            for (auto& bottom : lens.groundBottom)
                a(bottom);
        }
    }
    if (a.reading() ? a.hasMore() : extended || config.sceneMode != SceneMode::Active)
        a.choice(config.sceneMode, SceneMode::Active);
    // Default profiles keep the exact legacy bytes. A legacy decoder rejects an
    // unfamiliar extension before interpreting any non-default image sizes.
    if (a.reading() ? a.hasMore() : extended) {
        std::uint8_t version = 1;
        a(version);
        require(version == 1, "Unsupported ground profile version");
        a(v.grid.width, v.grid.height, v.grid.pixelsPerMetre);
        auto& ground = v.ground;
        a(ground.nearSideM,
          ground.nearEndM,
          ground.sideShadowM,
          ground.bumperShadowM,
          ground.mountInsetM,
          ground.edgeFeatherPx);
        a.count(v.outlineM, 64);
        for (auto& point : v.outlineM)
            a(point[0], point[1]);
    }
    config.validateParameters();
    validateRig(config.cameras);
    cameraBytes(config.cameras);
}
} // namespace

CoreConfig analysisConfig(const CoreConfig& native, unsigned maxWidth)
{
    native.validateParameters();
    validateRig(native.cameras);
    CoreConfig config = native;
    for (auto& lens : config.cameras) {
        if (!maxWidth || unsigned(lens.size.width) <= maxWidth)
            continue;
        const int height = cvRound(double(lens.size.height) * maxWidth / lens.size.width);
        const float sx = float(maxWidth) / lens.size.width, sy = float(height) / lens.size.height;
        auto& c = intrinsics(lens);
        c.fx *= sx;
        c.fy *= sy;
        c.cx = (c.cx + .5f) * sx - .5f;
        c.cy = (c.cy + .5f) * sy - .5f;
        c.image_width = maxWidth;
        c.image_height = height;
        lens.size = {int(maxWidth), height};
    }
    validateRig(config.cameras);
    cameraBytes(config.cameras);
    return config;
}

Bytes encodeConfig(CoreConfig config)
{
    Archive a;
    configuration(a, config);
    return std::move(a.output);
}

CoreConfig decodeConfig(const Bytes& bytes)
{
    Archive a(bytes);
    CoreConfig config;
    configuration(a, config);
    a.finish();
    return config;
}
} // namespace wire
} // namespace avm
