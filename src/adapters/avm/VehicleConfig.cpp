#include "VehicleConfig.h"

#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <stdexcept>

namespace avm {
namespace {
double number(const cv::FileNode &node, const char *key) {
    const auto value = node[key];
    if ((value.isInt() || value.isReal()) && std::isfinite(double(value)))
        return double(value);
    throw std::runtime_error(std::string("Expected a finite number for ") + key);
}

template<class T> void optional(const cv::FileNode &section, const char *key, T &value) {
    if (!section[key].empty())
        value = T(number(section, key));
}

std::string asset(const cv::FileNode &files, const char *key, const std::string &path) {
    if (files[key].empty())
        return {};
    const std::string name = files[key];
    if (name.empty())
        throw std::runtime_error(std::string("Empty vehicle profile path for ") + key);
    return name.front() == '/' ? name : path.substr(0, path.find_last_of('/') + 1) + name;
}

cv::FileNode section(const cv::FileStorage &file, const char *name) {
    const auto node = file[name];
    if (!node.empty() && !node.isMap())
        throw std::runtime_error(std::string("Expected a vehicle profile object for ") + name);
    return node;
}

void loadCore(const cv::FileStorage &file, CoreConfig &config, const cv::FileNode &externalSonar) {
    const auto body = section(file, "vehicle");
    auto &v = config.vehicle;
    v.wheelbaseM = number(body, "wheelbaseM");
    v.bodyWidthM = number(body, "bodyWidthM");
    v.frontOverhangM = number(body, "frontOverhangM");
    v.rearOverhangM = number(body, "rearOverhangM");
    optional(body, "wheelRadiusM", v.wheelRadiusM);
    const auto outline = body["outlineM"];
    if (!outline.empty()) {
        if (!outline.isSeq() || outline.size() < 3 || outline.size() > 64)
            throw std::runtime_error("Expected 3 to 64 vehicle.outlineM points");
        for (const auto &p : outline) {
            if (!p.isSeq() || p.size() != 2 || !(p[0].isReal() || p[0].isInt()) || !(p[1].isReal() || p[1].isInt()))
                throw std::runtime_error("Expected outline points as [forwardM, leftM]");
            v.outlineM.push_back({{double(p[0]), double(p[1])}});
        }
    }
    const auto grid = section(file, "grid");
    for (auto key : {"width", "height"})
        if (!grid[key].empty() && !grid[key].isInt())
            throw std::runtime_error("Expected integer bird grid dimensions");
    optional(grid, "width", v.grid.width);
    optional(grid, "height", v.grid.height);
    optional(grid, "pixelsPerMetre", v.grid.pixelsPerMetre);
    const auto policy = section(file, "ground");
    optional(policy, "nearSideM", v.ground.nearSideM);
    optional(policy, "nearEndM", v.ground.nearEndM);
    optional(policy, "sideShadowM", v.ground.sideShadowM);
    optional(policy, "bumperShadowM", v.ground.bumperShadowM);
    optional(policy, "mountInsetM", v.ground.mountInsetM);
    optional(policy, "edgeFeatherPx", v.ground.edgeFeatherPx);
    const auto guides = section(file, "guides");
    auto &g = config.guides;
    g.frontRangeM = number(guides, "frontRangeM");
    g.rearRangeM = number(guides, "rearRangeM");
    g.bumperGapM = number(guides, "bumperGapM");
    g.sideMarginM = number(guides, "sideMarginM");
    g.lineWidthM = number(guides, "lineWidthM");
    g.rearMarkerM = number(guides, "rearMarkerM");

    const auto parking = section(file, "parking");
    auto &p = config.parking;
    optional(parking, "closeM", p.closeM);
    optional(parking, "nearM", p.nearM);
    optional(parking, "maxRangeM", p.maxRangeM);
    optional(parking, "obstacleEnterM", p.obstacleEnterM);
    optional(parking, "obstacleExitM", p.obstacleExitM);
    optional(parking, "obstacleSpeedKmh", p.obstacleSpeedKmh);
    optional(parking, "standbySpeedKmh", p.standbySpeedKmh);
    if (!externalSonar.empty() && !parking["sonar"].empty())
        throw std::runtime_error("Specify sonar mounts only once");
    const auto sonar = externalSonar.empty() ? parking["sonar"] : externalSonar;
    if (!sonar.empty() && !sonar.isSeq())
        throw std::runtime_error("Expected a parking.sonar array");
    for (const auto &mount : sonar) {
        if (!mount.isMap())
            throw std::runtime_error("Expected a sonar mount object");
        const std::string name = mount["side"];
        int side = 0;
        while (side < 4 && name != sideName(side))
            ++side;
        if (side == 4)
            throw std::runtime_error("Invalid sonar camera side: " + name);
        p.sonar.push_back({Side(side), number(mount, "xM"), number(mount, "yM"), number(mount, "yawDeg")});
    }
    const auto algorithms = section(file, "algorithms");
    if (!algorithms["sceneMode"].empty()) {
        const std::string mode = algorithms["sceneMode"];
        if (mode == "off")
            config.sceneMode = SceneMode::Off;
        else if (mode == "observe")
            config.sceneMode = SceneMode::Observe;
        else if (mode == "active")
            config.sceneMode = SceneMode::Active;
        else
            throw std::runtime_error("Expected off, observe or active for algorithms.sceneMode");
    }
    auto &a = config.assistance;
    optional(algorithms, "laneSpeedKmh", a.laneSpeedKmh);
    optional(algorithms, "movingMaxSpeedKmh", a.movingMaxSpeedKmh);
    optional(algorithms, "blindDistanceM", a.blindDistanceM);
    optional(algorithms, "terrainHistorySeconds", a.terrainHistorySeconds);
    optional(algorithms, "maxSignalAgeSeconds", config.maxSignalAgeSeconds);
    if (!algorithms["balanceIntervalFrames"].empty()) {
        const auto interval = algorithms["balanceIntervalFrames"];
        if (!interval.isInt() || int(interval) < 1)
            throw std::runtime_error("Expected a positive integer for balanceIntervalFrames");
        config.balanceIntervalFrames = int(interval);
    }
    config.validateParameters();
}

// FNV-1a detects accidental mixing of trusted local files across releases.
std::string fingerprint(const std::string &path) {
    if (path.empty())
        return "-";
    std::ifstream stream(path, std::ios::binary);
    if (!stream)
        throw std::runtime_error("Cannot read vehicle resource: " + path);
    std::uint64_t value = 14695981039346656037ull;
    char buffer[16384];
    while (stream.read(buffer, sizeof buffer) || stream.gcount()) {
        for (std::streamsize i = 0; i < stream.gcount(); ++i)
            value = (value ^ static_cast<unsigned char>(buffer[i])) * 1099511628211ull;
    }
    if (!stream.eof() || stream.bad())
        throw std::runtime_error("Error reading vehicle resource: " + path);
    std::ostringstream output;
    output << std::hex << std::setw(16) << std::setfill('0') << value;
    return output.str();
}

using Assets = std::array<std::pair<const char *, std::string>, 6>;
Assets assets(const std::string &path, const VehicleConfig &v) {
    return {{{"vehicle", path},
             {"calibration", v.calibration},
             {"surface", v.surface},
             {"model", v.rendering.model},
             {"canMap", v.canMap},
             {"sensors", v.sensors}}};
}

VehicleConfig parseProfile(const std::string &path) {
    VehicleConfig config;
    if (const char *path = std::getenv("OSV_PROJECTION_CACHE_DIR"))
        config.core.projectionCacheDirectory = path;
    if (path.empty())
        return config;
    cv::FileStorage file(path, cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
    if (!file.isOpened())
        throw std::runtime_error("Cannot open AVM vehicle configuration: " + path);
    const auto version = file["schemaVersion"];
    if (!version.empty() && (!version.isInt() || int(version) != 1))
        throw std::runtime_error("Unsupported vehicle profile version");
    const auto files = section(file, "files");
    config.manifest = asset(files, "manifest", path);
    config.sensors = asset(files, "sensors", path);
    cv::FileStorage sensors;
    cv::FileNode mounts;
    if (!config.sensors.empty()) {
        sensors.open(config.sensors, cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
        if (!sensors.isOpened() || !sensors["sonar"].isSeq())
            throw std::runtime_error("Expected sensors file with sonar array");
        mounts = sensors["sonar"];
    }
    loadCore(file, config.core, mounts);
    config.calibration = asset(files, "calibration", path);
    config.canMap = asset(files, "canMap", path);
    config.surface = asset(files, "surface", path);
    config.rendering.model = asset(files, "model", path);
    const auto rendering = file["rendering"];
    if (rendering.empty())
        return config;
    if (!rendering.isMap())
        throw std::runtime_error("Expected a rendering object in the AVM vehicle configuration");
    optional(rendering, "turnAssistSteeringDeg", config.rendering.turnAssistSteeringDeg);
    if (config.rendering.turnAssistSteeringDeg < 0 || config.rendering.turnAssistSteeringDeg > 60)
        throw std::runtime_error("Expected rendering.turnAssistSteeringDeg in [0, 60]");
    const auto native = rendering["nativeGeometry"];
    if (!native.empty()) {
        if (!native.isInt() || (int(native) != 0 && int(native) != 1))
            throw std::runtime_error("Expected boolean rendering.nativeGeometry");
        config.rendering.nativeGeometry = int(native) != 0;
        if (config.rendering.nativeGeometry && config.rendering.model.empty())
            throw std::runtime_error("Native geometry requires files.model");
    }
    return config;
}

} // namespace

std::string vehicleManifest(const std::string &path) {
    auto profile = parseProfile(path);
    std::ostringstream out;
    out << "{\n  \"version\": 1";
    for (const auto &entry : assets(path, profile))
        out << ",\n  \"" << entry.first << "\": \"" << fingerprint(entry.second) << "\"";
    return out.str() + "\n}\n";
}

VehicleConfig readVehicleConfig(const std::string &path) {
    auto profile = parseProfile(path);
    if (!profile.manifest.empty()) {
        cv::FileStorage file(profile.manifest, cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
        if (!file.isOpened() || !file["version"].isInt() || int(file["version"]) != 1)
            throw std::runtime_error("Invalid vehicle manifest: " + profile.manifest);
        for (const auto &entry : assets(path, profile))
            if (!file[entry.first].isString() || std::string(file[entry.first]) != fingerprint(entry.second))
                throw std::runtime_error(std::string("Vehicle resource mismatch: ") + entry.first);
    }
    return profile;
}

void VehicleConfig::verifyOverride(const std::string &configured, const std::string &actual) const {
    if (!manifest.empty() && !actual.empty() && actual != configured && fingerprint(configured) != fingerprint(actual))
        throw std::runtime_error("Vehicle resource override differs from manifest: " + actual);
}
} // namespace avm
