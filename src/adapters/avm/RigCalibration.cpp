#include "RigCalibration.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace avm {
namespace {
const char *keys[] = {"FRONT", "RIGHT", "BACK", "LEFT"};
std::vector<float> readCalibrationNumbers(const cv::FileNode &parent, const char *key, size_t n) {
    auto node = parent[key];
    if (!node.isSeq() || node.size() != n)
        throw std::runtime_error(std::string("Invalid calibration field ") + key);
    std::vector<float> result;
    for (const auto &v : node) {
        const float x = float(v);
        if (!std::isfinite(x) || (!v.isInt() && !v.isReal()))
            throw std::runtime_error("Invalid calibration number");
        result.push_back(x);
    }
    return result;
}

} // namespace

CameraRing readCameraRing(const std::string &path, bool fromMemory) {
    cv::FileStorage file(path, cv::FileStorage::READ | (fromMemory ? cv::FileStorage::MEMORY : 0));
    if (!file.isOpened())
        throw std::runtime_error("Cannot open camera calibration: " + path);
    CameraRing ring;
    const auto nodes = file["cameras"], order = file["cameraOrder"];
    const size_t count = nodes.size();
    if (!nodes.isMap() || (count != 4 && count != 6 && count != 8))
        throw std::runtime_error("Expected a map of four, six or eight cameras");
    if (order.empty() && count == 4)
        ring.names.assign(keys, keys + 4);
    else {
        if (!order.isSeq() || order.size() != count)
            throw std::runtime_error("Expected one cameraOrder entry per camera");
        for (const auto &entry : order) {
            const std::string name = entry;
            if (!entry.isString() || name.empty() ||
                std::find(ring.names.begin(), ring.names.end(), name) != ring.names.end())
                throw std::runtime_error("Expected unique camera names in cameraOrder");
            ring.names.push_back(name);
        }
    }
    ring.cameras.resize(count);
    for (size_t i = 0; i < count; ++i) {
        auto node = nodes[ring.names[i]];
        if (!node.isMap())
            throw std::runtime_error("Missing camera calibration: " + ring.names[i]);
        auto dims = readCalibrationNumbers(node, "imageSize", 2), k = readCalibrationNumbers(node, "intrinsics", 4),
             dist = readCalibrationNumbers(node, "distortion", 4);
        auto origin = readCalibrationNumbers(node, "cameraWorld", 3);
        auto r = node["worldFromOptical"];
        if (!r.isSeq() || r.size() != 3 || dims[0] < 2 || dims[1] < 2 || dims[0] > 8192 || dims[1] > 8192 ||
            std::floor(dims[0]) != dims[0] || std::floor(dims[1]) != dims[1] || k[0] <= 0 || k[1] <= 0)
            throw std::runtime_error("Invalid camera geometry");
        auto &l = ring.cameras[i];
        const auto bottom = node["groundBottom"];
        if (!bottom.empty()) {
            if (!bottom.isSeq() || bottom.size() > 8192)
                throw std::runtime_error("Invalid ground visibility array");
            l.groundBottom = readCalibrationNumbers(node, "groundBottom", bottom.size());
        }
        l.size = {int(dims[0]), int(dims[1])};
        l.origin = {origin[0], origin[1], origin[2]};
        for (int row = 0; row < 3; ++row) {
            if (!r[row].isSeq() || r[row].size() != 3)
                throw std::runtime_error("Expected 3x3 optical rotation");
            for (int col = 0; col < 3; ++col) {
                if (!r[row][col].isInt() && !r[row][col].isReal())
                    throw std::runtime_error("Expected a numeric rotation");
                l.opticalToWorld(row, col) = float(r[row][col]);
            }
        }
        l.heading = std::atan2(l.opticalToWorld(1, 2), l.opticalToWorld(0, 2));
        const std::string model = node["model"].empty() ? "EQUIDISTANT" : std::string(node["model"]);
        l.unified = model == "MEI";
        if (!l.unified && model != "EQUIDISTANT")
            throw std::runtime_error("Unknown lens model: " + model);
        CameraCalibration &c = l.unified ? static_cast<CameraCalibration &>(l.mei)
                                         : static_cast<CameraCalibration &>(l.equidistant);
        c.fx = k[0];
        c.fy = k[1];
        c.cx = k[2];
        c.cy = k[3];
        c.image_width = dims[0];
        c.image_height = dims[1];
        c.distortion1 = dist[0];
        c.distortion2 = dist[1];
        c.distortion3 = dist[2];
        c.distortion4 = dist[3];
        if (l.unified) {
            if ((!node["xi"].isInt() && !node["xi"].isReal()) || !std::isfinite(double(node["xi"])))
                throw std::runtime_error("Missing MEI xi");
            c.xi = float(node["xi"]);
        }
        validateLens(l);
    }
    return ring;
}

Rig CameraRing::asRig() const {
    if (cameras.size() != 4 || names.size() != 4)
        throw std::runtime_error("Live AVM requires four cameras. Use SurroundProjector for larger rings.");
    Rig rig;
    for (int i = 0; i < 4; ++i) {
        const auto it = std::find(names.begin(), names.end(), keys[i]);
        if (it == names.end())
            throw std::runtime_error(std::string("Missing live camera: ") + keys[i]);
        rig[i] = cameras[it - names.begin()];
    }
    return rig;
}

Rig readRig(const std::string &path, bool fromMemory) {
    return readCameraRing(path, fromMemory).asRig();
}

} // namespace avm
