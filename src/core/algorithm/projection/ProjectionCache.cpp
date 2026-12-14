#include "ProjectionCache.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <opencv2/imgproc.hpp>

namespace avm {
namespace {
// Non-cryptographic checksum for trusted, local, same-platform caches.
// Consume unaligned words via memcpy. Include the tail on short rows.
using Digest = std::uint64_t;
Digest checksum(const void *bytes, size_t size, Digest value = 14695981039346656037ull) {
    const auto *p = static_cast<const unsigned char *>(bytes);
    while (size >= sizeof(Digest)) {
        Digest word;
        std::memcpy(&word, p, sizeof(word));
        value = (value ^ word) * 1099511628211ull;
        value ^= value >> 32;
        p += sizeof(word);
        size -= sizeof(word);
    }
    while (size--)
        value = (value ^ *p++) * 1099511628211ull;
    return value;
}

Digest digest(const ProjectionCache::Layers &layers, Digest seed) {
    for (const auto &layer : layers)
        seed = checksum(layer.data, layer.total() * layer.elemSize(), seed);
    return seed;
}

template <class T> void append(std::string &key, const T &value) {
    key.append(reinterpret_cast<const char *>(&value), sizeof(value));
}

using File = std::unique_ptr<std::FILE, int (*)(std::FILE *)>;
} // namespace

ProjectionCache::ProjectionCache(const std::string &directory, const Rig &rig, const cv::Mat &grid,
                                 const VehicleGeometry &vehicle, const std::array<cv::Size, 4> &sources, bool legacy)
    : m_grid(grid.size()) {
    if (directory.empty())
        return;
    // Bump the schema when the geometry, coverage or weight formula changes.
    m_key = legacy ? "OSV-adaptive-ground-v1-" CV_VERSION : "OSV-adaptive-ground-v2-" CV_VERSION;
    append(m_key, grid.rows);
    append(m_key, grid.cols);
    append(m_key, int(cv::INTER_BITS));
    append(m_key, vehicle.grid.pixelsPerMetre);
    append(m_key, checksum(grid.data, grid.total() * grid.elemSize()));
    if (legacy) {
        for (double v : {vehicle.wheelbaseM, vehicle.bodyWidthM, vehicle.frontOverhangM, vehicle.rearOverhangM,
                         vehicle.wheelRadiusM})
            append(m_key, v);
    } else {
        // The metric grid digest already accounts for the near-field crop.
        // Axle locations, wheel radius, guides and history never enter the projection.
        append(m_key, vehicle.length());
        append(m_key, vehicle.bodyWidthM);
        append(m_key, vehicle.ground.mountInsetM);
        append(m_key, vehicle.ground.edgeFeatherPx);
        append(m_key, int(vehicle.outlineM.size()));
        for (const auto &point : vehicle.outlineM)
            for (double v : point)
                append(m_key, v);
    }
    for (int i = 0; i < 4; ++i) {
        const auto &lens = rig[i];
        const auto size = sources[i].empty() ? lens.size : sources[i];
        const auto &c = lens.unified ? static_cast<const CameraCalibration &>(lens.mei)
                                     : static_cast<const CameraCalibration &>(lens.equidistant);
        append(m_key, lens.unified);
        for (int n : {lens.size.width, lens.size.height, size.width, size.height, int(lens.groundBottom.size())})
            append(m_key, n);
        for (float v : {c.fx, c.fy, c.cx, c.cy, c.xi, c.distortion1, c.distortion2,
                        c.distortion3, c.distortion4, c.distortion5, lens.heading})
            append(m_key, v);
        for (float v : lens.origin.val)
            append(m_key, v);
        for (float v : lens.opticalToWorld.val)
            append(m_key, v);
        for (float v : lens.groundBottom)
            append(m_key, v);
    }
    m_path = directory + "/osv-ground-" + std::to_string(checksum(m_key.data(), m_key.size())) + ".bin";
}

bool ProjectionCache::load(Layers &layers) const {
    if (m_path.empty())
        return false;
    File file(std::fopen(m_path.c_str(), "rb"), std::fclose);
    if (!file)
        return false;
    std::string header(m_key.size(), 0);
    if (std::fread(&header[0], 1, header.size(), file.get()) != header.size() || header != m_key)
        return false;
    Digest expected = 0;
    if (std::fread(&expected, sizeof(expected), 1, file.get()) != 1)
        return false;
    for (size_t i = 0; i < layers.size(); ++i) {
        const int type = i == 0 ? CV_32FC4 : i == 1 ? CV_8U : i < 6 ? CV_16SC2 : CV_16UC1;
        auto &layer = layers[i];
        layer.create(m_grid, type);
        if (std::fread(layer.data, layer.elemSize(), layer.total(), file.get()) != layer.total())
            return false;
    }
    if (std::fgetc(file.get()) != EOF || digest(layers, checksum(header.data(), header.size())) != expected ||
        !cv::checkRange(layers[0], true, nullptr, 0, 1.00001))
        return false;
    for (int i = 6; i < 10; ++i)
        if (!cv::checkRange(layers[i], true, nullptr, 0, cv::INTER_TAB_SIZE2))
            return false;
    return true;
}

void ProjectionCache::save(const Layers &layers) const {
    if (m_path.empty())
        return;
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto temp = m_path + "." + std::to_string(stamp) + ".tmp";
    File file(std::fopen(temp.c_str(), "wbx"), std::fclose);
    if (!file)
        return;
    const auto sum = digest(layers, checksum(m_key.data(), m_key.size()));
    bool ok = std::fwrite(m_key.data(), 1, m_key.size(), file.get()) == m_key.size() &&
              std::fwrite(&sum, sizeof(sum), 1, file.get()) == 1;
    for (const auto &layer : layers)
        ok = ok && std::fwrite(layer.data, layer.elemSize(), layer.total(), file.get()) == layer.total();
    if (std::fclose(file.release()) != 0 || !ok || std::rename(temp.c_str(), m_path.c_str()) != 0)
        std::remove(temp.c_str());
}
} // namespace avm
