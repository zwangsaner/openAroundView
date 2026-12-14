#include <cstring>
#include <stdexcept>

#include "Scene.h"

namespace osv {
const char* Reader::take(size_t n)
{
    if (n > left)
        throw std::runtime_error("Incomplete cockpit scene");
    const char* data = p;
    left -= n;
    p += n;
    return data;
}

std::string Reader::block()
{
    uint32_t n;
    std::memcpy(&n, take(sizeof n), sizeof n);
    return {take(n), n};
}

void Assets::load(const void* data, size_t size)
{
    if (!data || size < sizeof h || size > 512u * 1024 * 1024)
        throw std::runtime_error("Invalid scene size");
    auto p = static_cast<const char*>(data);
    bytes.assign(p, p + size);
    Reader r{bytes.data(), size};
    std::memcpy(&h, r.take(sizeof h), sizeof h);
    if (h.version != SceneHeader{}.version || h.exteriorIndices > h.totalIndices || !h.bowlVertices || !h.carVertices
        || !h.imageWidth || !h.imageHeight || h.slices > 91 || h.imageWidth > 8192 || h.imageHeight > 8192
        || h.mapWidth > 16384 || h.mapHeight > 16384 || h.paintWidth > 16384 || h.paintHeight > 16384
        || h.nearWidth > 8192 || h.nearHeight > 8192 || h.maskWidth > 8192 || h.maskHeight > 8192)
        throw std::runtime_error("Unsupported scene header");
    road = r.take(20ull * h.bowlVertices);
    indices = r.take(4ull * h.totalIndices);
    body = r.take(48ull * h.carVertices);
    faces = r.take(4ull * h.carIndices);
    maps = r.take(32ull * h.mapWidth * h.mapHeight);
    paint = r.take(4ull * h.paintWidth * h.paintHeight);
    mask = r.take(size_t(h.maskWidth) * h.maskHeight);
    for (auto& capture : images)
        capture = r.take(12ull * h.imageWidth * h.imageHeight);
    for (auto& shader : shaders)
        shader = r.block();
    calibration = r.block();
    material = r.block();
    cameras = r.take(8ull * panelWidth * panelHeight * 6);
    nearUV = r.take(16ull * h.nearWidth * h.nearHeight);
    weights = r.take(4ull * h.slices * h.nearWidth * h.nearHeight);
    studio = r.take(2ull * studioWidth * studioHeight * 3);
    if (r.left || material.empty() || calibration.empty())
        throw std::runtime_error("Unexpected scene payload");
}
} // namespace osv
