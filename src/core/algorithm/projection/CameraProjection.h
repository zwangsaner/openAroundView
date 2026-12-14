#pragma once
#include <cmath>

#include "avm/Rig.h"

namespace avm {
namespace projection_detail {
// A ray between two points beyond the same side of the body envelope clears the body.
inline bool clearsBody(const cv::Vec3f& origin, const cv::Vec3f& ground, const VehicleGeometry& vehicle)
{
    const auto length = vehicle.halfLength(), width = vehicle.halfWidth();
    return std::min(origin[0], ground[0]) > length || std::max(origin[0], ground[0]) < -length
           || std::min(origin[1], ground[1]) > width || std::max(origin[1], ground[1]) < -width;
}

inline float nearBodyWeight(
    const Lens& lens,
    const cv::Vec3f& ground,
    const cv::Vec3f& ray,
    float length,
    float facing,
    const VehicleGeometry& vehicle
)
{
    // Downward-tilted lenses can see pavement just inward of their mounting point.
    const float maximumMountInsetM = vehicle.ground.mountInsetM;
    if (std::abs(facing) > maximumMountInsetM || !clearsBody(lens.origin, ground, vehicle))
        return 0;
    const cv::Vec3f opticalAxis(lens.opticalToWorld(0, 2), lens.opticalToWorld(1, 2), lens.opticalToWorld(2, 2));
    const float cosine = ray.dot(opticalAxis) / length;
    return cosine >= .2f ? cosine * cosine : 0.f;
}

// Shared optical and body visibility rules for fixed and variable camera counts.
// The caller initializes both weights to zero and masks the vehicle footprint once.
inline bool projectPoint(
    const Lens& l,
    const cv::Vec3f& heading,
    const cv::Vec3f& p,
    const VehicleGeometry* maskVehicle,
    bool allowFallback,
    cv::Point2f& px,
    float& weight,
    float& fallback
)
{
    const auto ray = p - l.origin;
    if (!l.pixel(ray, px) || (maskVehicle && !l.seesGround(px)))
        return false;
    const float facing = ray.dot(heading);
    if (facing <= 0 && !allowFallback)
        return false;
    const float border = std::min(std::min(px.x, l.size.width - 1 - px.x), std::min(px.y, l.size.height - 1 - px.y));
    const float edgeWeight = std::min(1.f, border / (maskVehicle ? maskVehicle->ground.edgeFeatherPx : 24.f));
    const float length = std::max(0.001f, float(cv::norm(ray)));
    const float a = std::max(0.f, facing) / length;
    weight = a * a * edgeWeight;
    if (allowFallback)
        fallback = edgeWeight * nearBodyWeight(l, p, ray, length, facing, *maskVehicle);
    return true;
}
} // namespace projection_detail
} // namespace avm
