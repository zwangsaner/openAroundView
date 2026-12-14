#include "avm/ParkingTrajectory.h"

#include <algorithm>
#include <cmath>

namespace avm {
namespace {
constexpr double guideSampleSpacingM = .10;
constexpr double maxSamplesPerSpan = 200;

double steeringCurvature(float steering, double wheelbase) {
    return std::tan(steering * Pi / 180.0) / wheelbase;
}

Motion motionAtDistance(double distance, double curvature, double rearAxleToCenter) {
    Motion m;
    m.distance = distance;
    m.yaw = distance * curvature;
    // Integrate at the rear axle, then move the reference point to the calibrated body center.
    m.x = std::abs(curvature) < 1e-7 ? distance : std::sin(m.yaw) / curvature;
    m.y = std::abs(curvature) < 1e-7 ? 0 : (1 - std::cos(m.yaw)) / curvature;
    m.x += rearAxleToCenter * (std::cos(m.yaw) - 1);
    m.y += rearAxleToCenter * std::sin(m.yaw);
    return m;
}
} // namespace

Motion step(const Vehicle &vehicle, double dt, const VehicleGeometry &geometry) {
    if (!vehicle.valid || (vehicle.gear != 'D' && vehicle.gear != 'R') || dt <= 0 || dt > 0.5)
        return {};
    const double distance = vehicle.speed / 3.6 * dt * (vehicle.gear == 'R' ? -1 : 1);
    return motionAtDistance(distance, steeringCurvature(vehicle.steering, geometry.wheelbaseM), -geometry.rearAxleX());
}

std::vector<GuideSample> parkingTrack(const Vehicle &vehicle, Guides mode, Side end,
                                      const ParkingGuideConfig &config, const VehicleGeometry &geometry) {
    if (!vehicle.valid || mode == Guides::Off || (end != Front && end != Rear))
        return {};

    const bool rear = end == Rear;
    const double direction = rear ? -1 : 1;
    const double halfLength = geometry.halfLength();
    const double rearAxleToCenter = -geometry.rearAxleX();
    const double halfSpacing = geometry.halfWidth() + config.sideMarginM;
    const double curvature = mode == Guides::Static ? 0 : steeringCurvature(vehicle.steering, geometry.wheelbaseM);
    const double range = rear ? config.rearRangeM : config.frontRangeM;
    std::vector<GuideSample> samples;

    const auto append = [&](double distance) {
        const auto pose = motionAtDistance(direction * distance, curvature, rearAxleToCenter);
        const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
        const cv::Point2f center{float(pose.x + direction * halfLength * c),
                                 float(pose.y + direction * halfLength * s)};
        const cv::Point2f lateral{float(-halfSpacing * s), float(halfSpacing * c)};
        samples.push_back({distance, {{center - lateral, center + lateral}}});
    };
    const auto appendThrough = [&](double endDistance) {
        const double start = samples.back().distanceM;
        const double span = endDistance - start;
        const int steps = int(std::ceil(std::min(span / guideSampleSpacingM, maxSamplesPerSpan)));
        for (int i = 1; i < steps; ++i)
            append(start + span * i / steps);
        append(endDistance);
    };

    append(config.bumperGapM);
    if (rear)
        appendThrough(config.rearMarkerM);
    appendThrough(range);
    return samples;
}
} // namespace avm
