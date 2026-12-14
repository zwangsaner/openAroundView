#pragma once

#include <vector>

#include "SceneReference.h"

namespace avm {
namespace calibration {

// A longitudinal marking constrains its bearing, not translation along it.
// All angles in this interface are in degrees in the vehicle frame.
struct MarkingObservation
{
    // Bit i selects camera i or seam (i, i + 1). Missing views have no vote.
    unsigned visible = 0, paired = 0;

    bool sees(int i) const
    {
        return (visible & (1u << i)) != 0;
    }

    // Lateral position and width of each side stroke, indexed by seam.
    // A locally detected wide stroke needs a co-visible witness in this phase.
    std::array<cv::Vec2d, 4> flank{};
    bool corroborated(const std::vector<MarkingObservation>& observations, size_t begin) const;
    std::array<double, 4> bearing{}, tilt{};
    // Direction after removing a common diagonal image sampling offset,
    // estimated from the convergence of the two end-camera stripes.
    std::array<double, 4> parallelBearing{};
    // Part of a side camera's bearing that a pitch error alone could explain.
    std::array<double, 4> pitchBias{};
    double medianMm = 0, p95Mm = 0;
    Frames signatures;
    SceneMatch scene;
    bool requireScene = false;
};

class MarkingCalibration
{
public:
    MarkingCalibration(const Rig& rig, const VehicleGeometry& vehicle);
    bool measure(const Frames& gray, MarkingObservation& observation) const;
    static bool independent(const Frames& current, const Frames& previous);

private:
    struct Strip
    {
        int camera;
        double x0, y0, dx, dy;
        cv::Mat map;
    };

    std::array<Strip, 6> strips;
    std::array<cv::Vec3d, 4> centers;
};
} // namespace calibration
} // namespace avm
