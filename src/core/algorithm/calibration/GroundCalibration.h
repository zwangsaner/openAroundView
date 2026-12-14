#pragma once

#include "CalibrationMatches.h"
#include "avm/OnlineCalibration.h"

namespace avm {
namespace calibration {
using Rotation = cv::Matx33d;
using Rotations = std::array<Rotation, 4>;
extern const Rotations identity;

constexpr double driftMm = 18, maxAngleDeg = 1.5, minYawDeg = .40;
constexpr double maxMedianMm = 12, maxP95Mm = 30;

Rotation increment(const cv::Vec3d& x);
double degrees(const Rotation& r);
SeamMeasurement measure(int i, const Rig& rig, const Rotations& rotations, const Matches& matches);
bool explainedByPlane(const Rig& rig, const Rotations& active, const Matches& matches, cv::Vec2d* slope = nullptr);
bool moreInformative(const Rig& rig, const Rotations& active, const Matches& fit, int seam,
                     const std::vector<Match>& previous, const std::vector<Match>& incoming);
bool improves(const Rig& rig, const Rotations& active, const Rotations& candidate, const Matches& check);
bool mixedSupport(const Matches& matches, const CalibrationReport& report);
int driftCamera(const CalibrationReport& report);

// camera < 0 requests a full-rank joint solve. Otherwise only its yaw can change.
bool solveGround(const Rig& rig, const Matches& matches, Rotations& solution, int camera, CalibrationReport& report);
bool checkGroundYaw(
    const Rig& rig,
    const Matches& matches,
    const Rotations& candidate,
    int camera,
    CalibrationReport& report
);
} // namespace calibration
} // namespace avm
