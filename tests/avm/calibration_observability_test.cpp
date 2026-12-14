#include <cmath>
#include <stdexcept>

#include "calibration/GroundCalibration.h"
#include "calibration/ObservationWindow.h"

int main()
{
    using namespace avm;
    using namespace avm::calibration;

    Rig rig{};
    rig[Front].origin = {2, 0, 1};
    rig[Right].origin = {0, -1, 1};
    rig[Rear].origin = {-2, 0, 1};
    rig[Left].origin = {0, 1, 1};
    Matches measurements;
    const double angle = .6 * CV_PI / 180;
    const cv::Vec3d front = rig[Front].origin;
    const auto misplaced = [&](const cv::Vec3d& p) { return front + increment({0, 0, angle}) * (p - front); };
    for (int i = 0; i < 8; ++i) {
        for (int j = 0; j < 8; ++j) {
            const cv::Vec3d a(2.5 + .3 * i, -1.2 - .3 * j, 0);
            const cv::Vec3d b(a[0], -a[1], 0);
            measurements[0].push_back({misplaced(a), a, {}});
            measurements[3].push_back({b, misplaced(b), {}});
        }
        // Both rear overlaps see only x = -3. An infinitesimal rear yaw
        // and roll produce proportional displacements along the measured
        // normal. Adding more samples on that line cannot separate them.
        for (int seam : {1, 2}) {
            const cv::Vec3d p(-3, (seam == 1 ? -1 : 1) * (1.2 + .3 * i), 0);
            measurements[seam].push_back({p, p, {1, 0}});
        }
    }

    // During fitting the stronger observation wins. During validation a
    // second exposure cannot replace one that already constrains the seam.
    for (const bool validating : {false, true}) {
        ObservationWindow window;
        CalibrationReport progress;
        Matches early;
        early[Front].assign(measurements[Front].begin(), measurements[Front].begin() + 24);
        window.beginSample(0, true);
        if (window.selectSeam(Front, early, rig, identity, validating, progress)
            || !progress.seams[Front].observable)
            throw std::runtime_error("First complete seam must be reported immediately");
        auto stronger = measurements;
        window.beginSample(.2, true);
        if (!window.selectSeam(Front, stronger, rig, identity, validating, progress)
            || progress.replacedSeams != unsigned(!validating))
            throw std::runtime_error("Only a fitting group can replace a complete seam");
        const auto completed = window.takeGroup();
        if (window.samples || !window.partial[Front].empty() || completed[Front].size() != (validating ? 24 : 64))
            throw std::runtime_error("Group completion must consume exactly one observation");
    }

    Matches empty;
    std::vector<Match> narrow(measurements[0].begin(), measurements[0].begin() + 5);
    if (!moreInformative(rig, identity, empty, Front, narrow, measurements[0]) ||
        moreInformative(rig, identity, empty, Front, measurements[0], narrow) ||
        moreInformative(rig, identity, empty, Front, narrow, narrow))
        throw std::runtime_error("Information selection must be consistent and preserve exact ties");
    for (double pitch : {-.006, .006}) {
        Matches slope;
        for (int side = 0; side < 4; ++side) {
            for (int n = 0; n < 24; ++n) {
                const double x = (side == 0 || side == 3 ? 1. : -1.) * (2.6 + .1 * (n % 6));
                const double y = (side < 2 ? -1. : 1.) * (1.6 + .1 * (n / 6));
                const cv::Vec3d point(x, y, x * pitch);
                const auto projected = [&](int camera) {
                    const cv::Vec3d origin = rig[camera].origin;
                    return origin + (point - origin) * (origin[2] / (origin[2] - point[2]));
                };
                slope[side].push_back({projected(side), projected((side + 1) % 4), {}});
            }
        }
        cv::Vec2d local;
        if (!explainedByPlane(rig, identity, slope, &local) || std::abs(local[0] - pitch) > .0005)
            throw std::runtime_error("Local slope must be explained independently from mounting angles");
    }

    CalibrationReport report;
    Rotations solution;
    if (solveGround(rig, measurements, solution, -1, report) || report.informationRank != 11)
        throw std::runtime_error("A rank-11 observation must not produce a full rotation update");
    if (!solveGround(rig, measurements, solution, Front, report) || report.informationRank != 11
        || std::abs(std::atan2(solution[Front](1, 0), solution[Front](0, 0)) + angle) > 1.e-7)
        throw std::runtime_error("The independent front yaw was not recovered");
    for (int i : {Right, Rear, Left})
        if (cv::norm(solution[i] - identity[i]) != 0)
            throw std::runtime_error("A frozen rotation changed");
    if (checkGroundYaw(rig, measurements, solution, Rear, report) || report.informationRatio != 0)
        throw std::runtime_error("A perfectly aligned but ambiguous rear yaw was declared observable");
}
