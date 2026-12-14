#include "GroundCalibration.h"

#include <algorithm>
#include <cmath>

namespace avm {
namespace calibration {
const Rotations identity = {{Rotation::eye(), Rotation::eye(), Rotation::eye(), Rotation::eye()}};

Rotation increment(const cv::Vec3d& x)
{
    const double n = cv::norm(x);
    if (n < 1.e-12)
        return Rotation::eye();
    const Rotation cross(0, -x[2], x[1], x[2], 0, -x[0], -x[1], x[0], 0);
    return Rotation::eye() + cross * (std::sin(n) / n) + (cross * cross) * ((1 - std::cos(n)) / (n * n));
}

double degrees(const Rotation& r)
{
    return std::acos(std::max(-1., std::min(1., (cv::trace(r) - 1.) * .5))) * 180 / CV_PI;
}

namespace {
// Rotate the nominal ray about its own camera centre and intersect with z = 0.
// The two rows of J differentiate the intersection w.r.t. a left SO(3) increment.
using Jacobian = cv::Matx<double, 2, 3>;

cv::Vec2d intersect(const cv::Vec3d& center, const cv::Vec3d& point, const Rotation& rotation, Jacobian* j = nullptr)
{
    const cv::Vec3d r = rotation * (point - center);
    const double scale = -center[2] / r[2];
    if (j) {
        for (int k = 0; k < 3; ++k) {
            cv::Vec3d axis{};
            axis[k] = 1;
            const auto dr = axis.cross(r);
            for (int d = 0; d < 2; ++d)
                (*j)(d, k) = scale * (dr[d] - r[d] * dr[2] / r[2]);
        }
    }
    return {center[0] + scale * r[0], center[1] + scale * r[1]};
}

SeamMeasurement statistics(std::vector<double>& errors)
{
    std::sort(errors.begin(), errors.end());
    SeamMeasurement result;
    result.matches = unsigned(errors.size());
    if (!errors.empty()) {
        result.medianMm = .5 * (errors[(errors.size() - 1) / 2] + errors[errors.size() / 2]);
        result.p95Mm = errors[size_t(std::ceil(.95 * errors.size())) - 1];
    }
    return result;
}

} // namespace

SeamMeasurement measure(int i, const Rig& rig, const Rotations& rotations, const Matches& matches)
{
    const int j = (i + 1) % 4;
    std::vector<double> errors;
    for (const auto& pair : matches[i]) {
        auto a = intersect(rig[i].origin, pair.first, rotations[i]);
        auto b = intersect(rig[j].origin, pair.second, rotations[j]);
        errors.push_back(1000 * pair.error(a - b));
    }
    return statistics(errors);
}

// Fit z = ax + by with the mounts fixed at their current orientations. The
// first-order fit only proposes a plane. Verify it with exact ray intersections
// on every seam, using the same residual limits as a rotation candidate.
bool explainedByPlane(const Rig& rig, const Rotations& active, const Matches& matches, cv::Vec2d* estimate)
{
    cv::Matx22d normal = cv::Matx22d::zeros();
    cv::Vec2d rhs{};
    for (int i = 0; i < 4; ++i) {
        const int j = (i + 1) % 4;
        const cv::Vec3d a = rig[i].origin, b = rig[j].origin;
        for (const auto& pair : matches[i]) {
            const auto x = intersect(a, pair.first, active[i]);
            const auto y = intersect(b, pair.second, active[j]);
            for (int d = 0; d < (pair.edge() ? 1 : 2); ++d) {
                const auto axis = pair.axis(d);
                const auto row = x * ((x - cv::Vec2d(a[0], a[1])).dot(axis) / a[2])
                                 - y * ((y - cv::Vec2d(b[0], b[1])).dot(axis) / b[2]);
                normal += row * row.t();
                rhs += row * (x - y).dot(axis);
            }
        }
    }
    cv::Vec2d slope;
    if (!cv::solve(normal, rhs, slope, cv::DECOMP_CHOLESKY) || !(cv::norm(slope) <= .03))
        return false;
    const cv::Vec3d n(-slope[0], -slope[1], 1);
    const auto project = [&](int i, const cv::Vec3d& p, cv::Vec3d& out) {
        const cv::Vec3d center = rig[i].origin;
        const auto ray = active[i] * (p - center);
        if (ray.dot(n) >= -1.e-6)
            return false;
        out = center - ray * (center.dot(n) / ray.dot(n));
        return true;
    };
    for (int i = 0; i < 4; ++i) {
        std::vector<double> errors;
        for (const auto& pair : matches[i]) {
            cv::Vec3d a, b;
            if (!project(i, pair.first, a) || !project((i + 1) % 4, pair.second, b))
                return false;
            errors.push_back(1000 * pair.error({a[0] - b[0], a[1] - b[1]}));
        }
        const auto s = statistics(errors);
        if (!s.matches || s.medianMm > maxMedianMm || s.p95Mm > maxP95Mm)
            return false;
    }
    if (estimate)
        *estimate = slope;
    return true;
}

namespace {
// Point pairs measure two coordinates. Edges contribute only the normal
// component. Inspect the data matrix before fixing any weak directions.
struct GroundSystem
{
    cv::Mat normal = cv::Mat::zeros(12, 12, CV_64F), rhs = cv::Mat::zeros(12, 1, CV_64F);
    cv::Mat eigen, vectors;

    GroundSystem(const Rig& rig, const Matches& matches, const Rotations& rotations, bool refine)
    {
        for (int i = 0; i < 4; ++i) {
            const int j = (i + 1) % 4;
            const int index[] = {3 * i, 3 * i + 1, 3 * i + 2, 3 * j, 3 * j + 1, 3 * j + 2};
            for (const auto& m : matches[i]) {
                Jacobian ja, jb;
                const auto a = intersect(rig[i].origin, m.first, rotations[i], &ja);
                const auto b = intersect(rig[j].origin, m.second, rotations[j], &jb);
                const auto diff = a - b;
                const double error = m.error(diff);
                const double weight = 1. / (1 + error * error / (refine ? .000225 : .0025));
                for (int d = 0; d < (m.edge() ? 1 : 2); ++d) {
                    const auto axis = m.axis(d);
                    const auto ra = ja.t() * axis, rb = jb.t() * axis;
                    const double row[] = {ra[0], ra[1], ra[2], -rb[0], -rb[1], -rb[2]};
                    const double residual = diff.dot(axis);
                    for (int k = 0; k < 6; ++k) {
                        rhs.at<double>(index[k]) -= weight * row[k] * residual;
                        for (int l = 0; l < 6; ++l)
                            normal.at<double>(index[k], index[l]) += weight * row[k] * row[l];
                    }
                }
            }
        }
    }

    bool analyze(CalibrationReport& report)
    {
        report.informationSize = 12;
        report.informationRank = 0;
        report.informationRatio = 0;
        if (!cv::checkRange(normal) || !cv::checkRange(rhs) || !cv::eigen(normal, eigen, vectors)
            || eigen.at<double>(0) <= 0)
            return false;
        for (int k = 0; k < 12; ++k)
            report.informationRank += eigen.at<double>(k) >= eigen.at<double>(0) * 1.e-6;
        report.informationRatio = std::max(0., eigen.at<double>(11)) / eigen.at<double>(0);
        return true;
    }

    // Information for this yaw after eliminating the other eleven rotations.
    // A fixed prior must not rescue an axis with a component in the nullspace.
    bool observesYaw(int camera, CalibrationReport& report) const
    {
        const int axis = 3 * camera + 2;
        double missing = 0, variance = 0;
        for (unsigned k = 0; k < 12; ++k) {
            const double v = vectors.at<double>(k, axis);
            if (k < report.informationRank)
                variance += v * v / eigen.at<double>(k);
            else
                missing += v * v;
        }
        report.informationRatio = 0;
        if (missing > 1.e-6 || !(variance > 0))
            return false;
        report.informationRatio = 1. / (variance * eigen.at<double>(0));
        if (report.informationRatio < 1.e-5)
            return false;
        // At the fixed candidate the residual must not call for a different
        // rotation (including pitch/roll) of the suspect mount.
        const auto block = cv::Range(axis - 2, axis + 1);
        cv::Mat remaining;
        return cv::solve(normal(block, block), rhs.rowRange(block), remaining, cv::DECOMP_CHOLESKY)
               && cv::norm(remaining) <= .06 * CV_PI / 180;
    }
};

} // namespace

// D-optimal choice between complete observations of the same seam while
// waiting for the other views. The regularizer is used only for ranking.
// Independent verification and the final rank test always use unmodified data.
bool moreInformative(const Rig& rig, const Rotations& active, const Matches& fit, int seam,
                     const std::vector<Match>& previous, const std::vector<Match>& incoming)
{
    const GroundSystem base(rig, fit, active, false);
    const auto score = [&](const std::vector<Match>& points) -> double {
        Matches trial;
        trial[seam] = points;
        const GroundSystem sample(rig, trial, active, false);
        cv::Mat eigen;
        if (!cv::eigen(base.normal + sample.normal, eigen))
            return -INFINITY;
        double value = 0;
        for (int k = 0; k < eigen.rows; ++k)
            value += std::log1p(std::max(0., eigen.at<double>(k)));
        return value;
    };
    return score(incoming) > score(previous) + 1.e-6;
}

bool checkGroundYaw(
    const Rig& rig,
    const Matches& matches,
    const Rotations& candidate,
    int camera,
    CalibrationReport& report
)
{
    GroundSystem check(rig, matches, candidate, true);
    return check.analyze(report) && check.observesYaw(camera, report);
}

// Always solve against the immutable survey. The reduced model uses one
// scalar step and never applies a component from the weak eigenspace.
bool solveGround(const Rig& rig, const Matches& matches, Rotations& solution, int camera, CalibrationReport& report)
{
    solution = identity;
    for (int iter = 0; iter < 8; ++iter) {
        GroundSystem system(rig, matches, solution, iter != 0);
        if (camera >= 0) {
            const int axis = 3 * camera + 2;
            const double weight = system.normal.at<double>(axis, axis);
            if (!(weight > 0))
                return false;
            const double step = system.rhs.at<double>(axis) / weight;
            if (!std::isfinite(step) || std::abs(step) > maxAngleDeg * CV_PI / 180)
                return false;
            solution[camera] = increment({0, 0, step}) * solution[camera];
            if (degrees(solution[camera]) > maxAngleDeg)
                return false;
            if (std::abs(step) < 1.e-6)
                break;
            continue;
        }
        cv::Mat delta;
        if (!system.analyze(report) || report.informationRank != 12
            || !cv::solve(system.normal, system.rhs, delta, cv::DECOMP_CHOLESKY) || !cv::checkRange(delta))
            return false;
        for (int i = 0; i < 4; ++i) {
            const double* x = delta.ptr<double>() + 3 * i;
            solution[i] = increment({x[0], x[1], x[2]}) * solution[i];
            if (degrees(solution[i]) > maxAngleDeg)
                return false;
        }
        if (cv::norm(delta) < 1.e-6)
            break;
    }
    if (camera < 0)
        return true;
    return degrees(solution[camera]) >= minYawDeg && checkGroundYaw(rig, matches, solution, camera, report);
}

// A unique camera must explain both affected seams. The other two
// overlaps independently anchor its neighbours to the surveyed rig.
int driftCamera(const CalibrationReport& report)
{
    unsigned drift = 0;
    for (int i = 0; i < 4; ++i) {
        const auto& s = report.seams[i];
        if (s.medianMm >= driftMm)
            drift |= 1u << i;
        else if (s.medianMm > maxMedianMm || s.p95Mm > maxP95Mm)
            return -1;
    }
    for (int i = 0; i < 4; ++i) {
        const int previous = (i + 3) % 4;
        if (drift == ((1u << i) | (1u << previous))
            && (report.seams[i].observable || report.seams[previous].observable))
            return i;
    }
    return -1;
}

bool mixedSupport(const Matches& matches, const CalibrationReport& report)
{
    int full = 0;
    for (int i = 0; i < 4; ++i) {
        if (report.seams[i].observable) {
            ++full;
            continue;
        }
        if (report.seams[i].edgeMatches < 6)
            return false;
        double span = 0;
        for (const auto& a : matches[i])
            if (a.edge())
                for (const auto& b : matches[i])
                    if (b.edge())
                        span = std::max(span, cv::norm(a.first - b.first));
        if (span < .75)
            return false;
    }
    return full >= 2;
}

bool improves(const Rig& rig, const Rotations& active, const Rotations& candidate, const Matches& check)
{
    bool better = false;
    for (int i = 0; i < 4; ++i) {
        auto before = measure(i, rig, active, check);
        auto after = measure(i, rig, candidate, check);
        if (after.medianMm > maxMedianMm || after.p95Mm > maxP95Mm || after.medianMm > before.medianMm + 2
            || after.p95Mm > before.p95Mm + 5)
            return false;
        if (before.medianMm >= driftMm) {
            if (after.medianMm > before.medianMm * .65)
                return false;
            better = true;
        }
    }
    return better;
}
} // namespace calibration
} // namespace avm
