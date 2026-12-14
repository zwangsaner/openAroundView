#include "MarkingEvidence.h"

#include <algorithm>
#include <cmath>

#include "GroundCalibration.h"

namespace avm {
namespace calibrated_markings {
using calibration::maxAngleDeg;
double spread(const Bearings& values, const MarkingObservation& o)
{
    double lo = 180, hi = -180;
    for (int i = 0; i < 4; ++i)
        if (o.sees(i)) {
            lo = std::min(lo, values[i]);
            hi = std::max(hi, values[i]);
        }
    return hi - lo;
}

// Eliminate a separate, unknown road bearing at each exposure. For the
// visible-camera indicator v, the Schur complement is diag(v) - vv'/sum(v).
// A common yaw is a gauge direction, never a measured correction. Give a
// camera at most one vote per exposure, regardless of the number of pixels.
bool yawObservable(const std::vector<MarkingObservation>& observations, size_t begin, CalibrationReport& report)
{
    cv::Matx44d info = cv::Matx44d::zeros();
    unsigned& coverage = begin ? report.checkCoverage : report.fitCoverage;
    coverage = 0;
    for (size_t k = begin; k < observations.size(); ++k) {
        const auto& o = observations[k];
        coverage |= o.paired;
        cv::Vec4d v;
        for (int i = 0; i < 4; ++i) {
            v[i] = o.sees(i) ? 1. : 0.;
            info(i, i) += v[i];
        }
        info -= v * v.t() * (1. / v.dot(v));
    }
    report.informationSize = 3;
    report.informationRank = 0;
    cv::Vec4d eigen;
    if (!cv::eigen(info, eigen))
        return false;
    for (int i = 0; i < 3; ++i)
        report.informationRank += eigen[i] > eigen[0] * 1.e-6;
    // Require the weakest relative direction to retain at least a fifth
    // of the information of a fully observed window of the same length.
    report.informationRatio = std::max(0., eigen[2]) / (observations.size() - begin);
    if (coverage != 15 || report.informationRank != 3 || report.informationRatio < .20)
        return false;
    for (size_t k = begin; k < observations.size(); ++k)
        if (!observations[k].corroborated(observations, begin))
            return false;
    return true;
}

// The opposite camera is the angular reference. Both neighbours have to
// corroborate the estimate within each phase, but may do so at different times.
bool supportsYaw(const MarkingObservation& o, int camera, double delta)
{
    if (camera < 0)
        return spread(o.bearing, o) <= maxSpreadDeg;
    if (!o.sees(camera) || !o.sees((camera + 2) % 4))
        return false;
    Bearings adjusted = o.bearing;
    adjusted[camera] += delta;
    if (spread(adjusted, o) > maxSpreadDeg || std::abs(delta) > maxAngleDeg)
        return false;
    for (int i = 0; i < 4; ++i) {
        if (i == camera || !o.sees(i))
            continue;
        const double before = std::abs(o.bearing[camera] - o.bearing[i]);
        if (before < .30 || std::abs(adjusted[camera] - o.bearing[i]) > .65 * before)
            return false;
    }
    return std::abs(adjusted[camera] - o.bearing[(camera + 2) % 4]) <= .14;
}

bool explainedByPitch(const MarkingObservation& observation, int camera, double delta)
{
    return std::abs(delta + observation.pitchBias[camera]) <= maxSpreadDeg;
}

// The visible graph is a three-camera chain. Its middle camera has
// two directly paired, independent neighbours. Neither endpoint can
// be updated using this model. The fourth camera has no angular vote.
bool pairedNeighbours(const MarkingObservation& o, int camera)
{
    return o.visible == (15u ^ (1u << ((camera + 2) % 4))) && o.paired == ((1u << camera) | (1u << ((camera + 3) % 4)));
}

double neighbourDelta(const MarkingObservation& o, int camera)
{
    const auto& b = o.parallelBearing;
    return .5 * (b[(camera + 1) % 4] + b[(camera + 3) % 4]) - b[camera];
}

// Veto only. If the two surveyed axes have the same skew relative to
// their mounting baseline, the visual correction might apply to *both*
// members of the pair. With no independent image evidence for the far
// member, do not break that symmetry by changing just one. Mount positions
// never supply an angle to the estimator.
bool ambiguousPair(const Rig& rig, int camera, double delta)
{
    const int opposite = (camera + 2) % 4;
    const auto offset = [&](int i, int j) {
        const auto axis = rig[i].opticalToWorld;
        const auto d = rig[i].origin - rig[j].origin;
        const double dot = d[0] * axis(0, 2) + d[1] * axis(1, 2);
        if (dot <= 0)
            return 180.;
        return std::atan2(double(d[0] * axis(1, 2) - d[1] * axis(0, 2)), dot) * 180 / CV_PI;
    };
    const double a = offset(camera, opposite), b = offset(opposite, camera);
    return std::abs(a - b) <= .10 && std::abs(a + delta) <= .14 && std::abs(b + delta) <= .14;
}

bool supportsNeighbours(const MarkingObservation& o, int camera, double delta)
{
    if (o.requireScene && (o.scene.index < 0 || std::abs(o.scene.delta - delta) > .06))
        return false;
    if (!pairedNeighbours(o, camera) || explainedByPitch(o, camera, delta)
        || std::abs(delta - neighbourDelta(o, camera)) > .14)
        return false;
    // Both raw and corrected directions must independently support a
    // *single* outlier on a straight road. Two displaced references
    // must not be able to outvote a healthy camera.
    for (Bearings b : {o.bearing, o.parallelBearing}) {
        for (int j : {(camera + 1) % 4, (camera + 3) % 4}) {
            const double before = std::abs(b[camera] - b[j]);
            if (std::abs(b[j]) > maxSpreadDeg || before < .30 || std::abs(b[camera] + delta - b[j]) > .65 * before)
                return false;
        }
        b[camera] += delta;
        if (spread(b, o) > maxSpreadDeg)
            return false;
    }
    return true;
}

// A missing target requires an actual image measurement of that target.
// Never count a different view's paint as support for it. Do not reuse
// any matched landmark image across the fit/validation boundary.
bool sceneSupport(const std::vector<MarkingObservation>& window, int camera, double delta)
{
    int previousIndex = -1;
    for (const auto& o : window) {
        if (!pairedNeighbours(o, (camera + 2) % 4) || o.scene.index <= previousIndex
            || spread(o.bearing, o) > maxSpreadDeg || std::abs(o.scene.delta - delta) > .06)
            return false;
        previousIndex = o.scene.index;
    }
    return true;
}

} // namespace calibrated_markings
} // namespace avm
