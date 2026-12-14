#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

#include "CalibrationState.h"

namespace avm {
using calibration::driftMm;
using calibration::fitLength;
using calibration::identity;
using calibration::maxMedianMm;
using calibration::maxSamples;

CalibrationStatus OnlineCalibration::State::observeGround(const Frames& gray, Matches& raw, Signature& signature) const
{
    bool empty = true;
    for (int i = 0; i < 4; ++i) {
        maps[i].extract(i, geometry, gray, raw[i], signature[0][i], signature[1][(i + 1) % 4]);
        empty &= raw[i].empty();
    }
    if (empty)
        return CalibrationStatus::Insufficient;
    for (int i = 0; i < 4; ++i) {
        // A missing camera cannot be bridged by earlier samples.
        if (raw[i].empty() && raw[(i + 3) % 4].empty()) {
            double lo, hi;
            cv::minMaxLoc(gray[i], &lo, &hi);
            if (hi - lo < 10)
                return CalibrationStatus::Insufficient;
        }
        // Either ground region can show motion. One frozen stream vetoes
        // the group even if all three other streams are moving.
        if (window.repeated(signature, i))
            return CalibrationStatus::Repeated;
    }
    return CalibrationStatus::Monitoring;
}

bool OnlineCalibration::State::updateSeam(int i, Matches& raw, CalibrationReport& report, bool reliable, bool motion)
{
    const bool previouslyValid = window.selectSeam(i, raw, nominal, active, phase == Phase::Validating, report);
    auto& s = report.seams[i];
    const auto reference = isCorrected() ? calibration::measure(i, nominal, identity, window.partial) : s;
    s.nominalMedianMm = reference.medianMm;
    s.nominalP95Mm = reference.p95Mm;
    if (s.observable && !previouslyValid && reliable) {
        streak[i] = s.medianMm >= driftMm ? std::min(3u, streak[i] + 1) : 0;
        const bool worse = isCorrected() && motion && s.medianMm > reference.medianMm + 8 && s.medianMm > maxMedianMm;
        regression[i] = worse ? regression[i] + 1 : 0;
    } else if (!s.observable && window.samples == maxSamples) {
        streak[i] = regression[i] = 0;
    }
    s.drift = s.observable && streak[i] == 3;
    return regression[i] >= 3;
}

CalibrationStatus OnlineCalibration::State::collect(const Matches& matches, bool drift, CalibrationReport& report)
{
    phase = Phase::Collecting;
    const int suspect = calibration::driftCamera(report);
    if (!window.fitCount)
        consistentCamera = suspect;
    else if (consistentCamera != suspect)
        consistentCamera = -1;
    report.selectiveYaw = model == Model::GroundYaw;
    if (model == Model::GroundYaw && consistentCamera < 0) {
        report.reason = "ground_consensus";
        clearWindow();
        return CalibrationStatus::Insufficient;
    }
    window.addFit(matches, nominal, active, report);
    if (window.fitCount < fitLength)
        return CalibrationStatus::Collecting;
    if (!drift) {
        clearWindow();
        return CalibrationStatus::Monitoring;
    }
    const bool plane =
        window.planeGroups * 2 > window.fitCount || calibration::explainedByPlane(nominal, active, window.fit);
    yawCamera = model == Model::GroundYaw ? consistentCamera : -1;
    if (plane || !calibration::solveGround(nominal, window.fit, candidate, yawCamera, report)
        || !calibration::improves(nominal, active, candidate, window.fit)) {
        report.reason = plane ? "ground_plane" : (model == Model::GroundYaw ? "ground_observability" : "fit");
        clearWindow();
        return CalibrationStatus::Rejected;
    }
    if (model == Model::GroundYaw) {
        const auto& r = candidate[yawCamera];
        yawDelta = std::atan2(r(1, 0), r(0, 0)) * 180 / CV_PI;
        report.yawCamera = yawCamera;
        report.yawDeltaDeg = yawDelta;
    }
    prepareCandidate();
    return CalibrationStatus::Validating;
}

CalibrationStatus
OnlineCalibration::State::validate(const Matches& matches, ProjectionState projection, CalibrationReport& report)
{
    report.fitFrames = window.fitCount;
    report.selectiveYaw = model == Model::GroundYaw;
    report.yawCamera = yawCamera;
    report.yawDeltaDeg = yawDelta;
    if (projection == ProjectionState::Failed) {
        report.reason = "projection_failed";
        clearWindow();
        return CalibrationStatus::Rejected;
    }
    report.checkFrames = ++window.checks;
    // A failed independent frame vetoes the candidate. Never refit on it.
    if (model == Model::GroundYaw) {
        if (calibration::driftCamera(report) != yawCamera
            || !calibration::checkGroundYaw(nominal, matches, candidate, yawCamera, report)) {
            report.reason = "ground_observability";
            clearWindow();
            return CalibrationStatus::Rejected;
        }
    }
    const bool plane = calibration::explainedByPlane(nominal, active, matches, &report.roadSlope);
    report.planeGroups = plane;
    if (plane || !calibration::improves(nominal, active, candidate, matches)) {
        report.reason = plane ? "ground_plane" : "validation";
        clearWindow();
        return CalibrationStatus::Rejected;
    }
    return finishValidation(projection, report);
}
} // namespace avm
