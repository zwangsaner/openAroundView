#include <algorithm>
#include <cmath>

#include "CalibrationState.h"
#include "MarkingEvidence.h"

namespace avm {
using calibrated_markings::ambiguousPair;
using calibrated_markings::explainedByPitch;
using calibrated_markings::maxMedianTiltDeg;
using calibrated_markings::maxSpreadDeg;
using calibrated_markings::maxTiltDeg;
using calibrated_markings::neighbourDelta;
using calibrated_markings::pairedNeighbours;
using calibrated_markings::sceneSupport;
using calibrated_markings::spread;
using calibrated_markings::supportsNeighbours;
using calibrated_markings::supportsYaw;
using calibrated_markings::yawObservable;
using calibration::checkLength;
using calibration::fitLength;
using calibration::identity;
using calibration::MarkingObservation;
using calibration::maxAngleDeg;
using calibration::maxChecks;
using calibration::maxMarkingFit;
using calibration::minYawDeg;

template <class F>
double medianFit(const std::vector<MarkingObservation>& observations, int camera, F value)
{
    std::array<double, maxMarkingFit> data;
    unsigned count = 0;
    for (const auto& o : observations)
        if (o.sees(camera))
            data[count++] = value(o);
    if (!count)
        return 180.;
    std::sort(data.begin(), data.begin() + count);
    return .5 * (data[(count - 1) / 2] + data[count / 2]);
}

CalibrationStatus OnlineCalibration::State::rejectMarkings(CalibrationReport& report, const char* reason)
{
    report.reason = reason;
    clearWindow();
    return CalibrationStatus::Rejected;
}

CalibrationStatus OnlineCalibration::State::proposeYaw(CalibrationReport& report)
{
    report.yawCamera = yawCamera;
    report.yawDeltaDeg = yawDelta;
    candidate = identity;
    candidate[yawCamera] = calibration::increment({0, 0, yawDelta * CV_PI / 180});
    prepareCandidate();
    return CalibrationStatus::Validating;
}

bool OnlineCalibration::State::levelMarkings() const
{
    for (int i = 0; i < 4; ++i) {
        if (!window.directions.front().sees(i))
            continue;
        const auto tilt = [i](const MarkingObservation& o) { return std::abs(o.tilt[i]); };
        if (medianFit(window.directions, i, tilt) > maxMedianTiltDeg)
            return false;
    }
    return true;
}

bool OnlineCalibration::State::fitNeighbours(CalibrationReport& report)
{
    int camera = 0;
    while (camera < 4 && !pairedNeighbours(window.directions.front(), camera))
        ++camera;
    if (camera == 4)
        return false;
    for (const auto& o : window.directions)
        if (!pairedNeighbours(o, camera))
            return false;
    const double delta = medianFit(window.directions, camera, [camera](const MarkingObservation& o) {
        return neighbourDelta(o, camera);
    });
    if (std::abs(delta) < minYawDeg || std::abs(delta) > maxAngleDeg
        || medianFit(window.directions, camera, [camera](const MarkingObservation& o) {
               return std::abs(o.pitchBias[camera]);
           }) > maxSpreadDeg)
        return false;
    int previousIndex = -1;
    unsigned consistent = 0;
    for (const auto& o : window.directions) {
        if (!supportsNeighbours(o, camera, delta) || (o.requireScene && o.scene.index <= previousIndex))
            return false;
        previousIndex = o.scene.index;
        consistent += std::abs(delta - neighbourDelta(o, camera)) <= .10;
    }
    if (consistent * 2 <= window.fitCount)
        return false;
    model = Model::Neighbours;
    report.adjacentYaw = true;
    yawCamera = camera;
    yawDelta = delta;
    return true;
}

CalibrationStatus OnlineCalibration::State::fitMarkings(CalibrationReport& report)
{
    for (int i = 0; i < 4; ++i)
        if (medianFit(window.directions, i, [i](const MarkingObservation& o) { return std::abs(o.tilt[i]); })
            > maxMedianTiltDeg)
            return rejectMarkings(report, "marking_tilt");

    // Check the null hypothesis as rigorously as an update. It must
    // never create a projection, write a calibration file or report Accepted.
    bool aligned = true;
    for (const auto& o : window.directions)
        aligned &= supportsYaw(o, -1, 0);
    if (aligned) {
        phase = Phase::Verifying;
        return CalibrationStatus::Validating;
    }
    if (isCorrected())
        return rejectMarkings(report, "marking_inconsistent");

    for (int i = 0; i < 4; ++i) {
        if (!std::all_of(window.directions.begin(), window.directions.end(), [i](const MarkingObservation& o) {
                return o.sees(i) && o.sees((i + 2) % 4);
            }))
            continue;
        // Balance the two cross-check views. Otherwise the more
        // frequent view can dominate a median when the visible part
        // of a stripe (and its perspective bias) changes with the view.
        const auto difference = [i](const MarkingObservation& o) { return o.bearing[(i + 2) % 4] - o.bearing[i]; };
        const double a = medianFit(window.directions, (i + 1) % 4, difference);
        const double b = medianFit(window.directions, (i + 3) % 4, difference);
        if (std::abs(a - b) > .10)
            continue;
        const double delta = .5 * (a + b);
        if (std::abs(delta) < minYawDeg || std::abs(delta) > maxAngleDeg)
            continue;
        bool valid = true;
        for (const auto& o : window.directions)
            valid &= supportsYaw(o, i, delta);
        if (!valid)
            continue;
        for (const auto& o : window.directions)
            if (explainedByPitch(o, i, delta))
                return rejectMarkings(report, "marking_pitch");
        if (medianFit(window.directions, i, [i](const MarkingObservation& o) { return std::abs(o.pitchBias[i]); })
            > maxSpreadDeg)
            return rejectMarkings(report, "marking_pitch");
        if (yawCamera >= 0)
            return rejectMarkings(report, "marking_ambiguous");
        yawCamera = i;
        yawDelta = delta;
    }
    if (yawCamera < 0)
        return rejectMarkings(report, "marking_consensus");
    return proposeYaw(report);
}

bool OnlineCalibration::State::fitScene(CalibrationReport& report)
{
    if (window.directions.front().scene.index < 0)
        return false;
    int camera = 0;
    while (camera < 4 && window.directions.front().sees(camera))
        ++camera;
    if (camera == 4)
        return false;
    const double delta =
        medianFit(window.directions, (camera + 2) % 4, [](const MarkingObservation& o) { return o.scene.delta; });
    if (std::abs(delta) < minYawDeg || std::abs(delta) > maxAngleDeg || !sceneSupport(window.directions, camera, delta))
        return false;
    model = Model::Scene;
    report.sceneYaw = true;
    yawCamera = camera;
    yawDelta = delta;
    return true;
}

CalibrationStatus OnlineCalibration::State::observeMarkings(
    const Frames& gray,
    MarkingObservation&& o,
    ProjectionState projection,
    CalibrationReport& report
)
{
    report.groupSamples = 1;
    report.markingYaw = true;
    report.visibleCameras = o.visible;
    report.pairedSeams = o.paired;
    report.bearingDeg = o.bearing;
    report.parallelBearingDeg = o.parallelBearing;
    report.adjacentYaw = model == Model::Neighbours;
    report.sceneYaw = model == Model::Scene;
    report.tiltDeg = o.tilt;
    report.lineMedianMm = o.medianMm;
    report.lineP95Mm = o.p95Mm;
    report.fitFrames = window.fitCount;
    report.yawCamera = isCorrected() ? activeYawCamera : yawCamera;
    report.yawDeltaDeg = isCorrected() ? activeYawDelta : yawDelta;
    for (const auto& prior : window.directions)
        if (!calibration::MarkingCalibration::independent(o.signatures, prior.signatures)) {
            clearWindow();
            return CalibrationStatus::Repeated;
        }
    for (double tilt : o.tilt)
        if (std::abs(tilt) > maxTiltDeg)
            return rejectMarkings(report, "marking_tilt");
    if (!reference && o.visible == 15 && !isCorrected())
        reference.reset(new calibration::SceneReference(nominal));
    if (reference && !reference->ready() && o.visible == 15 && !isCorrected())
        reference->sample(gray);
    if (reference && reference->ready() && o.visible != 15) {
        int missing = 0;
        while (o.sees(missing))
            ++missing;
        // For a visible outlier include the unpainted view in the
        // three-view place check. A simultaneous second drift must
        // veto the update even if the remaining paint is consistent.
        const bool aligned = spread(o.bearing, o) <= maxSpreadDeg;
        const int suspect = aligned ? missing : (missing + 2) % 4;
        o.scene = reference->match(gray, suspect);
        o.requireScene = true;
        report.sceneCamera = suspect;
        report.sceneIndex = o.scene.index;
        report.sceneDeltaDeg = o.scene.delta;
        report.sceneCorrelation = o.scene.correlation;
    }
    if (activeYawCamera >= 0) {
        const bool original = o.sees(activeYawCamera) && spread(o.bearing, o) <= maxSpreadDeg;
        o.bearing[activeYawCamera] += activeYawDelta;
        const bool sceneWorse = !o.sees(activeYawCamera) && spread(o.bearing, o) <= maxSpreadDeg && o.scene.index >= 0
                                && std::abs(o.scene.delta) <= .06;
        const bool worse = sceneWorse || (original && spread(o.bearing, o) > maxSpreadDeg);
        if (worse && !yawRegression) {
            // Keep the first adverse frame even at a fit/check boundary.
            // The next two must be independent of it and of each other.
            window.restartMarkings();
            phase = Phase::Collecting;
            model = Model::Markings;
        }
        yawRegression = worse ? yawRegression + 1 : 0;
    }
    window.directions.push_back(std::move(o));
    if (phase == Phase::Collecting) {
        report.fitFrames = ++window.fitCount;
        const bool observable = yawObservable(window.directions, 0, report);
        if (yawRegression) {
            const bool paired =
                std::all_of(window.directions.begin(), window.directions.end(), [this](const MarkingObservation& s) {
                    return pairedNeighbours(s, activeYawCamera);
                });
            if (yawRegression >= 3 && (observable || paired || sceneSupport(window.directions, activeYawCamera, 0))) {
                install(false);
                return CalibrationStatus::RolledBack;
            }
            if (window.fitCount == maxMarkingFit)
                return rejectMarkings(report, "marking_coverage");
            report.reason = "marking_regression";
            return CalibrationStatus::Monitoring;
        }
        // A stationary view of parallel paint is ambiguous until another
        // independent exposure establishes that all four streams moved.
        if (window.fitCount == 1) {
            report.reason = "marking_motion";
            return CalibrationStatus::Insufficient;
        }
        if (window.fitCount >= fitLength && observable) {
            return fitMarkings(report);
        }
        if (window.fitCount == fitLength && !isCorrected() && report.informationRank == 2 && levelMarkings()) {
            if (fitNeighbours(report)) {
                if (!window.directions.front().requireScene && ambiguousPair(nominal, yawCamera, yawDelta))
                    return rejectMarkings(report, "paired_mount_ambiguity");
                return proposeYaw(report);
            }
            if (fitScene(report))
                return proposeYaw(report);
        }
        if (window.fitCount == maxMarkingFit)
            return rejectMarkings(report, "marking_coverage");
        if (window.fitCount >= fitLength && report.reason.empty())
            report.reason = "marking_coverage";
        return CalibrationStatus::Collecting;
    }
    report.checkFrames = ++window.checks;
    for (unsigned k = 0; k < window.fitCount; ++k)
        report.fitCoverage |= window.directions[k].paired;
    const bool observable = yawObservable(window.directions, window.fitCount, report);
    if (model == Model::Scene) {
        if (projection == ProjectionState::Failed)
            return rejectMarkings(report, "projection_failed");
        if (!sceneSupport(window.directions, yawCamera, yawDelta))
            return rejectMarkings(report, "scene_validation");
        return finishValidation(projection, report);
    }
    if (model == Model::Neighbours) {
        if (projection == ProjectionState::Failed)
            return rejectMarkings(report, "projection_failed");
        if (report.informationRank != 2 || !supportsNeighbours(window.directions.back(), yawCamera, yawDelta)
            || (window.directions.back().requireScene
                && window.directions.back().scene.index <= window.directions[window.directions.size() - 2].scene.index)
            || std::abs(yawDelta - neighbourDelta(window.directions.back(), yawCamera)) > .10)
            return rejectMarkings(report, "adjacent_validation");
        return finishValidation(projection, report);
    }
    if (!supportsYaw(window.directions.back(), yawCamera, yawDelta))
        return rejectMarkings(report, "marking_validation");
    if (yawCamera >= 0 && explainedByPitch(window.directions.back(), yawCamera, yawDelta))
        return rejectMarkings(report, "marking_pitch");
    if (yawCamera >= 0 && projection == ProjectionState::Failed)
        return rejectMarkings(report, "projection_failed");
    if (window.checks < checkLength)
        return CalibrationStatus::Validating;
    // Require a stable estimate on unseen images. A 0.10 degree
    // discrepancy corresponds to about 10 mm at a range of 6 m.
    if (yawCamera >= 0) {
        unsigned consistent = 0;
        for (unsigned k = window.fitCount; k < window.directions.size(); ++k) {
            const auto& b = window.directions[k].bearing;
            consistent += std::abs(b[yawCamera] + yawDelta - b[(yawCamera + 2) % 4]) <= .10;
        }
        if (consistent * 2 <= window.checks)
            return rejectMarkings(report, "marking_validation");
    }
    if (!observable) {
        if (window.checks == maxChecks)
            return rejectMarkings(report, "marking_coverage");
        report.reason = "marking_coverage";
        return CalibrationStatus::Validating;
    }
    if (yawCamera < 0) {
        report.reason = "relative_yaw";
        if (reference && !isCorrected()
            && std::all_of(window.directions.begin(), window.directions.end(), [](const MarkingObservation& s) {
                   return s.visible == 15 && s.paired == 15;
               }))
            report.learnedReference = reference->commit();
        clearWindow();
        return CalibrationStatus::Verified;
    }
    return finishValidation(projection, report);
}
} // namespace avm
