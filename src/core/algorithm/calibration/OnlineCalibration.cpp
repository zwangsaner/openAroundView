#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "CalibrationState.h"

namespace avm {
using calibration::checkLength;
using calibration::groupDuration;
using calibration::identity;
using calibration::maxChecks;
using calibration::maxSamples;

OnlineCalibration::State::State(const Rig& rig, const VehicleGeometry& v, bool update)
    : nominal(rig),
      geometry(v),
      estimate(update),
      current(rig)
{
    validateRig(rig);
    validateVehicleGeometry(v);
    for (int i = 0; i < 4; ++i) {
        if (rig[i].origin[2] < .25)
            throw std::invalid_argument("Online calibration needs cameras at least 0.25 m above ground");
        maps[i].build(i, rig, v);
    }
    if (estimate)
        markings.reset(new calibration::MarkingCalibration(rig, v));
}

void OnlineCalibration::State::clearWindow()
{
    window.clear();
    if (reference)
        reference->discard();
    phase = Phase::Monitoring;
    model = Model::JointGround;
    consistentCamera = -1;
    yawRegression = 0;
    yawCamera = -1;
    yawDelta = 0;
    gear = '?';
}

void OnlineCalibration::State::install(bool changed)
{
    activeYawCamera = changed ? yawCamera : -1;
    activeYawDelta = changed ? yawDelta : 0;
    active = changed ? candidate : identity;
    installation = changed ? Installation::Corrected : Installation::Survey;
    current = changed ? preview.rig : nominal;
    clearWindow();
    streak = regression = {};
}

void OnlineCalibration::State::prepareCandidate()
{
    preview.rig = nominal;
    for (int i = 0; i < 4; ++i) {
        auto& c = preview.rig[i];
        c.opticalToWorld = cv::Matx33f(candidate[i]) * c.opticalToWorld;
        c.heading = std::atan2(c.opticalToWorld(1, 2), c.opticalToWorld(0, 2));
    }
    validateRig(preview.rig);
    ++preview.revision;
    phase = Phase::Validating;
}

CalibrationStatus OnlineCalibration::State::finishValidation(ProjectionState projection, CalibrationReport& report)
{
    if (window.checks < checkLength)
        return CalibrationStatus::Validating;
    // Keep the active rig and check each additional independent sample.
    // Bound the lifetime of an unfinished job and the signature history.
    if (projection == ProjectionState::Pending) {
        if (window.checks < maxChecks) {
            report.reason = "projection_pending";
            return CalibrationStatus::Validating;
        }
        report.reason = "projection_timeout";
        clearWindow();
        return CalibrationStatus::Rejected;
    }
    install(true);
    return CalibrationStatus::Accepted;
}

Frames OnlineCalibration::State::grayscale(const ImageSet& images) const
{
    Frames gray;
    const bool nv12 = images.isNv12();
    for (int i = 0; i < 4; ++i) {
        if (nv12)
            gray[i] = images.nv12[i].y;
        else {
            if (images.bgr[i].empty() || images.bgr[i].type() != CV_8UC3)
                throw std::invalid_argument("Online calibration needs four BGR or NV12 images");
            cv::cvtColor(images.bgr[i], gray[i], cv::COLOR_BGR2GRAY);
        }
        const cv::Size size = nominal[i].size;
        if (gray[i].size() != size) {
            if (int64_t(gray[i].cols) * size.height != int64_t(gray[i].rows) * size.width)
                throw std::invalid_argument("Camera aspect ratio differs from calibration");
            cv::resize(gray[i], gray[i], size, 0, 0, cv::INTER_AREA);
        }
    }
    return gray;
}

CalibrationStatus OnlineCalibration::State::sample(
    const ImageSet& images,
    const Vehicle& vehicle,
    ProjectionState projection,
    CalibrationReport& report
)
{
    const double now = images.exposureSeconds;
    if (!std::isfinite(now) || now < 0 || (last >= 0 && now < lastExposure))
        throw std::invalid_argument("Invalid camera clock, reset calibration before replay");
    Matches raw;
    Signature signature;
    const bool motion = vehicle.valid && validVehicleSignals(vehicle) && (vehicle.gear == 'D' || vehicle.gear == 'R')
                        && vehicle.speed >= 1 && vehicle.speed <= 12 && std::abs(vehicle.steering) <= 10;
    const bool straight = motion && std::abs(vehicle.steering) <= 2;
    if (usingMarkings() && straight)
        window.markingDistance += (now - lastExposure) * vehicle.speed / 3.6;
    lastExposure = now;
    if (usingMarkings()
        && (!straight || gear != vehicle.gear || now - last > 1. || now - window.markingStart > 6.5
            || window.markingDistance > 6.)) {
        clearWindow();
        streak = regression = {};
    }
    // More frequent measurements only during a confirmed stripe track.
    // Require at least 16 cm of indicated travel and independent images.
    const double interval = !usingMarkings() ? .2 : std::max(1. / 15., .16 * 3.6 / vehicle.speed);
    if (last >= 0 && now - last < interval - 1.e-7)
        return CalibrationStatus::Skipped;
    if ((last >= 0 && now - last > 1.) || (window.samples && now - window.groupStart > groupDuration + 1.e-7)
        || (estimate && gear != '?' && (!motion || gear != vehicle.gear))) {
        clearWindow();
        streak = regression = {};
    }
    const auto gray = grayscale(images);
    last = now;
    if (usingMarkings()) {
        MarkingObservation next;
        if (!markings->measure(gray, next)) {
            clearWindow();
            report.reason = "marking_lost";
            return CalibrationStatus::Insufficient;
        }
        return observeMarkings(gray, std::move(next), projection, report);
    }
    const auto observation = observeGround(gray, raw, signature);
    const bool reliable = observation == CalibrationStatus::Monitoring;
    if (!reliable)
        streak = regression = {};
    report.groupSamples = window.beginSample(now, reliable);
    bool complete = true, rollback = false, drift = false;
    for (int i = 0; i < 4; ++i) {
        rollback |= updateSeam(i, raw, report, reliable, motion);
        complete &= report.seams[i].observable;
        drift |= report.seams[i].drift;
    }
    if (observation == CalibrationStatus::Repeated) {
        clearWindow();
        return observation;
    }
    if (rollback) {
        if (calibration::explainedByPlane(nominal, active, window.partial)) {
            clearWindow();
            regression = {};
            report.reason = "ground_plane";
            return CalibrationStatus::Rejected;
        }
        install(false);
        return CalibrationStatus::RolledBack;
    }
    if (estimate && !motion) {
        clearWindow();
        return complete ? CalibrationStatus::MotionRequired : CalibrationStatus::Insufficient;
    }
    gear = vehicle.gear;
    // Even an empty local patch can lie between two long strokes. Only
    // the independent four-camera test can open a marking window.
    if (markings && !complete && straight && phase == Phase::Monitoring && (!isCorrected() || activeYawCamera >= 0)) {
        MarkingObservation first;
        if (markings->measure(gray, first)) {
            clearWindow();
            gear = vehicle.gear;
            phase = Phase::Collecting;
            model = Model::Markings;
            window.markingStart = now;
            window.markingDistance = 0;
            streak = regression = {};
            return observeMarkings(gray, std::move(first), projection, report);
        }
    }
    if (!reliable) {
        clearWindow();
        return observation;
    }
    window.remember(std::move(signature));
    // Never weaken a full-rotation candidate during validation. Only
    // consider normal-only seams once the 2D accumulation period ends.
    if (!complete && estimate && !isCorrected() && window.samples == maxSamples
        && (phase != Phase::Validating || model == Model::GroundYaw)
        && calibration::mixedSupport(window.partial, report)) {
        model = Model::GroundYaw;
        complete = true;
    }
    if (!complete) {
        report.fitFrames = window.fitCount;
        report.checkFrames = window.checks;
        if (window.samples == maxSamples) {
            report.reason = "coverage";
            clearWindow();
        } else {
            report.reason = "accumulating";
        }
        return CalibrationStatus::Insufficient;
    }
    if (!estimate) {
        clearWindow();
        return CalibrationStatus::Monitoring;
    }
    const auto matches = window.takeGroup();
    return phase == Phase::Validating ? validate(matches, projection, report) : collect(matches, drift, report);
}

OnlineCalibration::OnlineCalibration(const Rig& rig, const VehicleGeometry& v, bool estimate)
    : m_state(new State(rig, v, estimate))
{}

OnlineCalibration::~OnlineCalibration() = default;

const Rig& OnlineCalibration::rig() const
{
    return m_state->current;
}

void OnlineCalibration::reset()
{
    m_state->install(false);
    if (m_state->reference)
        m_state->reference->reset();
    m_state->last = -1;
}

std::string OnlineCalibration::visualReference() const
{
    return m_state->reference ? m_state->reference->encode() : std::string();
}

void OnlineCalibration::loadVisualReference(const std::string& data)
{
    if (!m_state->estimate || m_state->last >= 0)
        throw std::invalid_argument("Load a visual reference before starting estimation");
    std::unique_ptr<calibration::SceneReference> profile(new calibration::SceneReference(m_state->nominal));
    profile->load(data);
    m_state->reference = std::move(profile);
}

const CalibrationCandidate* OnlineCalibration::pending() const
{
    return m_state->phase == State::Phase::Validating ? &m_state->preview : nullptr;
}

CalibrationReport OnlineCalibration::observe(const ImageSet& images, const Vehicle& vehicle, ProjectionState projection)
{
    CalibrationReport report;
    report.status = m_state->sample(images, vehicle, projection, report);
    for (int i = 0; i < 4; ++i)
        report.correctionDeg[i] = calibration::degrees(m_state->active[i]);
    return report;
}
} // namespace avm
