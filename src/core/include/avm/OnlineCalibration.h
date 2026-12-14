#pragma once

#include <string>

#include "Rig.h"

namespace avm {

// Each entry refers to the seam from camera i to (i + 1) % 4.
struct SeamMeasurement
{
    // Unprefixed fields describe the disjoint group. frame* counts only this
    // exposure. Each edge contributes one constraint along its normal.
    unsigned matches = 0;
    unsigned frameMatches = 0, frameEdges = 0, edgeMatches = 0;
    double medianMm = 0, p95Mm = 0;
    double nominalMedianMm = 0, nominalP95Mm = 0;
    bool frameObservable = false, observable = false, drift = false;
};

enum class CalibrationStatus
{
    Skipped,
    Insufficient,
    Monitoring,
    MotionRequired,
    Repeated,
    Collecting,
    Validating,
    Rejected,
    Accepted,
    RolledBack,
    Verified
};

struct CalibrationReport
{
    CalibrationStatus status = CalibrationStatus::Skipped;
    std::string reason;
    // Measurements precede the decision. In candidate mode, nominal values
    // continue to describe the fixed surface while the candidate is evaluated.
    std::array<SeamMeasurement, 4> seams;
    // Absolute changes from the surveyed orientation. Origins and intrinsics stay fixed.
    std::array<double, 4> correctionDeg{};
    unsigned fitFrames = 0, checkFrames = 0; // Completed observation groups.
    unsigned groupSamples = 0;
    // Information before adding any prior. For markings the common heading
    // is unobservable, so the maximum relative rank is three.
    unsigned informationRank = 0, informationSize = 0;
    double informationRatio = 0;
    unsigned fitCoverage = 0, checkCoverage = 0;
    bool selectiveYaw = false;
    unsigned replacedSeams = 0, planeGroups = 0;
    cv::Vec2d roadSlope{}; // Local nuisance parameter, never installed in a rig.
    // Stripe-direction diagnostics, separate from absolute seam distances.
    bool markingYaw = false;
    bool adjacentYaw = false;
    bool sceneYaw = false, learnedReference = false;
    int sceneIndex = -1, sceneCamera = -1;
    double sceneDeltaDeg = 0, sceneCorrelation = 0;
    std::array<double, 4> parallelBearingDeg{};
    unsigned visibleCameras = 0, pairedSeams = 0;
    std::array<double, 4> bearingDeg{}, tiltDeg{};
    double lineMedianMm = 0, lineP95Mm = 0;
    // Both reduced models may propose a single yaw.
    int yawCamera = -1;
    double yawDeltaDeg = 0;

    bool changed() const
    {
        return status == CalibrationStatus::Accepted || status == CalibrationStatus::RolledBack;
    }
};

// A preview is for map preparation only. Its revision is unique within this
// stream, including across reset(). Never display it before Accepted.
struct CalibrationCandidate
{
    std::uint64_t revision = 0;
    Rig rig;
};

enum class ProjectionState
{
    Ready,
    Pending,
    Failed
};

// One instance per synchronized stream. All measurements use the original, unwarped
// camera images, even when the caller has installed a corrected rig for display.
class OnlineCalibration
{
public:
    OnlineCalibration(const Rig& nominal, const VehicleGeometry& vehicle, bool estimate);
    ~OnlineCalibration();
    CalibrationReport
    observe(const ImageSet& images, const Vehicle& vehicle, ProjectionState projection = ProjectionState::Ready);
    // Borrowed until the next observe() or reset().
    const CalibrationCandidate* pending() const;
    const Rig& rig() const;
    void reset();
    // Opaque, verified above-horizon image features. Import before the first exposure.
    std::string visualReference() const;
    void loadVisualReference(const std::string& data);

private:
    struct State;
    std::unique_ptr<State> m_state;
};
} // namespace avm
