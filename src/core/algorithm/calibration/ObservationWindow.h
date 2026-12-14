#pragma once
#include "GroundCalibration.h"
#include "MarkingCalibration.h"

namespace avm {
namespace calibration {
constexpr unsigned fitLength = 5, checkLength = 3;
constexpr unsigned maxMarkingFit = fitLength + 2, maxChecks = checkLength + 2;
constexpr unsigned maxSamples = 3;
constexpr double groupDuration = .6;

// Fitting data is frozen during validation. Each partial group contributes
// at most one measurement per seam, even when a camera arrives late.
struct ObservationWindow
{
    using Signature = std::array<Frames, 2>;
    Matches fit, partial;
    std::vector<MarkingObservation> directions;
    unsigned planeGroups = 0, fitCount = 0, checks = 0, samples = 0;
    double groupStart = -1, markingStart = 0, markingDistance = 0;

    void clear();
    void restartMarkings();
    unsigned beginSample(double now, bool reliable);
    bool repeated(const Signature& current, int camera) const;
    void remember(Signature signature);
    Matches takeGroup();
    void addFit(const Matches& matches, const Rig& nominal, const Rotations& active, CalibrationReport& report);
    bool selectSeam(
        int i,
        Matches& raw,
        const Rig& nominal,
        const Rotations& active,
        bool validating,
        CalibrationReport& report
    );

private:
    std::vector<Signature> previous;
};
} // namespace calibration
} // namespace avm
