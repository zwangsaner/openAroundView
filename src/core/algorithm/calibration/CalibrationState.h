#pragma once
#include "ObservationWindow.h"
#include "avm/OnlineCalibration.h"

namespace avm {
struct OnlineCalibration::State
{
    using Rotations = calibration::Rotations;
    using Matches = calibration::Matches;
    using MarkingObservation = calibration::MarkingObservation;
    const Rig nominal;
    const VehicleGeometry geometry;
    const bool estimate;
    std::array<calibration::PatchMaps, 4> maps;
    Rig current;
    CalibrationCandidate preview;
    std::unique_ptr<calibration::MarkingCalibration> markings;
    std::unique_ptr<calibration::SceneReference> reference;
    int yawCamera = -1, activeYawCamera = -1;
    unsigned yawRegression = 0;
    enum class Phase
    {
        Monitoring,
        Collecting,
        Validating,
        Verifying
    };
    enum class Model
    {
        JointGround,
        GroundYaw,
        Markings,
        Neighbours,
        Scene
    };
    enum class Installation
    {
        Survey,
        Corrected
    };
    Phase phase = Phase::Monitoring;
    Model model = Model::JointGround;
    Installation installation = Installation::Survey;

    bool usingMarkings() const
    {
        return model == Model::Markings || model == Model::Neighbours || model == Model::Scene;
    }

    bool isCorrected() const
    {
        return installation == Installation::Corrected;
    }

    int consistentCamera = -1;
    double yawDelta = 0, activeYawDelta = 0;
    Rotations active = calibration::identity, candidate = calibration::identity;
    std::array<unsigned, 4> streak{}, regression{};
    using Signature = calibration::ObservationWindow::Signature;
    calibration::ObservationWindow window;
    double last = -1, lastExposure = 0;
    char gear = '?';

    State(const Rig& rig, const VehicleGeometry& v, bool update);
    void clearWindow();
    void install(bool changed);
    Frames grayscale(const ImageSet& images) const;
    CalibrationStatus observeGround(const Frames& gray, Matches& raw, Signature& signature) const;
    bool updateSeam(int i, Matches& raw, CalibrationReport& report, bool reliable, bool motion);
    CalibrationStatus validate(const Matches& matches, ProjectionState projection, CalibrationReport& report);
    CalibrationStatus finishValidation(ProjectionState projection, CalibrationReport& report);
    CalibrationStatus collect(const Matches& matches, bool drift, CalibrationReport& report);
    void prepareCandidate();
    CalibrationStatus rejectMarkings(CalibrationReport& report, const char* reason);
    CalibrationStatus proposeYaw(CalibrationReport& report);
    bool levelMarkings() const;
    bool fitNeighbours(CalibrationReport& report);
    CalibrationStatus fitMarkings(CalibrationReport& report);
    bool fitScene(CalibrationReport& report);
    CalibrationStatus
    observeMarkings(const Frames& gray, MarkingObservation&& o, ProjectionState projection, CalibrationReport& report);
    CalibrationStatus
    sample(const ImageSet& images, const Vehicle& vehicle, ProjectionState projection, CalibrationReport& report);
};
} // namespace avm
