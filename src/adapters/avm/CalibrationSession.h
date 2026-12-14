#pragma once

#include "avm/OnlineCalibration.h"
#include "avm/Processor.h"

namespace avm {
struct CalibrationOptions
{
    std::string mode = "off", output;
    std::string reference, referenceOutput;
    void validate(bool dynamicProjection) const;
};

// Fixed-map clients can export a candidate while continuing to render the survey.
// Only dynamic-projection clients are told to exchange maps.
class CalibrationSession
{
public:
    CalibrationSession(
        const CoreConfig& analysis,
        const CalibrationOptions& options,
        bool dynamicProjection,
        const Rig* native = nullptr
    );
    bool observe(
        const ImageSet& images,
        const VehicleSignals& telemetry,
        ProjectionState projection = ProjectionState::Ready
    );
    void reset();

    const CalibrationCandidate* pending() const
    {
        return m_options.mode == "auto" ? m_engine->pending() : nullptr;
    }

    bool rolledBack() const
    {
        return m_rolledBack;
    }

    const std::string& event() const
    {
        return m_event;
    }

    const Rig& rig() const
    {
        return m_native;
    }

private:
    std::unique_ptr<OnlineCalibration> m_engine;
    CalibrationOptions m_options;
    Rig m_native;
    double m_maxAge;
    std::string m_event;
    unsigned m_version = 0;
    unsigned m_referenceVersion = 0;
    bool m_rolledBack = false;
};
} // namespace avm
