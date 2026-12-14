#pragma once

#include "avm/Processor.h"

#include <string>

namespace avm {

struct VehicleRenderingConfig {
    std::string model;
    bool nativeGeometry = false;
    float turnAssistSteeringDeg = 0; // Optional front-wheel angle trigger for the cockpit.
};

struct VehicleConfig {
    CoreConfig core;
    // Paths are resolved relative to the profile by this adapter only.
    std::string calibration, canMap, surface, sensors, manifest;
    // When a manifest is present, external overrides must match its resources.
    void verifyOverride(const std::string &configured, const std::string &actual) const;
    VehicleRenderingConfig rendering;
};

// Local consistency check for a deployable profile. No filesystem paths enter the wire format.
std::string vehicleManifest(const std::string &path);
VehicleConfig readVehicleConfig(const std::string &path);

} // namespace avm
