#pragma once

#include "avm/Projection.h"

namespace avm {

struct CameraRing {
    std::vector<std::string> names;
    std::vector<Lens> cameras;

    // Only the canonical four-camera topology can enter the live processor.
    Rig asRig() const;
};

CameraRing readCameraRing(const std::string &source, bool fromMemory = false);
Rig readRig(const std::string &source, bool fromMemory = false);

} // namespace avm
