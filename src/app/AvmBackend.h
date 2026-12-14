#pragma once

#include "avm/RemapBackend.h"
#ifdef OSV_HAS_ASCEND
#include "backends/ascend/AscendRemap.h"
#endif
#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace avm {
// Hardware selection belongs to application startup, independent of the car
// profile, camera input, and whether the source is a replay or a live vehicle.
inline std::shared_ptr<RemapBackend> applicationRemapBackend() {
    const char *value = std::getenv("OSV_AVM_BACKEND");
    const std::string selection = value ? value : "auto";
    if (selection == "cpu")
        return {};
    if (selection != "auto" && selection != "ascend")
        throw std::invalid_argument("OSV_AVM_BACKEND must be auto, cpu or ascend");
#ifdef OSV_HAS_ASCEND
    try {
        return createAscendRemap();
    } catch (const std::runtime_error &e) {
        if (selection == "ascend")
            throw;
        std::cerr << e.what() << ", using OpenCV remap\n";
    }
#else
    if (selection == "ascend")
        throw std::runtime_error("Ascend backend was not built");
#endif
    return {};
}
} // namespace avm
