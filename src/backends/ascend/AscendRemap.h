#pragma once

#include "avm/RemapBackend.h"
#include <cstdint>

namespace avm {
class AscendImages;
struct AscendRemapStats {
    std::uint64_t prepared = 0, completed = 0, rejected = 0, failed = 0, directInputs = 0;
};

class AscendRemap : public RemapBackend {
  public:
    // Only registered, live device buffers can bypass staging. Clear after processing.
    virtual void bind(const AscendImages *decoded) = 0;
    virtual AscendRemapStats stats() const = 0;
};

// Create, run and release the DVPP session on the same thread.
// Initialization failures throw std::runtime_error.
std::shared_ptr<AscendRemap> createAscendRemap();
} // namespace avm
