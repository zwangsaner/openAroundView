#pragma once
#include <memory>

#include "rendering/avm/Scene.h"

namespace osv {
// Only the render thread touches Scene. The acquisition thread publishes
// complete, immutable camera groups together with their exposure metadata.
class LinuxSource
{
    struct Impl;
    std::unique_ptr<Impl> input;

public:
    LinuxSource(const Assets&, const std::string& directory, OsvState&);
    ~LinuxSource();
    int poll(OsvState&);
    void present(Scene&, OsvState&, Overlay&);
};
} // namespace osv
