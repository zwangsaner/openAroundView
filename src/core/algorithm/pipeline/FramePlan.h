#pragma once
#include "avm/Processor.h"

namespace avm {
// A full export owns the diagnostic grid. A display publisher only needs
// the requested layers. Alert processing may move bird sampling earlier.
struct Processor::FramePlan
{
    bool exportTerrain = true;
    bool deferDetail = false;
    bool needBird = true;

    FramePlan() = default;

    FramePlan(bool near, bool bgr, RenderLayers layers, bool prior)
        : exportTerrain(false),
          deferDetail(near && bgr && (prior || !layers.underbody)),
          needBird(!deferDetail || layers.wheels || layers.scene)
    {}

    bool requiresBird(const Vehicle& vehicle, unsigned invalid, bool motion, bool lane) const
    {
        return needBird || !vehicle.valid || invalid || motion || lane;
    }
};
} // namespace avm
