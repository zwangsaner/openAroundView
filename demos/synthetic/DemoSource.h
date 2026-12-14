#pragma once
#include "adapters/avm/ImageSource.h"
#include "avm/Projection.h"

namespace avm {
Rig demoRig(const VehicleGeometry &vehicle = {});

class DemoSource final : public ImageSource {
  public:
    DemoSource(const Rig &rig, double rate);
    bool read(ImageSet &images) override;
    static VehicleSignals vehicleSignals(double time);
    void rewind() override { m_frame = 0; }

  private:
    Frames m_ground;
};
} // namespace avm
