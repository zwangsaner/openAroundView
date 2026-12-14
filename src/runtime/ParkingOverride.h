#pragma once

#include <optional>

#include "CameraRig.h"

namespace osv {
// Remember the manual view once, even if several automatic triggers overlap.
// The camera springs belong to that view. Live signals and assist switches do not.
class ParkingOverride
{
    struct ManualView
    {
        uint32_t view, side;
        CameraRig rig;
    };

    std::optional<ManualView> manual;

public:
    bool active() const
    {
        return manual.has_value();
    }

    // The input supplies the nearest obstacle side, otherwise the requested turn side.
    void update(OsvState& s, CameraRig& rig, int side)
    {
        s.features &= ~OSV_TURN_ASSIST;
        if (s.valid && s.gear == 'R')
            side = 2;
        else if (s.alert)
            side = std::max(0, side);
        else if (s.valid && (side == 1 || side == 3))
            s.features |= OSV_TURN_ASSIST;
        else {
            if (manual) {
                s.view = manual->view;
                s.side = manual->side;
                rig = manual->rig;
                manual.reset();
            }
            return;
        }

        if (!manual) {
            // An interrupted clip must never resume without a new playback request.
            manual = s.view == OSV_REPLAY ? ManualView{OSV_HOME, 0, {}} : ManualView{s.view, s.side, rig};
            s.playing = 0;
            s.view = OSV_SPLIT;
            rig.select(OSV_SPLIT, true);
        }
        s.side = std::clamp(side, 0, 3);
    }
};
} // namespace osv
