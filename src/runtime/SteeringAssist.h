#pragma once

#include <cmath>

#include "bindings/osv_api.h"

namespace osv {
// Optional turn view for drives without indicators. The hold follows camera
// time, so repainting a frame never extends it or freezes the video.
class SteeringAssist
{
    static constexpr uint64_t holdUs = 1'000'000;
    uint64_t previousUs = 0, lastTurnUs = 0;
    int side = -1;

public:
    float enterDeg = 0;

    void reset()
    {
        side = -1;
    }

    int update(const OsvState& s)
    {
        if (enterDeg <= 0 || !s.valid || s.gear != 'D' || s.speed_kmh < .1f) {
            reset();
            return -1;
        }
        if (s.exposure_us < previousUs)
            reset();
        previousUs = s.exposure_us;

        // Small corrections can sustain the same view but cannot swap sides.
        const int candidate = s.steering_deg > 0 ? 3 : 1;
        const float limit = candidate == side ? .5f * enterDeg : enterDeg;
        if (std::abs(s.steering_deg) >= limit) {
            side = candidate;
            lastTurnUs = s.exposure_us;
        } else if (side >= 0 && s.exposure_us - lastTurnUs >= holdUs)
            reset();
        return side;
    }
};
} // namespace osv
