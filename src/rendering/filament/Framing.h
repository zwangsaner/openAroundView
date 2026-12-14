#pragma once
#include <algorithm>

namespace osv {
// Normalized optical center (origin at bottom left) and half-height at unit
// depth. The Filament frustum and the floor shader must use the same rays.
struct Framing
{
    float x, y, halfHeight;
};

inline Framing showroomFraming(float aspect, float zoom)
{
    const float detail = std::clamp((zoom - 1.f) * 3.f, 0.f, 1.f);
    const float scale = std::clamp(aspect * .64f, .68f, 1.27f);
    const float wide = std::clamp((aspect - 1.95f) / .25f, 0.f, 1.f);
    return {.5f + (.095f - .075f * wide) * (1.f - detail), .555f - .035f * detail, .305f / scale};
}
} // namespace osv
