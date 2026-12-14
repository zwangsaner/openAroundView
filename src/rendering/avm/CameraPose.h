#pragma once

namespace osv {
// Render-time values only. Input gestures and spring targets belong to the runtime.
struct CameraPose
{
    float yaw, elevation, zoom, top, wheels;
};
} // namespace osv
