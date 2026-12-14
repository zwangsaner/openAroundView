#pragma once
#include <algorithm>
#include <cmath>

#include "bindings/osv_api.h"
#include "rendering/avm/CameraPose.h"

namespace osv {
struct Spring
{
    float x, target, velocity = 0;

    void snap(float v)
    {
        x = target = v;
        velocity = 0;
    }

    // Closed form critical damping. Stable across refresh rates and dropped frames.
    void advance(float dt, float rate)
    {
        float delta = x - target, c = velocity + rate * delta, decay = std::exp(-rate * dt);
        x = target + (delta + c * dt) * decay;
        velocity = (velocity - rate * c * dt) * decay;
        if (std::abs(x - target) < .0005f && std::abs(velocity) < .01f)
            snap(target);
    }

    bool moving() const
    {
        return x != target || velocity != 0;
    }
};

struct CameraRig
{
    Spring yaw{46, 46}, elevation{14, 14}, zoom{1, 1}, top{0, 0}, wheels{0, 0};

    CameraPose pose() const
    {
        return {yaw.x, elevation.x, zoom.x, top.x, wheels.x};
    }

    void select(int view, bool immediate = false)
    {
        const float goal = view == OSV_HOME ? 46.f : view == OSV_ORBIT ? 210.f : 180.f;
        yaw.target = yaw.x + std::remainder(goal - yaw.x, 360.f);
        elevation.target = view == OSV_HOME ? 14.f : 27.f;
        zoom.target = 1;
        top.target = view == OSV_BIRD || view == OSV_SPLIT;
        wheels.target = view == OSV_FRONT_WHEELS || view == OSV_REAR_WHEELS;
        if (immediate)
            for (auto* s : {&yaw, &elevation, &zoom, &top, &wheels})
                s->snap(s->target);
    }

    void drag(float dx, float dy, bool home)
    {
        yaw.snap(yaw.x + dx);
        elevation.snap(std::clamp(elevation.x + dy, home ? 5.f : 20.f, 80.f));
    }

    void advance(float dt)
    {
        for (auto* s : {&yaw, &elevation, &zoom, &top, &wheels})
            s->advance(std::clamp(dt, 0.f, .1f), 15);
    }

    bool moving() const
    {
        return yaw.moving() || elevation.moving() || zoom.moving() || top.moving() || wheels.moving();
    }
};
} // namespace osv
