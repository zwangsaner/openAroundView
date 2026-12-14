#include <GLES3/gl3.h>
#include <chrono>
#include <cstdio>
#include <memory>
#include <mutex>
#include <stdexcept>

#include "CameraRig.h"
#include "ParkingOverride.h"
#include "bindings/osv_api.h"
#include "rendering/avm/Scene.h"
#include "rendering/filament/Showroom.h"
#ifndef __ANDROID__
#  include "LinuxSource.h"
#endif

namespace {
using Clock = std::chrono::steady_clock;

struct Request
{
    uint32_t id;
    double arg, extra;
};

bool parked(const OsvState& s)
{
    return s.valid && s.gear == 'P' && std::abs(s.speed_kmh) < .1f && !s.alert;
}
} // namespace

struct OsvRuntime
{
    std::mutex lock;
    OsvState state{}, published{};
    std::vector<Request> commands;
    std::string directory;
    osv::Assets assets;
    osv::Scene scene;
    osv::CameraRig rig;
    osv::ParkingOverride parking;
    int demoObstacleSide = -1, demoTurnSide = -1;
    osv::Overlay overlay;
    bool attached = false;
    void* room = nullptr;
    GLuint paint = 0;
    int width = 0, height = 0;
    Clock::time_point last;
    int missed = 0;
    uint32_t finish = 0;
#ifndef __ANDROID__
    std::unique_ptr<osv::LinuxSource> source;
#endif
    void publish(const char* error = nullptr)
    {
        auto& s = state;
        s.yaw = rig.yaw.x;
        s.elevation = rig.elevation.x;
        s.scale = rig.zoom.x;
        s.animating = rig.moving() || s.playing || s.recording || s.source != OSV_DEMO;
        if (error) {
            std::fprintf(stderr, "OSV: %s\n", error);
            std::snprintf(s.message, sizeof s.message, "%s", error);
        }
        std::lock_guard guard(lock);
        published = s;
        published.dirty = s.dirty || !commands.empty();
    }

    void select(int v, int side, bool snap = false)
    {
        if (v == OSV_REPLAY && (!parked(state) || state.recording || !state.clips))
            return;
        state.view = v;
        state.side = std::clamp(side, 0, v == OSV_REPLAY ? 4 : 3);
        if (v != OSV_REPLAY)
            state.playing = 0;
        rig.select(v, snap);
    }

    void apply(Request r)
    {
        auto& s = state;
        const int n = int(r.arg);
        if (parking.active() && (r.id == OSV_VIEW || r.id == OSV_CLIP || r.id == OSV_RESET || r.id == OSV_ZOOM))
            return;
        switch (r.id) {
            case OSV_VIEW:
                if (n >= 0 && n <= OSV_SPLIT)
                    select(n, int(r.extra));
                break;
            case OSV_DRAG:
                if (s.view == OSV_HOME || s.view == OSV_ORBIT)
                    rig.drag(r.arg, r.extra, s.view == OSV_HOME);
                break;
            case OSV_INERTIA:
                if (s.view == OSV_HOME || s.view == OSV_ORBIT)
                    rig.yaw.target += std::clamp(r.arg, -100., 100.);
                break;
            case OSV_ZOOM:
                rig.zoom.target = std::clamp(float(r.arg), .75f, 1.65f);
                break;
            case OSV_RESET:
                rig.select(s.view);
                break;
            case OSV_CAPTURE:
                if (s.source == OSV_DEMO && n >= 0 && n < 2) {
                    s.capture = n;
                    ++s.frame_id;
                }
                break;
            case OSV_UNDERBODY:
                s.opacity = std::clamp(float(r.arg), 0.f, 1.f);
                break;
            case OSV_GUIDES:
                s.guides = n != 0;
                break;
            case OSV_FINISH:
                finish = uint32_t(n);
                scene.setFinish(finish);
                break;
            case OSV_THEME:
                s.night = n != 0;
                break;
            case OSV_RECORD:
                if (n)
                    s.message[0] = 0;
                if (!n || ((s.features & OSV_RECORDER) && s.view != OSV_REPLAY))
                    s.recording = n != 0;
                break;
            case OSV_CLIP:
                if (parked(s) && !s.recording && n >= 0 && uint32_t(n) < s.clips) {
                    s.clip = n;
                    s.position = 0;
                    s.playing = 1;
                    select(OSV_REPLAY, 4);
                }
                break;
            case OSV_SEEK:
                if (s.view == OSV_REPLAY)
                    s.position = std::clamp(float(r.arg), 0.f, s.duration);
                break;
            case OSV_PLAY:
                if (s.view == OSV_REPLAY)
                    s.playing = n != 0;
                break;
            case OSV_DEMO_GEAR:
                if (s.source == OSV_DEMO && (n == 'R' || n == 'P' || n == 'D' || n == 'N')) {
                    s.gear = n;
                    // Preserve the original combined gear/front-sensor command.
                    if (demoObstacleSide < 0 || r.extra > 0) {
                        demoObstacleSide = -1;
                        s.nearest_m = r.extra > 0 ? r.extra : -1;
                        s.alert = s.nearest_m > 0 && s.nearest_m <= 1.5;
                    }
                }
                break;
            case OSV_DEMO_OBSTACLE:
                if (s.source == OSV_DEMO && n >= 0 && n < 4) {
                    s.nearest_m = r.extra > 0 ? r.extra : -1;
                    s.alert = s.nearest_m > 0 && s.nearest_m <= 1.5;
                    demoObstacleSide = s.alert ? n : -1;
                }
                break;
            case OSV_DEMO_TURN:
                if (s.source == OSV_DEMO)
                    demoTurnSide = n == 1 ? 3 : n == 2 ? 1 : -1;
                break;
            case OSV_SET_TURN_CAMERA:
                if (n)
                    s.features |= OSV_TURN_CAMERA;
                else
                    s.features &= ~OSV_TURN_CAMERA;
                break;
        }
    }

    void show(int w, int h)
    {
        // Resolve narrow light strips and spokes in the desktop demo. Only the
        // transparent car layer is supersampled, with a 2560 x 1440 ceiling.
        int scale = 1;
#ifndef __ANDROID__
        if (state.source == OSV_DEMO && w <= 1280 && h <= 720)
            scale = 2;
#endif
        const int targetWidth = w * scale, targetHeight = h * scale;
        if (!paint || targetWidth != width || targetHeight != height) {
            glActiveTexture(GL_TEXTURE9);
            GLuint old = paint;
            glGenTextures(1, &paint);
            glBindTexture(GL_TEXTURE_2D, paint);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, targetWidth, targetHeight, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
            if (old)
                glDeleteTextures(1, &old);
            glFinish();
            width = targetWidth;
            height = targetHeight;
        }
        if (!showroom_draw(room, paint, width, height, rig.yaw.x, rig.elevation.x, rig.zoom.x, state.night, finish)) {
            state.dirty = 1;
            if (++missed > 3) {
                state.features &= ~OSV_FILAMENT;
                showroom_destroy(room);
                room = nullptr;
                scene.draw(w, h, state, rig.pose(), overlay);
                return;
            }
        } else
            missed = 0;
        scene.showTexture(paint, state.night, rig.pose());
    }
};

uint32_t osv_version()
{
    return OSV_ABI;
}
OsvRuntime* osv_create(const char* dir)
try {
    auto host = std::make_unique<OsvRuntime>();
    host->directory = dir ? dir : "";
    auto& s = host->state;
    s.abi = OSV_ABI;
    s.size = sizeof s;
    s.opacity = 1;
    s.guides = 1;
    s.valid = 1;
    s.gear = 'P';
    s.nearest_m = -1;
    host->publish();
    return host.release();
} catch (...) {
    return nullptr;
}

void osv_destroy(OsvRuntime* h)
{
    if (h) {
        osv_detach(h);
        delete h;
    }
}

int osv_snapshot(OsvRuntime* h, OsvState* out, uint32_t bytes)
{
    if (!h || !out || bytes < sizeof *out)
        return 0;
    std::lock_guard guard(h->lock);
    *out = h->published;
    return 1;
}
int osv_command(OsvRuntime* h, uint32_t command, double a, double b)
try {
    if (!h || command > OSV_SET_TURN_CAMERA || !std::isfinite(a) || !std::isfinite(b) || std::abs(a) > 1e6
        || std::abs(b) > 1e6)
        return 0;
    if ((command == OSV_FINISH || command == OSV_DEMO_TURN) && (a < 0 || a > 3 || a != std::floor(a)))
        return 0;
    if (command == OSV_SET_TURN_CAMERA && a != 0 && a != 1)
        return 0;
    std::lock_guard guard(h->lock);
    if (h->commands.size() >= 256)
        return 0;
    h->commands.push_back({command, a, b});
    h->published.dirty = 1;
    return 1;
} catch (...) {
    return 0;
}

int osv_attach(OsvRuntime* h, const void* data, uint64_t bytes, void* shared)
{
    if (!h || h->attached)
        return 0;
    try {
        h->assets.load(data, bytes);
        auto& a = h->assets;
        auto& s = h->state;
        s.message[0] = 0;
        s.features &= OSV_TURN_CAMERA;
        s.dirty = 1;
        h->missed = 0;
        h->scene.load(a);
        h->scene.setFinish(h->finish);
        h->room = showroom_create(
            shared,
            a.material.data(),
            a.material.size(),
            reinterpret_cast<const float*>(a.body),
            a.h.carVertices,
            reinterpret_cast<const uint32_t*>(a.faces),
            a.h.carIndices
        );
        if (h->room)
            s.features |= OSV_FILAMENT;
#ifndef __ANDROID__
        h->source = std::make_unique<osv::LinuxSource>(a, h->directory, s);
#else
        s.features |= OSV_RECORDER;
        if (a.h.external)
            throw std::runtime_error("External calibration requires a matching video source");
#endif
        h->attached = true;
        h->last = Clock::now();
        h->publish();
        return 1;
    } catch (const std::exception& e) {
        osv_detach(h);
        h->publish(e.what());
        return 0;
    }
}

int osv_draw(OsvRuntime* h, uint32_t target, int w, int height)
{
    if (!h || !h->attached || w < 16 || height < 16)
        return 0;
    try {
        auto& s = h->state;
        s.dirty = 0;
        std::vector<Request> requests;
        {
            std::lock_guard guard(h->lock);
            h->commands.swap(requests);
        }
        for (auto r : requests)
            h->apply(r);
        int side = s.alert ? h->demoObstacleSide : h->demoTurnSide;
#ifndef __ANDROID__
        if (s.source != OSV_DEMO)
            side = h->source->poll(s);
#endif
        h->parking.update(s, h->rig, side);
        if (s.view == OSV_REPLAY && !parked(s))
            h->select(OSV_ORBIT, 0, true);
#ifndef __ANDROID__
        h->source->present(h->scene, s, h->overlay);
#endif
        auto now = Clock::now();
        h->rig.advance(std::chrono::duration<float>(now - h->last).count());
        h->last = now;
        glBindFramebuffer(GL_FRAMEBUFFER, target);
        glViewport(0, 0, w, height);
        if (s.view == OSV_HOME && h->room)
            h->show(w, height);
#ifdef __ANDROID__
        else if (s.view == OSV_REPLAY) {
            glClearColor(0, 0, 0, 1);
            glClear(GL_COLOR_BUFFER_BIT);
        }
#endif
        else if (s.source == OSV_UNAVAILABLE || s.source == OSV_CONNECTING) {
            glClearColor(.025f, .05f, .08f, 1);
            glClear(GL_COLOR_BUFFER_BIT);
        } else
            h->scene.draw(w, height, s, h->rig.pose(), h->overlay);
        ++s.rendered;
        h->publish();
        return 1;
    } catch (const std::exception& e) {
        h->state.recording = h->state.playing = 0;
        glBindFramebuffer(GL_FRAMEBUFFER, target);
        glClearColor(.02, .04, .06, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        h->publish(e.what());
        return 0;
    }
}

void osv_detach(OsvRuntime* h)
{
    if (!h)
        return;
#ifndef __ANDROID__
    h->source.reset();
#endif
    showroom_destroy(h->room);
    h->room = nullptr;
    if (h->paint)
        glDeleteTextures(1, &h->paint);
    h->scene.release();
    h->paint = 0;
    h->overlay = {};
    h->assets = {};
    h->attached = false;
    auto& s = h->state;
    s.recording = s.playing = 0;
    s.features &= OSV_TURN_CAMERA;
    s.coverage = 0;
    if (s.view == OSV_REPLAY)
        h->select(OSV_HOME, 0);
    h->publish();
}

#ifdef __ANDROID__
// Called on the EGL thread. The codec output surface is never shared with Dart.
bool androidRecordGroup(OsvRuntime* h)
{
    if (!h || !h->attached || !h->state.recording)
        return false;
    auto quad = h->state;
    quad.view = OSV_QUAD;
    try {
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(0, 0, 1280, 720);
        h->scene.draw(1280, 720, quad, h->rig.pose(), h->overlay);
        return true;
    } catch (const std::exception& e) {
        h->publish(e.what());
        return false;
    }
}

void androidMediaStatus(OsvRuntime* h, int clips, float position, float duration, bool playing, int status)
{
    if (!h)
        return;
    auto& s = h->state;
    s.clips = std::max(0, clips);
    s.position = position;
    s.duration = duration;
    s.playing = playing && s.view == OSV_REPLAY;
    if (status != 0) {
        s.recording = 0;
        if (s.view == OSV_REPLAY)
            h->select(OSV_HOME, 0, true);
        s.dirty = 1;
    }
    if (status < 0)
        h->publish("Android video codec or storage error");
    else
        h->publish();
}
#endif
