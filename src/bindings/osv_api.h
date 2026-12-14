#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C"
{
#endif

#define OSV_ABI 1
    typedef struct OsvRuntime OsvRuntime;

    enum OsvView
    {
        OSV_HOME,
        OSV_ORBIT,
        OSV_BIRD,
        OSV_FRONT_WHEELS,
        OSV_REAR_WHEELS,
        OSV_CAMERA,
        OSV_WIDE,
        OSV_RAW,
        OSV_QUAD,
        OSV_REPLAY,
        OSV_SPLIT
    };

    enum OsvFeature
    {
        OSV_FILAMENT = 1,
        OSV_HISTORY = 2, // Current frame has observed ground inside the vehicle footprint.
        OSV_RECORDER = 4,
        OSV_NVDEC = 8,
        OSV_LIVE = 16,
        OSV_TURN_ASSIST = 32, // Turn assist owns the split view. Side 3 is left, 1 is right.
        OSV_TURN_CAMERA = 64 // Prefer the corrected side camera to the rear-quarter 3D view.
    };

    enum OsvSource
    {
        OSV_DEMO,
        OSV_CONNECTING,
        OSV_STREAM,
        OSV_UNAVAILABLE,
        OSV_FILE
    };

    enum OsvCommand
    {
        OSV_VIEW,
        OSV_DRAG,
        OSV_ZOOM,
        OSV_RESET,
        OSV_CAPTURE,
        OSV_UNDERBODY, // Body opacity in [0, 1]. Wheels retain higher opacity. Demo previews never set OSV_HISTORY.
        OSV_GUIDES,
        OSV_THEME,
        OSV_RECORD,
        OSV_CLIP,
        OSV_SEEK,
        OSV_PLAY,
        OSV_DEMO_GEAR,
        OSV_INERTIA,
        OSV_FINISH, // Body paint: 0 blue, 1 silver, 2 graphite, 3 garnet
        OSV_DEMO_OBSTACLE, // Independent demo sensor: camera side and range in metres, zero to clear.
        OSV_DEMO_TURN, // Matches vehicle.csv: 0 off, 1 left, 2 right, 3 hazards.
        OSV_SET_TURN_CAMERA // 0 rear-quarter 3D, 1 side camera. Does not change the selected side.
    };

    typedef struct
    {
        uint32_t abi, size;
        uint64_t frame_id, exposure_us, rendered;
        uint32_t features, source, view, side, capture, gear, valid, alert;
        float speed_kmh, steering_deg, nearest_m, coverage;
        uint32_t recording, clips, clip, playing;
        float position, duration, yaw, elevation, scale, opacity;
        uint32_t guides, night, animating, dirty;
        char message[192];
        char clip_name[96];
    } OsvState;

    uint32_t osv_version(void);
    // One opaque instance per host. Destroy on the owner thread after the last FFI call.
    OsvRuntime* osv_create(const char* recording_dir);
    void osv_destroy(OsvRuntime* host);
    int osv_snapshot(OsvRuntime* host, OsvState* output, uint32_t size);
    int osv_command(OsvRuntime* host, uint32_t command, double arg, double extra);
    // The platform adapter owns the current GL context and output framebuffer.
    // No texture or pixel pointers are exposed to Dart.
    int osv_attach(OsvRuntime* host, const void* scene, uint64_t bytes, void* shared_context);
    int osv_draw(OsvRuntime* host, uint32_t framebuffer, int width, int height);
    void osv_detach(OsvRuntime* host);
#ifdef __cplusplus
}
#endif
