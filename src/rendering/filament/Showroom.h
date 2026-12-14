#pragma once
#include <stdint.h>

// Do not exchange STL objects between the libc++ Filament SDK and the OpenCV host.
extern "C"
{
    void* showroom_create(
        void* shared,
        const void* material,
        uint32_t bytes,
        const float* vertices,
        uint32_t count,
        const uint32_t* indices,
        uint32_t elements
    );
    bool showroom_draw(
        void* room,
        uint32_t texture,
        uint32_t width,
        uint32_t height,
        float yaw,
        float pitch,
        float zoom,
        bool night,
        uint32_t finish
    );
    void showroom_destroy(void* room);
}
