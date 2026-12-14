#pragma once

#include <memory>

#include "adapters/VideoPlanes.h"

namespace osv {

// Both camera views and the bowl render from these same two texture arrays.
// Texture names live in the share group of the cockpit texture.
struct Nv12View
{
    unsigned y = 0, uv = 0;
    cv::Size size;
    std::uint64_t serial = 0;

    explicit operator bool() const
    {
        return y != 0;
    }
};

class Nv12Textures
{
public:
    Nv12Textures();
    ~Nv12Textures();
    // All calls below require a current OpenGL context in the same share group.
    static int cudaDevice();
    Nv12View upload(const avm::GpuVideo& video);
    void reset();

private:
    struct Storage;
    std::array<std::unique_ptr<Storage>, 2> m_storage;
    std::uint64_t m_serial = 0;
};
} // namespace osv
