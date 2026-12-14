#pragma once
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <opencv2/core/mat.hpp>
#include <stdexcept>

namespace avm {
// Only device failures may trigger a software reconnect in automatic mode.
// Broken packets, timestamp errors and disconnects keep the current backend.
struct HardwareVideoError : std::runtime_error
{
    using std::runtime_error::runtime_error;
};

// Optional limited-range BT.601 YUV420p views of the decoder's reference-counted
// storage. Keep the owner with the views through the last GL texture upload.
struct Planar420
{
    std::shared_ptr<const void> owner;
    cv::Mat y, u, v;
};

using VideoPlanes = std::array<Planar420, 4>;

// Device pointers are opaque outside the CUDA/OpenGL adapter. The lazy
// download holds an AVFrame reference and is only for CPU consumers.
struct CudaNv12
{
    cv::Size size;
    std::array<std::uintptr_t, 2> address{};
    std::array<std::size_t, 2> pitch{};
    std::function<cv::Mat()> downloadBgr;
};

struct GpuVideo
{
    std::shared_ptr<void> context;
    void* stream = nullptr; // Producer stream, borrowed for the lifetime of context.
    std::array<CudaNv12, 4> cameras;

    explicit operator bool() const
    {
        return bool(context);
    }
};
} // namespace avm
