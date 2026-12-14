#pragma once

#include "avm/Types.h"
#include <memory>
#include <functional>

namespace avm {
// Optional page-backed capture pool. Drivers supporting USERPTR can write
// directly into an accelerator-owned buffer of the requested length and pitch.
using CaptureAllocator = std::function<std::shared_ptr<void>(std::size_t, std::size_t)>;

// Single-planar V4L2_PIX_FMT_NV12. A dequeued buffer stays mapped and out of
// the driver's queue until the last copy of the corresponding image expires.
class Nv12Capture {
  public:
    Nv12Capture(const std::string &path, const std::string &standard, cv::Size size, double fps,
                const CaptureAllocator &allocate = {});
    double fps() const { return m_rate; }
    Nv12Image read(double &timestampMs);

  private:
    struct Stream;
    std::shared_ptr<Stream> m_stream;
    double m_rate;
};
} // namespace avm
