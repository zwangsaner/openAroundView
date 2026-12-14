#pragma once
#include "ImageSource.h"
#include "Nv12Capture.h"
#include "avm/Projection.h"
#include <opencv2/videoio.hpp>

namespace avm {
enum class CameraFormat { Bgr, Mjpeg, Nv12 };
class FrameSource final : public ImageSource {
  public:
    FrameSource(const Rig &rig, const std::vector<std::string> &inputs, const std::string &standard,
                double rate, CameraFormat format = CameraFormat::Bgr, const CaptureAllocator &allocate = {});
    FrameSource(const Rig &rig, const std::vector<std::string> &paths, const std::string &standard,
                double rate, bool mjpegPackets)
        : FrameSource(rig, paths, standard, rate, mjpegPackets ? CameraFormat::Mjpeg : CameraFormat::Bgr) {}
    static std::vector<std::string> replayPaths(const std::string &directory, CameraFormat format);
    ~FrameSource() override;
    // Preserve original V4L2 or recorded MJPEG packets for the network worker.
    bool readMjpeg(ImageSet &images, Frames &encoded);
    static bool usesDevices(const std::vector<std::string> &inputs);
    bool read(ImageSet &images) override;
    void rewind() override;
    // Optional bounded preload for immutable files. Keeps the allocator's leases
    // through rewinds and lets both video and vision consume the same planes.
    std::uint64_t cacheNv12(const CaptureAllocator &allocate, std::uint64_t maxBytes);

  private:
    CameraFormat m_format;
    std::array<cv::Size, 4> m_sizes;
    std::array<std::shared_ptr<void>, 4> m_raw;
    std::uint64_t m_count = 0;
    std::vector<Nv12Frames> m_cached;
    std::array<std::unique_ptr<Nv12Capture>, 4> m_devices;
    bool readNv12Files(ImageSet &images);
    bool readFrames(ImageSet &images);
    Frames m_images;
    std::array<cv::VideoCapture, 4> m_cap;
    bool m_overrideRate = false;
    double m_start = -1;
};
} // namespace avm
