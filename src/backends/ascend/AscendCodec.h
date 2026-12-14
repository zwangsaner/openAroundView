#pragma once
#include "avm/Projection.h"
#include "adapters/PacketView.h"
#include <memory>
#include <functional>
#include <map>

namespace avm {
// Only memory issued by this pool may bypass the camera import. The driver
// owns the shared allocation until STREAMOFF and the last lease is released.
class AscendCapturePool {
  public:
    std::shared_ptr<void> allocate(std::size_t bytes, std::size_t pitch);
    bool owns(const Nv12Image &image) const;
  private:
    struct Entry {
        std::weak_ptr<void> allocation;
        std::size_t bytes, pitch;
    };
    std::map<const void *, Entry> m_entries;
};

// One reusable slot. The receiver writes directly to the device input
// buffer. Decoded cv::Mat headers borrow the slot until processing completes.
class AscendImages {
  public:
    AscendImages();
    ~AscendImages();
    unsigned char *reserve(std::size_t bytes);
    bool contains(const cv::Mat &frame) const;
    // Import capture memory once. VPC and all four video encoders share this slot.
    const Nv12Frames &stage(const Nv12Frames &source);
    // Writable destinations for live camera packets and hardware video decode.
    const Nv12Frames &prepareNv12(const Rig &rig, bool padded);
    const Nv12Frames &borrow(const Nv12Frames &source, const AscendCapturePool &pool);
    void releaseCapture();

  private:
    friend class AscendDecoder;
    friend class AscendVideoEncoder;
    struct Storage;
    std::unique_ptr<Storage> m_storage;
};

class AscendDecoder {
  public:
    AscendDecoder(const Rig &input, const Rig &output);
    ~AscendDecoder();
    void decode(AscendImages &slot, const Frames &jpeg, Frames &output);
    // Returns the number of cameras read directly from slot storage by VPC.
    unsigned convertNv12(AscendImages &slot, const Nv12Frames &images, Frames &output);

  private:
    struct Impl;
    std::unique_ptr<Impl> m;
};

// Four independent H.264/AVC low-delay streams. Each output lives in the
// caller's slot, shared by VPC and VENC until both consumers have finished.
class AscendVideoDecoder {
  public:
    explicit AscendVideoDecoder(const Rig &rig);
    ~AscendVideoDecoder();
    unsigned char *reserve(unsigned side, std::size_t bytes);
    void submit(unsigned side, std::uint64_t id, const Nv12Image &destination);
    void finish(std::uint64_t id, const Nv12Frames &destinations);
  private:
    struct Impl;
    std::unique_ptr<Impl> m;
};

class AscendVideoEncoder {
  public:
    AscendVideoEncoder(const Rig &input, unsigned fps, unsigned kbps);
    ~AscendVideoEncoder();
    void encode(const AscendImages &slot, std::uint64_t frameId, std::array<std::vector<uchar>, 4> &packets,
                const std::function<void(int, const PacketView *, size_t)> &ready = {});

  private:
    struct Impl;
    std::unique_ptr<Impl> m;
};

class AscendEncoder {
  public:
    AscendEncoder();
    ~AscendEncoder();
    void encode(const cv::Mat &bgr, std::vector<unsigned char> &jpeg);
  private:
    struct Impl;
    std::unique_ptr<Impl> m;
};
} // namespace avm
