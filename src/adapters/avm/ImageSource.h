#pragma once
#include "avm/Types.h"

namespace avm {
class ImageSource {
  public:
    virtual ~ImageSource() = default;
    virtual bool read(ImageSet &images) = 0;
    virtual void rewind() = 0;

    double captureMonotonicSeconds() const { return m_captureMonotonic; }
    double captureEpochSeconds() const { return m_captureEpoch; }
    double fps() const { return m_rate; }
    bool still() const { return m_still; }
    bool live() const { return m_live; }

  protected:
    bool m_still = false, m_live = false;
    double m_rate = 30, m_captureEpoch = 0, m_captureMonotonic = 0;
    std::uint64_t m_frame = 0;
};
} // namespace avm
