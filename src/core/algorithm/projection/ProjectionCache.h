#pragma once

#include "avm/Rig.h"

namespace avm {
// Local, disposable CPU data only. All dimensions and types are selected by
// the current rig, never by the file. A miss is equivalent to a cold start.
class ProjectionCache {
  public:
    ProjectionCache(const std::string &directory, const Rig &rig, const cv::Mat &grid, const VehicleGeometry &vehicle,
                    const std::array<cv::Size, 4> &sources, bool legacy = false);
    using Layers = std::array<cv::Mat, 10>;
    bool load(Layers &layers) const;
    void save(const Layers &layers) const;
    const std::string &path() const { return m_path; }

  private:
    std::string m_path, m_key;
    cv::Size m_grid;
};
} // namespace avm
