#pragma once
#include "RemapBackend.h"
#include "Rig.h"

namespace avm {
cv::Matx33f viewAxes(float heading, float pitch);
cv::Point2f sidePixel(const Rig &rig, int side, cv::Point3f point, cv::Size size);
bool sidePixel(const Rig &rig, int side, cv::Point3f point, cv::Size size, cv::Point2f &pixel);

// Reuse the same virtual camera for all vertices of one overlay.
class PanelProjection {
  public:
    PanelProjection(const Lens &lens, cv::Size size, bool front, bool wide = false, int panel = 0);
    cv::Vec3f rayAt(float u, float v) const;
    bool project(const cv::Vec3f &world, cv::Point2f &pixel) const;
    bool pixel(cv::Point3f p, cv::Point2f &output) const {
        return project(cv::Vec3f(p.x, p.y, p.z) - origin, output);
    }
  private:
    cv::Vec3f origin;
    cv::Matx33f axes;
    cv::Point2f centre;
    float focal, d;
};

// Single-camera correction for a display that already owns native images.
// It does not allocate a bird projection, compute gains or advance the algorithm.
class CameraViews {
  public:
    explicit CameraViews(const Rig &rig, std::shared_ptr<RemapBackend> backend = {})
        : m_rig(rig), m_backend(backend) {}
    void prepareSingle(int side, bool wide, const Frames &sources, cv::Size size);
    cv::Mat single(int side, bool wide, const Frames &sources, cv::Size size);
    // Normalized source coordinates and camera index, one entry per display pixel.
    cv::Mat textureMap(int side, bool wide, cv::Size size);

  private:
    Rig m_rig;
    std::shared_ptr<RemapBackend> m_backend;
    std::array<std::array<std::unique_ptr<RemapPlan>, 3>, 8> m_sidePlans;
    std::array<cv::Mat, 8> m_sideMaps, m_sideFractions;
    std::array<std::array<cv::Size, 4>, 8> m_sideSourceSize;
};
} // namespace avm
