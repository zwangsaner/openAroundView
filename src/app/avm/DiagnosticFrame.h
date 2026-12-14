#pragma once
#include "avm/Processor.h"

namespace avm {
std::string viewName(View view);
View parseView(const std::string &viewName);

class DiagnosticFrame {
  public:
    explicit DiagnosticFrame(const CoreConfig &config)
        : m_guideConfig(config.guides), m_vehicle(config.vehicle), m_outline(outlineMask(m_vehicle)) {}
    double knownUnderbody(const FrameResult &result) const;
    cv::Mat composeFrame(Panorama &panorama, const FrameResult &result, View view, Guides guides,
                         double azimuth, double elevation);

  private:
    cv::Mat renderOrbit(Panorama &pano, const Vehicle &v, double wheel, double yaw, double pitch);
    ParkingGuideConfig m_guideConfig;
    VehicleGeometry m_vehicle;
    cv::Mat m_outline, m_orbitMap, m_fraction;
    double m_yaw = 100, m_pitch = 100;
};
} // namespace avm
