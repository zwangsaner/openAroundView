#pragma once

#include "avm/geometry/VehicleGeometry.h"

#include <QByteArray>
#include <QImage>
#include <QVector3D>
#include <array>
#include <opencv2/core.hpp>
#include <vector>

namespace cockpit {

struct VehicleMesh {
    static constexpr int FloatsPerVertex = 12;
    std::vector<float> vertices;
    std::vector<quint32> indices;
    std::array<QVector3D, 4> wheelCenters;
    QImage baseColor;
    // Inward distance in metres, encoded as R8 UNORM. Zero outside the
    // chassis. Texture coordinates run from right to left and rear to front.
    cv::Mat chassisDepth;
};

VehicleMesh decodeVehicleMesh(const QByteArray &data, const avm::VehicleGeometry &geometry,
                              bool nativeGeometry = false);

} // namespace cockpit
