#include "rendering/mesh/VehicleMesh.h"
#include "rendering/avm/ChassisMask.h"
#include "avm/FrameState.h"

#include <QFile>
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>

int main(int argc, char **argv) {
    if (argc != 2)
        return 1;
    QFile model(QString::fromLocal8Bit(argv[1]));
    if (!model.open(QIODevice::ReadOnly))
        return 1;
    avm::VehicleGeometry geometry;
    geometry.frontOverhangM = .73;
    geometry.rearOverhangM = 1.02;
    geometry.wheelbaseM = 2.63;
    geometry.wheelRadiusM = .31;
    const auto mesh = cockpit::decodeVehicleMesh(model.readAll(), geometry);
    // Check the packed contract consumed by both vehicle.vert and paint.mat.
    // Untextured triangles carry the material ID in V and the wheel ID after it.
    std::array<bool, 4> calipers{}, rims{};
    bool paint = false, glass = false, leftLight = false, rightLight = false, tail = false;
    for (size_t i = 0; i < mesh.vertices.size(); i += cockpit::VehicleMesh::FloatsPerVertex) {
        const float *v = mesh.vertices.data() + i;
        if (!std::all_of(v, v + cockpit::VehicleMesh::FloatsPerVertex, [](float x) { return std::isfinite(x); })) {
            std::cerr << "Non-finite vertex attribute\n";
            return 1;
        }
        if (v[9] >= 0)
            continue;
        const int part = int(v[10]), wheel = int(v[11]);
        if (wheel >= 0 && wheel < 4) {
            calipers[wheel] |= part == 9;
            rims[wheel] |= part == 3;
        } else if (wheel == -1) {
            paint |= part == 1;
            glass |= part == 2;
            leftLight |= part == 7 && v[0] > 0 && v[1] > 0;
            rightLight |= part == 7 && v[0] > 0 && v[1] < 0;
            tail |= part == 8 && v[0] < 0;
        }
    }
    if (!paint || !glass || !leftLight || !rightLight || !tail) {
        std::cerr << "Missing body finish, glazing or lamp groups\n";
        return 1;
    }
    const auto &depth = mesh.chassisDepth;
    if (depth.empty() || depth.type() != CV_8U || depth.at<uchar>(depth.rows / 2, depth.cols / 2) < 120) {
        std::cerr << "No connected lower shell at the centre of the vehicle\n";
        return 1;
    }
    for (const int scale : {1, 2}) {
        const auto mask = cockpit::chassisMask(depth, geometry, scale);
        const double fraction = cv::countNonZero(mask) / double(mask.total());
        std::cout << "chassis area fraction at scale " << scale << " = " << fraction << '\n';
        if (fraction < .65 || fraction > .98 || !mask.at<uchar>(mask.rows / 2, mask.cols / 2))
            return 1;
        const auto area = avm::underbodyArea(geometry);
        const auto footprint = avm::carFootprint(geometry);
        const cv::Rect body((footprint.tl() - area.tl()) * scale, mask.size());
        cockpit::ChassisCoverage coverage(depth, geometry, scale);
        cv::Mat alpha(area.size() * scale, CV_8U, cv::Scalar(255));
        alpha(body).setTo(0, mask);
        if (coverage.fraction(alpha, area) != 0) {
            std::cerr << "Road outside the lower shell counted as underbody history\n";
            return 1;
        }
        alpha(body).colRange(0, body.width / 2).setTo(255);
        if (std::abs(coverage.fraction(alpha, area) - .5f) > .05f)
            return 1;
        alpha.setTo(255);
        if (coverage.fraction(alpha, area) != 1)
            return 1;
        for (int y : {2, mask.rows - 3})
            for (int x : {2, mask.cols - 3})
                if (mask.at<uchar>(y,x)) {
                    std::cerr << "History extends into a corner outside the bumper\n";
                    return 1;
                }
    }
    for (int i = 0; i < 4; ++i) {
        if (!calipers[i] || !rims[i]) {
            std::cerr << "Missing caliper or rim on wheel " << i << '\n';
            return 1;
        }
        const auto &hub = mesh.wheelCenters[i];
        const double axle = i < 2 ? geometry.frontAxleX() : geometry.rearAxleX();
        if (std::abs(hub.x() - axle) > 1e-5 || std::abs(hub.z() - geometry.wheelRadiusM) > 1e-5 ||
            hub.y() * (i % 2 ? -1 : 1) <= 0) {
            std::cerr << "Incorrect wheel centre for asymmetric vehicle geometry\n";
            return 1;
        }
    }
    return 0;
}
