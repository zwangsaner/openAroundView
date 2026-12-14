#include "adapters/avm/RigCalibration.h"
#include "adapters/avm/VehicleConfig.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <exception>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {

constexpr unsigned int kAtlasWidth = 2048;
constexpr unsigned int kAtlasHeight = 512;
constexpr std::size_t kCameraCount = 4;
static_assert(sizeof(unsigned int) == sizeof(std::uint32_t), "The exported index format is 32-bit");

using Sample = std::array<float, 3 + 2 * kCameraCount>;

bool ReadLegacyCalibration(avm::Rig& rig)
{
    for (auto& lens : rig) {
        auto& camera = lens.equidistant;
        std::cin >> camera.fx >> camera.fy >> camera.cx >> camera.cy
                 >> camera.image_width >> camera.image_height
                 >> camera.distortion1 >> camera.distortion2 >> camera.distortion3 >> camera.distortion4
                 >> camera.rotation.yaw >> camera.rotation.pitch >> camera.rotation.roll
                 >> camera.translation.x >> camera.translation.y >> camera.translation.z;
        if (!std::cin || camera.image_width <= 0 || camera.image_height <= 0) {
            return false;
        }
        lens.size = {int(camera.image_width), int(camera.image_height)};
        lens.origin = {camera.translation.x, camera.translation.y, camera.translation.z};
        const auto view = opticalFromBody(camera);
        for (int row = 0; row < 3; ++row)
            for (int col = 0; col < 3; ++col)
                lens.opticalToWorld(row, col) = view[row][col];
    }
    return true;
}

Sample Project(const avm::Rig& cameras, const float* xyz)
{
    const cv::Vec3f point(xyz[0], xyz[1], xyz[2]);
    Sample sample{{xyz[0], xyz[1], xyz[2]}};
    for (std::size_t index = 0; index < cameras.size(); ++index) {
        const auto& camera = cameras[index];
        cv::Point2f uv;
        if (camera.uv(point - camera.origin, uv)) {
            sample[3 + 2 * index] = uv.x;
            sample[4 + 2 * index] = uv.y;
        }
    }
    return sample;
}

// Above the metric floor, continue a viewing ray to the road or to a
// shared background cylinder. Projecting nearby bowl vertices directly
// gives adjacent cameras very different bearings for distant objects.
class PanoramaWall {
    static constexpr float distance = 30.f; // nominal background distance in metres
    float height = 0;
    std::array<float, kCameraCount> slope{};
    std::array<cv::Vec2f, kCameraCount> axes{};

public:
    explicit PanoramaWall(const avm::Rig& rig)
    {
        for (const auto& lens : rig)
            height += lens.origin[2] / rig.size();
        for (size_t i = 0; i < rig.size(); ++i) {
            const auto& lens = rig[i];
            axes[i] = {std::cos(lens.heading), std::sin(lens.heading)};
            // Find the elevation available above the horizon for this lens,
            // including the sensor crop. Keep a margin for bilinear sampling.
            float low = 0, high = 1;
            for (int step = 0; step < 14; ++step) {
                const float mid = .5f * (low + high);
                const cv::Vec3f point(distance * axes[i][0], distance * axes[i][1], height + distance * mid);
                cv::Point2f pixel;
                if (lens.pixel(point - lens.origin, pixel) && pixel.y > .01f * lens.size.height)
                    low = mid;
                else
                    high = mid;
            }
            slope[i] = low;
        }
    }

    bool supportsStreetView() const
    {
        // A low orbit exposes the entire skyline. If any lens sees less than
        // 15 degrees above the horizon, keep the steeper parking viewpoint.
        return *std::min_element(slope.begin(), slope.end()) >= std::tan(15.f * avm::Pi / 180.f);
    }

    void project(std::array<float, 3>& p) const
    {
        const float r = std::hypot(p[0], p[1]);
        if (height <= 0 || r <= 0 || r >= distance || p[2] <= 0)
            return;
        const float dz = p[2] - height;
        const float scale = dz < -height * r / distance ? -height / dz : distance / r;
        if (dz <= 0) {
            p[2] = std::max(0.f, height + dz * scale);
        } else {
            // Interpolate the vertical limit across camera seams. Preserve
            // the slope at the horizon and compress only higher elevations.
            const cv::Vec2f direction(p[0] / r, p[1] / r);
            float sum = 0, weight = 0;
            for (size_t i = 0; i < slope.size(); ++i) {
                const float c = std::max(0.f, direction.dot(axes[i]));
                sum += slope[i] * c * c;
                weight += c * c;
            }
            if (sum <= 0)
                return;
            const float limit = sum / weight;
            p[2] = height + distance * limit * std::tanh(dz / (r * limit));
        }
        p[0] *= scale;
        p[1] *= scale;
    }
};

std::array<float, 3> TrianglePoint(const std::vector<float>& points, unsigned int columns,
                                  float ringPosition, float columnPosition, unsigned int ringCount)
{
    const auto ring = std::min(static_cast<unsigned int>(ringPosition), ringCount - 2);
    const auto column = static_cast<unsigned int>(columnPosition);
    const auto next = (column + 1) % columns;
    const float radial = ringPosition - ring;
    const float angular = columnPosition - column;
    const float* inner = &points[3 * (ring * columns + column)];
    const float* diagonal = &points[3 * ((ring + 1) * columns + next)];
    const bool useOuter = radial >= angular;
    const float* corner = useOuter ? &points[3 * ((ring + 1) * columns + column)]
                                   : &points[3 * (ring * columns + next)];
    const float first = 1.0f - std::max(radial, angular);
    const float second = std::min(radial, angular);
    const float third = 1.0f - first - second;

    std::array<float, 3> position;
    for (unsigned int axis = 0; axis < position.size(); ++axis) {
        position[axis] = first * inner[axis] + second * diagonal[axis] + third * corner[axis];
    }
    return position;
}

template <class T>
void Write(std::ofstream& file, const T* data, std::size_t count)
{
    file.write(reinterpret_cast<const char*>(data), count * sizeof(T));
}

}

int main(int argc, char** argv)
{
    const std::string profile = (argc >= 3 && argc <= 5) ? argv[1] : "";
    const bool panorama = profile == "panorama";
    if (profile != "quadratic" && profile != "raised" && profile != "extended" && !panorama) {
        std::cerr << "Usage: osv_export_bowl <quadratic|raised|extended|panorama> <output.bin> <calibration.json> [vehicle.json]\n";
        return 1;
    }
    avm::Rig cameras;
    avm::VehicleGeometry vehicle;
    try {
        if (argc >= 4)
            cameras = avm::readRig(argv[3]);
        else if (!ReadLegacyCalibration(cameras)) {
            std::cerr << "Expected four complete camera calibrations on stdin.\n";
            return 1;
        }
        if (argc == 5) {
            const auto settings = avm::readVehicleConfig(argv[4]);
            settings.verifyOverride(settings.calibration, argv[3]);
            vehicle = settings.core.vehicle;
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }

    const PanoramaWall background(cameras);
    BowlMesh bowl;
    auto wall = BowlMesh::WallProfile::RaisedTransition;
    if (profile == "quadratic")
        wall = BowlMesh::WallProfile::Quadratic;
    else if (profile == "extended" || (panorama && background.supportsStreetView()))
        wall = BowlMesh::WallProfile::ExtendedWall;
    bowl.build(wall, vehicle);
    std::vector<unsigned int> indices;
    bowl.buildIndices(indices);
    const auto rings = bowl.ringCount();
    const auto columns = bowl.pointsPerRing();
    const auto& points = bowl.vertices();

    // Native little-endian output for the Isaac Sim validation tool.
    const std::array<std::uint32_t, 6> header{{rings, columns, bowl.firstWallRing(),
        static_cast<std::uint32_t>(indices.size()), kAtlasHeight, kAtlasWidth}};
    std::ofstream file(argv[2], std::ios::binary);
    Write(file, header.data(), header.size());
    Write(file, indices.data(), indices.size());
    for (std::size_t offset = 0; offset < points.size(); offset += 3) {
        const auto sample = Project(cameras, &points[offset]);
        Write(file, sample.data(), sample.size());
    }
    std::vector<Sample> row(kAtlasWidth);
    for (unsigned int y = 0; y < kAtlasHeight; ++y) {
        const float ring = static_cast<float>(y) * (rings - 1) / (kAtlasHeight - 1);
        for (unsigned int x = 0; x < kAtlasWidth; ++x) {
            const float column = (x + 0.5f) * columns / kAtlasWidth;
            auto position = TrianglePoint(points, columns, ring, column, rings);
            if (panorama && ring > bowl.firstWallRing())
                background.project(position);
            row[x] = Project(cameras, position.data());
        }
        Write(file, row.data(), row.size());
    }
    file.close();
    if (!file) {
        std::cerr << "Could not write all bowl samples.\n";
        return 1;
    }
    std::cout << "Exported " << rings * columns << " vertices and "
              << kAtlasWidth << " x " << kAtlasHeight << " projected texture samples\n";
}
