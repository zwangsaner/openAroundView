#pragma once
#include "Types.h"
#include "avm/geometry/CameraModel.h"

namespace avm {
struct Lens {
    EquidistantCamera equidistant;
    MEICamera mei;
    bool unified = false;
    cv::Matx33f opticalToWorld;
    cv::Vec3f origin;
    float heading = 0;
    cv::Size size;
    // Optional lower limit of visible road. Each equal-width sensor bin stores
    // the first occluded row as a fraction of height, independent of analysis scale.
    std::vector<float> groundBottom;
    bool seesGround(const cv::Point2f &pixel) const {
        if (groundBottom.empty())
            return true;
        const auto bin = size_t((pixel.x + .5f) * groundBottom.size() / size.width);
        return bin < groundBottom.size() && pixel.y + .5f < groundBottom[bin] * size.height;
    }
    bool uv(const cv::Vec3f &worldRay, cv::Point2f &result) const;
    bool pixel(const cv::Vec3f &worldRay, cv::Point2f &result) const;
};
using Rig = std::array<Lens, 4>;
void validateLens(const Lens &lens);
void validateRig(const Rig &rig);
Frames calibrationSize(const Frames &native, const Rig &rig);
} // namespace avm
