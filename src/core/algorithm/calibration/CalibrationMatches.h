#pragma once
#include <cmath>

#include "avm/Rig.h"

namespace avm {
namespace calibration {
struct Match
{
    cv::Vec3d first, second;
    // Zero for a point correspondence. For a line, only displacement along
    // the unit normal in vehicle coordinates is measurable.
    cv::Vec2d normal;

    bool edge() const
    {
        return normal.dot(normal) > 0;
    }

    cv::Vec2d axis(int d) const
    {
        return edge() ? normal : (d ? cv::Vec2d(0, 1) : cv::Vec2d(1, 0));
    }

    double error(const cv::Vec2d& delta) const
    {
        return edge() ? std::abs(normal.dot(delta)) : cv::norm(delta);
    }
};

using Matches = std::array<std::vector<Match>, 4>;

struct PatchMaps
{
    cv::Mat first, second, valid, corners;
    void build(int i, const Rig& rig, const VehicleGeometry& v);
    void extract(
        int i,
        const VehicleGeometry& v,
        const Frames& gray,
        std::vector<Match>& pairs,
        cv::Mat& firstSignature,
        cv::Mat& secondSignature
    ) const;
};

bool observable(const std::vector<Match>& pairs);
void accumulate(std::vector<Match>& group, const std::vector<Match>& sample);
} // namespace calibration
} // namespace avm
