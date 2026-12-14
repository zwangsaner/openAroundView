#pragma once
#include "ProjectionPlan.h"

namespace avm {
namespace projection_detail {
struct GainTable
{
    std::array<cv::Vec3f, 4> values{};
    cv::Vec3b corrected[4][256];
    bool valid = false, compact = false;
    void update(const std::array<cv::Vec3f, 4>& gains);
};

bool clippedFrame(const cv::Mat& image);
std::array<cv::Vec3f, 4> balance(const ProjectionPlan& plan, const Frames& frames, unsigned invalid);
} // namespace projection_detail
} // namespace avm
