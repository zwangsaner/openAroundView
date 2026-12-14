#pragma once
#include "ProjectionPlan.h"

namespace avm {
namespace projection_detail {
// Each corner may execute on a separate thread. No shared writable tiles.
struct SeamBuffers
{
    cv::Mat difference, local, region, labels, stats, centres;
    std::vector<float> score, confidence, votes;
    std::vector<int> discard, proposed;
};

struct SeamWorkspace
{
    std::array<SeamBuffers, 4> corners;
    cv::Mat canvas, coarse, full;
    Frames reduced;
};

struct Selection
{
    GroundScene* scene = nullptr;
    cv::Mat prior, instantaneous;
    unsigned invalid = 0;
    cv::Rect nearArea;
};

cv::Mat suppressDisagreement(
    const ProjectionPlan& plan,
    const Frames& tiles,
    const std::array<cv::Vec3f, 4>& gains,
    cv::Rect& bounds,
    const Selection& selection,
    SeamWorkspace& workspace,
    bool sampleCoarse
);
} // namespace projection_detail
} // namespace avm
