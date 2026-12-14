#pragma once
#include "avm/Types.h"

namespace avm {
namespace evidence {
// A horizontal plane seen by two cameras induces a scale and translation
// between their ground projections, even with different sensor heights.
using Transfers = std::array<cv::Vec3f, 5>;
Transfers planes(const cv::Vec3f &from, const cv::Vec3f &to, const BirdGrid &grid = {});
void measureHeight(const Transfers &planes, const cv::Mat &reference, const cv::Mat &other,
                   cv::Point refOrigin, cv::Point otherOrigin, const cv::Mat &weights,
                   int a, int b, cv::Rect region, cv::Mat &cells);
} // namespace evidence
} // namespace avm
