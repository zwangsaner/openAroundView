#pragma once
#include "avm/Types.h"

namespace cockpit {
// Use the same texel centres and axis orientation as the GL mapping.
// The incoming patch may have a different density from the bird view.
inline cv::Mat chassisMask(const cv::Mat &depth, const avm::VehicleGeometry &geometry, int scale) {
    if (depth.empty())
        return {};
    const auto area = avm::carFootprint(geometry);
    const auto outline = avm::outlineMask(geometry, scale);
    cv::Mat mask(area.size() * scale, CV_8U, cv::Scalar(0));
    for (int y = 0; y < mask.rows; ++y) {
        auto *row = mask.ptr<uchar>(y);
        for (int x = 0; x < mask.cols; ++x) {
            const auto p =
                avm::groundPoint(area.x + (x + .5) / scale - .5, area.y + (y + .5) / scale - .5, geometry.grid);
            if (!outline.empty() && !outline.at<uchar>(y, x))
                continue;
            const int u = cvFloor((.5 + p.y / geometry.bodyWidthM) * depth.cols);
            const int v = cvFloor((.5 + p.x / geometry.length()) * depth.rows);
            if (unsigned(u) < unsigned(depth.cols) && unsigned(v) < unsigned(depth.rows) && depth.at<uchar>(v, u))
                row[x] = 255;
        }
    }
    return mask;
}

// A history patch includes a feathering margin outside the vehicle. Only
// observations within the projected lower shell count towards coverage.
class ChassisCoverage {
  public:
    ChassisCoverage() = default;
    ChassisCoverage(const cv::Mat &depth, const avm::VehicleGeometry &geometry, int scale)
        : origin(avm::carFootprint(geometry).tl()), density(scale),
          mask(chassisMask(depth, geometry, scale)), pixels(mask.empty() ? 0 : cv::countNonZero(mask)) {}

    float fraction(const cv::Mat &alpha, const cv::Rect &area) {
        const cv::Rect body((origin - area.tl()) * density, mask.size());
        if (!pixels || alpha.size() != area.size() * density || (body & cv::Rect({}, alpha.size())) != body)
            return 0;
        cv::bitwise_and(alpha(body), mask, visible);
        return float(cv::countNonZero(visible)) / pixels;
    }

  private:
    cv::Point origin;
    int density = 0;
    cv::Mat mask, visible;
    int pixels = 0;
};
} // namespace cockpit
