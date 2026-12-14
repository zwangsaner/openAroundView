#pragma once

#include "avm/Types.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>

namespace avm {
namespace canvas {

inline void text(cv::Mat &out, const std::string &value, cv::Point p, double scale = 0.6, cv::Scalar color = {245, 245, 245}) {
    cv::putText(out, value, p, cv::FONT_HERSHEY_SIMPLEX, scale, {12, 18, 20}, 4, cv::LINE_AA);
    cv::putText(out, value, p, cv::FONT_HERSHEY_SIMPLEX, scale, color, 1, cv::LINE_AA);
}
inline std::string speedLabel(const Vehicle &v) {
    return v.valid ? std::string(1, v.gear) + "   " + std::to_string(cvRound(v.speed)) + " km/h"
                   : "vehicle signal unavailable";
}
inline void fit(const cv::Mat &src, cv::Mat &dst, cv::Rect area) {
    double scale = std::min(double(area.width) / src.cols, double(area.height) / src.rows);
    cv::Size sz(cvRound(src.cols * scale), cvRound(src.rows * scale));
    cv::Rect r(area.x + (area.width - sz.width) / 2, area.y + (area.height - sz.height) / 2, sz.width,
               sz.height);
    cv::resize(src, dst(r), sz);
}
} // namespace canvas
} // namespace avm
