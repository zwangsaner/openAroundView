#include "ExposureBalance.h"

#include <cmath>

namespace avm {
namespace projection_detail {
// Check a sparse grid in the existing source buffer. Stop at the first usable
// sample. Only reject an entire camera for a stuck black/white exposure.
bool clippedFrame(const cv::Mat& image)
{
    bool black = true, white = true;
    const int dx = std::max(1, image.cols / 48), dy = std::max(1, image.rows / 32);
    for (int y = dy / 2; y < image.rows; y += dy) {
        const auto* row = image.ptr<cv::Vec3b>(y);
        for (int x = dx / 2; x < image.cols; x += dx) {
            const auto p = row[x];
            black = black && p[0] <= 3 && p[1] <= 3 && p[2] <= 3;
            white = white && p[0] >= 253 && p[1] >= 253 && p[2] >= 253;
            if (!black && !white)
                return false;
        }
    }
    return true;
}

std::array<cv::Vec3f, 4> balance(const ProjectionPlan& plan, const Frames& frames, unsigned invalid)
{
    cv::Matx44d lap = cv::Matx44d::eye() * 0.01;
    cv::Matx<double, 4, 3> rhs = cv::Matx<double, 4, 3>::zeros();
    for (const auto& pair : plan.pairs) {
        const int i = pair.first, j = pair.second;
        if (invalid & ((1u << i) | (1u << j)))
            continue;
        if (!cv::Rect({}, frames[i].size()).contains(pair.p) || !cv::Rect({}, frames[j].size()).contains(pair.q))
            continue;
        const auto a = frames[i].at<cv::Vec3b>(pair.p), b = frames[j].at<cv::Vec3b>(pair.q);
        if (std::min(a[1], b[1]) < 16 || std::max(a[1], b[1]) > 238)
            continue;
        lap(i, i)++;
        lap(j, j)++;
        lap(i, j)--;
        lap(j, i)--;
        for (int k = 0; k < 3; ++k) {
            const double ratio = std::log((b[k] + 4.0) / (a[k] + 4.0));
            rhs(i, k) += ratio;
            rhs(j, k) -= ratio;
        }
    }
    const auto solution = lap.inv(cv::DECOMP_CHOLESKY) * rhs;
    std::array<cv::Vec3f, 4> gains;
    for (int i = 0; i < 4; ++i)
        for (int k = 0; k < 3; ++k)
            gains[i][k] = float(std::exp(std::max(-0.5, std::min(0.5, solution(i, k)))));
    return gains;
}

void GainTable::update(const std::array<cv::Vec3f, 4>& gains)
{
    if (valid && values == gains)
        return;
    values = gains;
    valid = compact = true;
    const float belowOne = std::nextafter(1.f, 0.f);
    for (int c = 0; c < 4; ++c)
        for (int v = 0; v < 256; ++v) {
            const auto scaled = gains[c] * float(v);
            corrected[c][v] = scaled;
            const cv::Vec3b rounded = scaled * belowOne;
            compact &= rounded == corrected[c][v];
        }
}
} // namespace projection_detail
} // namespace avm
