#include "GroundEvidence.h"

#include <algorithm>
#include <cmath>

namespace avm {
namespace evidence {
namespace {
constexpr int heights[] = {0, 10, 20, 35, 50};
constexpr int radius = 2;
using Patch = std::array<float, 9>;

// A small green-channel patch avoids further fisheye resampling. Require
// coverage at every tap, including near the silhouette of the vehicle.
bool read(const cv::Mat &tile, cv::Point origin, const cv::Mat &weights, int camera,
          cv::Point centre, float scale, Patch &out) {
    const int r = cvRound(radius * scale);
    const auto p = centre - origin;
    if (r < 1 || p.x < r || p.y < r || p.x + r >= tile.cols || p.y + r >= tile.rows)
        return false;
    int k = 0;
    float mean = 0;
    for (int y : {-r, 0, r}) {
        const auto *pixels = tile.ptr<cv::Vec3b>(p.y + y);
        const auto *w = weights.ptr<cv::Vec4f>(centre.y + y);
        for (int x : {-r, 0, r}) {
            if (w[centre.x + x][camera] < .025f)
                return false;
            mean += out[k++] = pixels[p.x + x][1];
        }
    }
    for (auto &v : out)
        v -= mean / out.size();
    return true;
}

int match(const Transfers &planes, const cv::Mat &a, const cv::Mat &b, cv::Point oa, cv::Point ob,
          const cv::Mat &weights, int i, int j, cv::Point p) {
    Patch ref, sample;
    if (!read(a, oa, weights, i, p, 1.f, ref))
        return 0;
    const auto range = std::minmax_element(ref.begin(), ref.end());
    if (*range.second - *range.first < 35.f)
        return 0;
    float best = 1e6f, next = best, floor = 0;
    int z = 0, valid = 0;
    for (size_t k = 0; k < planes.size(); ++k) {
        const auto &t = planes[k];
        const cv::Point q(cvRound(t[0] * p.x + t[1]), cvRound(t[0] * p.y + t[2]));
        if (t[0] <= 0 || !read(b, ob, weights, j, q, t[0], sample))
            continue;
        ++valid;
        float error = 0;
        for (size_t n = 0; n < ref.size(); ++n)
            error += std::abs(ref[n] - sample[n]);
        error /= ref.size();
        if (k == 0)
            floor = error;
        if (error < best) {
            next = best;
            best = error;
            z = heights[k];
        } else
            next = std::min(next, error);
    }
    // No estimate for ambiguous texture, a plausible floor or poor agreement.
    return valid >= 3 && best < 12 && best + 9 < floor && best < .65f * next ? z : 0;
}
} // namespace

Transfers planes(const cv::Vec3f &from, const cv::Vec3f &to, const BirdGrid &grid) {
    Transfers result{};
    const auto a = birdPixel(from[0], from[1], grid), b = birdPixel(to[0], to[1], grid);
    for (size_t i = 0; i < result.size(); ++i) {
        const float h = .01f * heights[i];
        if (std::min(from[2], to[2]) <= h + .08f)
            continue;
        const float s = to[2] / (to[2] - h);
        const auto offset = a * (s * h / from[2]) + b * (1 - s);
        result[i] = {s * (1 - h / from[2]), offset.x, offset.y};
    }
    return result;
}

void measureHeight(const Transfers &planes, const cv::Mat &reference, const cv::Mat &other,
                   cv::Point refOrigin, cv::Point otherOrigin, const cv::Mat &weights,
                   int a, int b, cv::Rect region, cv::Mat &cells) {
    if (region.empty())
        return;
    cv::Mat heights = cv::Mat::zeros(region.size(), CV_8U);
    for (int y = 0; y < heights.rows; ++y)
        for (int x = 0; x < heights.cols; ++x) {
            const auto cell = region.tl() + cv::Point(x, y);
            const auto bits = cells.at<cv::Vec4b>(cell)[0];
            if (!(bits & (16 << a)) || !(bits & (1 << b)))
                continue;
            const cv::Point p = cell * SceneScale + cv::Point(2, 2);
            heights.at<uchar>(y, x) = match(planes, reference, other, refOrigin, otherOrigin, weights, a, b, p);
        }
    for (int y = 0; y < heights.rows; ++y)
        for (int x = 0; x < heights.cols; ++x) {
            const int z = heights.at<uchar>(y, x);
            if (!z)
                continue;
            int support = 0;
            for (int r = std::max(0, y - 1); r <= std::min(y + 1, heights.rows - 1); ++r)
                for (int c = std::max(0, x - 1); c <= std::min(x + 1, heights.cols - 1); ++c)
                    support += heights.at<uchar>(r, c) == z;
            if (support >= 3)
                cells.at<cv::Vec4b>(region.tl() + cv::Point(x, y))[2] = z;
        }
}
} // namespace evidence
} // namespace avm
