#include "CalibrationMatches.h"

#include <algorithm>
#include <opencv2/imgproc.hpp>

namespace avm {
namespace calibration {
namespace {
constexpr int tile = 256, inset = 48, radius = 10, cornerRadius = 16, search = 13;
constexpr double density = 72; // Ground pixels per metre.

cv::Vec2d signs(int seam)
{
    return {seam == 0 || seam == 3 ? 1. : -1., seam < 2 ? -1. : 1.};
}

cv::Vec3d ground(int seam, const VehicleGeometry& v, cv::Point2d p)
{
    const auto s = signs(seam);
    return {
        s[0] * (v.halfLength() + .06 + (p.x - inset) / density),
        s[1] * (v.halfWidth() + .06 + (p.y - inset) / density),
        0
    };
}

cv::Rect around(cv::Point p, int r)
{
    return {p.x - r, p.y - r, 2 * r + 1, 2 * r + 1};
}

bool textured(const cv::Mat& pattern)
{
    cv::Scalar mean, sigma;
    cv::meanStdDev(pattern, mean, sigma);
    return sigma[0] >= 5 && mean[0] >= 10 && mean[0] <= 245;
}

double peak(float a, float b, float c)
{
    const double curve = 2 * b - a - c;
    return curve > 1.e-5 ? .5 * (c - a) / curve : 0;
}

// Search a square for points, and only the normal of a rectified strip for edges.
bool match(const cv::Mat& a, const cv::Mat& b, cv::Point p, cv::Point2d& target, int r, bool edge = false)
{
    const int h = edge ? a.rows / 2 : r;
    const cv::Point offset(search, edge ? 0 : search);
    const cv::Rect patch(p.x - r, p.y - h, 2 * r + 1, 2 * h + 1);
    const cv::Rect area(patch.tl() - offset, patch.br() + offset);
    cv::Mat score;
    cv::matchTemplate(b(area), a(patch), score, cv::TM_CCOEFF_NORMED);
    cv::Point best;
    double value;
    cv::minMaxLoc(score, nullptr, &value, nullptr, &best);
    if (value < (edge ? .85 : .72) || best.x < 1 || best.x >= 2 * search
        || (!edge && (best.y < 1 || best.y >= 2 * search)))
        return false;
    const auto at = [&](int dx, int dy) { return score.at<float>(best.y + dy, best.x + dx); };
    const auto delta = best - offset;
    target = cv::Point2d(p + delta)
             + cv::Point2d(peak(at(-1, 0), value, at(1, 0)), edge ? 0 : peak(at(0, -1), value, at(0, 1)));
    score(around(best, 3) & cv::Rect(0, 0, score.cols, score.rows)).setTo(-1);
    double other;
    cv::minMaxLoc(score, nullptr, &other);
    if (value - other < .06)
        return false;
    cv::matchTemplate(a(area), b(patch + delta), score, cv::TM_CCOEFF_NORMED);
    cv::minMaxLoc(score, nullptr, &value, nullptr, &best);
    return value >= (edge ? .82 : .68) && cv::norm(best - offset) <= (edge ? 1. : 1.5);
}

bool distinct(const std::vector<Match>& pairs, const cv::Vec3d& p)
{
    for (const auto& m : pairs)
        if (cv::norm(p - m.first) < .15)
            return false;
    return true;
}

cv::Mat detail(const cv::Mat& image)
{
    cv::Mat low, out;
    cv::boxFilter(image, low, CV_32F, {19, 19});
    cv::subtract(image, low, out, cv::noArray(), CV_32F);
    return out;
}

// A straight marking must have the same contrast polarity and a stable normal
// at both ends of a short segment in *both* cameras.
bool straight(const cv::Mat& strip, int x)
{
    for (int y : {2, 6, 10}) {
        const auto row = strip.ptr<uchar>(y);
        const double across = row[x + 3] - row[x - 3];
        const double along = strip.at<uchar>(y + 2, x) - strip.at<uchar>(y - 2, x);
        if (across < 15 || std::abs(along) > .25 * across)
            return false;
    }
    return true;
}

void addEdges(
    int i,
    const VehicleGeometry& v,
    const cv::Mat& a,
    const cv::Mat& b,
    const cv::Mat& valid,
    std::vector<Match>& pairs
)
{
    cv::Mat dx, dy, magnitude;
    cv::Sobel(a, dx, CV_32F, 1, 0, 3, .125);
    cv::Sobel(a, dy, CV_32F, 0, 1, 3, .125);
    cv::magnitude(dx, dy, magnitude);
    constexpr int spacing = 22, half = radius + search;
    unsigned added = 0;
    for (int y = 0; y + spacing <= tile; y += spacing)
        for (int x = 0; x + spacing <= tile; x += spacing) {
            const cv::Rect cell(x, y, spacing, spacing);
            cv::Point p;
            double strength;
            cv::minMaxLoc(magnitude(cell), nullptr, &strength, nullptr, &p, valid(cell));
            if (strength < 4)
                continue;
            p += cell.tl();
            const auto from = ground(i, v, p);
            if (!distinct(pairs, from))
                continue;
            const cv::Point2d n(dx.at<float>(p) / strength, dy.at<float>(p) / strength);
            const cv::Matx23d transform(n.x, -n.y, p.x - half * n.x + 6 * n.y, n.y, n.x, p.y - half * n.y - 6 * n.x);
            const cv::Size size(2 * half + 1, 13);
            const int flags = cv::WARP_INVERSE_MAP | cv::INTER_LINEAR;
            cv::Mat first, second;
            cv::warpAffine(a, first, transform, size, flags);
            if (!straight(first, half))
                continue;
            cv::warpAffine(b, second, transform, size, flags);
            cv::Point2d q;
            if (!match(first, second, {half, 6}, q, radius, true) || !straight(second, cvRound(q.x)))
                continue;
            const auto to = ground(i, v, cv::Point2d(p) + n * (q.x - half));
            pairs.push_back({from, to, signs(i).mul(cv::Vec2d(n.x, n.y))});
            if (++added == 20)
                return;
        }
}
} // namespace

void PatchMaps::build(int i, const Rig& rig, const VehicleGeometry& v)
{
    first.create(tile, tile, CV_32FC2);
    second.create(tile, tile, CV_32FC2);
    cv::Mat visible(tile, tile, CV_8U);
    const auto &a = rig[i], &b = rig[(i + 1) % 4];
    for (int y = 0; y < tile; ++y)
        for (int x = 0; x < tile; ++x) {
            const cv::Vec3f point = ground(i, v, {double(x), double(y)});
            cv::Point2f u, w;
            const bool ok = (x >= inset || y >= inset) && a.pixel(point - a.origin, u) && b.pixel(point - b.origin, w);
            first.at<cv::Point2f>(y, x) = ok ? u : cv::Point2f(-1, -1);
            second.at<cv::Point2f>(y, x) = ok ? w : cv::Point2f(-1, -1);
            visible.at<uchar>(y, x) = ok ? 255 : 0;
        }
    const auto mask = [&](cv::Mat& out, int margin) {
        const int width = 2 * margin + 1;
        cv::erode(visible, out, cv::Mat::ones(width, width, CV_8U), {-1, -1}, 1, cv::BORDER_CONSTANT, cv::Scalar(0));
    };
    mask(valid, radius + search + 2);
    mask(corners, cornerRadius + search + 2 + 9);
}

void PatchMaps::extract(
    int i,
    const VehicleGeometry& v,
    const Frames& gray,
    std::vector<Match>& pairs,
    cv::Mat& firstSignature,
    cv::Mat& secondSignature
) const
{
    cv::Mat a, b;
    const auto sample = [&](cv::Rect region) {
        cv::remap(gray[i], a, first(region), {}, cv::INTER_LINEAR);
        cv::remap(gray[(i + 1) % 4], b, second(region), {}, cv::INTER_LINEAR);
        cv::GaussianBlur(a, a, {5, 5}, 1.1);
        cv::GaussianBlur(b, b, {5, 5}, 1.1);
    };
    // Preserve the original grid's filter boundary and skip the larger warp
    // entirely when the central region already provides enough information.
    const cv::Rect center(inset, inset, 160, 160);
    sample(center);
    cv::resize(a, firstSignature, {32, 32}, 0, 0, cv::INTER_AREA);
    cv::resize(b, secondSignature, {32, 32}, 0, 0, cv::INTER_AREA);
    for (int y = 25; y <= 135; y += 22)
        for (int x = 25; x <= 135; x += 22) {
            const cv::Point p(x, y);
            cv::Point2d target;
            if (valid.at<uchar>(p + center.tl()) && textured(a(around(p, radius))) && match(a, b, p, target, radius))
                pairs.push_back({ground(i, v, p + center.tl()), ground(i, v, target + cv::Point2d(center.tl())), {}});
        }
    if (observable(pairs))
        return;
    // On sparse ground choose actual corners over a larger common footprint.
    // Compare local detail to suppress lighting gradients across cameras.
    sample({0, 0, tile, tile});
    std::vector<cv::Point> features;
    cv::goodFeaturesToTrack(a, features, 32, .003, 11, corners, 11);
    if (!features.empty()) {
        const auto da = detail(a), db = detail(b);
        for (auto p : features) {
            const auto from = ground(i, v, p);
            cv::Point2d target;
            if (distinct(pairs, from) && textured(a(around(p, cornerRadius))) && match(da, db, p, target, cornerRadius))
                pairs.push_back({from, ground(i, v, target), {}});
        }
    }
    if (!observable(pairs))
        addEdges(i, v, a, b, valid, pairs);
}

bool observable(const std::vector<Match>& pairs)
{
    if (pairs.size() < 6)
        return false;
    std::vector<cv::Point2f> points, hull;
    cv::Matx22d information = cv::Matx22d::zeros();
    for (const auto& m : pairs) {
        points.emplace_back(m.first[0], m.first[1]);
        if (m.edge())
            information += m.normal * m.normal.t();
        else
            information += cv::Matx22d::eye();
    }
    // Require at least two independent constraints in the least observed
    // direction. Parallel stripes alone cannot recover along-line motion.
    const double trace = cv::trace(information);
    const double anisotropy = std::hypot(information(0, 0) - information(1, 1), 2 * information(0, 1));
    if (trace - anisotropy < 4 - 1.e-6)
        return false;
    cv::convexHull(points, hull);
    return cv::contourArea(hull) >= .3;
}

void accumulate(std::vector<Match>& group, const std::vector<Match>& sample)
{
    for (const auto& m : sample)
        if (distinct(group, m.first))
            group.push_back(m);
}
} // namespace calibration
} // namespace avm
