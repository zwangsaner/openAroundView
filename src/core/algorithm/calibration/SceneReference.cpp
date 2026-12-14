#include "SceneReference.h"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace avm {
namespace calibration {
namespace {
// On a sphere a vehicle-Z rotation translates azimuth, irrespective of
// object depth. Stay above the road and leave room for a peak on both sides.
constexpr int cols = 1280, rows = 70, radius = 20;
constexpr double step = .1;
constexpr unsigned count = 8;
const std::string magic = "OSV-HORIZON-1\n";

bool sufficient(const cv::Mat& features)
{
    cv::Mat strong;
    cv::compare(cv::abs(features), 5., strong, cv::CMP_GE);
    if (cv::countNonZero(strong) < 32)
        return false;
    if (cv::boundingRect(strong).height < 5)
        return false;
    // A weak but coherent vertical edge can have no single pixel above
    // the strong threshold. Count angular span using column energy and
    // require multiple rows, so isolated speckles cannot provide it.
    int first = features.cols, last = -1;
    for (int x = 0; x < features.cols; ++x) {
        int energy = 0, support = 0;
        for (int y = 0; y < features.rows; ++y) {
            const int gradient = features.at<signed char>(y, x);
            energy += gradient * gradient;
            support += std::abs(gradient) >= 2;
        }
        if (energy >= 100 && support >= 5) {
            first = std::min(first, x);
            last = x;
        }
    }
    return last - first >= 20;
}

double agreement(const cv::Mat& a, const cv::Mat& b)
{
    const double norm = std::sqrt(a.dot(a) * b.dot(b));
    return norm > 0 ? a.dot(b) / norm : 0;
}

std::string checksum(const std::string& data)
{
    std::uint32_t hash = 2166136261u;
    for (unsigned char c : data)
        hash = (hash ^ c) * 16777619u;
    std::string result;
    for (unsigned i = 0; i < 4; ++i)
        result.push_back(char(hash >> (8 * i)));
    return result;
}
} // namespace

SceneReference::SceneReference(const Rig& rig)
{
    for (int i = 0; i < 4; ++i) {
        maps[i].create(rows, cols, CV_32FC2);
        valid[i] = cv::Mat::zeros(rows, cols, CV_8U);
        for (int r = 0; r < rows; ++r) {
            const double elevation = (.5 + r * .25) * CV_PI / 180;
            for (int c = 0; c < cols; ++c) {
                const double angle = ((c - cols / 2) * step - 90 * i) * CV_PI / 180;
                const cv::Vec3f direction(
                    std::cos(angle) * std::cos(elevation),
                    std::sin(angle) * std::cos(elevation),
                    std::sin(elevation)
                );
                auto& p = maps[i].at<cv::Point2f>(r, c);
                if (rig[i].pixel(direction, p))
                    valid[i].at<uchar>(r, c) = 255;
                else
                    p = {-1, -1};
            }
        }
        // Invalid fisheye borders must never create a motion feature.
        cv::erode(
            valid[i],
            valid[i],
            cv::Mat::ones(3, 2 * (radius + 6) + 1, CV_8U),
            {-1, -1},
            1,
            cv::BORDER_CONSTANT,
            cv::Scalar(0)
        );
    }
}

cv::Mat SceneReference::profile(const cv::Mat& gray, int camera) const
{
    cv::Mat panorama, grad;
    cv::remap(gray, panorama, maps[camera], cv::noArray(), cv::INTER_LINEAR);
    panorama.convertTo(panorama, CV_32F);
    cv::GaussianBlur(panorama, panorama, {5, 3}, 1);
    const cv::Mat kernel = (cv::Mat_<float>(1, 9) << -1, 0, 0, 0, 0, 0, 0, 0, 1);
    cv::filter2D(panorama, grad, CV_32F, kernel);
    grad.setTo(0, valid[camera] == 0);
    grad.convertTo(grad, CV_8S);
    return grad;
}

void SceneReference::sample(const Frames& gray)
{
    if (ready() || samples.size() >= count)
        return;
    Frames f;
    for (int i = 0; i < 4; ++i)
        f[i] = profile(gray[i], i);
    samples.push_back(std::move(f));
}

bool SceneReference::commit()
{
    if (ready() || samples.size() != count)
        return false;
    for (const auto& f : samples)
        for (const auto& g : f)
            if (!sufficient(g))
                return false;
    bank.swap(samples);
    return true;
}

void SceneReference::reset()
{
    discard();
    if (!external)
        bank.clear();
}

std::string SceneReference::encode() const
{
    if (!ready())
        return {};
    std::string data = magic;
    for (const auto& f : bank)
        for (const auto& g : f)
            data.append(reinterpret_cast<const char*>(g.data), g.total());
    return data + checksum(data);
}

void SceneReference::load(const std::string& data)
{
    const size_t length = magic.size() + count * 4 * rows * cols;
    if (data.size() != length + 4 || data.compare(0, magic.size(), magic)
        || data.substr(length) != checksum(data.substr(0, length)))
        throw std::invalid_argument("Invalid scene reference");
    std::vector<Frames> incoming(count);
    size_t pos = magic.size();
    for (auto& f : incoming)
        for (auto& g : f) {
            g.create(rows, cols, CV_8S);
            data.copy(reinterpret_cast<char*>(g.data), g.total(), pos);
            pos += g.total();
            if (!sufficient(g))
                throw std::invalid_argument("Insufficient scene reference texture");
        }
    bank.swap(incoming);
    external = true;
}

SceneMatch SceneReference::match(const Frames& gray, int missing) const
{
    SceneMatch result;
    // Relocalize with the other three images alone. No nearest timestamp
    // fallback and no use of the suspect image to pick the reference.
    Frames now;
    for (int i = 0; i < 4; ++i) {
        now[i] = profile(gray[i], i);
        if (!sufficient(now[i]))
            return result;
    }
    int best = -1;
    double high = 0, second = 0;
    for (unsigned k = 0; k < bank.size(); ++k) {
        double score = 1;
        for (int i = 0; i < 4; ++i)
            if (i != missing)
                score = std::min(score, agreement(now[i], bank[k][i]));
        if (score > high) {
            second = high;
            high = score;
            best = int(k);
        } else
            second = std::max(second, score);
    }
    if (high < .90 || high - second < .05)
        return result;

    cv::Mat a, b, scores;
    now[missing].convertTo(a, CV_32F);
    bank[best][missing].convertTo(b, CV_32F);
    // Compare a common inner field at every shift. Landmarks entering or
    // leaving the field at either end must not determine the optimum.
    const int margin = 2 * radius;
    cv::matchTemplate(
        a.colRange(margin, cols - margin),
        b.colRange(margin + radius, cols - margin - radius),
        scores,
        cv::TM_CCORR_NORMED
    );
    cv::Point peak;
    double value;
    cv::minMaxLoc(scores, nullptr, &value, nullptr, &peak);
    if (value < .90 || !peak.x || peak.x == 2 * radius)
        return result;
    const float* s = scores.ptr<float>();
    for (int j = 0; j < scores.cols; ++j)
        if (std::abs(j - peak.x) >= 4 && value - s[j] < .03)
            return result;
    const double curvature = 2 * value - s[peak.x - 1] - s[peak.x + 1];
    if (curvature < .005)
        return result;
    const double sub = .5 * (s[peak.x + 1] - s[peak.x - 1]) / curvature;
    result.delta = (radius - peak.x - sub) * step;
    result.index = best;
    result.correlation = value;
    return result;
}
} // namespace calibration
} // namespace avm
