#include "avm/SurroundProjector.h"

#include <algorithm>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "CameraProjection.h"
#include "ExposureBalance.h"

namespace avm {
using namespace projection_detail;

SurroundProjector::SurroundProjector(
    const std::vector<Lens>& cameras,
    const VehicleGeometry& vehicle,
    const std::vector<cv::Size>& sourceSizes
)
    : m_size(vehicle.grid.width, vehicle.grid.height)
{
    validateVehicleGeometry(vehicle);
    if (cameras.size() != 4 && cameras.size() != 6 && cameras.size() != 8)
        throw std::invalid_argument("Expected a ring of four, six or eight cameras");
    if (!sourceSizes.empty() && sourceSizes.size() != cameras.size())
        throw std::invalid_argument("Expected one input size per camera");
    for (const auto& lens : cameras)
        validateLens(lens);
    cv::Mat ground(m_size, CV_32FC3), outside(m_size, CV_8U);
    for (int y = 0; y < m_size.height; ++y)
        for (int x = 0; x < m_size.width; ++x) {
            const auto p = groundPoint(x, y, vehicle.grid);
            ground.at<cv::Vec3f>(y, x) = {p.x, p.y, 0};
            outside.at<uchar>(y, x) = !insideCar(p.x, p.y, vehicle);
        }

    m_sources.resize(cameras.size());
    for (size_t i = 0; i < cameras.size(); ++i) {
        const auto& lens = cameras[i];
        auto& source = m_sources[i];
        source.size = sourceSizes.empty() ? lens.size : sourceSizes[i];
        if (source.size.width < 2 || source.size.height < 2 || source.size.width > 8192 || source.size.height > 8192
            || int64_t(source.size.width) * lens.size.height != int64_t(source.size.height) * lens.size.width)
            throw std::invalid_argument("Invalid source size or aspect ratio differs from calibration");
        const float scale = float(source.size.width) / lens.size.width;
        source.weights = cv::Mat::zeros(m_size, CV_32FC2);
        cv::Mat map(m_size, CV_32FC2, cv::Scalar(-1, -1));
        const cv::Vec3f heading(std::cos(lens.heading), std::sin(lens.heading), 0);
        for (int y = 0; y < m_size.height; ++y)
            for (int x = 0; x < m_size.width; ++x) {
                if (!outside.at<uchar>(y, x))
                    continue;
                auto& weights = source.weights.at<cv::Vec2f>(y, x);
                cv::Point2f pixel;
                if (projectPoint(
                        lens,
                        heading,
                        ground.at<cv::Vec3f>(y, x),
                        &vehicle,
                        true,
                        pixel,
                        weights[0],
                        weights[1]
                    )
                    && (weights[0] > 0 || weights[1] > 0)) {
                    if (scale != 1.f)
                        pixel = {(pixel.x + .5f) * scale - .5f, (pixel.y + .5f) * scale - .5f};
                    map.at<cv::Point2f>(y, x) = pixel;
                    source.area |= cv::Rect(x, y, 1, 1);
                }
            }
        if (!source.area.empty())
            cv::convertMaps(map(source.area), cv::noArray(), source.map, source.fractions, CV_16SC2);
    }
    m_pairs.resize(m_size.area());
    select((1u << cameras.size()) - 1);
}

// Retain just the current visibility pattern, never a table of all 2^N subsets.
void SurroundProjector::select(unsigned live)
{
    const int count = int(m_sources.size());
    for (size_t p = 0; p < m_pairs.size(); ++p) {
        auto& pair = m_pairs[p];
        pair = {0, 0, -1.f};
        // Prefer forward-facing rays. Use near-body visibility only for remaining holes.
        for (int pass = 0; pass < 2; ++pass) {
            float weights[8] = {};
            for (int i = 0; i < count; ++i)
                if (live & (1u << i))
                    weights[i] = m_sources[i].weights.ptr<cv::Vec2f>()[p][pass];
            float best = minimumCoverageWeight;
            for (int i = 0, j = count - 1; i < count; j = i++) {
                const float sum = weights[i] + weights[j];
                if (sum > best) {
                    best = sum;
                    pair = {uchar(weights[i] ? i : j), uchar(weights[j] ? j : i), weights[j] / sum};
                }
            }
            if (pair.fraction >= 0)
                break;
        }
    }
    m_live = live;
}

bool SurroundProjector::hasCoverage() const
{
    return std::any_of(m_pairs.begin(), m_pairs.end(), [](const Pair& pair) { return pair.fraction >= 0; });
}

void SurroundProjector::render(const std::vector<cv::Mat>& images, cv::Mat& bird, cv::Mat& coverage)
{
    if (images.size() != m_sources.size() || &bird == &coverage)
        throw std::invalid_argument("Camera count mismatch or aliased outputs");
    unsigned live = 0;
    for (size_t i = 0; i < images.size(); ++i) {
        const auto& frame = images[i];
        if (frame.empty())
            continue;
        auto& source = m_sources[i];
        if (frame.type() != CV_8UC3 || frame.size() != source.size)
            throw std::invalid_argument("Expected calibrated BGR8 images in ring order");
        if (source.area.empty() || clippedFrame(frame))
            continue;
        live |= 1u << i;
        cv::remap(frame, source.samples, source.map, source.fractions, cv::INTER_LINEAR, cv::BORDER_REPLICATE);
    }
    if (live != m_live)
        select(live);

    bird.create(m_size, CV_8UC3);
    coverage.create(m_size, CV_8U);
    cv::parallel_for_(cv::Range(0, m_size.height), [&](const cv::Range& rows) {
        for (int y = rows.start; y < rows.end; ++y) {
            auto* dst = bird.ptr<cv::Vec3b>(y);
            auto* mask = coverage.ptr<uchar>(y);
            const auto* pairs = m_pairs.data() + y * m_size.width;
            for (int x = 0; x < m_size.width; ++x) {
                const auto& pair = pairs[x];
                if (pair.fraction < 0) {
                    mask[x] = 0;
                    dst[x] = {};
                    continue;
                }
                const auto sample = [&](int i) {
                    const auto& s = m_sources[i];
                    return s.samples.ptr<cv::Vec3b>(y - s.area.y)[x - s.area.x];
                };
                const auto a = sample(pair.first);
                mask[x] = 255;
                if (pair.first == pair.second)
                    dst[x] = a;
                else {
                    const auto b = sample(pair.second);
                    dst[x] = cv::Vec3f(a) + (cv::Vec3f(b) - cv::Vec3f(a)) * pair.fraction;
                }
            }
        }
    });
}
} // namespace avm
