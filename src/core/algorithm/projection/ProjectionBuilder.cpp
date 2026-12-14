#include <cmath>
#include <opencv2/imgproc.hpp>

#include "../scene/GroundEvidence.h"
#include "CameraProjection.h"
#include "ProjectionCache.h"
#include "ProjectionPlan.h"

namespace avm {
namespace projection_detail {
namespace {
constexpr int bandHeight = 16; // Multiple of the four-row seam sampling grid.

void indexPlan(
    ProjectionPlan& plan,
    const Rig& rig,
    const std::array<cv::Size, 4>& sourceSizes,
    BlendMode mode,
    const BirdGrid& grid
)
{
    for (int i = 0; i < 4; ++i)
        plan.sources[i] = sourceSizes[i].empty() ? rig[i].size : sourceSizes[i];
    // Keep the exact plan for gains that distinguish adjacent floats at an
    // 8-bit rounding boundary. The compact plan also groups adjacent pixels
    // with the same two sources, in the general blend's accumulation order.
    plan.spans.assign(plan.weights.rows, {});
    plan.compactSpans.assign(plan.weights.rows, {});
    const float belowOne = std::nextafter(1.f, 0.f);
    for (int y = 0; y < plan.weights.rows; ++y) {
        const auto* weights = plan.weights.ptr<cv::Vec4f>(y);
        const auto* covered = plan.mask.ptr<uchar>(y);
        for (int x = 0; x < plan.weights.cols; ++x) {
            int sources[4], count = 0;
            for (int i = 0; i < 4; ++i)
                if (weights[x][i] > 0)
                    sources[count++] = i;
            const auto append = [x](std::vector<Span>& spans, int first, int second) {
                if (spans.empty() || spans.back().first != first || spans.back().second != second)
                    spans.push_back({x + 1, std::int8_t(first), std::int8_t(second)});
                else
                    spans.back().end = x + 1;
            };
            int source = count == 0 ? Span::None : Span::Weighted;
            if (count == 1 && weights[x][sources[0]] == 1.f)
                source = sources[0];
            append(plan.spans[y], source, Span::None);
            if (count == 2) {
                append(plan.compactSpans[y], sources[0], sources[1]);
            } else {
                if (count == 1 && covered[x] && weights[x][sources[0]] == belowOne)
                    source = sources[0];
                append(plan.compactSpans[y], source, Span::None);
            }
        }
    }
    plan.seamWeights.release();
    if (mode == BlendMode::AdaptiveGround) {
        cv::resize(
            plan.weights,
            plan.seamWeights,
            {std::max(1, plan.weights.cols / 4), std::max(1, plan.weights.rows / 4)},
            0,
            0,
            cv::INTER_AREA
        );
        // The calibrated overlap is invariant throughout the capture session.
        for (size_t i = 0; i < adjacentCameras.size(); ++i) {
            auto& overlap = plan.overlaps[i];
            cv::Mat first, second;
            cv::extractChannel(plan.seamWeights, first, adjacentCameras[i][0]);
            cv::extractChannel(plan.seamWeights, second, adjacentCameras[i][1]);
            auto mask = cv::Mat((first >= .05f) & (second >= .05f));
            auto area = cv::boundingRect(mask);
            overlap = {};
            if (area.empty())
                continue;
            // Keep a zero halo for the blur and both passes of the 5x5 close.
            area = cv::Rect(area.x - 6, area.y - 6, area.width + 12, area.height + 12)
                   & cv::Rect(0, 0, mask.cols, mask.rows);
            for (size_t j = 0; j < i; ++j)
                plan.disjoint &= (area & plan.overlaps[j].area).empty();
            const auto &a = rig[adjacentCameras[i][0]].origin, &b = rig[adjacentCameras[i][1]].origin;
            overlap.forward = evidence::planes(a, b, grid);
            overlap.reverse = evidence::planes(b, a, grid);
            overlap.area = area;
            overlap.mask = mask(area).clone();
            cv::findNonZero(overlap.mask, overlap.points);
        }
    }
    for (int i = 0; i < 4; ++i) {
        cv::Mat weight;
        cv::extractChannel(plan.weights, weight, i);
        plan.sampleAreas[i] = cv::boundingRect(weight > 0);
    }
    if (plan.weights.size() == plan.seamWeights.size() * 4) {
        for (size_t i = 0; i < adjacentCameras.size(); ++i) {
            auto& overlap = plan.overlaps[i];
            const cv::Rect both = plan.sampleAreas[adjacentCameras[i][0]] & plan.sampleAreas[adjacentCameras[i][1]];
            auto end = std::stable_partition(overlap.points.begin(), overlap.points.end(), [&](cv::Point at) {
                const auto corner = (at + overlap.area.tl()) * 4;
                return both.contains(corner) && both.contains(corner + cv::Point(3, 3));
            });
            overlap.fullCount = static_cast<size_t>(end - overlap.points.begin());
        }
    }
    // Adaptive seam analysis reads complete 4x4 blocks, including pixels
    // just outside the calibrated overlap. Irregular grids need a full resize.
    plan.bands.clear();
    const bool quarter = plan.weights.size() == plan.seamWeights.size() * 4;
    for (int y = 0; y < plan.weights.rows; y += bandHeight) {
        const cv::Range rows(y, std::min(y + bandHeight, plan.weights.rows));
        bool needsSeam = !plan.seamWeights.empty() && !quarter;
        if (quarter)
            for (const auto& overlap : plan.overlaps)
                if (!overlap.area.empty() && rows.start < overlap.area.br().y * 4 && rows.end > overlap.area.y * 4)
                    needsSeam = true;
        plan.bands.push_back({rows, needsSeam});
    }
    // The photometric checks stay live, the two sensor coordinates do not.
    for (int y = 0; y < plan.weights.rows; y += 8)
        for (int x = 0; x < plan.weights.cols; x += 8) {
            const auto w = plan.weights.at<cv::Vec4f>(y, x);
            for (int i = 0; i < 4; ++i)
                for (int j = i + 1; j < 4; ++j) {
                    if (w[i] < .12f || w[j] < .12f)
                        continue;
                    const auto a = plan.maps[i].at<cv::Vec2s>(y, x), b = plan.maps[j].at<cv::Vec2s>(y, x);
                    plan.pairs.push_back({i, j, {a[0], a[1]}, {b[0], b[1]}});
                }
        }
}
} // namespace

ProjectionPlan ProjectionBuilder::build(
    const Rig& rig,
    const cv::Mat& xyz,
    const VehicleGeometry* maskVehicle,
    const std::array<cv::Size, 4>& sourceSizes,
    BlendMode mode
)
{
    ProjectionPlan plan;
    std::array<cv::Mat, 4> maps;
    for (auto& map : maps)
        map = cv::Mat(xyz.size(), CV_32FC2, cv::Scalar(-1, -1));
    std::array<cv::Point2f, 4> sourceScale;
    std::array<cv::Vec3f, 4> heading;
    for (int i = 0; i < 4; ++i) {
        const auto size = sourceSizes[i].empty() ? rig[i].size : sourceSizes[i];
        sourceScale[i] = {float(size.width) / rig[i].size.width, float(size.height) / rig[i].size.height};
        heading[i] = {std::cos(rig[i].heading), std::sin(rig[i].heading), 0.f};
    }
    plan.weights = cv::Mat::zeros(xyz.size(), CV_32FC4);
    plan.mask = cv::Mat::zeros(xyz.size(), CV_8U);
    for (int y = 0; y < xyz.rows; ++y)
        for (int x = 0; x < xyz.cols; ++x) {
            const auto p = xyz.at<cv::Vec3f>(y, x);
            if (maskVehicle && insideCar(p[0], p[1], *maskVehicle))
                continue;
            auto& w = plan.weights.at<cv::Vec4f>(y, x);
            cv::Vec4f fallback(0, 0, 0, 0);
            float sum = 0;
            for (int c = 0; c < 4; ++c) {
                cv::Point2f px;
                const bool allowFallback = mode == BlendMode::AdaptiveGround && maskVehicle;
                if (!projectPoint(rig[c], heading[c], p, maskVehicle, allowFallback, px, w[c], fallback[c]))
                    continue;
                sum += w[c];
                if (sourceScale[c].x != 1.f || sourceScale[c].y != 1.f)
                    px = {(px.x + .5f) * sourceScale[c].x - .5f, (px.y + .5f) * sourceScale[c].y - .5f};
                maps[c].at<cv::Point2f>(y, x) = px;
            }
            if (sum <= minimumCoverageWeight && mode == BlendMode::AdaptiveGround) {
                const float fallbackSum = fallback[0] + fallback[1] + fallback[2] + fallback[3];
                if (fallbackSum > minimumCoverageWeight) {
                    w = fallback;
                    sum = fallbackSum;
                }
            }
            if (sum > minimumCoverageWeight) {
                w *= 1 / sum;
                plan.mask.at<uchar>(y, x) = 255;
            }
        }
    for (int i = 0; i < 4; ++i)
        cv::convertMaps(maps[i], cv::noArray(), plan.maps[i], plan.fractions[i], CV_16SC2);
    indexPlan(plan, rig, sourceSizes, mode, maskVehicle ? maskVehicle->grid : BirdGrid{});
    return plan;
}

ProjectionPlan ProjectionBuilder::floor(
    const Rig& rig,
    const cv::Mat& xyz,
    const VehicleGeometry& vehicle,
    const std::array<cv::Size, 4>& sizes,
    const std::string& directory
)
{
    ProjectionCache cache(directory, rig, xyz, vehicle, sizes);
    ProjectionCache::Layers layers;
    bool loaded = cache.load(layers);
    // Import trusted v1 ground caches only for the original projection formula.
    if (!loaded && !directory.empty() && vehicle.grid == BirdGrid{} && vehicle.outlineM.empty()
        && vehicle.ground == GroundPolicy{}) {
        ProjectionCache legacy(directory, rig, xyz, vehicle, sizes, true);
        loaded = legacy.load(layers);
        if (loaded)
            cache.save(layers);
    }
    if (loaded) {
        ProjectionPlan plan;
        plan.weights = layers[0];
        plan.mask = layers[1];
        for (int i = 0; i < 4; ++i) {
            plan.maps[i] = layers[2 + i];
            plan.fractions[i] = layers[6 + i];
        }
        indexPlan(plan, rig, sizes, BlendMode::AdaptiveGround, vehicle.grid);
        return plan;
    }
    auto plan = build(rig, xyz, &vehicle, sizes, BlendMode::AdaptiveGround);
    if (!directory.empty()) {
        layers[0] = plan.weights;
        layers[1] = plan.mask;
        for (int i = 0; i < 4; ++i) {
            layers[2 + i] = plan.maps[i];
            layers[6 + i] = plan.fractions[i];
        }
        cache.save(layers);
    }
    return plan;
}
} // namespace projection_detail
} // namespace avm
