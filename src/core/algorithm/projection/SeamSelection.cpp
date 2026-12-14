#include "SeamSelection.h"

#include <opencv2/imgproc.hpp>

#include "../scene/GroundEvidence.h"

namespace avm {
namespace projection_detail {
namespace {
// The common floor grids have an exact 4:1 reduction. Average just the
// overlapping 4x4 cells, using the same rounding as INTER_AREA.
cv::Vec3b seamColor(const cv::Mat& image, cv::Point cell, bool quarter, cv::Point offset)
{
    if (!quarter)
        return image.at<cv::Vec3b>(cell);
    int b = 0, g = 0, r = 0;
    // Tiles contain only the projected ROI. Outside it the full canvas was black.
    const auto tile = cv::Rect(cell * 4 - offset, cv::Size(4, 4)) & cv::Rect(0, 0, image.cols, image.rows);
    for (int row = tile.y; row < tile.y + tile.height; ++row) {
        const auto* p = image.ptr<cv::Vec3b>(row) + tile.x;
        for (int x = 0; x < tile.width; ++x) {
            b += p[x][0];
            g += p[x][1];
            r += p[x][2];
        }
    }
    return {uchar(cvRound(b * .0625f)), uchar(cvRound(g * .0625f)), uchar(cvRound(r * .0625f))};
}

cv::Vec3b fullColor(const cv::Mat& image, cv::Point cell, cv::Point origin)
{
    const auto p = cell * 4 - origin;
    int b = 0, g = 0, r = 0;
    for (int row = 0; row < 4; ++row) {
        const auto* px = image.ptr<cv::Vec3b>(p.y + row) + p.x;
        for (int k = 0; k < 4; ++k) {
            b += px[k][0];
            g += px[k][1];
            r += px[k][2];
        }
    }
    return {uchar(cvRound(b * .0625f)), uchar(cvRound(g * .0625f)), uchar(cvRound(r * .0625f))};
}

void suppressPair(
    const ProjectionPlan& plan,
    int index,
    const Frames& images,
    const std::array<cv::Vec3f, 4>& gains,
    bool quarter,
    cv::Mat& coarse,
    SeamBuffers& scratch,
    cv::Rect& bounds,
    const Selection& selection
)
{
    const auto& pair = adjacentCameras[index];
    const auto& overlap = plan.overlaps[index];
    const int a = pair[0], b = pair[1];
    if (overlap.points.empty() || (selection.invalid & ((1u << a) | (1u << b))))
        return;
    const auto origin = overlap.area.tl();
    const auto weights = plan.seamWeights(overlap.area);
    auto result = coarse(overlap.area);
    auto instantaneous = selection.instantaneous;
    const auto& nearArea = selection.nearArea;
    auto* scene = selection.scene;
    auto& difference = scratch.difference;
    difference.create(weights.size(), CV_32F);
    difference.setTo(0);
    float peak = 0;
    size_t j = 0;
    for (auto cell : overlap.points) {
        const bool full = j++ < overlap.fullCount;
        const auto p = full ? fullColor(images[a], cell + origin, plan.sampleAreas[a].tl())
                            : seamColor(images[a], cell + origin, quarter, plan.sampleAreas[a].tl());
        const auto q = full ? fullColor(images[b], cell + origin, plan.sampleAreas[b].tl())
                            : seamColor(images[b], cell + origin, quarter, plan.sampleAreas[b].tl());
        float sum = 0;
        for (int k = 0; k < 3; ++k)
            sum += std::abs(std::min(255.f, p[k] * gains[a][k]) - std::min(255.f, q[k] * gains[b][k]));
        difference.at<float>(cell) = sum / 3;
        peak = std::max(peak, sum / 3);
    }
    if (peak <= 16)
        return;

    auto &local = scratch.local, &region = scratch.region;
    cv::blur(difference, local, {3, 3});
    cv::bitwise_and((local > 16) | (difference > 29), overlap.mask, region);
    static const cv::Mat neighbourhood = cv::getStructuringElement(cv::MORPH_ELLIPSE, {3, 3});
    static const cv::Mat close = cv::getStructuringElement(cv::MORPH_ELLIPSE, {5, 5});
    cv::dilate(region, region, neighbourhood);
    cv::bitwise_and(region, overlap.mask, region);
    cv::morphologyEx(region, region, cv::MORPH_CLOSE, close);
    cv::bitwise_and(region, overlap.mask, region);
    if (!cv::countNonZero(region))
        return;

    // Use one camera across each connected patch of parallax. Feather the surrounding agreement.
    auto &labels = scratch.labels, &stats = scratch.stats, &centres = scratch.centres;
    const int count = cv::connectedComponentsWithStats(region, labels, stats, centres);
    auto &score = scratch.score, &confidence = scratch.confidence, &votes = scratch.votes;
    for (auto* v : {&score, &confidence, &votes})
        v->assign(count, 0.f);
    const auto preference = [a, b](cv::Vec4b value) {
        if (value[3] || value[2])
            return 0;
        const int bits = value[0];
        if ((bits & (16 << a)) && (bits & (1 << b)))
            return 1;
        if ((bits & (16 << b)) && (bits & (1 << a)))
            return -1;
        return 0;
    };
    for (int y = 0; y < weights.rows; ++y) {
        const auto* w = weights.ptr<cv::Vec4f>(y);
        const auto* delta = difference.ptr<float>(y);
        const auto* label = labels.ptr<int>(y);
        for (int x = 0; x < weights.cols; ++x) {
            const int id = label[x];
            if (!id)
                continue;
            const float weight = std::max(5.f, delta[x]);
            score[id] += weight * (w[x][a] - w[x][b]);
            confidence[id] += weight;
            if (!selection.prior.empty())
                votes[id] += weight * preference(selection.prior.at<cv::Vec4b>(origin + cv::Point(x, y)));
        }
    }
    auto &discard = scratch.discard, &proposed = scratch.proposed;
    discard.assign(count, -1);
    proposed.assign(count, -1);
    for (int label = 1; label < count; ++label) {
        if (stats.at<int>(label, cv::CC_STAT_AREA) < 5)
            continue;
        // A fixed tie-break keeps low-confidence seam choices stable across nearby frames.
        const int preferred =
            std::abs(score[label]) <= .02f * confidence[label] ? std::min(a, b) : (score[label] > 0 ? a : b);
        // History only breaks close calls in an independently detected
        // current conflict. A new donor wins immediately on strong evidence.
        int winner = preferred;
        if (std::abs(votes[label]) > .55f * confidence[label] && std::abs(score[label]) < .10f * confidence[label])
            winner = votes[label] > 0 ? a : b;
        proposed[label] = winner == a ? b : a;
        discard[label] = scene && scene->mode == SceneMode::Active ? proposed[label] : (preferred == a ? b : a);
        bounds |= cv::Rect(
            origin.x + stats.at<int>(label, cv::CC_STAT_LEFT),
            origin.y + stats.at<int>(label, cv::CC_STAT_TOP),
            stats.at<int>(label, cv::CC_STAT_WIDTH),
            stats.at<int>(label, cv::CC_STAT_HEIGHT)
        );
    }
    for (int y = 0; y < labels.rows; ++y) {
        const auto* label = labels.ptr<int>(y);
        auto* row = result.ptr<cv::Vec4f>(y);
        for (int x = 0; x < labels.cols; ++x) {
            const int id = label[x];
            int side = discard[id];
            if (side < 0)
                continue;
            const auto cell = origin + cv::Point(x, y);
            if (scene && nearArea.empty()) {
                if (!instantaneous.empty())
                    instantaneous.at<uchar>(cell) |= 1 << (side == a ? b : a);
                auto& value = scene->cells.at<cv::Vec4b>(cell);
                const int donor = proposed[id] == a ? b : a;
                value[0] |= (1 << proposed[id]) | (16 << donor);
                value[1] = std::max(value[1], cv::saturate_cast<uchar>(255 * std::abs(score[id]) / confidence[id]));
            } else if (scene && !scene->cells.empty()) {
                const cv::Point q(
                    int((nearArea.x + (cell.x + .5) * nearArea.width / coarse.cols) / SceneScale),
                    int((nearArea.y + (cell.y + .5) * nearArea.height / coarse.rows) / SceneScale)
                );
                const auto bits = scene->cells.at<cv::Vec4b>(q)[0];
                if ((bits & (16 << a)) && (bits & (1 << b)))
                    side = b;
                else if ((bits & (16 << b)) && (bits & (1 << a)))
                    side = a;
            }
            row[x][side] = .98f;
        }
    }
}

} // namespace

cv::Mat suppressDisagreement(
    const ProjectionPlan& plan,
    const Frames& tiles,
    const std::array<cv::Vec3f, 4>& gains,
    cv::Rect& bounds,
    const Selection& selection,
    SeamWorkspace& workspace,
    bool sampleCoarse
)
{
    const bool quarter = plan.weights.size() == plan.seamWeights.size() * 4;
    auto& reduced = workspace.reduced;
    if (!quarter) {
        auto& canvas = workspace.canvas;
        canvas.create(plan.weights.size(), CV_8UC3);
        for (int c = 0; c < 4; ++c) {
            canvas.setTo(cv::Scalar::all(0));
            if (!tiles[c].empty())
                tiles[c].copyTo(canvas(plan.sampleAreas[c]));
            cv::resize(canvas, reduced[c], plan.seamWeights.size(), 0, 0, cv::INTER_AREA);
        }
    }
    const auto& images = quarter ? tiles : reduced;
    auto &coarse = workspace.coarse, &full = workspace.full;
    coarse.create(plan.seamWeights.size(), CV_32FC4);
    coarse.setTo(cv::Scalar::all(0));
    // The four corners normally occupy disjoint regions. Preserve the
    // sequential path for wider lenses whose overlap rectangles intersect.
    std::array<cv::Rect, 4> regions{};
    const auto corners = [&](const cv::Range& range) {
        for (int i = range.start; i < range.end; ++i) {
            const auto& pair = adjacentCameras[i];
            const auto& overlap = plan.overlaps[i];
            suppressPair(plan, i, images, gains, quarter, coarse, workspace.corners[i], regions[i], selection);
            if (selection.scene && selection.nearArea.empty() && !regions[i].empty()) {
                const int a = pair[0], b = pair[1];
                auto& cells = selection.scene->cells;
                evidence::measureHeight(
                    overlap.forward,
                    tiles[a],
                    tiles[b],
                    plan.sampleAreas[a].tl(),
                    plan.sampleAreas[b].tl(),
                    plan.weights,
                    a,
                    b,
                    regions[i],
                    cells
                );
                evidence::measureHeight(
                    overlap.reverse,
                    tiles[b],
                    tiles[a],
                    plan.sampleAreas[b].tl(),
                    plan.sampleAreas[a].tl(),
                    plan.weights,
                    b,
                    a,
                    regions[i],
                    cells
                );
            }
        }
    };
    const cv::Range all(0, int(adjacentCameras.size()));
    if (plan.disjoint)
        cv::parallel_for_(all, corners);
    else
        corners(all);
    for (const auto& region : regions)
        bounds |= region;
    if (bounds.empty())
        return {};
    if (quarter) {
        // A one-cell halo covers the full support of bilinear interpolation.
        bounds = cv::Rect(bounds.x - 1, bounds.y - 1, bounds.width + 2, bounds.height + 2)
                 & cv::Rect(0, 0, coarse.cols, coarse.rows);
        if (sampleCoarse)
            cv::copyMakeBorder(coarse(bounds), full, 1, 1, 1, 1, cv::BORDER_REPLICATE | cv::BORDER_ISOLATED);
        else
            cv::resize(coarse(bounds), full, bounds.size() * 4, 0, 0, cv::INTER_LINEAR);
        bounds = cv::Rect(bounds.tl() * 4, bounds.size() * 4);
    } else {
        cv::resize(coarse, full, plan.weights.size(), 0, 0, cv::INTER_LINEAR);
        bounds = cv::Rect(0, 0, full.cols, full.rows);
    }
    return full;
}
} // namespace projection_detail
} // namespace avm
