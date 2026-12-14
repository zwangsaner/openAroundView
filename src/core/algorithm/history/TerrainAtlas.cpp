#include "TerrainAtlas.h"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

namespace avm {
namespace {
// With no rotation and matching grid densities a nearest-neighbour warp
// reduces to an integer translation. Keep fractional motion in the transform,
// and keep the general warp for rotated, scaled or clipped regions.
bool translatedRegion(const cv::Matx23d& map, cv::Size size, cv::Size atlas, cv::Rect& area)
{
    if (map(0, 0) != 1 || map(1, 1) != 1 || map(0, 1) != 0 || map(1, 0) != 0)
        return false;
    const double x = map(0, 2), y = map(1, 2);
    // Resolve half-pixel ties identically on write and read. Otherwise a
    // stationary vehicle can acquire a one-pixel strip of its own outline.
    const auto shift = [](double value) { return cvFloor((cvRound(value * 1024) + 512) / 1024.); };
    area = cv::Rect(shift(x), shift(y), size.width, size.height);
    return area.x >= 0 && area.y >= 0 && area.br().x <= atlas.width && area.br().y <= atlas.height;
}

enum Observation : uchar
{
    Missing,
    Near,
    BodyFixed,
    Clear
};

int difference(cv::Vec3b a, cv::Vec3b b)
{
    return std::max({std::abs(a[0] - b[0]), std::abs(a[1] - b[1]), std::abs(a[2] - b[2])});
}

// A subpixel shift across a painted edge may put the previous colour
// between two live samples. Search at most one bird-grid cell
// along either axis. A flat new patch cannot validate an old edge.
bool edgeSupports(const cv::Mat& color, const cv::Mat& mask, int x, int y, cv::Vec3b old, int radius)
{
    const cv::Vec3i a = color.at<cv::Vec3b>(y, x);
    const cv::Vec3i delta = cv::Vec3i(old) - a;
    for (int v = std::max(0, y - radius); v <= std::min(color.rows - 1, y + radius); ++v) {
        const auto* row = color.ptr<cv::Vec3b>(v);
        const auto* valid = mask.ptr<uchar>(v);
        for (int u = std::max(0, x - radius); u <= std::min(color.cols - 1, x + radius); ++u) {
            if (!valid[u] || (x == u && y == v))
                continue;
            if (difference(old, row[u]) <= 12)
                return true;
            const cv::Vec3i edge = cv::Vec3i(row[u]) - a;
            const int length = edge.dot(edge), along = delta.dot(edge);
            if (along > 0 && along < length && double(delta.dot(delta) - 144) * length <= double(along) * along)
                return true;
        }
    }
    return false;
}

// Require clipping over a patch, not just a dark pixel. Only count ground
// which the calibration actually covers. Keep dark asphalt and thin markings.
void rejectBlackTiles(const cv::Mat& ground, cv::Mat& quality)
{
    constexpr int block = 12;
    for (int y = 0; y < ground.rows; y += block)
        for (int x = 0; x < ground.cols; x += block) {
            const int bottom = std::min(y + block, ground.rows);
            const int right = std::min(x + block, ground.cols);
            int samples = 0, usable = 0;
            for (int v = y; v < bottom && usable < 3; ++v) {
                const auto* valid = quality.ptr<uchar>(v);
                const auto* row = ground.ptr<cv::Vec3b>(v);
                for (int u = x; u < right; ++u) {
                    if (!valid[u])
                        continue;
                    ++samples;
                    const auto p = row[u];
                    if (p[0] > 3 || p[1] > 3 || p[2] > 3)
                        ++usable;
                }
            }
            if (samples >= 8 && usable * 50 <= samples)
                quality(cv::Rect(x, y, right - x, bottom - y)).setTo(Missing);
        }
}

// A cast shadow is stationary in vehicle coordinates but darkens a
// previously lighter world point. Require approximately preserved chroma.
bool shadow(cv::Vec3b prev, cv::Vec3b now)
{
    const int light = prev[0] + prev[1] * 2 + prev[2], dark = now[0] + now[1] * 2 + now[2];
    if (light - dark < 96 || dark * 4 > light * 3)
        return false;
    return std::abs(now[0] * light - prev[0] * dark) <= 18 * light
           && std::abs(now[2] * light - prev[2] * dark) <= 18 * light;
}

// Logical coordinates are already inside the atlas. Both axes wrap at most once.
int wrapped(int coordinate, int first, int extent)
{
    const int index = coordinate + first;
    return index < extent ? index : index - extent;
}

// Move the origin, invalidating only newly exposed strips. Colour, confidence
// and candidates stay in their physical slots and are never read after expiry.
void rollAxis(cv::Mat& seen, int shift, int& first, bool rows)
{
    if (!shift)
        return;
    const int extent = rows ? seen.rows : seen.cols;
    if (std::abs(shift) >= extent) {
        seen.setTo(-1e30);
        first = 0;
        return;
    }
    const int next = (first - shift + extent) % extent;
    const int start = shift > 0 ? next : first;
    const int count = std::abs(shift);
    const auto clear = [&](int a, int b) { (rows ? seen.rowRange(a, b) : seen.colRange(a, b)).setTo(-1e30); };
    clear(start, std::min(start + count, extent));
    if (start + count > extent)
        clear(0, start + count - extent);
    first = next;
}
} // namespace

TerrainAtlas::TerrainAtlas(const VehicleGeometry& geometry, double budget)
    : m_footprint(outlineMask(geometry)),
      m_geometry(geometry),
      m_budget(budget)
{}

void TerrainAtlas::invalidateProjection()
{
    // Keep the world grid and motion clock. Old observations may never reappear after reversing.
    if (!m_lastSeen.empty())
        m_lastSeen.setTo(-1e30);
    m_previousGround.release();
    m_displayGain = 1.f;
}

void TerrainAtlas::detach()
{
    for (auto* scratch : {&m_quality, &m_blocked, &m_usable, &m_observed, &m_color})
        scratch->release();
    for (auto* image : {&m_worldColor, &m_lastSeen, &m_strength, &m_candidate, &m_previousGround})
        *image = image->clone();
}

TerrainAtlas::MapPose TerrainAtlas::predict(const MotionSample& sample, const cv::Mat& coverage) const
{
    if (!sample.continuous)
        return {};
    auto next = m_pose;
    next.clock.advance(sample.dt, sample.motion.distance, coverage, m_budget, m_geometry);
    advancePose(next.position, next.yaw, sample.motion);
    return next;
}

void TerrainAtlas::advance(const MotionSample& sample, int scale, const cv::Mat& coverage)
{
    m_pose = predict(sample, coverage);
    m_terrainScale = scale;
    m_travel = std::abs(sample.motion.distance);
    m_stopped = sample.stopped;
    if (!sample.continuous) {
        m_origin = {};
        m_displayGain = 1.f;
        m_worldColor.release();
        m_lastSeen.release();
        m_strength.release();
        m_candidate.release();
        m_previousGround.release();
    }
}

void TerrainAtlas::observe(const cv::Mat& image, const cv::Mat& coverage, const cv::Rect& area, const cv::Mat& excluded)
{
    if (excluded.empty()) {
        updateTerrain(image, coverage, area);
        return;
    }
    auto& blocked = m_blocked;
    cv::resize(excluded(area), blocked, coverage.size(), 0, 0, cv::INTER_NEAREST);
    auto& usable = m_usable;
    coverage.copyTo(usable);
    usable.setTo(0, blocked);
    updateTerrain(image, usable, area);
}

cv::Matx23d TerrainAtlas::gridTransform(const MapPose& pose, int extent) const
{
    const double mid = (extent - 1) * .5;
    const auto offset = (pose.position - m_origin) * (m_geometry.grid.pixelsPerMetre * m_terrainScale);
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    const auto center =
        (birdPixel(0, 0, m_geometry.grid) + cv::Point2f(.5f, .5f)) * m_terrainScale - cv::Point2f(.5f, .5f);
    return {c, s, mid - offset.y - c * center.x - s * center.y, -s, c, mid - offset.x + s * center.x - c * center.y};
}

void TerrainAtlas::alignTerrain(cv::Size size, bool recenter)
{
    const double density = m_geometry.grid.pixelsPerMetre * m_terrainScale;
    const bool local = m_terrainScale > 1;
    const int roomToMove = cvCeil(density * 1.25);
    const int extent = local ? cvCeil(std::hypot(size.width, size.height)) + 2 * roomToMove + 2
                             : 2 * std::max(size.width, size.height);
    if (m_worldColor.empty()) {
        if (!recenter)
            return;
        m_firstCell = {};
        m_worldColor.create(extent, extent, CV_8UC3);
        m_lastSeen = cv::Mat(extent, extent, CV_64F, cv::Scalar(-1e30));
        m_strength.create(extent, extent, CV_8U);
        m_candidate.create(extent, extent, CV_8UC3);
    }
    const auto offset = (m_pose.position - m_origin) * density;
    if (recenter && std::max(std::abs(offset.x), std::abs(offset.y)) > (local ? roomToMove : extent / 6)) {
        const cv::Point shift(cvRound(offset.y), cvRound(offset.x));
        rollAxis(m_lastSeen, shift.x, m_firstCell.x, false);
        rollAxis(m_lastSeen, shift.y, m_firstCell.y, true);
        m_origin += cv::Point2d(shift.y, shift.x) / density;
    }
    m_groundToWorld = gridTransform(m_pose, extent);
}

// Register only the well-observed outer strips. Work in atlas pixels around
// the vehicle centre so the rotation parameter has the scale of a translation.
// Use the atlas as the reference, not the last resampled display patch.
void TerrainAtlas::refineTerrain(const cv::Mat& ground, const cv::Mat& quality, const cv::Rect& area)
{
    const int n = m_worldColor.rows;
    const double density = m_geometry.grid.pixelsPerMetre * m_terrainScale;
    const auto centre = (m_pose.position - m_origin) * density;
    const double cx = (n - 1) * .5 - centre.y, cy = (n - 1) * .5 - centre.x;
    const auto map = terrainTransform(area, m_terrainScale, m_groundToWorld);
    const double oldest = std::max(m_pose.clock.displaySince(), m_pose.clock.age() - m_budget);
    const auto luma = [](cv::Vec3b c) { return (c[0] + c[1] * 2 + c[2]) * .25f; };
    const auto read = [&](float x, float y, float& gx, float& gy) -> float {
        const int u = cvFloor(x), v = cvFloor(y);
        if (unsigned(u) >= unsigned(n - 1) || unsigned(v) >= unsigned(n - 1))
            return -1;
        const int a = wrapped(u, m_firstCell.x, n), b = wrapped(u + 1, m_firstCell.x, n);
        float z[4];
        for (int j = 0; j < 2; ++j) {
            const int row = wrapped(v + j, m_firstCell.y, n);
            const auto* seen = m_lastSeen.ptr<double>(row);
            const auto* weight = m_strength.ptr<uchar>(row);
            if (seen[a] < oldest || seen[b] < oldest || weight[a] < 2 || weight[b] < 2)
                return -1;
            const auto* p = m_worldColor.ptr<cv::Vec3b>(row);
            z[2 * j] = luma(p[a]);
            z[2 * j + 1] = luma(p[b]);
        }
        const float dx = x - u, dy = y - v;
        gx = (z[1] - z[0]) * (1 - dy) + (z[3] - z[2]) * dy;
        gy = (z[2] - z[0]) * (1 - dx) + (z[3] - z[1]) * dx;
        return z[0] + dx * (z[1] - z[0]) + dy * gy;
    };

    struct Sample
    {
        float x, y, live, reference, gx, gy;
        int sector;
    };

    std::vector<Sample> edges;
    edges.reserve(256);
    int ratios[41] = {}, matches = 0, available = 0;
    for (int y = 2; y < ground.rows; y += 5) {
        const auto* q = quality.ptr<uchar>(y);
        const auto* p = ground.ptr<cv::Vec3b>(y);
        for (int x = 2; x < ground.cols; x += 5) {
            if (q[x] <= Near)
                continue;
            const float u = map(0, 0) * x + map(0, 1) * y + map(0, 2);
            const float v = map(1, 0) * x + map(1, 1) * y + map(1, 2);
            float gx, gy;
            const float ref = read(u, v, gx, gy), live = luma(p[x]);
            if (ref < 18 || ref > 242 || live < 18 || live > 242)
                continue;
            ++available;
            const float ratio = live / ref;
            if (ratio > .80f && ratio < 1.20f) {
                ++ratios[cvRound(100 * ratio) - 80];
                ++matches;
            }
            if (gx * gx + gy * gy >= 25 && std::abs(live - ref) < 45)
                edges.push_back({u, v, live, ref, gx, gy, (x >= ground.cols / 2) + 2 * (y >= ground.rows / 2)});
        }
    }
    if (matches < 80 || matches * 4 < available * 3 || edges.size() < 32)
        return;

    // Estimate exposure separately so an illumination change is not fitted
    // as an apparent translation of a marking.
    int median = 0, count = ratios[0];
    while (count * 2 < matches)
        count += ratios[++median];
    const double gain = .8 + median * .01;
    cv::Matx33d normal = cv::Matx33d::zeros();
    cv::Vec3d rhs(0, 0, 0);
    int sectors[4] = {};
    for (const auto& e : edges) {
        const double error = e.live / gain - e.reference;
        const double w = 1. / (1. + error * error / 144.);
        const cv::Vec3d j(e.gx, e.gy, (e.gx * (e.y - cy) - e.gy * (e.x - cx)) / density);
        normal += j * j.t() * w;
        rhs += j * (w * error);
        if (std::abs(error) < 18)
            ++sectors[e.sector];
    }
    int supported = 0;
    for (int count : sectors)
        supported += count >= 5;
    // A single line or one moving object does not constrain the full pose.
    const double trace = normal(0, 0) + normal(1, 1);
    if (supported < 3 || trace < 1000 || cv::determinant(normal) < .002 * trace * trace * trace)
        return;
    const auto step = normal.solve(rhs, cv::DECOMP_CHOLESKY);
    const double shift = std::hypot(step[0], step[1]), yaw = step[2] / density;
    if (!std::isfinite(shift + yaw) || shift > std::min(1.5, .15 * m_travel * density + .12) || std::abs(yaw) > .004)
        return;
    double before = 0, after = 0;
    int tested = 0;
    for (const auto& e : edges) {
        float gx, gy;
        const float ref = read(e.x + step[0] + yaw * (e.y - cy), e.y + step[1] - yaw * (e.x - cx), gx, gy);
        if (ref < 0)
            continue;
        before += std::min(20., std::abs(e.live / gain - e.reference));
        after += std::min(20., std::abs(e.live / gain - ref));
        ++tested;
    }
    if (tested * 4 < int(edges.size()) * 3 || after > before + .1 * tested || after > 10 * tested)
        return;
    if (after < .92 * before && before - after > .20 * tested) {
        m_pose.position -= cv::Point2d(step[1], step[0]) / density;
        m_pose.yaw = std::remainder(m_pose.yaw + yaw, 2 * Pi);
        alignTerrain(ground.size(), true);
    }
    // Apply only on readout. Feeding a corrected colour back into the atlas
    // would repeatedly amplify an exposure error after a turn.
    const double target = std::max(.90, std::min(1.10, gain));
    m_displayGain += float(std::max(-.015, std::min(.015, (target - m_displayGain) * .25)));
}

void TerrainAtlas::updateTerrain(const cv::Mat& ground, const cv::Mat& coverage, const cv::Rect& groundArea)
{
    alignTerrain(ground.size(), true);
    const int extent = m_worldColor.rows;
    const auto body = carFootprint(m_geometry);
    const int side = cvCeil(m_geometry.ground.sideShadowM * m_geometry.grid.pixelsPerMetre),
              end = cvCeil(m_geometry.ground.bumperShadowM * m_geometry.grid.pixelsPerMetre);
    const auto band = cv::Rect(body.x - side, body.y - end, body.width + 2 * side, body.height + 2 * end) & groundArea;
    const cv::Rect near((band.tl() - groundArea.tl()) * m_terrainScale, band.size() * m_terrainScale);
    // Compute vehicle-relative evidence before rotating into the world grid.
    // A fixed bumper margin alone misses long shadows on either end.
    const bool moving = !m_stopped && m_previousGround.size() == ground.size();
    auto& quality = m_quality;
    quality.create(ground.size(), CV_8U);
    cv::parallel_for_(cv::Range(0, ground.rows), [&](const cv::Range& range) {
        for (int y = range.start; y < range.end; ++y) {
            const auto* mask = coverage.ptr<uchar>(y);
            const auto* prev = moving ? m_previousGround.ptr<cv::Vec3b>(y) : nullptr;
            const auto* row = ground.ptr<cv::Vec3b>(y);
            auto* q = quality.ptr<uchar>(y);
            for (int x = 0; x < ground.cols; ++x) {
                if (!mask[x])
                    q[x] = Missing;
                else if (near.contains({x, y}))
                    q[x] = Near;
                else
                    q[x] = prev && difference(prev[x], row[x]) <= 8 ? BodyFixed : Clear;
            }
        }
    });
    rejectBlackTiles(ground, quality);
    if (moving)
        m_displayGain += (1.f - m_displayGain) * .05f;
    if (moving && m_terrainScale > 1 && m_travel > .004 && m_travel < .55)
        refineTerrain(ground, quality, groundArea);
    ground.copyTo(m_previousGround);
    const double oldest = std::max(m_stopped ? -1e30 : m_pose.clock.displaySince(), m_pose.clock.age() - m_budget);
    const auto commit = [&](const cv::Mat& color, const cv::Mat& observed, const cv::Rect& target) {
        cv::parallel_for_(cv::Range(0, target.height), [&](const cv::Range& range) {
            for (int y = range.start; y < range.end; ++y) {
                const auto* obs = observed.ptr<uchar>(y);
                const auto* pixels = color.ptr<cv::Vec3b>(y);
                const int row = wrapped(target.y + y, m_firstCell.y, extent);
                auto* seen = m_lastSeen.ptr<double>(row);
                auto* best = m_worldColor.ptr<cv::Vec3b>(row);
                auto* weight = m_strength.ptr<uchar>(row);
                auto* pending = m_candidate.ptr<cv::Vec3b>(row);
                for (int x = 0; x < target.width; ++x) {
                    if (obs[x] == Missing)
                        continue;
                    const int col = wrapped(target.x + x, m_firstCell.x, extent);
                    const bool fresh = seen[col] >= oldest;
                    const auto p = pixels[x];
                    // A near observation may corroborate the original colour
                    // of a disputed cell. It cannot confirm its replacement,
                    // overwrite a clearer view or refresh its timestamp.
                    if (fresh && obs[x] == Near) {
                        if (!weight[col] && difference(best[col], p) <= 12)
                            weight[col] = 2;
                        continue;
                    }
                    if (!fresh || weight[col] == 1) {
                        best[col] = p;
                        weight[col] = obs[x] == Near ? 1 : 2;
                    } else if (obs[x] == BodyFixed && shadow(best[col], p)) {
                        continue; // Do not extend the life of the previous colour.
                    } else if (difference(best[col], p) > 36) {
                        // The two nearest-neighbour projections can round to
                        // opposite sides of a painted edge. Keep a corroborated
                        // estimate without ageing it anew.
                        if (weight[col] >= 2 && edgeSupports(color, observed, x, y, best[col], m_terrainScale))
                            continue;
                        // A large residual may be a moving occluder. Hide the
                        // disputed cell until the old colour returns or two
                        // independent observations agree on its replacement.
                        if (weight[col] || difference(pending[col], p) > 12) {
                            pending[col] = p;
                            weight[col] = 0;
                            continue;
                        }
                        best[col] = p;
                        weight[col] = 2;
                    } else {
                        // Cap accumulated weight so slow lighting changes track
                        // the live image. A pending cell retains its old colour.
                        const int bits = weight[col] >= 3 ? 2 : 1;
                        const int n = 1 << bits;
                        for (int c = 0; c < 3; ++c)
                            best[col][c] = uchar(((n - 1) * best[col][c] + p[c] + n / 2) >> bits);
                        weight[col] = 3;
                    }
                    seen[col] = m_pose.clock.age();
                }
            }
        });
    };
    // Each observation is written once in world coordinates, including motion smaller than one pixel.
    auto toArea = terrainTransform(groundArea, m_terrainScale, m_groundToWorld);
    cv::Rect translated;
    if (translatedRegion(toArea, ground.size(), m_worldColor.size(), translated)) {
        commit(ground, quality, translated);
        return;
    }
    std::vector<cv::Point2f>
        corners{{0, 0}, {float(ground.cols), 0}, {0, float(ground.rows)}, {float(ground.cols), float(ground.rows)}};
    cv::transform(corners, corners, toArea);
    const auto area = cv::boundingRect(corners) & cv::Rect(0, 0, extent, extent);
    toArea(0, 2) -= area.x;
    toArea(1, 2) -= area.y;
    auto &observed = m_observed, &color = m_color;
    cv::warpAffine(quality, observed, toArea, area.size(), cv::INTER_NEAREST);
    cv::warpAffine(ground, color, toArea, area.size(), cv::INTER_NEAREST);
    commit(color, observed, area);
}

void TerrainAtlas::prior(
    const MotionSample& sample,
    const cv::Mat& coverage,
    int scale,
    const cv::Rect& area,
    cv::Mat& image,
    cv::Mat& known
) const
{
    const auto next = predict(sample, coverage);
    const auto transform = sample.continuous ? gridTransform(next, m_worldColor.rows) : cv::Matx23d();
    readPatch(area, scale, image, known, transform, next.clock, true, sample.continuous);
}

void TerrainAtlas::patch(const cv::Rect& area, cv::Mat& image, cv::Mat& known, bool forDisplay) const
{
    readPatch(area, m_terrainScale, image, known, m_groundToWorld, m_pose.clock, forDisplay, available());
}

void TerrainAtlas::fillFootprint(cv::Mat& image, cv::Mat& known) const
{
    const auto car = carFootprint(m_geometry);
    sampleTerrain(car, 1, image(car), known(car), m_groundToWorld, m_pose.clock, false, m_footprint);
}

void TerrainAtlas::readPatch(
    const cv::Rect& area,
    int scale,
    cv::Mat& image,
    cv::Mat& known,
    const cv::Matx23d& transform,
    const HistoryClock& clock,
    bool forDisplay,
    bool valid
) const
{
    image.create(area.size() * scale, CV_8UC3);
    known.create(area.size() * scale, CV_8U);
    if (!valid) {
        image.setTo(cv::Scalar());
        known.setTo(0);
        return;
    }
    sampleTerrain(area, scale, image, known, transform, clock, forDisplay);
    if (forDisplay && std::abs(m_displayGain - 1.f) > .003f)
        image.convertTo(image, CV_8U, m_displayGain);
}

cv::Matx23d TerrainAtlas::terrainTransform(const cv::Rect& area, int scale, cv::Matx23d transform) const
{
    const double ratio = double(m_terrainScale) / scale;
    const double x = area.x * m_terrainScale + (ratio - 1) * .5;
    const double y = area.y * m_terrainScale + (ratio - 1) * .5;
    for (int i = 0; i < 2; ++i) {
        transform(i, 2) += transform(i, 0) * x + transform(i, 1) * y;
        transform(i, 0) *= ratio;
        transform(i, 1) *= ratio;
    }
    return transform;
}

void TerrainAtlas::sampleTerrain(
    const cv::Rect& area,
    int scale,
    cv::Mat image,
    cv::Mat known,
    const cv::Matx23d& transform,
    const HistoryClock& clock,
    bool forDisplay,
    const cv::Mat& footprint
) const
{
    const double oldest = std::max(forDisplay ? clock.displaySince() : -1e30, clock.age() - m_budget);
    const auto fromPatch = terrainTransform(area, scale, transform);
    // Project colour, confidence and timestamp with one nearest-neighbour
    // lookup. Match warpAffine's 10 fractional bits, including half-pixel ties.
    constexpr int unit = 1 << 10;
    const int extent = m_worldColor.rows;
    cv::AutoBuffer<cv::Point> offsets(image.cols);
    for (int x = 0; x < image.cols; ++x)
        offsets[x] = {cvRound(fromPatch(0, 0) * x * unit), cvRound(fromPatch(1, 0) * x * unit)};
    cv::parallel_for_(cv::Range(0, image.rows), [&](const cv::Range& range) {
        for (int y = range.start; y < range.end; ++y) {
            const int dx = cvRound((fromPatch(0, 1) * y + fromPatch(0, 2)) * unit) + unit / 2;
            const int dy = cvRound((fromPatch(1, 1) * y + fromPatch(1, 2)) * unit) + unit / 2;
            auto* out = image.ptr<cv::Vec3b>(y);
            auto* mask = known.ptr<uchar>(y);
            const auto* body = footprint.empty() ? nullptr : footprint.ptr<uchar>(y);
            for (int x = 0; x < image.cols; ++x) {
                if (body && !body[x])
                    continue;
                const int u = (dx + offsets[x].x) >> 10, v = (dy + offsets[x].y) >> 10;
                if (unsigned(u) < unsigned(extent) && unsigned(v) < unsigned(extent)) {
                    const int col = wrapped(u, m_firstCell.x, extent), row = wrapped(v, m_firstCell.y, extent);
                    if (m_lastSeen.ptr<double>(row)[col] >= oldest && m_strength.ptr<uchar>(row)[col]) {
                        out[x] = m_worldColor.ptr<cv::Vec3b>(row)[col];
                        mask[x] = 255;
                        continue;
                    }
                }
                mask[x] = 0;
                out[x] = {};
            }
        }
    });
}
} // namespace avm
