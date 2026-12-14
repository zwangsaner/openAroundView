#include "ProjectionExecutor.h"

#include <functional>
#include <opencv2/imgproc.hpp>

namespace avm {
namespace projection_detail {
namespace {
bool overlapsInput(const cv::Mat& output, const Frames& frames)
{
    if (output.empty())
        return false;
    // Different Mat headers may refer to overlapping views of a capture buffer.
    const std::less<const uchar*> before;
    for (const auto& frame : frames)
        if (!frame.empty() && before(output.datastart, frame.dataend) && before(frame.datastart, output.dataend))
            return true;
    return false;
}

// In a 4x enlargement, source centres are at (x + .5) / 4 - .5.
// A replicated one-cell border shifts the left tap to (x + 2) / 4.
float fraction4(int coordinate)
{
    return .125f + ((coordinate + 2) % 4) * .25f;
}

// Only weighted pixels need a rejection value. Interpolate it as part of
// blending, keeping INTER_LINEAR's horizontal-then-vertical arithmetic.
class SeamRow
{
public:
    SeamRow(const cv::Mat& values, cv::Rect bounds, bool coarse, int y)
        : m_bounds(bounds)
    {
        const int row = y - bounds.y;
        if (row < 0 || row >= bounds.height)
            return;
        if (coarse) {
            const int i = (row + 2) / 4;
            m_top = values.ptr<cv::Vec4f>(i);
            m_bottom = values.ptr<cv::Vec4f>(i + 1);
            m_fraction = fraction4(row);
        } else {
            m_top = values.ptr<cv::Vec4f>(row);
        }
    }

    cv::Vec4f apply(int x, cv::Vec4f w) const
    {
        if (!m_top || x < m_bounds.x || x >= m_bounds.br().x)
            return w;
        const auto r = sample(x - m_bounds.x);
        const float total = w[0] + w[1] + w[2] + w[3];
        if (total > .99f && r[0] + r[1] + r[2] + r[3] > 0) {
            w = w.mul(cv::Vec4f(1.f, 1.f, 1.f, 1.f) - r);
            w *= 1.f / (w[0] + w[1] + w[2] + w[3]);
        }
        return w;
    }

private:
    cv::Vec4f sample(int x) const
    {
        if (!m_bottom)
            return m_top[x];
        const int i = (x + 2) / 4;
        const float f = fraction4(x);
        const auto top = m_top[i] * (1.f - f) + m_top[i + 1] * f;
        const auto bottom = m_bottom[i] * (1.f - f) + m_bottom[i + 1] * f;
        return top * (1.f - m_fraction) + bottom * m_fraction;
    }

    cv::Rect m_bounds;
    const cv::Vec4f *m_top = nullptr, *m_bottom = nullptr;
    float m_fraction = 0;
};
} // namespace

ProjectionExecutor::ProjectionExecutor(ProjectionPlan plan, std::shared_ptr<RemapBackend> backend)
    : m_plan(std::move(plan))
{
    bind(std::move(backend));
}

void ProjectionExecutor::bind(std::shared_ptr<RemapBackend> backend)
{
    ProjectionWorkspace workspace;
    workspace.prepare(m_plan, bool(backend));
    decltype(m_plans) prepared;
    if (backend) {
        for (int i = 0; i < 4; ++i) {
            const auto& area = m_plan.sampleAreas[i];
            if (!area.empty())
                prepared[i] = backend->prepare(m_plan.sources[i], m_plan.maps[i](area), m_plan.fractions[i](area));
        }
    }
    // Retire old device resources while their backend is still alive.
    m_plans = std::move(prepared);
    m_backend = std::move(backend);
    m_workspace = std::move(workspace);
}

void ProjectionExecutor::remapRows(const Frames& frames, const Frames& tiles, cv::Range rows) const
{
    const cv::Rect strip(0, rows.start, m_plan.weights.cols, rows.size());
    for (int c = 0; c < 4; ++c) {
        const auto area = strip & m_plan.sampleAreas[c];
        if (area.empty())
            continue;
        const int row = area.y - m_plan.sampleAreas[c].y;
        cv::remap(
            frames[c],
            tiles[c].rowRange(row, row + area.height),
            m_plan.maps[c](area),
            m_plan.fractions[c](area),
            cv::INTER_LINEAR
        );
    }
}

void ProjectionExecutor::render(
    const Frames& frames,
    const GainTable& table,
    cv::Mat& image,
    cv::Mat* appliedWeights,
    cv::Mat* terrainCoverage,
    const Selection& selection
)
{
    const auto& gains = table.values;
    const unsigned invalid = selection.invalid;
    if (terrainCoverage)
        m_plan.mask.copyTo(*terrainCoverage);
    // Finish reading aliased inputs before allocating or writing the output.
    const bool inPlace = !m_backend && !overlapsInput(image, frames);
    if (inPlace)
        image.create(m_plan.weights.size(), CV_8UC3);
    auto destinations = m_workspace.tiles(m_plan, inPlace ? &image : nullptr);

    // Height matching can sample outside the seam. Finish all projections
    // first in that case, and keep device calls on the backend owner thread.
    const bool height = selection.scene && selection.nearArea.empty();
    const bool stream = inPlace && !height;
    const cv::Range bands(0, int(m_plan.bands.size()));
    if (m_backend) {
        if (!m_backend->applyGroup(m_plans, frames, destinations)) {
            for (int c = 0; c < 4; ++c) {
                const auto& area = m_plan.sampleAreas[c];
                if (!area.empty())
                    RemapPlan::execute(
                        m_plans[c],
                        frames[c],
                        destinations[c],
                        m_plan.maps[c](area),
                        m_plan.fractions[c](area)
                    );
            }
        }
    } else if (!stream || !m_plan.seamWeights.empty()) {
        cv::parallel_for_(bands, [&](const cv::Range& range) {
            for (int i = range.start; i < range.end; ++i)
                if (!stream || m_plan.bands[i].needsSeam)
                    remapRows(frames, destinations, m_plan.bands[i].rows);
        });
    }

    // Diagnostic output keeps the dense OpenCV resize as an independent reference.
    const bool sampleCoarse = !appliedWeights && m_plan.weights.size() == m_plan.seamWeights.size() * 4;
    cv::Rect bounds;
    cv::Mat suppressed;
    if (!m_plan.seamWeights.empty())
        suppressed =
            suppressDisagreement(m_plan, destinations, gains, bounds, selection, m_workspace.seams, sampleCoarse);
    if (appliedWeights)
        m_plan.weights.copyTo(*appliedWeights);
    const auto& corrected = table.corrected;
    const bool compact = table.compact && !invalid && !appliedWeights;
    const auto& spans = compact ? m_plan.compactSpans : m_plan.spans;
    if (!inPlace)
        image.create(m_plan.weights.size(), CV_8UC3);
    const auto blendRows = [&](cv::Range rowsToBlend) {
        for (int y = rowsToBlend.start; y < rowsToBlend.end; ++y) {
            const auto* weights = m_plan.weights.ptr<cv::Vec4f>(y);
            const SeamRow seam(suppressed, bounds, sampleCoarse, y);
            auto* used = appliedWeights ? appliedWeights->ptr<cv::Vec4f>(y) : nullptr;
            auto* valid = invalid && terrainCoverage ? terrainCoverage->ptr<uchar>(y) : nullptr;
            auto* out = image.ptr<cv::Vec3b>(y);
            const cv::Vec3b* rows[4]{};
            for (int c = 0; c < 4; ++c) {
                const int row = y - m_plan.sampleAreas[c].y;
                if (row >= 0 && row < destinations[c].rows)
                    rows[c] = destinations[c].ptr<cv::Vec3b>(row);
            }
            int x = 0;
            for (const Span& span : spans[y]) {
                const int camera = span.first;
                if (camera == Span::None || (camera >= 0 && (invalid & (1u << camera)))) {
                    if (camera >= 0) {
                        if (valid)
                            std::fill(valid + x, valid + span.end, 0);
                        if (used)
                            std::fill(used + x, used + span.end, cv::Vec4f(0, 0, 0, 0));
                    }
                    std::fill(out + x, out + span.end, cv::Vec3b(0, 0, 0));
                    x = span.end;
                    continue;
                }
                if (camera >= 0 && span.second == Span::None) {
                    const auto* lut = corrected[camera];
                    const auto* src = rows[camera] + (x - m_plan.sampleAreas[camera].x);
                    for (; x < span.end; ++x, ++src)
                        out[x] = {lut[(*src)[0]][0], lut[(*src)[1]][1], lut[(*src)[2]][2]};
                    continue;
                }
                // Only the compact table contains pairs. Failed cameras and
                // requested diagnostic weights always use the exact plan.
                if (span.second >= 0) {
                    const int a = span.first, b = span.second;
                    const auto* pa = rows[a] + (x - m_plan.sampleAreas[a].x);
                    const auto* pb = rows[b] + (x - m_plan.sampleAreas[b].x);
                    const auto ga = gains[a], gb = gains[b];
                    for (; x < span.end; ++x, ++pa, ++pb) {
                        const auto w = seam.apply(x, weights[x]);
                        const float wa = w[a], wb = w[b];
                        cv::Vec3f sum;
                        for (int k = 0; k < 3; ++k) {
                            sum[k] = (*pa)[k] * ga[k] * wa;
                            sum[k] += (*pb)[k] * gb[k] * wb;
                        }
                        out[x] = sum;
                    }
                    continue;
                }
                for (; x < span.end; ++x) {
                    cv::Vec4f w = seam.apply(x, weights[x]);
                    if (invalid) {
                        // Only unhealthy channels are removed. Other pairs retain their seam.
                        for (int c = 0; c < 4; ++c)
                            if (invalid & (1u << c))
                                w[c] = 0;
                        const float sum = w[0] + w[1] + w[2] + w[3];
                        if (sum > minimumCoverageWeight)
                            w *= 1.f / sum;
                        else {
                            if (valid)
                                valid[x] = 0;
                            w = {};
                        }
                    }
                    if (used)
                        used[x] = w;
                    cv::Vec3f sum(0, 0, 0);
                    for (int c = 0; c < 4; ++c)
                        if (w[c] > 0) {
                            for (int k = 0; k < 3; ++k)
                                sum[k] += rows[c][x - m_plan.sampleAreas[c].x][k] * gains[c][k] * w[c];
                        }
                    out[x] = sum;
                }
            }
        }
    };
    cv::parallel_for_(bands, [&](const cv::Range& range) {
        for (int i = range.start; i < range.end; ++i) {
            const auto& band = m_plan.bands[i];
            if (stream && !band.needsSeam)
                remapRows(frames, destinations, band.rows);
            blendRows(band.rows);
        }
    });
}
} // namespace projection_detail
} // namespace avm
