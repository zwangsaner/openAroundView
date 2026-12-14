#include "ProjectionExecutor.h"

namespace avm {
using projection_detail::ProjectionBuilder;
using projection_detail::ProjectionExecutor;

BlendMap::BlendMap(std::shared_ptr<RemapBackend> backend)
    : m_executor(new ProjectionExecutor({}, std::move(backend)))
{}

BlendMap::~BlendMap() = default;
BlendMap::BlendMap(BlendMap&&) noexcept = default;
BlendMap& BlendMap::operator=(BlendMap&&) noexcept = default;

void BlendMap::build(
    const Rig& rig,
    const cv::Mat& xyz,
    const VehicleGeometry* vehicle,
    const std::array<cv::Size, 4>& sizes,
    BlendMode mode
)
{
    auto plan = ProjectionBuilder::build(rig, xyz, vehicle, sizes, mode);
    m_executor.reset(new ProjectionExecutor(std::move(plan), m_executor->backend()));
}

void BlendMap::buildFloor(
    const Rig& rig,
    const cv::Mat& xyz,
    const VehicleGeometry& vehicle,
    const std::array<cv::Size, 4>& sizes,
    const std::string& directory
)
{
    auto plan = ProjectionBuilder::floor(rig, xyz, vehicle, sizes, directory);
    m_executor.reset(new ProjectionExecutor(std::move(plan), m_executor->backend()));
}

void BlendMap::bind(std::shared_ptr<RemapBackend> backend)
{
    m_executor->bind(std::move(backend));
}

const cv::Mat& BlendMap::coverage() const
{
    return m_executor->plan().mask;
}

std::array<cv::Vec3f, 4> BlendMap::balance(const Frames& frames, unsigned invalid) const
{
    return projection_detail::balance(m_executor->plan(), frames, invalid);
}

void BlendMap::render(
    const Frames& frames,
    const projection_detail::GainTable& table,
    cv::Mat& image,
    cv::Mat* coverage,
    const projection_detail::Selection& selection
)
{
    m_executor->render(frames, table, image, nullptr, coverage, selection);
}

void BlendMap::sample(
    const Frames& frames,
    const std::array<cv::Vec3f, 4>& gains,
    cv::Mat& image,
    cv::Mat* appliedWeights,
    cv::Mat* terrainCoverage
)
{
    projection_detail::Selection selection;
    if (terrainCoverage)
        for (int c = 0; c < 4; ++c)
            if (!m_executor->plan().sampleAreas[c].empty() && projection_detail::clippedFrame(frames[c]))
                selection.invalid |= 1u << c;
    if (!m_localTable)
        m_localTable.reset(new projection_detail::GainTable);
    m_localTable->update(gains);
    m_executor->render(frames, *m_localTable, image, appliedWeights, terrainCoverage, selection);
}

} // namespace avm
