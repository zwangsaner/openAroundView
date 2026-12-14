#pragma once
#include "ExposureBalance.h"
#include "ProjectionWorkspace.h"
#include "SeamSelection.h"

namespace avm {
namespace projection_detail {

class ProjectionExecutor
{
public:
    ProjectionExecutor(ProjectionPlan plan, std::shared_ptr<RemapBackend> backend);
    void bind(std::shared_ptr<RemapBackend> backend);
    void render(
        const Frames& frames,
        const GainTable& table,
        cv::Mat& image,
        cv::Mat* appliedWeights,
        cv::Mat* coverage,
        const Selection& selection
    );

    const ProjectionPlan& plan() const
    {
        return m_plan;
    }

    std::shared_ptr<RemapBackend> backend() const
    {
        return m_backend;
    }

private:
    void remapRows(const Frames& frames, const Frames& tiles, cv::Range rows) const;
    const ProjectionPlan m_plan;
    ProjectionWorkspace m_workspace;
    std::shared_ptr<RemapBackend> m_backend;
    std::array<std::unique_ptr<RemapPlan>, 4> m_plans;
};
} // namespace projection_detail
} // namespace avm
