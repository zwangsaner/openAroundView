#pragma once
#include "SeamSelection.h"

namespace avm {
namespace projection_detail {
// Own only reusable storage. Device batches may replace the local tile
// headers with borrowed views that expire on the very next backend call.
class ProjectionWorkspace
{
public:
    SeamWorkspace seams;
    void prepare(const ProjectionPlan& plan, bool device)
    {
        m_scratch = {};
        for (int i = 0; i < 4; ++i) {
            const auto& area = plan.sampleAreas[i];
            if (area.empty())
                continue;
            // Non-overlapping CPU tiles can use the output until the blend
            // consumes each pixel. A device requires separate destinations.
            bool separate = device;
            for (int j = 0; j < i && !separate; ++j)
                separate = m_scratch[j].empty() && !(area & plan.sampleAreas[j]).empty();
            if (separate)
                m_scratch[i].create(area.size(), CV_8UC3);
        }
    }

    Frames tiles(const ProjectionPlan& plan, cv::Mat* output) const
    {
        Frames result;
        for (int c = 0; c < 4; ++c) {
            const auto& area = plan.sampleAreas[c];
            if (area.empty())
                continue;
            if (!m_scratch[c].empty())
                result[c] = m_scratch[c];
            else if (output)
                result[c] = (*output)(area);
            else
                result[c].create(area.size(), CV_8UC3);
        }
        return result;
    }

private:
    Frames m_scratch;
};
} // namespace projection_detail
} // namespace avm
