#pragma once
#include "avm/Types.h"

namespace avm {
class LaneTracker
{
public:
    int update(
        const cv::Mat& ground,
        const Vehicle& v,
        double time,
        double dt,
        const VehicleGeometry& geometry,
        bool enabled
    );

private:
    std::vector<std::pair<float, int>> m_scans;
    BirdGrid m_grid;
    std::array<float, 2> m_lastLane{{-1, -1}}, m_laneRate{{0, 0}};
    std::array<bool, 2> m_laneCandidate{{false, false}};
    std::array<double, 2> m_laneUntil{{-1, -1}};
};
} // namespace avm
