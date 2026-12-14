#pragma once
#include "avm/Types.h"

namespace avm {

// Moving time and parked display expiry have different lifetimes.
class HistoryClock
{
public:
    void advance(double dt, double distance, const cv::Mat& coverage, double budget, const VehicleGeometry& geometry);

    double age() const
    {
        return m_terrainTime;
    }

    double displaySince() const
    {
        return m_displaySince;
    }

    HistoryState state() const
    {
        return m_state;
    }

private:
    HistoryState m_state;
    double m_terrainTime = 0, m_displaySince = -1e30;
};
} // namespace avm
