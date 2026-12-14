#include "HistoryClock.h"

#include <cmath>

#include "avm/Assistance.h"

namespace avm {
void HistoryClock::advance(
    double dt,
    double distance,
    const cv::Mat& coverage,
    double budget,
    const VehicleGeometry& geometry
)
{
    if (distance != 0) {
        m_state.phase = m_state.phase == HistoryPhase::Expired ? HistoryPhase::Recovering : HistoryPhase::Tracking;
        m_state.idleSeconds = 0;
        // At parking speeds the last reliable observation can be older than
        // the time budget before it even reaches the opposite bumper. Bound
        // ageing by path length as well as time. Reversing cannot undo age.
        const double pass =
            2 * (std::hypot(geometry.halfLength(), geometry.halfWidth()) + geometry.ground.bumperShadowM);
        const double age = std::abs(distance) * budget / pass;
        // No usable camera coverage means we cannot refresh the atlas.
        // Do not extend the normal travel timeout in that case.
        m_terrainTime += age < dt && cv::countNonZero(coverage) ? age : dt;
    } else {
        m_state.idleSeconds += dt;
        m_state.phase = m_state.idleSeconds < ParkedHistoryLimitSeconds - ParkedFadeSeconds ? HistoryPhase::Holding
                                                                                            : HistoryPhase::Fading;
        if (m_state.idleSeconds >= ParkedHistoryLimitSeconds) {
            m_state.phase = HistoryPhase::Expired;
            // All cells last seen before departure stay hidden, even if
            // the caller toggles the view or reverses back over the stop.
            m_displaySince = std::nextafter(m_terrainTime, INFINITY);
        }
    }
}
} // namespace avm
