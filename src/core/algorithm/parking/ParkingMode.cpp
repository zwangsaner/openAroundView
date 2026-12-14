#include "avm/ParkingMode.h"

#include <algorithm>
#include <cmath>

namespace avm {
ParkingSignals::ParkingSignals(const ParkingConfig &config, const VehicleGeometry &geometry)
    : m_config(config) {
    if (m_config.sonar.empty()) {
        for (Side side : {Front, Rear}) {
            const double x = geometry.halfLength() * (side == Front ? 1 : -1);
            for (int i = 0; i < 4; ++i) {
                const float y = float(geometry.halfWidth() * (.75f - .5f * i));
                m_config.sonar.push_back({side, x, y, side == Front ? 0.f : 180.f});
            }
        }
    }
    for (const auto &mount : m_config.sonar) {
        const double yaw = mount.yawDeg * CV_PI / 180;
        const cv::Point2d direction(std::cos(yaw), std::sin(yaw));
        const auto tangent = cv::Point2f(-direction.y, direction.x) * (direction.x < 0 ? -.25f : .25f);
        m_beams.push_back({direction, tangent});
    }
}

AutomaticView ParkingSignals::select(const Vehicle &v, const ParkingUpdate &obstacles) const {
    using Trigger = ParkingTrigger;
    if (!v.valid)
        return {{Mode::Bird}, Trigger::None};
    if (v.gear == 'R')
        return {{Mode::Split, Rear}, Trigger::Reverse};
    if (v.speed >= m_config.standbySpeedKmh)
        return {{Mode::Standby}, Trigger::None};
    const float limit = m_trigger == Trigger::Obstacle ? m_config.obstacleExitM : m_config.obstacleEnterM;
    if (v.speed < m_config.obstacleSpeedKmh && obstacles.nearestM >= 0 && obstacles.nearestM < limit)
        return {{Mode::Split, obstacles.nearestSide}, Trigger::Obstacle};
    if (v.turn == 1 || v.turn == 2)
        return {{Mode::SplitOrbit, v.turn == 1 ? Left : Right}, Trigger::Indicator};
    return {v.gear == 'D' ? View(Mode::Split, Front) : View(Mode::Bird), Trigger::None};
}

ParkingUpdate ParkingSignals::update(const Vehicle &v, bool buttonValid) {
    ParkingUpdate result;
    const size_t count = v.valid ? std::min(v.sonar.size(), m_config.sonar.size()) : 0;
    result.sonar.reserve(count);
    for (size_t i = 0; i < count; ++i) {
        const float range = v.sonar[i];
        if (!(range >= 0 && range <= m_config.maxRangeM))
            continue;
        const auto &mount = m_config.sonar[i];
        const auto &beam = m_beams[i];
        const auto tangent = beam.tangent;
        const cv::Point2f center = cv::Point2d(mount.xM, mount.yM) + beam.direction * double(std::max(.15f, range));
        const auto zone = range < m_config.closeM ? SonarZone::Close :
                          range < m_config.nearM ? SonarZone::Near : SonarZone::Clear;
        result.sonar.push_back({center + tangent, center - tangent, mount.side, zone, range, i});
        if (result.nearestM < 0 || range < result.nearestM) {
            result.nearestM = range;
            result.nearestSide = mount.side;
        }
    }
    result.automatic = select(v, result);
    result.triggerChanged = result.automatic.trigger != m_trigger;
    m_trigger = result.automatic.trigger;
    if (v.valid && buttonValid) {
        result.buttonPressed = v.button && !m_held && m_trigger != ParkingTrigger::Reverse &&
                               result.automatic.view.mode != Mode::Standby;
        m_held = v.button;
    }
    return result;
}

AutomaticView parkingMode(const Vehicle &vehicle) {
    return ParkingSignals().update(vehicle).automatic;
}

View chooseView(View manual, const Vehicle &vehicle) {
    return manual.mode == Mode::Auto ? parkingMode(vehicle).view : manual;
}
} // namespace avm
