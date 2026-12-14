#include <stdexcept>

#include "runtime/ParkingOverride.h"
#include "runtime/SteeringAssist.h"

#define CHECK(x)                          \
    do {                                  \
        if (!(x))                         \
            throw std::runtime_error(#x); \
    } while (0)

int main()
{
    osv::ParkingOverride parking;
    osv::CameraRig rig;
    OsvState s{};
    s.valid = 1;
    s.gear = 'D';
    s.features = OSV_LIVE;
    s.view = OSV_ORBIT;
    s.side = 3;
    rig.select(s.view, true);
    rig.drag(36, 8, false);
    rig.zoom.snap(1.4f);
    const auto before = rig.pose();

    // Indicator -> obstacle -> reverse -> obstacle -> indicator -> manual.
    parking.update(s, rig, 3);
    CHECK(parking.active() && s.view == OSV_SPLIT && s.side == 3 && !rig.moving());
    CHECK(s.features == (OSV_LIVE | OSV_TURN_ASSIST));
    parking.update(s, rig, 1);
    CHECK(s.side == 1 && (s.features & OSV_TURN_ASSIST));
    s.alert = 1;
    parking.update(s, rig, 1);
    CHECK(s.side == 1 && s.features == OSV_LIVE);
    s.gear = 'R';
    parking.update(s, rig, 1);
    CHECK(s.side == 2 && s.alert && rig.top.x == 1);
    s.gear = 'D';
    parking.update(s, rig, 1);
    CHECK(s.side == 1);
    s.alert = 0;
    parking.update(s, rig, 3);
    CHECK(s.side == 3 && (s.features & OSV_TURN_ASSIST));
    s.opacity = .5f;
    parking.update(s, rig, -1);
    CHECK(!parking.active() && s.view == OSV_ORBIT && s.side == 3);
    CHECK(s.features == OSV_LIVE && s.opacity == .5f);
    CHECK(rig.yaw.x == before.yaw && rig.zoom.x == before.zoom && rig.elevation.x == before.elevation);
    CHECK(!rig.moving() && rig.top.x == 0);

    // Steering assistance is opt-in, with a separate exit threshold on the
    // current side. Neither a stopped vehicle nor small corrections trigger it.
    osv::SteeringAssist steering;
    auto steer = [&](float angle, uint64_t time) {
        s.steering_deg = angle;
        s.exposure_us = time;
        parking.update(s, rig, steering.update(s));
        return s.features & OSV_TURN_ASSIST ? int(s.side) : -1;
    };
    s.speed_kmh = 10;
    CHECK(steer(6, 0) == -1);
    steering.enterDeg = 5;
    CHECK(steer(4, 0) == -1);
    CHECK(steer(5, 100'000) == 3);
    CHECK(steer(2.5f, 450'000) == 3);
    CHECK(steer(-3, 800'000) == 3);
    CHECK(steer(0, 1'449'999) == 3);
    CHECK(steer(0, 1'450'000) == -1 && s.view == OSV_ORBIT);
    CHECK(steer(-6, 1'500'000) == 1);
    CHECK(steer(6, 1'600'000) == 3);
    CHECK(steer(0, 1'700'000) == 3);
    CHECK(steer(0, 0) == -1); // Replay restart.
    CHECK(steer(-6, 100'000) == 1);
    s.gear = 'N';
    CHECK(steer(-6, 200'000) == -1 && s.view == OSV_ORBIT);
    s.gear = 'D';
    s.speed_kmh = 0;
    CHECK(steer(6, 300'000) == -1);

    // Loss of a valid signal clears the turn indication and does not latch R.
    parking.update(s, rig, 1);
    s.valid = 0;
    s.gear = 'R';
    parking.update(s, rig, -1);
    CHECK(!parking.active() && s.view == OSV_ORBIT && !(s.features & OSV_TURN_ASSIST));
    s.valid = 1;
    s.view = OSV_REPLAY;
    s.playing = 1;
    parking.update(s, rig, -1);
    CHECK(!s.playing && s.view == OSV_SPLIT && s.side == 2);
    s.gear = 'P';
    parking.update(s, rig, -1);
    CHECK(!s.playing && s.view == OSV_HOME);
}
