#pragma once
#include "Types.h"

namespace avm {
enum class ParkingTrigger { None, Reverse, Indicator, Obstacle };
struct AutomaticView {
    View view;
    ParkingTrigger trigger;
};

struct SonarMount {
    Side side; // Associated camera. Position is relative to the body centre, yaw is positive left.
    double xM, yM, yawDeg;
};
struct ParkingConfig {
    std::vector<SonarMount> sonar; // Empty selects the standard four sensors per bumper.
    float closeM = .5f, nearM = 1.1f, maxRangeM = 3;
    float obstacleEnterM = 1.5f, obstacleExitM = 1.7f;
    float obstacleSpeedKmh = 18, standbySpeedKmh = 25;
};

enum class SonarZone { Clear, Near, Close };
struct SonarMarker {
    cv::Point2f from, to;
    Side side;
    SonarZone zone;
    float distanceM;
    size_t sensorIndex;
};

struct ParkingUpdate {
    AutomaticView automatic{{Mode::Bird}, ParkingTrigger::None};
    bool triggerChanged = false;
    bool buttonPressed = false;
    std::vector<SonarMarker> sonar;
    float nearestM = -1;
    Side nearestSide = Front;
};

class ParkingSignals {
  public:
    explicit ParkingSignals(const ParkingConfig &config = {}, const VehicleGeometry &geometry = {});
    ParkingUpdate update(const Vehicle &vehicle, bool buttonValid = true);
    void reset() { m_trigger = ParkingTrigger::None; m_held = false; }

  private:
    AutomaticView select(const Vehicle &vehicle, const ParkingUpdate &obstacles) const;
    struct Beam {
        cv::Point2d direction;
        cv::Point2f tangent;
    };
    std::vector<Beam> m_beams;
    ParkingConfig m_config;
    ParkingTrigger m_trigger = ParkingTrigger::None;
    bool m_held = false;
};

AutomaticView parkingMode(const Vehicle &vehicle);
} // namespace avm
