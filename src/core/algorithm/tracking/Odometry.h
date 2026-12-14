#pragma once
#include "avm/Types.h"

namespace avm {
struct MotionSample
{
    Motion motion;
    double time, dt, creep;
    bool continuous, stopped, valid;
};

class Odometry
{
public:
    MotionSample predict(const Vehicle& v, double time, bool hasHistory, const VehicleGeometry& geometry) const;
    void commit(const MotionSample& sample, const VehicleGeometry& geometry);

    const VehiclePose& pose() const
    {
        return m_pose;
    }

    double wheelAngle() const
    {
        return m_wheelAngle;
    }

private:
    VehiclePose m_pose;
    double m_time = -1, m_wheelAngle = 0, m_creep = 0;
    bool m_stopped = true;
};

// Both coordinate systems integrate the same motion. Only the terrain pose
// receives image-registration corrections.
void advancePose(cv::Point2d& position, double& yaw, const Motion& motion);
} // namespace avm
