#include "Odometry.h"

#include <cmath>

namespace avm {
MotionSample Odometry::predict(const Vehicle& v, double time, bool hasHistory, const VehicleGeometry& geometry) const
{
    const double dt = time - m_time;
    const bool continuous = m_time >= 0 && dt > 0 && dt <= .5 && v.valid && hasHistory;
    double creep = m_creep;
    bool stopped = m_stopped;
    // Reject brief wheel-speed pulses after a stop. Sustained creep, even
    // below the release threshold, must still move the ground and wheels.
    const bool drive = v.gear == 'D' || v.gear == 'R';
    if (!continuous || !drive || v.speed == 0) {
        stopped = true;
        creep = 0;
    } else if (stopped) {
        creep += dt;
        stopped = v.speed < .2f && creep < .25;
    }
    return {step(v, stopped ? 0 : dt, geometry), time, dt, creep, continuous, stopped, v.valid};
}

void advancePose(cv::Point2d& position, double& yaw, const Motion& motion)
{
    const double c = std::cos(yaw), s = std::sin(yaw);
    position += cv::Point2d(c * motion.x - s * motion.y, s * motion.x + c * motion.y);
    yaw = std::remainder(yaw + motion.yaw, 2 * Pi);
}

void Odometry::commit(const MotionSample& sample, const VehicleGeometry& geometry)
{
    m_time = sample.time;
    m_creep = sample.creep;
    m_stopped = sample.stopped;
    m_wheelAngle = std::remainder(m_wheelAngle + sample.motion.distance / geometry.wheelRadiusM, 2 * Pi);
    if (!sample.continuous)
        m_pose = {};
    m_pose.valid = sample.valid;
    if (sample.valid) {
        cv::Point2d position(m_pose.xM, m_pose.yM);
        advancePose(position, m_pose.yawRad, sample.motion);
        m_pose.xM = position.x;
        m_pose.yM = position.y;
    }
}
} // namespace avm
