#include "LaneTracker.h"

#include <cmath>
#include <opencv2/imgproc.hpp>

namespace avm {
namespace {
// Fit markings in metres. The first narrow white/yellow run outside the car
// on each scan line is a candidate for that side's lane boundary.
float laneDistance(
    const cv::Mat& mask,
    int side,
    float frontBumperX,
    float& slope,
    const BirdGrid& grid,
    const std::vector<std::pair<float, int>>& scans
)
{
    std::vector<cv::Point2f> points;
    const int centre = cvRound(birdPixel(0, 0, grid).x);
    const int limit = std::min(int(3.8f * grid.pixelsPerMetre), std::min(centre, mask.cols - centre));
    for (const auto& scan : scans) {
        const float x = scan.first;
        const int row = scan.second;
        const auto* line = mask.ptr<uchar>(row);
        int run = 0;
        for (int d = int(0.45f * grid.pixelsPerMetre); d < limit; ++d) {
            const int u = centre + side * d;
            if (line[u]) {
                ++run;
                continue;
            }
            if (run >= 2 && run <= int(0.30f * grid.pixelsPerMetre)) {
                points.emplace_back(x, (d - run) / grid.pixelsPerMetre);
                break;
            }
            run = 0;
        }
    }
    if (points.size() < 10 || points.back().x - points.front().x < 2.0f)
        return -1;
    cv::Vec4f fit;
    cv::fitLine(points, fit, cv::DIST_HUBER, 0, 0.01, 0.01);
    if (std::abs(fit[0]) < 0.9f)
        return -1;
    slope = fit[1] / fit[0];
    float intercept = fit[3] - slope * fit[2];
    int inliers = 0;
    for (const auto& p : points)
        if (std::abs(p.y - intercept - slope * p.x) < 0.13f)
            ++inliers;
    if (inliers < 10 || inliers * 3 < int(points.size()) * 2)
        return -1;
    return intercept + frontBumperX * slope;
}
} // namespace

int LaneTracker::update(
    const cv::Mat& ground,
    const Vehicle& v,
    double time,
    double dt,
    const VehicleGeometry& geometry,
    bool enabled
)
{
    if (!enabled || dt <= 0) {
        *this = LaneTracker();
        return 0;
    }
    const auto& grid = geometry.grid;
    if (m_scans.empty() || !(m_grid == grid)) {
        m_grid = grid;
        m_scans.clear();
        for (float x = -1.5f; x < 5.9f; x += .22f) {
            const auto row = cvRound(birdPixel(x, 0, grid).y);
            if (row >= 0 && row < ground.rows)
                m_scans.emplace_back(x, row);
        }
    }
    cv::Mat hsv, white, yellow, gray, marking;
    cv::cvtColor(ground, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, cv::Scalar(0, 0, 90), cv::Scalar(180, 85, 255), white);
    cv::inRange(hsv, cv::Scalar(14, 75, 115), cv::Scalar(40, 255, 255), yellow);
    cv::bitwise_or(white, yellow, white);
    cv::cvtColor(ground, gray, cv::COLOR_BGR2GRAY);
    cv::morphologyEx(
        gray,
        marking,
        cv::MORPH_TOPHAT,
        cv::getStructuringElement(cv::MORPH_RECT, {2 * std::max(1, cvRound(.29f * grid.pixelsPerMetre)) + 1, 1})
    );
    cv::threshold(marking, marking, 12, 255, cv::THRESH_BINARY);
    cv::bitwise_and(white, marking, white);
    int alert = 0;
    for (int i = 0; i < 2; ++i) {
        float slope = 0;
        const float distance = laneDistance(white, i ? 1 : -1, geometry.halfLength(), slope, grid, m_scans);
        if (m_lastLane[i] >= 0 && distance >= 0 && dt > 0 && dt <= 0.5) {
            float measured = (m_lastLane[i] - distance) / float(dt);
            measured = std::max(-3.0f, std::min(3.0f, measured));
            const float gain = float(dt / (dt + 0.08));
            m_laneRate[i] += (measured - m_laneRate[i]) * gain;
        } else
            m_laneRate[i] = 0;
        m_lastLane[i] = distance;
        if (v.turn & (i + 1)) {
            m_laneCandidate[i] = false;
            m_laneUntil[i] = -1;
            continue;
        }
        // The fitted edge is quantized on the bird's-eye grid.
        const float clearance = distance - geometry.halfWidth() - 1.0f / grid.pixelsPerMetre;
        const float speed = v.speed / 3.6f;
        const float yawRate = speed * std::tan(v.steering * Pi / 180) / geometry.wheelbaseM;
        const float cornerDrift = (i ? -1 : 1) * (geometry.wheelbaseM + geometry.frontOverhangM) * yawRate;
        const float closing = std::max(m_laneRate[i], cornerDrift - speed * slope);
        // Compare the inner paint edge to the front corner, allowing for the two-frame confirmation.
        const bool predicted = distance >= 0 && closing > 0.08f && clearance <= (0.5f + 2 * std::min(dt, .1)) * closing
                               && clearance >= -0.5f;
        if (predicted && m_laneCandidate[i])
            m_laneUntil[i] = time + .3;
        m_laneCandidate[i] = predicted;
        if (time <= m_laneUntil[i])
            alert = i ? 1 : -1;
    }
    return alert;
}
} // namespace avm
