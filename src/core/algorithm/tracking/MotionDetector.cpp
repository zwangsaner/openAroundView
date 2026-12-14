#include "MotionDetector.h"

#include <opencv2/imgproc.hpp>

namespace avm {
static void motionImage(const cv::Mat& ground, cv::Mat& gray)
{
    cv::cvtColor(ground, gray, cv::COLOR_BGR2GRAY);
    cv::GaussianBlur(gray, gray, {5, 5}, 1.2);
}

void MotionDetector::update(
    const cv::Mat& ground,
    const cv::Mat& coverage,
    const Motion& motion,
    bool track,
    Alerts& alerts,
    cv::Mat* moving
)
{
    motionImage(ground, m_gray);
    if (track && !m_previousGray.empty())
        detectMotion(m_gray, coverage, motion, alerts, moving);
    coverage.copyTo(m_previousCoverage);
    std::swap(m_previousGray, m_gray);
}

void MotionDetector::finish(const cv::Mat& ground, const cv::Mat& coverage)
{
    if (m_previousGray.empty()) {
        motionImage(ground, m_previousGray);
        coverage.copyTo(m_previousCoverage);
    }
}

void MotionDetector::detach()
{
    for (auto* image : {&m_gray, &m_expected, &m_valid, &m_binary, &m_lo, &m_hi})
        image->release();
    m_previousGray = m_previousGray.clone();
    m_previousCoverage = m_previousCoverage.clone();
}

void MotionDetector::detectMotion(
    const cv::Mat& gray,
    const cv::Mat& coverage,
    const Motion& motion,
    Alerts& result,
    cv::Mat* moving
)
{
    auto &valid = m_valid, &binary = m_binary;
    // Keep the warp destination distinct from the previous frame even after a stop.
    cv::Mat expected;
    if (motion.distance == 0) {
        expected = m_previousGray;
        cv::bitwise_and(m_previousCoverage, coverage, valid);
    } else {
        const auto warp = previousToCurrent(motion, m_grid);
        cv::warpAffine(m_previousGray, m_expected, warp, gray.size());
        expected = m_expected;
        cv::warpAffine(m_previousCoverage, valid, warp, gray.size(), cv::INTER_NEAREST);
        cv::bitwise_and(valid, coverage, valid);
    }
    cv::erode(valid, valid, cv::Mat(), {-1, -1}, 3);
    if (std::abs(motion.distance) * m_grid.pixelsPerMetre > .5) {
        // Elevated stationary surfaces have parallax along the camera's direction of travel.
        const auto travel = birdPixel(motion.x, motion.y, m_grid) - birdPixel(0, 0, m_grid);
        const auto offset = cv::Point(travel * float(std::min(3., 20. / cv::norm(travel))));
        const cv::Point mid(std::abs(offset.x) + 1, std::abs(offset.y) + 1);
        cv::Mat kernel = cv::Mat::zeros(2 * mid.y + 1, 2 * mid.x + 1, CV_8U);
        cv::line(kernel, mid - offset, mid + offset, cv::Scalar(1), 2);
        auto &lo = m_lo, &hi = m_hi;
        cv::erode(expected, lo, kernel);
        cv::dilate(expected, hi, kernel);
        cv::subtract(lo, gray, lo);
        cv::subtract(gray, hi, hi);
        cv::max(lo, hi, binary);
    } else
        cv::absdiff(gray, expected, binary);
    cv::threshold(binary, binary, 22, 255, cv::THRESH_BINARY);
    cv::bitwise_and(binary, valid, binary);
    cv::morphologyEx(binary, binary, cv::MORPH_OPEN, cv::getStructuringElement(cv::MORPH_RECT, {3, 3}));
    cv::dilate(binary, binary, cv::Mat(), {-1, -1}, 2);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (size_t i = 0; i < contours.size(); ++i) {
        const auto rect = cv::boundingRect(contours[i]);
        if (cv::contourArea(contours[i])
                < 45. * m_grid.pixelsPerMetre * m_grid.pixelsPerMetre / (PixelsPerMetre * PixelsPerMetre)
            || size_t(rect.area()) >= gray.total() / 6)
            continue;
        result.moving.push_back(rect);
        if (moving) {
            if (moving->empty())
                *moving = cv::Mat::zeros(gray.size(), CV_8U);
            cv::drawContours(*moving, contours, int(i), cv::Scalar(255), cv::FILLED);
        }
    }
}
} // namespace avm
