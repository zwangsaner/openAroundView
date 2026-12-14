#pragma once
#include "avm/Types.h"

namespace avm {
class MotionDetector
{
public:
    explicit MotionDetector(const BirdGrid& grid = {})
        : m_grid(grid)
    {}
    void update(
        const cv::Mat& ground,
        const cv::Mat& coverage,
        const Motion& motion,
        bool track,
        Alerts& alerts,
        cv::Mat* moving
    );

    void defer()
    {
        m_previousGray.release();
    }

    void finish(const cv::Mat& ground, const cv::Mat& coverage);
    void detach();

private:
    void
    detectMotion(const cv::Mat& gray, const cv::Mat& coverage, const Motion& motion, Alerts& result, cv::Mat* moving);
    BirdGrid m_grid;
    cv::Mat m_previousGray, m_previousCoverage, m_gray, m_expected, m_valid, m_binary, m_lo, m_hi;
};
} // namespace avm
