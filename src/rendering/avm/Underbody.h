#pragma once
#include "avm/Assistance.h"
#include <algorithm>
#include <opencv2/imgproc.hpp>

namespace cockpit {
inline float historyVisibility(double idleSeconds) {
    const double t = std::min(1., std::max(0., (avm::ParkedHistoryLimitSeconds - idleSeconds) / avm::ParkedFadeSeconds));
    return float(t * t * (3. - 2. * t));
}

// A straight coverage boundary fades over about 12 cm. An isolated disputed
// pixel does not cast a 12 cm opaque halo over adjacent, confirmed pavement.
inline cv::Mat underbodyAlpha(const cv::Mat &observed, int scale, const avm::BirdGrid &grid = {}) {
    const int diameter = 2 * cvRound(.12 * grid.pixelsPerMetre * scale) + 1;
    cv::Mat alpha;
    cv::blur(observed, alpha, {diameter, diameter}, {-1, -1}, cv::BORDER_REPLICATE);
    alpha.convertTo(alpha, CV_8U, 2., -255.);
    // The neighbourhood controls the taper only. It cannot fill an unseen cell.
    alpha.setTo(0, observed == 0);
    return alpha;
}
} // namespace cockpit
