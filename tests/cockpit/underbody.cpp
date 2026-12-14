#include "rendering/avm/Underbody.h"
#include <iostream>
#include <stdexcept>

namespace {
void check(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}
} // namespace

int main() {
    try {
        const auto expiry = avm::ParkedHistoryLimitSeconds;
        check(cockpit::historyVisibility(0) == 1.f && cockpit::historyVisibility(expiry - 10) == 1.f &&
              cockpit::historyVisibility(expiry - 9) > .95f && cockpit::historyVisibility(expiry - 5) == .5f &&
              cockpit::historyVisibility(expiry - 1) < .05f && cockpit::historyVisibility(expiry) == 0.f &&
              cockpit::historyVisibility(expiry + 5) == 0.f, "unexpected parked history fade");
        cv::Mat mask(64, 64, CV_8U, cv::Scalar(255));
        mask.colRange(0, 16).setTo(0);
        mask.at<uchar>(32, 48) = 0;
        const auto alpha = cockpit::underbodyAlpha(mask, 2);
        check(alpha.at<uchar>(32, 48) == 0 && alpha.at<uchar>(32, 49) > 245,
              "an isolated unknown pixel should not darken the neighbouring road");
        check(alpha.at<uchar>(32, 15) == 0 && alpha.at<uchar>(32, 16) < 40 && alpha.at<uchar>(32, 28) == 255,
              "fade on the known side of a coverage boundary only");
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
