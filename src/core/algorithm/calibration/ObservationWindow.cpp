#include "ObservationWindow.h"

#include <algorithm>
#include <opencv2/imgproc.hpp>

namespace avm {
namespace calibration {
namespace {
bool nearCopy(const cv::Mat& a, const cv::Mat& b)
{
    if (cv::norm(a, b, cv::NORM_L1) < 3 * a.total()) {
        cv::Mat difference;
        cv::absdiff(a, b, difference);
        // Sparse markings may move substantially over a largely uniform road.
        if (cv::countNonZero(difference > 12) < .01 * a.total())
            return true;
    }
    // A frozen exposure can still change black level or gain.
    cv::Mat correlation;
    cv::matchTemplate(a, b, correlation, cv::TM_CCOEFF_NORMED);
    return correlation.at<float>(0, 0) > .98f;
}

} // namespace

void ObservationWindow::clear()
{
    fit = {};
    partial = {};
    samples = planeGroups = 0;
    groupStart = -1;
    markingStart = markingDistance = 0;
    previous.clear();
    restartMarkings();
}

void ObservationWindow::restartMarkings()
{
    directions.clear();
    fitCount = checks = 0;
}

unsigned ObservationWindow::beginSample(double now, bool reliable)
{
    if (!reliable) {
        partial = {};
        samples = 0;
    }
    if (!samples)
        groupStart = now;
    return ++samples;
}

bool ObservationWindow::repeated(const Signature& current, int camera) const
{
    for (const auto& prior : previous)
        if (nearCopy(current[0][camera], prior[0][camera]) && nearCopy(current[1][camera], prior[1][camera]))
            return true;
    return false;
}

void ObservationWindow::remember(Signature signature)
{
    previous.push_back(std::move(signature));
}

Matches ObservationWindow::takeGroup()
{
    Matches completed;
    completed.swap(partial);
    samples = 0;
    return completed;
}

void ObservationWindow::addFit(
    const Matches& matches,
    const Rig& nominal,
    const Rotations& active,
    CalibrationReport& report
)
{
    for (int i = 0; i < 4; ++i)
        fit[i].insert(fit[i].end(), matches[i].begin(), matches[i].end());
    // Estimate a separate plane per observation group. A changing slope
    // need not admit a single plane across the entire fitting window.
    planeGroups += calibration::explainedByPlane(nominal, active, matches, &report.roadSlope);
    report.planeGroups = planeGroups;
    report.fitFrames = ++fitCount;
}

bool ObservationWindow::selectSeam(
    int i,
    Matches& raw,
    const Rig& nominal,
    const Rotations& active,
    bool validating,
    CalibrationReport& report
)
{
    const unsigned count = unsigned(raw[i].size());
    const auto countEdges = [](const std::vector<calibration::Match>& data) {
        return unsigned(std::count_if(data.begin(), data.end(), [](const calibration::Match& m) { return m.edge(); }));
    };
    const unsigned edges = countEdges(raw[i]);
    const bool full = calibration::observable(raw[i]);
    const bool previouslyValid = calibration::observable(partial[i]);
    if (full && previouslyValid) {
        // During review freeze the first complete observation. Do not
        // search future exposures for a better validation residual.
        if (!validating && calibration::moreInformative(nominal, active, fit, i, partial[i], raw[i])) {
            partial[i] = std::move(raw[i]);
            ++report.replacedSeams;
        }
    } else if (full || partial[i].empty())
        partial[i] = std::move(raw[i]);
    else if (!previouslyValid)
        calibration::accumulate(partial[i], raw[i]);
    const bool valid = full || calibration::observable(partial[i]);
    auto& s = report.seams[i];
    s = calibration::measure(i, nominal, active, partial);
    s.frameMatches = count;
    s.frameEdges = edges;
    s.frameObservable = full;
    s.edgeMatches = countEdges(partial[i]);
    s.observable = valid;
    return previouslyValid;
}
} // namespace calibration
} // namespace avm
