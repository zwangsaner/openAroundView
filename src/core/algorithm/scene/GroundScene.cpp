#include "GroundScene.h"

#include <opencv2/imgproc.hpp>

namespace avm {
void SceneObservation::recordMotion(const cv::Mat& mask) const
{
    if (!available() || mask.empty())
        return;
    // Cell coverage preserves the contour instead of masking a bounding rectangle.
    cv::Mat moving;
    cv::resize(mask, moving, m_scene->cells.size(), 0, 0, cv::INTER_AREA);
    cv::insertChannel(moving, m_scene->cells, 3);
}

cv::Mat SceneObservation::excluded() const
{
    return available() ? excludedGround(*m_scene) : cv::Mat();
}

cv::Mat excludedGround(const GroundScene& scene)
{
    if (scene.mode != SceneMode::Active || scene.cells.empty())
        return {};
    cv::Mat height, moving, excluded;
    cv::extractChannel(scene.cells, height, 2);
    cv::extractChannel(scene.cells, moving, 3);
    cv::bitwise_or(moving >= 64, height, moving);
    if (cv::countNonZero(moving))
        cv::resize(moving, excluded, scene.cells.size() * SceneScale, 0, 0, cv::INTER_NEAREST);
    return excluded;
}

} // namespace avm
