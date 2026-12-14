#pragma once
#include "avm/Types.h"

namespace avm {
// Narrow write access for the motion detector, only before frame publication.
class SceneObservation
{
public:
    SceneObservation() = default;

    explicit SceneObservation(GroundScene& scene)
        : m_scene(&scene)
    {}

    bool available() const
    {
        return m_scene && !m_scene->cells.empty();
    }

    void recordMotion(const cv::Mat& mask) const;
    cv::Mat excluded() const;

private:
    GroundScene* m_scene = nullptr;
};

cv::Mat excludedGround(const GroundScene& scene);
} // namespace avm
