#pragma once
#include "Rig.h"

namespace avm {
// Reusable ground-only projection for a cyclic camera array. Inputs are in physical
// neighbour order, including the edge between the last camera and the first.
// Each stream owns its projector and its remap workspace.
class SurroundProjector
{
public:
    // Optional per-camera source sizes must preserve the calibrated aspect ratio.
    SurroundProjector(
        const std::vector<Lens>& cameras,
        const VehicleGeometry& vehicle,
        const std::vector<cv::Size>& sourceSizes = {}
    );
    SurroundProjector(const SurroundProjector&) = delete;
    SurroundProjector& operator=(const SurroundProjector&) = delete;
    // Current coverage, initially with all cameras available.
    bool hasCoverage() const;
    // BGR8 at the configured source resolution. An empty slot marks a missing exposure.
    // Pixels without usable observations have zero colour and zero coverage.
    void render(const std::vector<cv::Mat>& images, cv::Mat& bird, cv::Mat& coverage);

private:
    struct Source
    {
        cv::Size size;
        cv::Rect area;
        cv::Mat weights, map, fractions, samples;
    };

    struct Pair
    {
        uchar first, second;
        float fraction;
    };

    void select(unsigned live);
    cv::Size m_size;
    std::vector<Source> m_sources;
    std::vector<Pair> m_pairs;
    unsigned m_live = ~0u;
};
} // namespace avm
