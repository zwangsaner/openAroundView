#pragma once
#include "avm/Projection.h"

namespace avm {
namespace projection_detail {
constexpr float minimumCoverageWeight = 0.0001f;
constexpr std::array<std::array<int, 2>, 4> adjacentCameras{
    {{{Front, Right}}, {{Right, Rear}}, {{Rear, Left}}, {{Left, Front}}}
};

struct ExposurePair
{
    int first, second;
    cv::Point p, q;
};

struct Overlap
{
    cv::Mat mask;
    cv::Rect area;
    std::vector<cv::Point> points;
    size_t fullCount = 0;
    std::array<cv::Vec3f, 5> forward, reverse;
};

struct Band
{
    cv::Range rows;
    bool needsSeam;
};

struct Span
{
    enum : std::int8_t
    {
        Weighted = -2,
        None = -1
    };

    int end;
    // first is a camera, None (black) or Weighted (general blend).
    // Only compact two-camera runs have a second camera.
    std::int8_t first, second;
};

// Built once per geometry/size combination. After installation even Mat
// storage is read-only. Per-exposure masks and device resources live elsewhere.
struct ProjectionPlan
{
    std::array<cv::Size, 4> sources;
    std::array<cv::Mat, 4> maps, fractions;
    std::array<cv::Rect, 4> sampleAreas;
    cv::Mat weights, mask, seamWeights;
    std::vector<ExposurePair> pairs;
    bool disjoint = true;
    std::array<Overlap, 4> overlaps;
    std::vector<Band> bands;
    std::vector<std::vector<Span>> spans, compactSpans;
};

class ProjectionBuilder
{
public:
    static ProjectionPlan build(
        const Rig& rig,
        const cv::Mat& xyz,
        const VehicleGeometry* maskVehicle,
        const std::array<cv::Size, 4>& sizes,
        BlendMode mode
    );
    static ProjectionPlan floor(
        const Rig& rig,
        const cv::Mat& xyz,
        const VehicleGeometry& vehicle,
        const std::array<cv::Size, 4>& sizes,
        const std::string& directory
    );
};
} // namespace projection_detail
} // namespace avm
