#pragma once
#include "../tracking/Odometry.h"
#include "HistoryClock.h"

namespace avm {
class TerrainAtlas
{
public:
    TerrainAtlas(const VehicleGeometry& geometry, double budget);

    bool available() const
    {
        return !m_worldColor.empty();
    }

    bool available(int scale) const
    {
        return available() && m_terrainScale == scale;
    }

    HistoryState historyState() const
    {
        return m_pose.clock.state();
    }

    void invalidateProjection();
    void detach();
    void advance(const MotionSample& sample, int scale, const cv::Mat& coverage);
    void observe(const cv::Mat& image, const cv::Mat& coverage, const cv::Rect& area, const cv::Mat& excluded);
    void alignTerrain(cv::Size size, bool recenter);
    void prior(
        const MotionSample& sample,
        const cv::Mat& coverage,
        int scale,
        const cv::Rect& area,
        cv::Mat& image,
        cv::Mat& known
    ) const;
    void patch(const cv::Rect& area, cv::Mat& image, cv::Mat& known, bool forDisplay) const;
    void fillFootprint(cv::Mat& image, cv::Mat& known) const;

private:
    cv::Mat m_footprint;
    cv::Mat m_quality, m_usable, m_blocked, m_observed, m_color;
    // A prediction contains no image headers and cannot move or modify the circular atlas.
    struct MapPose
    {
        HistoryClock clock;
        cv::Point2d position;
        double yaw = 0;
    };

    MapPose predict(const MotionSample& sample, const cv::Mat& coverage) const;
    cv::Matx23d gridTransform(const MapPose& pose, int extent) const;
    cv::Matx23d terrainTransform(const cv::Rect& area, int scale, cv::Matx23d transform) const;
    void sampleTerrain(
        const cv::Rect& area,
        int scale,
        cv::Mat image,
        cv::Mat known,
        const cv::Matx23d& transform,
        const HistoryClock& clock,
        bool forDisplay,
        const cv::Mat& footprint = {}
    ) const;
    void readPatch(
        const cv::Rect& area,
        int scale,
        cv::Mat& image,
        cv::Mat& known,
        const cv::Matx23d& transform,
        const HistoryClock& clock,
        bool forDisplay,
        bool valid
    ) const;
    void updateTerrain(const cv::Mat& ground, const cv::Mat& coverage, const cv::Rect& groundArea);
    void refineTerrain(const cv::Mat& ground, const cv::Mat& quality, const cv::Rect& area);

    VehicleGeometry m_geometry;
    double m_budget;
    MapPose m_pose;
    cv::Mat m_worldColor, m_lastSeen, m_strength, m_candidate, m_previousGround;
    cv::Point m_firstCell;
    cv::Point2d m_origin;
    cv::Matx23d m_groundToWorld;
    float m_displayGain = 1.f;
    double m_travel = 0;
    bool m_stopped = true;
    int m_terrainScale = 1;
};
} // namespace avm
