#pragma once

#include "Types.h"

namespace avm {
struct ParkingGuideConfig {
    double frontRangeM = 3, rearRangeM = 3;
    double bumperGapM = .2, sideMarginM = .05;
    double lineWidthM = .12, rearMarkerM = 1;
};

struct GuideSample {
    double distanceM;
    // Points in the calibrated vehicle frame, ordered vehicle right, then left.
    std::array<cv::Point2f, 2> rails;
};

std::vector<GuideSample> parkingTrack(const Vehicle &vehicle, Guides mode, Side end,
                                      const ParkingGuideConfig &config, const VehicleGeometry &geometry = {});
} // namespace avm
