#pragma once

#include "ParkingMode.h"
#include "ParkingTrajectory.h"

namespace avm {
struct FrameState {
    BirdGrid grid;
    std::uint64_t frameId = 0;
    double exposureSeconds = 0;
    Vehicle vehicle;
    VehiclePose pose;
    HistoryState history;
    GroundScene scene;
    std::array<cv::Vec3f, 4> gains{};
    double wheelAngleRad = 0;
    Alerts alerts;
    ParkingUpdate parking;
    Side trackEnd = Front;
    std::vector<GuideSample> dynamicTrack, staticTrack;
    const std::vector<GuideSample> &track(Guides mode) const {
        static const std::vector<GuideSample> empty;
        return mode == Guides::Off ? empty : mode == Guides::Static ? staticTrack : dynamicTrack;
    }
};

// Only request extra pixels for the views currently displayed. History and
// alerts continue to advance even if no image is returned.
struct RenderLayers {
    bool wheels, underbody, scene;
    RenderLayers(bool wheels = true, bool underbody = true, bool scene = false)
        : wheels(wheels), underbody(underbody), scene(scene) {}
};

// The renderer retains native video. Optional products are the wheel grid,
// the underbody patch and the current scene decisions.
struct RenderFrame : FrameState {
    cv::Mat bird, underbody, underbodyKnown;
    cv::Rect underbodyArea;
    bool hasScene = false; // Includes authoritative history timing, also in Off mode.
};

constexpr float UnderbodyFeatherM = .25f;
inline cv::Rect underbodyArea(const VehicleGeometry &vehicle) {
    const auto body = carFootprint(vehicle);
    const int margin = cvCeil(UnderbodyFeatherM * vehicle.grid.pixelsPerMetre) + 2;
    return cv::Rect(body.x - margin, body.y - margin, body.width + 2 * margin, body.height + 2 * margin) &
           cv::Rect(0, 0, vehicle.grid.width, vehicle.grid.height);
}
} // namespace avm
