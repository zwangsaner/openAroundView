#pragma once

#include "avm/geometry/VehicleGeometry.h"
#include <opencv2/core.hpp>

#include <array>
#include <memory>
#include <cstdint>
#include <string>
#include <vector>

namespace avm {

enum Side { Front, Right, Rear, Left };
using Frames = std::array<cv::Mat, 4>;
constexpr float Pi = 3.14159265358979323846f;
constexpr float PixelsPerMetre = BirdGrid{}.pixelsPerMetre;
constexpr int BirdWidth = BirdGrid{}.width, BirdHeight = BirdGrid{}.height;
constexpr int PanelWidth = 640, PanelHeight = 480;
const char *sideName(int side);
cv::Point2f birdPixel(double x, double y, const BirdGrid &grid = {});
cv::Point2f groundPoint(double col, double row, const BirdGrid &grid = {});
bool insideCar(double x, double y, const VehicleGeometry &vehicle = {});
cv::Rect carFootprint(const VehicleGeometry &vehicle = {});
// Optional CV_8U mask within carFootprint, sampled at the requested density.
// An empty mask selects the complete rectangle.
cv::Mat outlineMask(const VehicleGeometry &vehicle, int scale = 1);
void validateGrid(const BirdGrid &grid);
void validateVehicleGeometry(const VehicleGeometry &vehicle);

// NV12, 8-bit BT.601 limited range. Each Mat retains its own row stride.
// External camera buffers must stay alive until their last consumer returns.
struct Nv12Image {
    cv::Mat y;  // H x W, CV_8UC1
    cv::Mat uv; // H/2 x W/2, CV_8UC2, U then V
    std::shared_ptr<void> owner; // Optional lease on an external camera buffer.
    static Nv12Image fromPacked(const cv::Mat &rows);
    void validate() const;
};
using Nv12Frames = std::array<Nv12Image, 4>;

// Exposure and telemetry timestamps use the same session clock, in seconds.
struct ImageSet {
    // Populate exactly one representation, in Front / Right / Rear / Left order.
    Frames bgr;
    Nv12Frames nv12;
    bool isNv12() const;
    ImageSet asBgr() const;
    double exposureSeconds;
    std::uint64_t frameId;

    ImageSet() : exposureSeconds(0), frameId(0) {}
    ImageSet(const Frames &frames, double seconds, std::uint64_t id = 0)
        : bgr(frames), exposureSeconds(seconds), frameId(id) {}
};

enum class Gear : char { Unknown = '?', Park = 'P', Reverse = 'R', Neutral = 'N', Drive = 'D' };
enum class Indicator { Off, Left, Right, Hazard };

template <typename T> struct SignalSample {
    T value{};
    double seconds = 0;
    bool valid = false;

    SignalSample() = default;
    SignalSample(T value, double seconds) : value(value), seconds(seconds), valid(true) {}
    bool fresh(double time, double maxAge) const {
        return valid && seconds <= time + 1e-7 && time - seconds <= maxAge;
    }
};

// Normalized, time-aligned values used by the algorithms and by display/recording clients.
struct Vehicle {
    bool valid = false;
    char gear = '?';
    float speed = 0, steering = 0;
    int turn = 0;
    bool button = false;
    std::vector<float> sonar;
    std::array<float, 2> blind{{-1, -1}};
};
bool validVehicleSignals(const Vehicle &vehicle);

struct VehicleSignals {
    SignalSample<Gear> gear;
    SignalSample<float> speedKmh, frontWheelDeg; // Positive angle turns left.
    SignalSample<Indicator> indicator;
    SignalSample<bool> avmButton;
    std::vector<SignalSample<float>> sonarM; // Indexed in configured mounting order.
    std::array<SignalSample<float>, 2> blindM; // Left, right.

    static VehicleSignals synchronized(const Vehicle &vehicle, double seconds);
    Vehicle at(double exposureSeconds, double maxAgeSeconds) const;
};

// Dead reckoning relative to the last continuous sequence, X forward, Y left.
struct VehiclePose {
    bool valid = false;
    double xM = 0, yM = 0, yawRad = 0;
};

// One cell represents a 4x4 block of the standard bird grid. Channels are
// rejected cameras (low nibble) and donors (high), seam confidence, measured
// elevation in cm and motion evidence. Zero elevation means unknown.
constexpr int SceneScale = 4;
inline cv::Size sceneSize(const BirdGrid &grid = {}) {
    return {grid.width / SceneScale, grid.height / SceneScale};
}
enum class SceneMode { Off, Observe, Active };
struct GroundScene {
    SceneMode mode = SceneMode::Off;
    unsigned invalid = 0;
    cv::Mat cells; // CV_8UC4, owned by this exposure, immutable after publication.
};

enum class HistoryPhase { Unknown, Tracking, Holding, Fading, Expired, Recovering };
struct HistoryState {
    HistoryPhase phase = HistoryPhase::Unknown;
    double idleSeconds = 0;
};

struct Motion {
    double x = 0, y = 0, yaw = 0, distance = 0;
};
Motion step(const Vehicle &vehicle, double dt, const VehicleGeometry &geometry = {});
cv::Mat previousToCurrent(const Motion &motion, const BirdGrid &grid = {});
// Convert an affine bird-grid transform to the centres of 4x4 scene cells.
cv::Mat sceneTransform(const cv::Mat &birdTransform);

enum class Mode { Auto, Bird, Orbit, Single, Split, SplitOrbit, Wide, Terrain, Standby };
struct View {
    View(Mode m = Mode::Auto, int s = Front) : mode(m), side(s) {}
    Mode mode;
    int side;
};
enum class Guides { Off, Static, Dynamic };
View chooseView(View manual, const Vehicle &vehicle);
struct Alerts {
    std::vector<cv::Rect> moving;
    int lane = 0;
    bool blindLeft = false, blindRight = false;
    bool proximity = false;
    bool audible() const { return proximity || !moving.empty() || lane || blindLeft || blindRight; }
};
} // namespace avm
