#include <opencv2/imgcodecs.hpp>

#include "Archive.h"

namespace avm {
namespace wire {
using detail::Archive;
using detail::checkJpeg;
using detail::decodeJpeg;
using detail::require;

namespace {
void colorLayer(Archive& a, cv::Mat& image, cv::Size size, bool compressed, const EncodeColor& encoder)
{
    if (!compressed) {
        a.image(image, size, CV_8UC3);
    } else if (a.reading()) {
        const auto encoded = a.jpegView();
        checkJpeg(encoded, size);
        image = decodeJpeg(encoded, size);
    } else {
        Bytes encoded;
        require(image.size() == size && image.type() == CV_8UC3, "Wrong layer shape");
        encoder(image, encoded);
        a.compressed(encoded);
    }
}

// Underbody coverage is binary. Packing rows avoids JPEG artifacts at the
// boundary of unknown terrain and bounds mask bandwidth at one bit per pixel.
void coverageLayer(Archive& a, cv::Mat& mask, cv::Size size)
{
    cv::Mat bits(size.height, (size.width + 7) / 8, CV_8U);
    if (a.reading()) {
        a.image(bits, bits.size(), CV_8U);
        mask.create(size, CV_8U);
        for (int y = 0; y < size.height; ++y) {
            const auto* src = bits.ptr<uchar>(y);
            auto* dst = mask.ptr<uchar>(y);
            for (int x = 0; x < size.width; ++x)
                dst[x] = (src[x / 8] >> (x % 8)) & 1 ? 255 : 0;
        }
    } else {
        require(mask.size() == size && mask.type() == CV_8U, "Wrong coverage size");
        for (int y = 0; y < size.height; ++y) {
            const auto* src = mask.ptr<uchar>(y);
            auto* dst = bits.ptr<uchar>(y);
            for (int i = 0; i < bits.cols; ++i) {
                unsigned byte = 0;
                for (int k = 0; k < 8 && 8 * i + k < size.width; ++k)
                    byte |= (src[8 * i + k] != 0) << k;
                dst[i] = byte;
            }
        }
        a.image(bits, bits.size(), CV_8U);
    }
}

void resultFields(Archive& a, RenderFrame& f, const EncodeColor& encoder = {})
{
    a(f.frameId, f.exposureSeconds, f.wheelAngleRad);
    a(f.pose.valid, f.pose.xM, f.pose.yM, f.pose.yawRad);
    auto& v = f.vehicle;
    a(v.valid, v.gear, v.speed, v.steering, v.turn, v.button, v.blind[0], v.blind[1]);
    require(!v.valid || validVehicleSignals(v), "Invalid returned vehicle");
    a.count(v.sonar, 128);
    for (auto& range : v.sonar)
        a(range);
    for (auto& gain : f.gains)
        a(gain[0], gain[1], gain[2]);
    auto& alerts = f.alerts;
    a(alerts.lane, alerts.blindLeft, alerts.blindRight, alerts.proximity);
    a.count(alerts.moving, 4096);
    for (auto& r : alerts.moving) {
        a(r.x, r.y, r.width, r.height);
        require(
            r.x >= 0 && r.y >= 0 && r.width > 0 && r.height > 0 && r.width <= f.grid.width - r.x
                && r.height <= f.grid.height - r.y,
            "Invalid motion region"
        );
    }
    auto& p = f.parking;
    a.choice(p.automatic.view.mode, Mode::Standby);
    a(p.automatic.view.side, p.triggerChanged, p.buttonPressed, p.nearestM);
    require(p.automatic.view.side >= Front && p.automatic.view.side <= Left, "Invalid view side");
    a.choice(p.automatic.trigger, ParkingTrigger::Obstacle);
    a.choice(p.nearestSide, Left);
    a.count(p.sonar, 128);
    for (auto& m : p.sonar) {
        a(m.from.x, m.from.y, m.to.x, m.to.y, m.distanceM);
        a.choice(m.side, Left);
        a.choice(m.zone, SonarZone::Close);
        std::uint32_t index = m.sensorIndex;
        a(index);
        require(index < 128, "Invalid sensor index");
        m.sensorIndex = index;
    }
    a.choice(f.trackEnd, Left);
    for (auto* track : {&f.dynamicTrack, &f.staticTrack}) {
        a.count(*track, 401);
        for (auto& s : *track)
            a(s.distanceM, s.rails[0].x, s.rails[0].y, s.rails[1].x, s.rails[1].y);
    }
    // Bit 0 retains the v1 raw layout. Bit 1 is opt-in JPEG for color only.
    std::uint8_t flags = (!f.bird.empty() ? 1 : 0) | (encoder ? 2 : 0);
    a(flags);
    require(flags <= 3, "Invalid layer flags");
    if (flags & 1)
        colorLayer(a, f.bird, {f.grid.width, f.grid.height}, flags & 2, encoder);
    require(f.underbody.empty() || f.underbodyArea.width > 0, "Missing underbody area");
    int scale = f.underbody.empty() ? 0 : f.underbody.cols / f.underbodyArea.width;
    a(scale);
    if (!scale) {
        f.underbodyArea = {};
        return;
    }
    require(scale == 1 || scale == 2, "Invalid underbody scale");
    colorLayer(a, f.underbody, f.underbodyArea.size() * scale, flags & 2, encoder);
    if (flags & 2)
        coverageLayer(a, f.underbodyKnown, f.underbody.size());
    else
        a.image(f.underbodyKnown, f.underbody.size(), CV_8U);
}

// Sparse, ordered cell indices keep the common no-conflict response small.
// Dimensions come from the negotiated grid. The extension belongs to this result,
// with the same frame ID, exposure, session and calibrated projection.
static void sceneFields(Archive& a, RenderFrame& frame)
{
    std::uint8_t version = 1;
    auto& scene = frame.scene;
    auto& history = frame.history;
    a(version);
    require(version == 1, "Unsupported AVM scene version");
    a.choice(history.phase, HistoryPhase::Recovering);
    a(history.idleSeconds);
    a.choice(scene.mode, SceneMode::Active);
    a(scene.invalid);
    require(history.idleSeconds >= 0 && scene.invalid <= 15, "Invalid AVM scene metadata");
    if (scene.mode == SceneMode::Off)
        return;
    const auto size = sceneSize(frame.grid);
    if (a.reading())
        scene.cells = cv::Mat::zeros(size, CV_8UC4);
    require(scene.cells.size() == size && scene.cells.type() == CV_8UC4, "Invalid AVM scene grid");
    // Store each nonempty cell with a uint16 index. A sentinel terminates
    // the bounded stream without a second pass over the grid.
    constexpr std::uint16_t end = 65535;
    int last = -1;
    for (int i = 0; i <= size.area(); ++i) {
        std::uint16_t index = i == size.area() ? end : std::uint16_t(i);
        cv::Vec4b value{};
        if (!a.reading() && index != end) {
            value = scene.cells.at<cv::Vec4b>(i / size.width, i % size.width);
            if (value == cv::Vec4b())
                continue;
        }
        a(index);
        if (index == end)
            return;
        require(index > last && index < size.area(), "Invalid AVM scene index");
        last = index;
        a(value[0], value[1], value[2], value[3]);
        require(value[2] <= 50 && !((value[0] | (value[0] >> 4)) & scene.invalid), "Invalid AVM scene cell");
        if (a.reading())
            scene.cells.at<cv::Vec4b>(index / size.width, index % size.width) = value;
    }
    throw std::runtime_error("Unterminated AVM scene");
}
} // namespace

Bytes encodeResult(RenderFrame result, const EncodeColor& encoder)
{
    Archive a;
    validateGrid(result.grid);
    a.output.reserve(result.bird.total() * 3 + result.underbody.total() * 4 + 16384);
    resultFields(a, result, encoder);
    if (result.hasScene)
        sceneFields(a, result);
    return std::move(a.output);
}

RenderFrame
decodeResult(const Bytes& bytes, const VehicleGeometry& geometry, const ImageSet& expected, RenderLayers layers)
{
    Archive a(bytes);
    RenderFrame result;
    validateGrid(geometry.grid);
    result.grid = geometry.grid;
    result.underbodyArea = underbodyArea(geometry);
    resultFields(a, result);
    if (layers.scene) {
        result.hasScene = true;
        sceneFields(a, result);
    }
    a.finish();
    require(
        layers.wheels == !result.bird.empty() && layers.underbody == !result.underbody.empty(),
        "AVM response layers do not match request"
    );
    require(
        result.frameId == expected.frameId && result.exposureSeconds == expected.exposureSeconds,
        "Mismatched AVM frame ID or exposure"
    );
    return result;
}
} // namespace wire
} // namespace avm
