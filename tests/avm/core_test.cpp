#include "avm/ParkingTrajectory.h"
#include "avm/Processor.h"
#include "avm/SurroundProjector.h"
#include "scene/GroundEvidence.h"
#include "history/HistoryClock.h"
#include "tracking/Odometry.h"
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using namespace avm;

void check(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}

Rig testRig() {
    Rig rig;
    const std::array<float, 4> headings{{0, -Pi / 2, Pi, Pi / 2}};
    const std::array<cv::Vec3f, 4> origins{{{1.7f, 0, .8f}, {0, -.7f, .8f},
                                           {-1.7f, 0, .8f}, {0, .7f, .8f}}};
    for (size_t i = 0; i < rig.size(); ++i) {
        auto &lens = rig[i];
        lens.size = {160, 120};
        lens.origin = origins[i];
        lens.heading = headings[i];
        lens.opticalToWorld = viewAxes(lens.heading, -38 * Pi / 180);
        auto &camera = lens.equidistant;
        camera.image_width = 160;
        camera.image_height = 120;
        camera.fx = camera.fy = 48;
        camera.cx = 79.5f;
        camera.cy = 59.5f;
    }
    return rig;
}

void frontProjection() {
    auto rig = testRig();
    auto &lens = rig[Front];
    lens.size = {1920, 1080};
    lens.opticalToWorld = viewAxes(0, -40 * Pi / 180);
    auto &c = lens.equidistant;
    c.image_width = 1920;
    c.image_height = 1080;
    c.fx = c.fy = 1920 / Pi;
    c.cx = 959.5f;
    c.cy = 539.5f;
    CameraViews views(rig);
    const cv::Size panel(960, 600);
    const auto uv = views.textureMap(Front, false, panel);
    for (int y = 0; y < panel.height; ++y) {
        const auto *row = uv.ptr<cv::Vec3f>(y);
        for (int x = 0; x < panel.width; ++x)
            check(row[x][0] > 0 && row[x][0] < 1 && row[x][1] > 0 && row[x][1] < 1 && row[x][2] == Front,
                  "cropped fisheye must fill the front view");
    }
    // Guide vertices use the forward projection; the GPU and CPU lookup
    // maps must take the same screen locations back to their sensor pixels.
    for (float lateral : {-1.2f, 0.f, 1.2f}) {
        for (float forward : {1.f, 2.f, 3.5f}) {
            const cv::Vec3f ray(forward, lateral, -lens.origin[2]);
            const auto p = sidePixel(rig, Front, cv::Point3f(lens.origin + ray), panel);
            const int x = cvFloor(p.x), y = cvFloor(p.y);
            check(x >= 0 && x + 1 < panel.width && y >= 0 && y + 1 < panel.height, "front guide visible");
            const float u = p.x - x, v = p.y - y;
            const auto pixel = (1-u)*(1-v)*uv.at<cv::Vec3f>(y,x) + u*(1-v)*uv.at<cv::Vec3f>(y,x+1) +
                               (1-u)*v*uv.at<cv::Vec3f>(y+1,x) + u*v*uv.at<cv::Vec3f>(y+1,x+1);
            cv::Point2f expected;
            check(lens.pixel(ray, expected) && std::abs(pixel[0]*1920 - .5f - expected.x) < .05f &&
                  std::abs(pixel[1]*1080 - .5f - expected.y) < .05f, "front overlay and video projection disagree");
        }
    }
}

// Emulate an unsupported projection and a device failing after a partial write.
class FailingRemap final : public RemapBackend {
  public:
    struct Plan final : RemapPlan {
        int &calls;
        explicit Plan(int &calls) : calls(calls) {}
        bool apply(const cv::Mat &, cv::Mat target) override {
            ++calls;
            target.setTo(cv::Scalar(0, 255, 0));
            return false;
        }
    };
    int prepared = 0, calls = 0;
    std::unique_ptr<RemapPlan> prepare(cv::Size source, const cv::Mat &xy, const cv::Mat &fractions) override {
        check(!source.empty() && xy.size() == fractions.size() && xy.type() == CV_16SC2 &&
              fractions.type() == CV_16UC1, "backend receives packed coordinates and fractions");
        if (++prepared == 1)
            return {};
        return std::unique_ptr<RemapPlan>(new Plan(calls));
    }
};

void projectionFallback() {
    CoreConfig config;
    config.cameras = testRig();
    config.terrainDetail = TerrainDetail::NearVehicle;
    auto failing = std::make_shared<FailingRemap>();
    Processor cpu(config), accelerated(config, failing);
    Frames images;
    for (auto &image : images) {
        image = cv::Mat(120, 168, CV_8UC3).colRange(1, 161);
        cv::randu(image, 0, 255);
    }
    Vehicle car;
    car.gear = 'D';
    car.valid = true;
    int prepared = 0;
    for (int i = 0; i < 2; ++i) {
        const ImageSet frame{images, i * .1};
        const auto signals = VehicleSignals::synchronized(car, frame.exposureSeconds);
        const auto a = cpu.process(frame, signals);
        const auto b = accelerated.process(frame, signals);
        check(!cv::norm(a.bird, b.bird, cv::NORM_INF) && !cv::norm(a.terrain, b.terrain, cv::NORM_INF),
              "CPU replaces partial hardware results in the same frame");
        auto &p = cpu.panorama();
        auto &q = accelerated.panorama();
        for (bool wide : {false, true})
            check(!cv::norm(p.single(Front, wide), q.single(Front, wide), cv::NORM_INF),
                  "corrected panel fallback including strided destinations");
        check(!cv::norm(p.atlas(), q.atlas(), cv::NORM_INF), "atlas fallback");
        if (i == 0)
            prepared = failing->prepared;
        check(prepared == 16 && failing->prepared == prepared && failing->calls == prepared - 1,
              "one preparation per map, failed plans are retired");
    }
    accelerated.panorama().single(Front, false, nullptr, {321, 201});
    check(failing->prepared == prepared + 1, "a new output size prepares a new map");
    std::unique_ptr<Panorama> staged(new Panorama(config.cameras));
    check(failing->prepared == prepared + 1, "CPU staging must not use device plans");
    staged->attachBackend(failing);
    check(failing->prepared == prepared + 5, "prepare four device plans on attachment");
    accelerated.exchangeProjection(staged);
    const ImageSet frame{images, .2};
    const auto signals = VehicleSignals::synchronized(car, .2);
    const auto a = cpu.process(frame, signals), b = accelerated.process(frame, signals);
    check(!cv::norm(a.bird, b.bird, cv::NORM_INF) && failing->prepared == prepared + 9,
          "fallback and rebuilt terrain maps after device attachment");
}

void historyClockAndOdometry() {
    HistoryClock clock;
    VehicleGeometry geometry;
    cv::Mat covered(1, 1, CV_8U, cv::Scalar(255));
    for (int i = 1; i <= 60; ++i) {
        clock.advance(.5, 0, covered, 12, geometry);
        const auto expected = i < 40 ? HistoryPhase::Holding : i < 60 ? HistoryPhase::Fading : HistoryPhase::Expired;
        check(clock.state().phase == expected && clock.age() == 0, "stationary display time and motion age");
    }
    const double cutoff = clock.displaySince();
    clock.advance(.1, -.01, cv::Mat::zeros(1, 1, CV_8U), 12, geometry);
    check(clock.state().phase == HistoryPhase::Recovering && clock.age() == .1 && cutoff > 0,
          "reverse without coverage must age the atlas and retire pre-stop history");
    clock.advance(.1, .01, covered, 12, geometry);
    check(clock.state().phase == HistoryPhase::Tracking && clock.displaySince() == cutoff &&
          clock.age() > .1 && clock.age() < .2, "creep ages history by distance");

    Odometry odometry;
    Vehicle vehicle;
    vehicle.valid = true;
    vehicle.gear = 'D';
    vehicle.speed = .1f;
    odometry.commit(odometry.predict(vehicle, 0, false, geometry), geometry);
    const auto first = odometry.predict(vehicle, .15, true, geometry);
    check(first.stopped && odometry.predict(vehicle, .15, true, geometry).stopped,
          "predictions cannot advance creep twice");
    odometry.commit(first, geometry);
    const auto next = odometry.predict(vehicle, .3, true, geometry);
    check(!next.stopped && next.motion.distance > 0 && odometry.wheelAngle() == 0,
          "creep starts only after sustained speed");
    odometry.commit(next, geometry);
    check(odometry.pose().xM > 0 && odometry.wheelAngle() > 0, "motion commits exactly once");
}

void displayHistory() {
    CoreConfig config;
    config.cameras = testRig();
    config.terrainDetail = TerrainDetail::NearVehicle;
    Processor reference(config), streaming(config), early(config);
    Frames pixels;
    for (auto &image : pixels)
        image.create(120, 160, CV_8UC3);
    Vehicle car;
    car.gear = 'D';
    car.speed = 8;
    car.steering = 9;
    for (int i = 0; i < 12; ++i) {
        for (auto &image : pixels)
            cv::randu(image, 0, 255);
        car.valid = i != 6;
        car.speed = (i == 1 || i == 3 || i == 6 || i == 10) ? 28 : i == 4 ? 50 : 8;
        const double t = i * .15 + (i >= 9 ? 1 : 0);
        ImageSet images(pixels, t, i);
        const auto signals = VehicleSignals::synchronized(car, t);
        const auto expected = reference.processForDisplay(images, signals);
        const RenderLayers layers(i % 2 == 0, i % 3 == 2);
        int calls = 0;
        streaming.publishForDisplay(images, signals, layers, [&](RenderFrame actual) {
            ++calls;
            check(actual.pose.valid == expected.pose.valid && actual.pose.xM == expected.pose.xM &&
                  actual.pose.yM == expected.pose.yM && actual.pose.yawRad == expected.pose.yawRad &&
                  actual.wheelAngleRad == expected.wheelAngleRad && actual.alerts.moving == expected.alerts.moving &&
                  actual.frameId == expected.frameId, "early result must include current pose and alarms");
            check(actual.bird.empty() != layers.wheels && actual.underbody.empty() != layers.underbody,
                  "only requested pixels");
            if (layers.underbody)
                check(!cv::norm(actual.underbody, expected.underbody, cv::NORM_INF), "requested terrain is current");
        });
        cv::Mat color, known;
        streaming.terrainPatch(expected.underbodyArea, color, known);
        check(calls == 1 && !cv::norm(color, expected.underbody, cv::NORM_INF) &&
              !cv::norm(known, expected.underbodyKnown, cv::NORM_INF), "history must be committed before return");
        cv::Mat prior, priorKnown, repeated, repeatedKnown, before, beforeKnown;
        early.terrainPatch(expected.underbodyArea, before, beforeKnown);
        early.priorTerrain(t, signals, prior, priorKnown);
        early.priorTerrain(t, signals, repeated, repeatedKnown);
        early.terrainPatch(expected.underbodyArea, color, known);
        check(!cv::norm(prior, repeated, cv::NORM_INF) && !cv::norm(priorKnown, repeatedKnown, cv::NORM_INF) &&
              !cv::norm(before, color, cv::NORM_INF) && !cv::norm(beforeKnown, known, cv::NORM_INF),
              "repeated previews must leave the committed patch and its validity unchanged");
        early.publishForDisplay(images, signals, {false, true}, [&](RenderFrame actual) {
            check(!cv::norm(prior, actual.underbody, cv::NORM_INF) &&
                  !cv::norm(priorKnown, actual.underbodyKnown, cv::NORM_INF), "early and synchronous projection agree");
            check(actual.frameId == expected.frameId && actual.pose.valid == expected.pose.valid &&
                  actual.pose.xM == expected.pose.xM && actual.pose.yawRad == expected.pose.yawRad &&
                  actual.alerts.moving == expected.alerts.moving && actual.alerts.lane == expected.alerts.lane &&
                  actual.gains == expected.gains, "prior terrain cannot delay signals or alarms");
            if (i == 0 || i == 6 || i == 7 || i == 9)
                check(cv::countNonZero(actual.underbodyKnown) == 0, "no history across a pose discontinuity");
        }, true);
        check(!cv::norm(reference.panorama().bird(), early.panorama().bird(), cv::NORM_INF) &&
              !cv::norm(reference.panorama().bird(), streaming.panorama().bird(), cv::NORM_INF),
              "deferred bird view must be current before the next exposure");
        early.terrainPatch(expected.underbodyArea, color, known);
        check(!cv::norm(color, expected.underbody, cv::NORM_INF) &&
              !cv::norm(known, expected.underbodyKnown, cv::NORM_INF), "prior terrain must commit exactly once");
    }
}

void adaptiveGround() {
    const VehicleGeometry vehicle;
    auto rig = testRig();
    rig[Front].origin[0] = float(vehicle.halfLength() + .08);
    cv::Mat edge(1, 2, CV_32FC3);
    edge.at<cv::Vec3f>(0, 0) = {float(vehicle.halfLength() + .03), 0, 0};
    edge.at<cv::Vec3f>(0, 1) = {float(vehicle.halfLength() - .03), 0, 0};
    BlendMap before, after;
    before.build(rig, edge, &vehicle);
    after.build(rig, edge, &vehicle, {}, BlendMode::AdaptiveGround);
    check(!before.coverage().at<uchar>(0, 0) && after.coverage().at<uchar>(0, 0),
          "a downward-tilted camera covers pavement behind its mounting point");
    check(!after.coverage().at<uchar>(0, 1), "the ground recovery cannot see through the body mask");

    rig = testRig();
    cv::Mat seam(64, 64, CV_32FC3);
    for (int row = 0; row < seam.rows; ++row)
        for (int col = 0; col < seam.cols; ++col)
            seam.at<cv::Vec3f>(row, col) = {3.2f + .001f * col, -2.5f + .001f * row, 0};
    before.build(rig, seam, &vehicle);
    after.build(rig, seam, &vehicle, {}, BlendMode::AdaptiveGround);
    Frames frames;
    for (auto &frame : frames)
        frame = cv::Mat(rig[Front].size, CV_8UC3, cv::Scalar::all(156));
    const std::array<cv::Vec3f, 4> gains{{{1, 1, 1}, {1, 1, 1}, {1, 1, 1}, {1, 1, 1}}};
    cv::Mat reference, stitched, weightsBefore, weightsAfter;
    before.sample(frames, gains, reference, &weightsBefore);
    after.sample(frames, gains, stitched, &weightsAfter);
    check(cv::norm(weightsBefore, weightsAfter, cv::NORM_INF) < 1e-5 &&
              cv::norm(reference, stitched, cv::NORM_INF) == 0,
          "matching views retain their feathered weights");
    frames[Right].setTo(cv::Scalar::all(36));
    before.sample(frames, gains, reference, &weightsBefore);
    after.sample(frames, gains, stitched, &weightsAfter);
    const auto centre = cv::Point(32, 32);
    const auto baseline = weightsBefore.at<cv::Vec4f>(centre);
    const auto adaptive = weightsAfter.at<cv::Vec4f>(centre);
    check(std::min(baseline[Front], baseline[Right]) > .15f &&
              std::max(adaptive[Front], adaptive[Right]) > .95f,
          "disagreeing views keep one dominant camera throughout the seam patch");
    cv::Mat fast;
    after.sample(frames, gains, fast);
    check(!cv::norm(fast, stitched, cv::NORM_INF), "pair spans must apply the current seam decision");
    check(cv::norm(before.coverage(), after.coverage(), cv::NORM_INF) == 0,
          "suppressing seam ghosts preserves ground coverage");

    cv::Mat valid;
    frames[Rear].setTo(cv::Scalar::all(0));
    after.sample(frames, gains, stitched, &weightsAfter, &valid);
    check(cv::norm(adaptive - weightsAfter.at<cv::Vec4f>(centre)) < 1e-5,
          "an unrelated camera failure must preserve the healthy seam");
    frames[Right].setTo(cv::Scalar::all(0));
    after.sample(frames, gains, stitched, &weightsAfter, &valid);
    check(valid.at<uchar>(centre) && weightsAfter.at<cv::Vec4f>(centre)[Right] == 0 &&
              stitched.at<cv::Vec3b>(centre)[1] == 156, "healthy camera takes over a failed overlap");
    frames[Front].setTo(cv::Scalar::all(255));
    after.sample(frames, gains, stitched, &weightsAfter, &valid);
    check(!cv::countNonZero(valid) && after.coverage().at<uchar>(centre),
          "clipped cameras must not invalidate calibrated coverage");
    frames[Right].setTo(cv::Scalar::all(12));
    after.sample(frames, gains, stitched, nullptr, &valid);
    check(valid.at<uchar>(centre) && stitched.at<cv::Vec3b>(centre)[1] == 12,
          "a recovered dark camera can supply the next exposure");
}

void heightEvidence() {
    const auto transfers = evidence::planes({0, 0, 1}, {0, -40.f / PixelsPerMetre, 1});
    const cv::Size size(128, 128);
    cv::Mat first(size, CV_8UC3), second(size, CV_8UC3, cv::Scalar::all(0));
    cv::RNG rng(185);
    rng.fill(first, cv::RNG::UNIFORM, 0, 255);
    // At h=20 cm, disparity is 40 * h / (1-h) = 10 bird pixels.
    first.colRange(10, size.width).copyTo(second.colRange(0, size.width - 10));
    cv::Mat weights(size, CV_32FC4, cv::Scalar(.5, .5, 0, 0));
    const cv::Rect region(12, 8, 12, 12);
    const auto measure = [&](const cv::Mat &a, const cv::Mat &b) {
        cv::Mat cells(size / SceneScale, CV_8UC4, cv::Scalar(0x12, 30, 0, 0));
        evidence::measureHeight(transfers, a, b, {}, {}, weights, Front, Right, region, cells);
        cv::Mat height;
        cv::extractChannel(cells(region), height, 2);
        return cv::countNonZero(height == 20);
    };
    check(measure(first, second) > 135, "known elevation must be recovered across the overlap");
    check(!measure(first, first), "matching pavement must not be lifted");
    second.setTo(cv::Scalar::all(120));
    check(!measure(second, second), "textureless surfaces are unknown");
    weights.setTo(cv::Scalar(1, 0, 0, 0));
    check(!measure(first, second), "unobserved height needs two independent views");
}

void groundScene() {
    CoreConfig config;
    config.cameras = testRig();
    config.terrainDetail = TerrainDetail::NearVehicle;
    Processor active(config);
    config.sceneMode = SceneMode::Observe;
    Processor observe(config);
    config.sceneMode = SceneMode::Off;
    Processor off(config);
    Frames frames;
    for (auto &image : frames)
        image = cv::Mat(config.cameras[0].size, CV_8UC3, cv::Scalar::all(145));
    Vehicle car;
    car.gear = 'D';
    car.valid = true;
    const auto process = [&](Processor &p, int id) {
        const double t = id * .1;
        return p.process({frames, t, unsigned(id)}, VehicleSignals::synchronized(car, t));
    };
    const auto first = process(active, 0);
    Motion shift;
    shift.x = double(SceneScale) / PixelsPerMetre;
    const auto cell = sceneTransform(previousToCurrent(shift));
    check(std::abs(cell.at<double>(1, 2) - 1) < 1.e-6 && !cell.at<double>(0, 2),
          "a four-pixel forward motion shifts the previous ground by one cell");
    const cv::Mat calibrated = first.coverage.clone();
    process(off, 0);
    process(observe, 0);
    frames[Right].setTo(cv::Scalar::all(38));
    const auto changed = process(active, 1);
    const auto baseline = process(off, 1);
    const auto recorded = process(observe, 1);
    check(cv::norm(recorded.bird, baseline.bird, cv::NORM_INF) == 0 &&
          cv::norm(recorded.terrainKnown, baseline.terrainKnown, cv::NORM_INF) == 0 &&
          baseline.scene.cells.empty() && recorded.scene.cells.size() == sceneSize(),
          "observe records decisions without changing rendering or history");
    cv::Mat seam;
    cv::extractChannel(changed.scene.cells, seam, 0);
    check(cv::countNonZero(seam) && !cv::countNonZero(first.scene.cells.reshape(1)),
          "seam evidence belongs to its exposure");
    const auto retained = changed.scene.cells.clone();
    frames[Right].setTo(cv::Scalar::all(0));
    const auto failed = process(active, 2);
    check(failed.scene.invalid == (1u << Right) && cv::countNonZero(failed.coverage) < cv::countNonZero(calibrated) &&
          !cv::norm(active.panorama().coverage(), calibrated, cv::NORM_INF),
          "black frames reduce live coverage and preserve the calibrated mask");
    cv::extractChannel(failed.scene.cells, seam, 0);
    check(!cv::countNonZero(seam & 0x22) && !cv::norm(retained, changed.scene.cells, cv::NORM_INF),
          "retired camera cannot be a donor and cannot mutate published decisions");
    frames[Right].setTo(cv::Scalar::all(145));
    const auto recovered = process(active, 3);
    check(!recovered.scene.invalid && !cv::norm(calibrated, recovered.coverage, cv::NORM_INF) &&
          recovered.alerts.moving.empty(), "camera recovery cannot create false motion");
    active.reset();
    const auto fresh = process(active, 0);
    check(!cv::countNonZero(fresh.scene.cells.reshape(1)) && fresh.history.phase == HistoryPhase::Unknown,
          "reset forgets old evidence");
    frames[Front](cv::Rect(62, 52, 28, 22)).setTo(cv::Scalar::all(230));
    const auto moving = process(active, 1);
    cv::Mat motion;
    cv::extractChannel(moving.scene.cells, motion, 3);
    check(!moving.alerts.moving.empty() && cv::countNonZero(motion), "local motion is recorded at cell scale");
    check(process(active, 10).history.phase == HistoryPhase::Unknown, "a time gap cancels history");

    // The metadata-only callback can fail after the caller accepted the
    // frame. The next exposure must still see a single, complete commit.
    Processor uninterrupted(config), interrupted(config);
    process(uninterrupted, 0);
    process(interrupted, 0);
    car.speed = 24;
    const auto signals = VehicleSignals::synchronized(car, .1);
    const auto normal = uninterrupted.processForDisplay({frames, .1, 1}, signals, {false, false});
    int callbacks = 0;
    try {
        interrupted.publishForDisplay({frames, .1, 1}, signals, {false, false}, [&](RenderFrame) {
            ++callbacks;
            throw std::runtime_error("consumer detached");
        });
    } catch (const std::runtime_error &e) {
        check(std::string(e.what()) == "consumer detached", "original publication exception");
    }
    const auto a = process(uninterrupted, 2), b = process(interrupted, 2);
    check(callbacks == 1 && normal.frameId == 1 && a.pose.xM == b.pose.xM &&
          !cv::norm(a.terrainKnown, b.terrainKnown, cv::NORM_INF) && !cv::norm(a.terrain, b.terrain, cv::NORM_INF),
          "a publication failure must not skip or duplicate observation");
}

void pairSpans() {
    auto rig = testRig();
    const VehicleGeometry vehicle;
    cv::Mat grid(128, 96, CV_32FC3);
    for (int y = 0; y < grid.rows; ++y)
        for (int x = 0; x < grid.cols; ++x) {
            const auto p = groundPoint(4 * x + 1.5, 4 * y + 1.5);
            grid.at<cv::Vec3f>(y, x) = {p.x, p.y, 0.f};
        }
    // Adjacent pairs change just one camera at a time, without a single-camera gap.
    grid.at<cv::Vec3f>(0, 0) = {3.2f, -2.5f, 0};
    grid.at<cv::Vec3f>(0, 1) = {3.2f, 2.5f, 0};
    grid.at<cv::Vec3f>(0, 2) = {-3.2f, 2.5f, 0};
    grid.at<cv::Vec3f>(0, 3) = {-3.2f, -2.5f, 0};
    Frames frames;
    cv::RNG rng(218);
    for (auto &f : frames) {
        f = cv::Mat(120, 166, CV_8UC3).colRange(1, 161);
        rng.fill(f, cv::RNG::UNIFORM, 0, 256);
    }
    BlendMap map;
    cv::Mat fast, reference, weights, valid, expected;
    std::array<cv::Vec3f, 4> gains;
    const auto compare = [&] {
        map.sample(frames, gains, fast, nullptr, &valid);
        // Asking for diagnostic weights forces the general per-camera loop.
        map.sample(frames, gains, reference, &weights, &expected);
        check(!cv::norm(fast, reference, cv::NORM_INF) && !cv::norm(valid, expected, cv::NORM_INF),
              "pair spans must preserve full-precision blending and current coverage");
    };
    const auto sources = [&](int x) {
        const auto w = weights.at<cv::Vec4f>(0, x);
        unsigned mask = 0;
        for (int c = 0; c < 4; ++c)
            if (w[c] > 0)
                mask |= 1u << c;
        return mask;
    };
    constexpr unsigned front = 1u << Front, right = 1u << Right, rear = 1u << Rear, left = 1u << Left;
    for (const auto mode : {BlendMode::Feathered, BlendMode::AdaptiveGround}) {
        map.build(rig, grid, &vehicle, {}, mode);
        gains.fill(cv::Vec3f::all(1.f));
        compare();
        check(sources(0) == (front | right) && sources(1) == (front | left) &&
                  sources(2) == (rear | left) && sources(3) == (rear | right),
              "pair fixture must cover all four seams");
        for (int i = 0; i < 4; ++i)
            gains[i] = {1.1001f, .9001f + i * .03f, 1.2001f};
        compare();
        gains.fill(cv::Vec3f::all(1.5f));
        compare();
        gains.fill(cv::Vec3f::all(1.f));
        frames[Right].setTo(cv::Scalar::all(0));
        compare();
        check(sources(0) == front && sources(3) == rear, "clipped source must drop out of both pairs");
        rng.fill(frames[Right], cv::RNG::UNIFORM, 0, 256);
        compare();
        check(sources(0) == (front | right) && sources(3) == (rear | right), "both pairs must recover immediately");
    }
    // Rebuild the same map with three forward-facing cameras.
    rig[Rear] = rig[Left] = rig[Front];
    map.build(rig, grid, &vehicle);
    compare();
    check(sources(0) == (front | right | rear | left) && sources(1) == (front | rear | left),
          "three and four sources need general blending");
}

// Emulate a backend returning padded, borrowed tiles instead of using the
// requested destination. This also gives a full-ROI reference for CPU bands.
class BorrowedRemap final : public RemapBackend {
    struct Plan final : RemapPlan {
        cv::Mat xy, fractions;
        Plan(const cv::Mat &map, const cv::Mat &frac) : xy(map.clone()), fractions(frac.clone()) {}
        bool apply(const cv::Mat &, cv::Mat) override { return false; }
    };
    Frames storage;

  public:
    std::unique_ptr<RemapPlan> prepare(cv::Size, const cv::Mat &map, const cv::Mat &frac) override {
        return std::unique_ptr<RemapPlan>(new Plan(map, frac));
    }
    bool applyGroup(const std::array<std::unique_ptr<RemapPlan>, 4> &plans,
                    const Frames &frames, Frames &tiles) override {
        for (int c = 0; c < 4; ++c) {
            if (!plans[c])
                continue;
            const auto &plan = static_cast<const Plan &>(*plans[c]);
            check(tiles[c].size() == plan.xy.size(), "backend receives the complete projected ROI");
            storage[c].create(plan.xy.rows, plan.xy.cols + 8, CV_8UC3);
            tiles[c] = storage[c].colRange(3, plan.xy.cols + 3);
            cv::remap(frames[c], tiles[c], plan.xy, plan.fractions, cv::INTER_LINEAR);
        }
        return true;
    }
};

void projectionBands() {
    const auto rig = testRig();
    const VehicleGeometry vehicle;
    cv::Mat grid(120, 160, CV_32FC3);
    for (int y = 0; y < grid.rows; ++y)
        for (int x = 0; x < grid.cols; ++x) {
            // Stagger seam edges across row bands. Keep the centre single-source.
            const float lateral = y < 20 + x / 12 || y > 100 - x / 12 ? (x < 80 ? -2.5f : 2.5f) : 0.f;
            grid.at<cv::Vec3f>(y, x) = {y < 60 ? 3.2f : -3.2f, lateral, 0.f};
        }
    BlendMap cpu, reference(std::make_shared<BorrowedRemap>());
    Frames frames;
    cv::RNG rng(418);
    for (auto &frame : frames)
        frame = cv::Mat(120, 172, CV_8UC3).colRange(2, 162);
    std::array<cv::Vec3f, 4> gains;
    gains.fill(cv::Vec3f(1.1001f, .9001f, 1.2001f));
    for (const auto mode : {BlendMode::AdaptiveGround, BlendMode::Feathered}) {
        for (const auto size : {grid.size(), cv::Size(157, 117)}) {
            const auto points = grid(cv::Rect({}, size));
            cpu.build(rig, points, &vehicle, {}, mode);
            reference.build(rig, points, &vehicle, {}, mode);
            cv::Mat padded(size.height, size.width + 5, CV_8UC3, cv::Scalar::all(91));
            auto result = padded.colRange(2, size.width + 2);
            cv::Mat expected, weights, mask, expectedMask;
            for (int i = 0; i < 4; ++i) {
                for (int c = 0; c < 4; ++c) {
                    const int low = c % 2 ? 20 : 140;
                    rng.fill(frames[c], cv::RNG::UNIFORM, low, low + 90);
                }
                if (i == 1)
                    frames[Front].setTo(cv::Scalar::all(0));
                if (i == 2)
                    for (auto &frame : frames)
                        frame.setTo(cv::Scalar::all(120));
                reference.sample(frames, gains, expected, &weights, &expectedMask);
                cpu.sample(frames, gains, result, nullptr, &mask);
                check(!cv::norm(result, expected, cv::NORM_INF) && !cv::norm(mask, expectedMask, cv::NORM_INF),
                      "CPU bands and dense, borrowed tiles must agree across seam and exposure changes");
                check(padded.at<cv::Vec3b>(0, 0) == cv::Vec3b(91, 91, 91), "keep output padding untouched");
            }
            // The output shares a capture allocation but has a different data pointer.
            auto alias = frames[Front];
            alias.adjustROI(0, 0, -1, 1);
            alias = alias(cv::Rect({}, size));
            cpu.sample(frames, gains, alias);
            check(!cv::norm(alias, expected, cv::NORM_INF), "aliased output must wait for all camera reads");
        }
    }
}

void singleSourceRounding() {
    const auto rig = testRig();
    const VehicleGeometry vehicle;
    cv::Mat grid(64, 256, CV_32FC3);
    for (int y = 0; y < grid.rows; ++y)
        for (int x = 0; x < grid.cols; ++x)
            grid.at<cv::Vec3f>(y, x) = {3.f + .01f * x, .01f * (y - 32), 0.f};
    BlendMap map;
    map.build(rig, grid, &vehicle, {}, BlendMode::AdaptiveGround);
    Frames frames;
    for (auto &f : frames)
        f = cv::Mat(rig[Front].size, CV_8UC3, cv::Scalar::all(101));
    std::array<cv::Vec3f, 4> gains;
    cv::Mat fast, reference, weights;
    for (const float gain : {1.f, 1.5f, 1.f}) {
        gains.fill(cv::Vec3f::all(gain));
        map.sample(frames, gains, fast);
        map.sample(frames, gains, reference, &weights);
        check(cv::norm(fast, reference, cv::NORM_INF) == 0, "single-source gain rounding differs");
        if (gain == 1.5f) {
            double lo, hi;
            cv::minMaxLoc(reference.reshape(1), &lo, &hi);
            check(lo == 151 && hi == 152, "rounding fixture needs both neighbouring weights");
        }
    }
}

void metricProfiles() {
    CoreConfig config;
    config.cameras = testRig();
    auto &v = config.vehicle;
    v.outlineM = {{{2.4, 0}}, {{1.6, 1}}, {{-2.4, 1}}, {{-2.4, -1}}, {{1.6, -1}}};
    check(insideCar(0, 0, v) && insideCar(2.4, 0, v) && !insideCar(2.2, .85, v), "polygon cuts the front corners");
    Frames frames;
    for (auto &image : frames)
        image = cv::Mat(120, 164, CV_8UC3, cv::Scalar(40, 90, 130)).colRange(1, 161);
    Vehicle car;
    car.valid = true;
    car.gear = 'D';
    for (int i : {0, 1}) {
        auto &grid = v.grid;
        grid.width = i ? 456 : 160;
        grid.height = i ? 560 : 200;
        grid.pixelsPerMetre = i ? 46.5f : 23.f;
        v.ground.nearEndM = .82;
        v.ground.nearSideM = .42;
        config.terrainDetail = i ? TerrainDetail::NearVehicle : TerrainDetail::Standard;
        Processor p(config);
        const auto corner = birdPixel(2.2, .85, grid);
        check(cv::norm(groundPoint(corner.x, corner.y, grid) - cv::Point2f(2.2, .85)) < .00001, "grid roundtrip");
        for (int j = 0; j < 6; ++j) {
            car.speed = j < 3 ? 3.6f : 60.f;
            const double time = j * .1;
            auto result = p.process({frames, time, unsigned(j)}, VehicleSignals::synchronized(car, time));
            check(result.grid == grid && result.bird.size() == cv::Size(grid.width, grid.height) &&
                      result.terrain.size() == result.bird.size() && result.scene.cells.size() == sceneSize(grid),
                  "bird, terrain and scene use the profile in both speed modes");
            if (!j)
                check(result.coverage.at<uchar>(cv::Point(corner)) &&
                          result.terrainKnown.at<uchar>(cv::Point(corner)) &&
                          !result.terrainKnown.at<uchar>(cv::Point(birdPixel(0, 0, grid))),
                      "historical footprint must not erase live road outside the polygon");
        }
        p.reset();
    }
    const auto invalid = [](const VehicleGeometry &bad) {
        try {
            validateVehicleGeometry(bad);
        } catch (const std::invalid_argument &) {
            return;
        }
        throw std::runtime_error("invalid metric profile accepted");
    };
    auto bad = v;
    bad.grid.width += 2;
    invalid(bad);
    bad = v;
    bad.grid.width = bad.grid.height = 1024;
    invalid(bad);
    bad = v;
    bad.outlineM = {{{1, 1}}, {{-1, -1}}, {{1, -1}}, {{-1, 1}}};
    invalid(bad);
    bad = v;
    bad.outlineM[0][0] = 10;
    invalid(bad);
    bad = v;
    bad.ground.edgeFeatherPx = 0;
    invalid(bad);
}

void cameraRings() {
    VehicleGeometry vehicle;
    vehicle.grid.width = 160;
    vehicle.grid.height = 200;
    vehicle.grid.pixelsPerMetre = 18;
    const auto lens = testRig()[Front];
    for (int n : {4, 6, 8}) {
        std::vector<Lens> lenses(n, lens);
        std::vector<cv::Mat> images(n);
        for (int i = 0; i < n; ++i) {
            auto &l = lenses[i];
            l.heading = -2 * Pi * i / n;
            l.origin = {1.5f * std::cos(l.heading), .75f * std::sin(l.heading), .8f};
            l.opticalToWorld = viewAxes(l.heading, -38 * Pi / 180);
            images[i] = cv::Mat(120, 165, CV_8UC3, cv::Scalar(50 + i * 20, 110, 120)).colRange(2, 162);
        }
        SurroundProjector projector(lenses, vehicle);
        cv::Mat bird, mask;
        projector.render(images, bird, mask);
        auto valid = cv::countNonZero(mask);
        check(valid > 10000 && !cv::countNonZero(mask(carFootprint(vehicle))), "camera ring covers road only");
        const auto baseline = bird.clone();
        const auto original = images;
        for (int i = 0; i < n; ++i) {
            images[i].release();
            projector.render(images, bird, mask);
            check(cv::countNonZero(mask) > 0 && cv::norm(baseline, bird, cv::NORM_INF) > 0,
                  "every camera contributes and a missing exposure changes the blend");
            images[i] = original[i];
        }
        images.assign(n, cv::Mat(120, 160, CV_8UC3, cv::Scalar(255, 255, 255)));
        projector.render(images, bird, mask);
        check(!cv::countNonZero(mask) && !cv::norm(bird, cv::NORM_INF), "no stale data on total clipping");
        projector.render(original, bird, mask);
        check(!cv::norm(baseline, bird, cv::NORM_INF) && cv::countNonZero(mask) == valid, "coverage recovers");
        images.pop_back();
        bool rejected = false;
        try {
            projector.render(images, bird, mask);
        } catch (const std::invalid_argument &) {
            rejected = true;
        }
        check(rejected, "ring requires an explicit slot for every camera");
    }
}

void profiles() {
    const auto rig = testRig();
    const VehicleGeometry reference;
    VehicleGeometry compact;
    compact.wheelbaseM = 2.55;
    compact.bodyWidthM = 1.78;
    compact.frontOverhangM = .72;
    compact.rearOverhangM = .88;
    compact.wheelRadiusM = .29;
    CoreConfig config;
    config.cameras = rig;
    config.vehicle = reference;
    Processor first(config);
    config.vehicle = compact;
    Processor second(config);

    const auto side = cv::Point(birdPixel(0, 1));
    check(!first.panorama().coverage().at<uchar>(side) && second.panorama().coverage().at<uchar>(side),
          "the narrower body excludes less road from the ground projection");
    const auto footprint = carFootprint(compact);
    check(cv::countNonZero(second.panorama().coverage()(footprint)) == 0, "camera blend masks the configured footprint");
    const auto &mesh = second.panorama().bowl();
    check(std::abs(mesh[0] - compact.halfLength()) < 1e-6 && std::abs(mesh[1] - compact.halfWidth()) < 1e-6,
          "the 3D bowl opening fits the same vehicle footprint as the ground mask");

    Frames frames;
    for (auto &image : frames)
        image = cv::Mat(240, 320, CV_8UC3, cv::Scalar(70, 110, 145));
    Vehicle v;
    v.valid = true;
    v.gear = 'D';
    v.speed = 3.6f;
    auto initial = second.process({frames, 0, 0}, VehicleSignals::synchronized(v, 0));
    check(cv::countNonZero(initial.terrainKnown(footprint)) == 0, "underbody starts empty");
    const auto result = second.process({frames, .4, 1}, VehicleSignals::synchronized(v, .4));
    check(cv::countNonZero(result.terrainKnown(footprint)) > 0, "travel fills the configured underbody area");
    const int border = 8;
    const cv::Rect area(footprint.x - border, footprint.y - border,
                        footprint.width + 2 * border, footprint.height + 2 * border);
    cv::Mat road, observed;
    second.terrainPatch(area, road, observed);
    const cv::Rect middle(border, border, footprint.width, footprint.height);
    check(cv::norm(observed(middle), result.terrainKnown(footprint), cv::NORM_INF) == 0 &&
              cv::norm(road(middle), result.terrain(footprint), cv::NORM_INF) == 0 &&
              cv::countNonZero(observed) > cv::countNonZero(observed(middle)),
          "history spans the footprint boundary in the same metric grid");
    check(std::abs(result.wheelAngleRad - .4 / compact.wheelRadiusM) < 1e-6, "wheel travel uses the configured radius");
    second.reset();
    initial = second.process({frames, 0, 0}, VehicleSignals::synchronized(v, 0));
    check(cv::countNonZero(initial.terrainKnown(footprint)) == 0, "a new session clears historical terrain");

    v.steering = 28;
    const double curvature = std::tan(28 * Pi / 180.) / compact.wheelbaseM;
    const auto turn = step(v, .4, compact);
    const double y = (1 - std::cos(turn.yaw)) / curvature - compact.rearAxleX() * std::sin(turn.yaw);
    check(std::abs(turn.yaw - .4 * curvature) < 1e-6 && std::abs(turn.y - y) < 1e-6,
          "terrain motion uses the configured wheelbase and asymmetric rear axle offset");

    ParkingGuideConfig guide;
    const auto track = parkingTrack(v, Guides::Static, Front, guide, compact);
    const cv::Point2f bumper(compact.halfLength() + guide.bumperGapM, compact.halfWidth() + guide.sideMarginM);
    check(cv::norm(track.front().rails[1] - bumper) < 1e-6, "parking guides share the same dimensions as the terrain mask");
    second.process({frames, .1, 1}, {});
    second.terrainPatch(area, road, observed);
    check(cv::countNonZero(observed) == 0, "the history border expires with invalid vehicle data");
}

template <class F> void rejected(F run) {
    try {
        run();
    } catch (const std::invalid_argument &) {
        return;
    }
    throw std::runtime_error("Invalid input accepted");
}

void projectionContinuity() {
    CoreConfig config;
    config.cameras = testRig();
    config.terrainDetail = TerrainDetail::NearVehicle;
    Processor processor(config), reference(config);
    auto changed = config.cameras;
    changed[Front].opticalToWorld = viewAxes(0, -39 * Pi / 180);
    VehicleGeometry wrong = config.vehicle;
    wrong.bodyWidthM += .2;
    std::unique_ptr<Panorama> incompatible(new Panorama(changed, wrong));
    rejected([&] { processor.exchangeProjection(incompatible); });
    std::unique_ptr<Panorama> other(new Panorama(changed));
    Vehicle car;
    car.valid = car.button = true;
    car.gear = 'D';
    car.speed = 7;
    car.steering = 6;
    ImageSet images{};
    for (auto &image : images.bgr)
        image = cv::Mat(120, 160, CV_8UC3);
    for (int i = 0; i < 9; ++i) {
        if (i == 3 || i == 6) {
            cv::Mat pixels, known;
            const auto area = underbodyArea(config.vehicle);
            processor.terrainPatch(area, pixels, known);
            check(cv::countNonZero(known) > 0, "terrain before projection switch");
            processor.exchangeProjection(other);
            processor.terrainPatch(area, pixels, known);
            check(cv::countNonZero(known) == 0, "invalidate old projected terrain");
            rejected([&] { processor.process(images, {}); });
        }
        for (auto &image : images.bgr)
            image.setTo(cv::Scalar::all(i >= 3 && i < 6 ? 225 : 25));
        images.exposureSeconds = i * .15;
        car.sonar = {i == 0 ? 1.f : 1.6f}; // In the hysteresis band after entry.
        car.valid = i != 7;
        auto signals = VehicleSignals::synchronized(car, images.exposureSeconds);
        const auto frame = processor.process(images, signals);
        const auto expected = reference.process(images, signals);
        check(frame.pose.valid == expected.pose.valid && frame.pose.xM == expected.pose.xM &&
              frame.pose.yM == expected.pose.yM && frame.pose.yawRad == expected.pose.yawRad &&
              frame.wheelAngleRad == expected.wheelAngleRad, "continuous odometry on accept and rollback");
        check(frame.parking.buttonPressed == (i == 0) &&
              frame.parking.triggerChanged == expected.parking.triggerChanged &&
              frame.parking.automatic.trigger == expected.parking.automatic.trigger,
              "held AVM button and obstacle hysteresis survive projection changes");
        if (i == 3 || i == 6)
            check(frame.alerts.moving.empty(), "no motion comparison across projections");
    }
    processor.reset();
    images.exposureSeconds = 0;
    const auto restart = processor.process(images, VehicleSignals::synchronized(car, 0));
    check(restart.parking.buttonPressed && restart.pose.xM == 0 && restart.wheelAngleRad == 0,
          "explicit reset still starts a new session");
}

void nv12Input() {
    CoreConfig config;
    config.cameras = testRig();
    Processor processor(config), reference(config);
    ImageSet group({}, 1, 63);
    for (int i = 0; i < 4; ++i) {
        auto &image = group.nv12[i];
        image.y = cv::Mat(120, 174, CV_8U, cv::Scalar(81)).colRange(1, 161);
        image.uv = cv::Mat(60, 91, CV_8UC2, cv::Scalar(90, 240)).colRange(2, 82);
    }
    auto bad = group;
    bad.nv12[Right].uv.release();
    rejected([&] { processor.process(bad, {}); });
    bad = group;
    bad.nv12[Rear].y = bad.nv12[Rear].y.rowRange(0, 119);
    rejected([&] { processor.process(bad, {}); });
    group.bgr[0] = cv::Mat(120, 160, CV_8UC3);
    rejected([&] { processor.process(group, {}); });
    group.bgr[0].release();
    const auto color = group.asBgr();
    const auto pixel = color.bgr[Left].at<cv::Vec3b>(119, 159);
    check(pixel[0] <= 1 && pixel[1] <= 1 && pixel[2] >= 253, "NV12 UV order and independent strides");
    const auto output = processor.process(group, {});
    const auto expected = reference.process(color, {});
    check(output.frameId == 63 && output.exposureSeconds == 1 &&
              cv::norm(output.bird, expected.bird, cv::NORM_INF) == 0, "NV12 core contract");
}

void contract() {
    CoreConfig config;
    rejected([&] { Processor invalid(config); });
    config.cameras = testRig();
    config.parking.sonar = {{Left, .5f, 1.f, 90.f}, {Rear, -2.f, 0, 180.f}};
    config.parking.obstacleExitM = 2;
    config.parking.nearM = .85f;
    config.maxSignalAgeSeconds = .2;
    Processor processor(config);
    ImageSet images{{}, 1, 47};
    for (auto &image : images.bgr)
        image = cv::Mat(120, 160, CV_8UC3, cv::Scalar(42, 52, 62));
    VehicleSignals input;
    input.gear = {Gear::Drive, 1};
    input.speedKmh = {4, 1};
    input.frontWheelDeg = {23, 1};
    input.indicator = {Indicator::Right, 1};
    input.avmButton = {true, 1};
    input.sonarM = {{.8f, 1}, {.2f, .7}};
    input.blindM[0] = {1.f, 1.5};
    const auto first = processor.process(images, input);
    check(first.frameId == 47 && first.exposureSeconds == 1 && first.vehicle.valid &&
              first.parking.buttonPressed && first.parking.triggerChanged &&
              first.parking.automatic.view.side == Left && first.parking.sonar.size() == 1 &&
              first.parking.nearestM == .8f && first.alerts.proximity && first.alerts.audible() &&
              !first.alerts.blindLeft, "independent signal timestamps and custom sonar layout");
    const auto &wall = first.parking.sonar.front();
    check(cv::norm((wall.from + wall.to) * .5f - cv::Point2f(.5f, 1.8f)) < 1e-5,
          "sonar markers use the mounting position and direction");
    check(first.trackEnd == Front && !first.dynamicTrack.empty() && first.track(Guides::Off).empty() &&
              first.dynamicTrack.back().rails != first.staticTrack.back().rails, "both track modes share a frame");
    rejected([&] { processor.process(images, input); });
    for (double time : {-.1, .99, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        images.exposureSeconds = time;
        rejected([&] { processor.process(images, input); });
    }
    images.exposureSeconds = 1.1;
    auto invalid = images;
    invalid.bgr[Left] = cv::Mat(120, 160, CV_8U);
    rejected([&] { processor.process(invalid, input); });
    input.sonarM[0] = {1.85f, 1.1};
    const auto held = processor.process(images, input);
    check(!held.parking.buttonPressed && !held.parking.triggerChanged && !held.alerts.proximity &&
              held.parking.automatic.trigger == ParkingTrigger::Obstacle && held.wheelAngleRad > 0,
          "rejected frames preserve history, button latch and obstacle hysteresis");
    images.exposureSeconds = 1.3;
    const auto stale = processor.process(images, input);
    check(!stale.vehicle.valid && !stale.bird.empty() && !stale.coverage.empty() && stale.dynamicTrack.empty() &&
              stale.parking.sonar.empty() && !stale.alerts.audible() &&
              cv::countNonZero(stale.terrainKnown(carFootprint(config.vehicle))) == 0,
          "missing motion signals clear history and warnings but preserve images");
    processor.reset();
    images.exposureSeconds = 1;
    const auto fresh = processor.process(images, input);
    check(fresh.parking.buttonPressed && fresh.wheelAngleRad == 0 &&
              fresh.parking.automatic.trigger == ParkingTrigger::Indicator, "reset starts a new session");
    config.parking.obstacleExitM = .5f;
    rejected([&] { Processor invalidConfig(config); });
}

void stationaryHistory() {
    const VehicleGeometry geometry;
    const auto body = carFootprint(geometry);
    const cv::Size size(BirdWidth, BirdHeight);
    cv::Mat ground(size, CV_8UC3, cv::Scalar::all(165)), visible(size, CV_8U, cv::Scalar(255));
    visible(body).setTo(0);
    // The road has a real dark longitudinal marking. Only the moving
    // shadow attached to the two bumpers should be absent from history.
    ground.colRange(body.x + 5, body.x + 12).setTo(cv::Scalar::all(12));
    ground.rowRange(body.y - 24, body.br().y + 24).setTo(cv::Scalar::all(4));
    for (char gear : {'D', 'R'}) {
        Assistance model;
        Vehicle car;
        car.valid = true;
        car.gear = gear;
        car.speed = 7.2f;
        double t = 0;
        for (int i = 0; i < 36; ++i)
            model.update(ground, visible, car, t += .1, nullptr, false);
        cv::Mat parked, mask;
        model.terrainPatch(body, parked, mask);
        check(size_t(cv::countNonZero(mask)) == mask.total(), "full footprint after travel");
        check(cv::norm(parked.col(body.width / 2), cv::Mat(body.height, 1, CV_8UC3, cv::Scalar::all(165)),
                       cv::NORM_INF) == 0,
              "bumper shadow must not be repeated across the floor");
        check(cv::norm(parked.col(8), cv::Mat(body.height, 1, CV_8UC3, cv::Scalar::all(12)), cv::NORM_INF) == 0,
              "keep a genuine dark road marking");
        car.speed = 0;
        for (int i = 0; i < 80; ++i) {
            if (i == 40)
                car.gear = 'P';
            model.update(ground, visible, car, t += .4, nullptr, false);
            if (i == 30 || i == 55 || i == 79)
                check(model.historyState().phase == (i == 30 ? HistoryPhase::Holding :
                    i == 55 ? HistoryPhase::Fading : HistoryPhase::Expired), "parked history phase");
        }
        cv::Mat actual, known;
        model.terrainPatch(body, actual, known);
        check(cv::norm(actual, parked, cv::NORM_INF) == 0 && cv::norm(known, mask, cv::NORM_INF) == 0,
              "a long stop in gear and in park must not erase the floor");
        model.terrainPatch(body, actual, known, true);
        check(!cv::countNonZero(known), "expired history is retained only for diagnostics");
        car.gear = gear;
        const auto start = model.pose();
        for (int i = 0; i < 160; ++i) {
            car.speed = i % 2 ? 0 : .1f;
            model.update(ground, visible, car, t += .1, nullptr, false);
        }
        check(model.pose().xM == start.xM, "isolated near-zero pulses cannot move a parked vehicle");
        for (float speed : {.1f, 1.f}) {
            const auto before = model.pose();
            car.speed = speed;
            for (int i = 0; i < 55; ++i)
                model.update(ground, visible, car, t += .25, nullptr, false);
            model.terrainPatch(body, actual, known);
            check(size_t(cv::countNonZero(known)) == known.total(), "creep preserves the covered floor");
            const double travel = (model.pose().xM - before.xM) * (gear == 'D' ? 1 : -1);
            check(std::abs(travel - speed * 13.75 / 3.6) < 1e-5, "sustained creep advances the vehicle");
            model.terrainPatch(body, actual, known, true);
            check(cv::countNonZero(known) > 0 && size_t(cv::countNonZero(known)) < known.total(),
                  "after a long stop reveal only the newly observed part of the footprint");
        }
        car.speed = 3.6f;
        model.update(ground, visible, car, t += .1, nullptr, false);
        model.terrainPatch(body, actual, known);
        check(size_t(cv::countNonZero(known)) == known.total(), "known floor survives restart");
        model.update(ground, visible, car, t + 1, nullptr, false);
        model.terrainPatch(body, actual, known);
        check(!cv::countNonZero(known), "exposure gap invalidates the parked floor");
    }
}

void terrainEvidence() {
    Vehicle v;
    v.valid = true;
    v.gear = 'D';
    const auto body = carFootprint({});
    const cv::Size size(BirdWidth, BirdHeight);
    cv::Mat ground(size, CV_8UC3, cv::Scalar::all(160)), mask(size, CV_8U, cv::Scalar(255));
    mask(body).setTo(0);
    Assistance model;
    const cv::Rect test(36, 36, 24, 24);
    cv::Mat road, known;
    auto sample = [&](double time, int value) {
        ground(test).setTo(cv::Scalar::all(value));
        model.update(ground, mask, v, time, nullptr, false);
        model.terrainPatch(test, road, known);
    };
    sample(0, 0);
    check(!cv::countNonZero(known), "a clipped tile cannot seed unknown terrain");
    sample(.1, 120);
    sample(.2, 136);
    const cv::Point centre(12, 12);
    const auto mixed = road.at<cv::Vec3b>(centre)[0];
    check(mixed > 120 && mixed < 136, "consistent observations should be fused");
    sample(.3, 0);
    check(road.at<cv::Vec3b>(centre)[0] == mixed && cv::countNonZero(known) == test.area(),
          "partial blackout cannot overwrite a reliable tile");
    sample(.4, 210);
    check(!known.at<uchar>(centre), "an unconfirmed change hides the historic colour");
    sample(.5, 211);
    check(known.at<uchar>(centre) && road.at<cv::Vec3b>(centre)[0] == 211, "confirmed change updates history");

    // Two opposite rounding errors in the high-density projection can
    // shift a slanted stripe by one standard bird-grid cell.
    model.reset();
    TerrainObservation stripe;
    stripe.scale = 2;
    stripe.area = {body.x, body.y - 48, 24, body.height + 96};
    stripe.image = cv::Mat(stripe.area.size() * 2, CV_8UC3, cv::Scalar::all(135));
    stripe.coverage = cv::Mat(stripe.image.size(), CV_8U, cv::Scalar(255));
    stripe.image.colRange(12, 20).setTo(cv::Scalar::all(220));
    for (int i = 0; i < 2; ++i)
        model.update(ground, mask, v, i * .1, &stripe, false);
    stripe.image.colRange(12, 14).setTo(cv::Scalar::all(135));
    model.update(ground, mask, v, .2, &stripe, false);
    model.terrainPatch(stripe.area, road, known);
    check(known.at<uchar>(centre) && road.at<cv::Vec3b>(centre)[0] == 220,
          "a shifted observed edge must not leave a dark trace");
    stripe.image.setTo(cv::Scalar::all(135));
    model.update(ground, mask, v, .3, &stripe, false);
    model.terrainPatch(stripe.area, road, known);
    check(!known.at<uchar>(centre), "a missing stripe must not be silently restored");

    for (char gear : {'D', 'R'}) {
        model.reset();
        v.gear = gear;
        v.speed = 7.2f;
        TerrainObservation near;
        near.scale = 2;
        near.area = {body.x - 23, body.y - 48, body.width + 46, body.height + 96};
        const cv::Rect foot((body.tl() - near.area.tl()) * 2, body.size() * 2);
        near.image = cv::Mat(near.area.size() * 2, CV_8UC3, cv::Scalar::all(170));
        near.coverage = cv::Mat(near.image.size(), CV_8U, cv::Scalar(255));
        near.coverage(foot).setTo(0);
        near.image.colRange(foot.x + 8, foot.x + 16).setTo(cv::Scalar::all(12));
        const int rows = cvRound(1.05 * PixelsPerMetre * 2);
        near.image(cv::Rect(foot.x + foot.width / 2, gear == 'D' ? foot.y - rows : foot.br().y,
                            foot.width / 2, rows)).setTo(cv::Scalar::all(34));
        for (int i = 0; i <= 100; ++i)
            model.update(ground, mask, v, i / 30., &near, false);
        model.terrainPatch(body, road, known, true);
        check(cv::countNonZero(known) == foot.area() && cv::norm(road, near.image(foot), cv::NORM_INF) == 0,
              "reject a 1.05 m vehicle-fixed shadow while preserving dark road markings");
    }
}

void visualTerrainRegistration() {
    // At 76 px/m a 7% speed bias would move the pavement by about 25 pixels
    // while it crosses the blind zone. The vehicle pose must remain odometry.
    const auto body = carFootprint({});
    const cv::Size size(BirdWidth, BirdHeight);
    cv::Mat bird(size, CV_8UC3, cv::Scalar::all(100)), visible(size, CV_8U, cv::Scalar(255));
    visible(body).setTo(0);
    TerrainObservation detail;
    detail.scale = 2;
    detail.area = {body.x - 23, body.y - 48, body.width + 46, body.height + 96};
    const cv::Rect foot((body.tl() - detail.area.tl()) * 2, body.size() * 2);
    const cv::Size patch = detail.area.size() * 2;
    detail.coverage = cv::Mat(patch, CV_8U, cv::Scalar(255));
    detail.coverage(foot).setTo(0);
    const int frames = 84, stride = 6;
    cv::Mat road(patch.height + stride * frames, patch.width, CV_8UC3);
    for (int y = 0; y < road.rows; ++y)
        for (int x = 0; x < road.cols; ++x) {
            const auto p = uchar(120 + 35 * std::sin(.26 * x + .04 * y) + 40 * std::sin(.235 * y)
                                 + 18 * std::cos(.215 * (x - y)));
            road.at<cv::Vec3b>(y, x) = {p, p, p};
        }
    for (char gear : {'D', 'R'}) {
        Assistance model;
        Vehicle v;
        v.valid = true;
        v.gear = gear;
        v.speed = 1.07 * stride * 3.6 * 30 / (PixelsPerMetre * 2);
        for (int i = 0; i <= frames; ++i) {
            const int start = stride * (gear == 'D' ? frames - i : i);
            detail.image = road.rowRange(start, start + patch.height);
            model.update(bird, visible, v, i / 30., &detail, false);
        }
        cv::Mat recovered, known;
        model.terrainPatch(body, recovered, known, true);
        check(std::abs(std::abs(model.pose().xM) - frames * v.speed / (3.6 * 30)) < .001,
              "visual alignment must not change the vehicle pose");
        const double mae = cv::norm(recovered, detail.image(foot), cv::NORM_L1, known) /
                           (3. * std::max(1, cv::countNonZero(known)));
        std::cout << "terrain alignment " << gear << " mae=" << mae << " known=" << cv::countNonZero(known) << '\n';
        check(cv::countNonZero(known) > .98 * foot.area() && mae < 5.,
              "textured ground should compensate a biased wheel speed");
    }
}

void detailedTerrain() {
    const auto rig = testRig();
    const VehicleGeometry geometry;
    CoreConfig config;
    config.cameras = rig;
    config.vehicle = geometry;
    config.terrainDetail = TerrainDetail::NearVehicle;
    Processor processor(config);
    const auto body = carFootprint(geometry);
    cv::Mat striped(240, 320, CV_8UC3);
    for (int x = 0; x < striped.cols; ++x)
        striped.col(x).setTo(cv::Scalar::all(x % 2 ? 240 : 16));
    const Frames frames{{striped, striped, striped, striped}};
    const auto calibrated = calibrationSize(frames, rig);
    check(cv::norm(calibrated[0], cv::Mat(calibrated[0].size(), CV_8UC3, cv::Scalar::all(128)), cv::NORM_INF) == 0,
          "the standard camera resize averages out the source detail");

    Vehicle v;
    v.valid = true;
    v.gear = 'D';
    v.speed = 3.6f;
    cv::Mat road, observed, green;
    processor.process({frames, 0, 0}, VehicleSignals::synchronized(v, 0));
    processor.terrainPatch(body, road, observed);
    check(road.size() == body.size() * 2, "detail uses twice the standard history density on both axes");
    const cv::Rect interior(2, 2, observed.cols - 4, observed.rows - 4);
    check(cv::countNonZero(observed(interior)) == 0, "the detailed blind zone starts unknown");
    processor.process({frames, .4, 1}, VehicleSignals::synchronized(v, .4));
    processor.terrainPatch(body, road, observed);
    cv::extractChannel(road(interior), green, 1);
    double low = 0, high = 0;
    cv::minMaxLoc(green, &low, &high, nullptr, nullptr, observed(interior));
    check(high - low > 64, "native camera detail survives entry into the historical blind zone");
    processor.process({frames, .45, 2}, {});
    processor.terrainPatch(body, road, observed);
    check(cv::countNonZero(observed) == 0, "signal loss clears detailed history");
}
} // namespace

int main() {
    try {
        cv::setNumThreads(2);
        frontProjection();
        projectionFallback();
        adaptiveGround();
        singleSourceRounding();
        pairSpans();
        projectionBands();
        heightEvidence();
        groundScene();
        historyClockAndOdometry();
        displayHistory();
        profiles();
        metricProfiles();
        cameraRings();
        projectionContinuity();
        nv12Input();
        contract();
        stationaryHistory();
        terrainEvidence();
        visualTerrainRegistration();
        detailedTerrain();
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
