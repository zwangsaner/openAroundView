#include "app/avm/DiagnosticFrame.h"
#include "DemoSource.h"
#include "adapters/avm/Recorder.h"
#include "avm/ParkingMode.h"
#include "app/avm/AvmApplication.h"
#include "app/avm/CalibrationProjection.h"
#include "adapters/avm/RigCalibration.h"
#include "adapters/avm/VehicleInput.h"
#include "adapters/avm/VehicleConfig.h"
#include "adapters/avm/FrameSource.h"
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <unistd.h>

using namespace avm;
namespace {
const VehicleGeometry referenceVehicle;
const float HalfLength = referenceVehicle.halfLength(), HalfWidth = referenceVehicle.halfWidth();
void check(bool ok, const std::string &message) {
    if (!ok)
        throw std::runtime_error(message);
}
Vehicle vehicle(char gear, float speed, float angle = 0) {
    Vehicle v;
    v.valid = true;
    v.gear = gear;
    v.speed = speed;
    v.steering = angle;
    return v;
}
void views() {
    Vehicle v = vehicle('D', 6);
    check(viewName(chooseView({}, v)) == "split-front", "forward split");
    for (int turn : {1, 2}) {
        v.turn = turn;
        check(viewName(chooseView({}, v)) == (turn == 1 ? "split-orbit-left" : "split-orbit-right"),
              "indicator split");
        check(parkingMode(v).trigger == ParkingTrigger::Indicator, "low-speed indicator can open parking");
    }
    v.gear = 'R';
    check(viewName(chooseView({}, v)) == "split-rear", "reverse priority");
    check(parkingMode(v).trigger == ParkingTrigger::Reverse, "reverse wins over indicator");
    v.gear = 'D';
    v.speed = 25;
    check(parkingMode(v).trigger == ParkingTrigger::None && parkingMode(v).view.mode == Mode::Standby,
          "high-speed indicator releases parking view and trigger");
    v = vehicle('P', 0);
    for (int i = 0; i < 8; ++i) {
        v.sonar.assign(8, -1);
        v.sonar[i] = .4;
        check(viewName(chooseView({}, v)) == (i < 4 ? "split-front" : "split-rear"), "sonar wake");
        check(parkingMode(v).trigger == ParkingTrigger::Obstacle, "sonar can open parking");
    }
    check(viewName(chooseView({}, vehicle('D', 54))) == "standby", "speed standby");
    check(viewName(chooseView(parseView("terrain"), v)) == "terrain", "manual select");
    ParkingGuideConfig config;
    v = vehicle('R', 7.2, 22);
    const auto left = parkingTrack(v, Guides::Dynamic, Rear, config);
    const auto straight = parkingTrack(v, Guides::Static, Rear, config);
    v.steering = -22;
    const auto right = parkingTrack(v, Guides::Dynamic, Rear, config);
    check(std::abs(left.back().rails[1].y + right.back().rails[0].y) < 1e-5,
          "mirrored reverse curvature");
    check(left.back().rails[1].y > straight.back().rails[1].y + .7 &&
              straight.back().rails[1].y == straight.front().rails[1].y,
          "steering displacement");
    check(std::abs(straight.back().rails[1].x + HalfLength + config.rearRangeM) < 1e-4 &&
              parkingTrack(v, Guides::Off, Rear, config).empty(),
          "guide range");
    v.gear = 'D';
    const auto forward = parkingTrack(v, Guides::Dynamic, Front, config);
    const auto frontStatic = parkingTrack(v, Guides::Static, Front, config);
    check(std::abs(frontStatic.front().rails[0].x - (HalfLength + config.bumperGapM)) < 1e-5 &&
              std::abs(frontStatic.back().rails[0].x - (HalfLength + config.frontRangeM)) < 1e-5 &&
              forward.back().rails[0].y < frontStatic.back().rails[0].y - 1.5f,
          "front guides start at the configured bumper gap and follow the steered front overhang");
    v.steering = 22;
    const auto mirror = parkingTrack(v, Guides::Dynamic, Front, config);
    check(std::abs(forward.back().rails[0].y + mirror.back().rails[1].y) < 1e-5 &&
              std::abs(forward.back().rails[0].x - mirror.back().rails[1].x) < 1e-5,
          "mirrored forward curvature");
    check(parkingTrack(Vehicle{}, Guides::Dynamic, Rear, config).empty(), "no path with invalid signals");

    VehicleGeometry custom;
    custom.wheelbaseM = 3.1;
    custom.frontOverhangM = .8;
    custom.rearOverhangM = 1.2;
    custom.bodyWidthM = 2.0;
    config.sideMarginM = .12;
    config.frontRangeM = 2.8;
    config.rearRangeM = 2.4;
    config.rearMarkerM = 1.27;
    const auto customFront = parkingTrack(v, Guides::Static, Front, config, custom);
    check(cv::norm(customFront.back().rails[1] - cv::Point2f(5.35f, 1.12f)) < 1e-5,
          "configured body length, width, margin and front range set the straight path");
    const auto customRear = parkingTrack(v, Guides::Dynamic, Rear, config, custom);
    const auto mark = std::find_if(customRear.begin(), customRear.end(), [&](const GuideSample &sample) {
        return sample.distanceM == config.rearMarkerM;
    });
    check(mark != customRear.end() && customRear.back().distanceM == 2.4, "exact configured rear stations");
    const double radius = 3.1 / std::tan(22.0 * Pi / 180.0), yaw = -1.27 / radius;
    const cv::Point2f expected(float(-1.35 + (radius - 1.12) * std::sin(yaw) - 1.2 * std::cos(yaw)),
                              float(radius - (radius - 1.12) * std::cos(yaw) - 1.2 * std::sin(yaw)));
    check(cv::norm(mark->rails[1] - expected) < 1e-5, "turning path uses the configured axle and rear overhang");
    const auto body = carFootprint();
    for (int y = 0; y < BirdHeight; ++y)
        for (int x = 0; x < BirdWidth; ++x) {
            auto p = groundPoint(x, y);
            check(insideCar(p.x, p.y) == body.contains({x, y}), "metric footprint");
        }
}
void terrain() {
    const cv::Size size(BirdWidth, BirdHeight);
    cv::Mat visible(size, CV_8U, cv::Scalar(255));
    visible(carFootprint()).setTo(0);
    Assistance assistance;
    auto v = vehicle('D', 1.8);
    const double marker = HalfLength + .16, dt = .02;
    double t = 0;
    for (int i = 0; i <= 70; ++i) {
        cv::Mat ground(size, CV_8UC3, cv::Scalar(30, 30, 30));
        cv::circle(ground, birdPixel(marker - i * .01, .35), 3, {200, 10, 220}, -1);
        ground(carFootprint()).setTo(cv::Scalar());
        t = i * dt;
        assistance.update(ground, visible, v, t);
        if (i == 0)
            check(cv::countNonZero(assistance.knownTerrain()(carFootprint())) == 0, "unknown at startup");
    }
    const cv::Point p = birdPixel(marker - .7, .35);
    check(assistance.terrain().at<cv::Vec3b>(p)[2] > 180 && assistance.knownTerrain().at<uchar>(p),
          "preserve subpixel odometry and real observed color under car");
    check(std::abs(assistance.wheelAngle() - std::remainder(.7 / .34, 2 * Pi)) < 1e-4, "wheel travel");
    v.gear = 'P';
    v.speed = 0;
    cv::Mat empty(size, CV_8UC3, cv::Scalar());
    for (int i = 0; i < 26; ++i)
        assistance.update(empty, visible, v, t += .49);
    check(assistance.knownTerrain().at<uchar>(p) && assistance.terrain().at<cv::Vec3b>(p)[2] > 180,
          "parked floor retains observed markings beyond the travel timeout");
    v = vehicle('D', .1);
    cv::Mat blind(size, CV_8U, cv::Scalar());
    for (int i = 0; i < 26; ++i)
        assistance.update(empty, blind, v, t += .49);
    check(!cv::countNonZero(assistance.knownTerrain()(carFootprint())), "expire unseen floor during travel");
    assistance.update(empty, visible, Vehicle{}, t + 1);
    check(!cv::countNonZero(assistance.knownTerrain()(carFootprint())), "signal loss invalidates history");
}
void assistance() {
    const cv::Size size(BirdWidth, BirdHeight);
    cv::Mat visible(size, CV_8U, cv::Scalar(255));
    visible(carFootprint()).setTo(0);
    cv::Mat background(size, CV_8UC3, cv::Scalar(46, 46, 46));
    Assistance model;
    auto v = vehicle('P', 0);
    model.update(background, visible, v, 0);
    check(model.update(background, visible, v, .1).moving.empty(), "stationary scene");
    auto obj = background.clone();
    cv::rectangle(obj, {24, 75, 18, 21}, {210, 210, 210}, -1);
    v.blind = {{1.8f, 8.f}};
    auto alert = model.update(obj, visible, v, .2);
    check(!alert.moving.empty() && alert.blindLeft && !alert.blindRight && alert.audible(), "MOD and BSD");
    for (int side : {-1, 1})
        for (int gate : {0, 1, 2}) {
            Assistance lanes;
            auto state = vehicle('D', gate == 2 ? 45 : 54);
            if (gate == 1)
                state.turn = side < 0 ? 1 : 2;
            bool warned = false;
            for (int i = 0; i < 22; ++i) {
                double distance = 1.95 - .045 * i;
                auto frame = background.clone();
                cv::Point a = birdPixel(6, -side * distance), b = birdPixel(-3, -side * distance);
                cv::line(frame, a, b, {225, 225, 225}, 4);
                frame(carFootprint()).setTo(cv::Scalar());
                const auto lane = lanes.update(frame, visible, state, i * .05).lane;
                if (lane) {
                    check(lane == side, "correct departure side");
                    if (!warned)
                        check(distance >= HalfWidth && distance - 2 / PixelsPerMetre < HalfWidth + .55,
                              "advance warning window");
                    warned = true;
                }
            }
            check(warned == (gate == 0), "indicator and speed gates");
        }
}
struct TempDir {
    std::string path;
    TempDir() {
        char pattern[] = "/tmp/osv-avm-test-XXXXXX";
        if (!mkdtemp(pattern))
            throw std::runtime_error("mkdtemp");
        path = pattern;
    }
    ~TempDir() {
        std::vector<cv::String> files;
        cv::glob(path + "/*", files);
        for (const auto &f : files)
            unlink(f.c_str());
        unlink((path + "/.osv-dvr.lock").c_str());
        rmdir(path.c_str());
    }
};
void signals(const std::string &map) {
    TempDir dir;
    auto packets = dir.path + "/frames.txt";
    std::ofstream(packets) << "0 100 010201\n0 101 1C02B6FF\n0 110 2800FFFFFFFFFFFF\n0 120 FFFF9600\n"
                           << "0.6 110 2000FFFFFFFFFFFF\n0.6 120 FFFF9600\n";
    VehicleInput can("", map, "", packets);
    auto v = can.sampleAt(0).at(0, .5);
    check(v.valid && v.gear == 'R' && v.turn == 2 && v.button && std::abs(v.speed - 5.4) < 1e-4 &&
              std::abs(v.steering + 7.4) < 1e-4 && v.sonar[0] == .4f && v.blind[1] == 1.5f,
          "CAN decode");
    check(!can.sampleAt(.51).at(.51, .5).valid, "stale CAN");
    v = can.sampleAt(.6).at(.6, .5);
    check(!v.valid && v.sonar.empty() && v.blind[1] < 0, "partial CAN must not issue parking warnings");
    const auto big = dir.path + "/big.json";
    std::ofstream(big)
        << R"({"signals":[{"name":"gear","id":65,"extended":1,"start":7,"bits":8,"order":"motorola"},{"name":"speed","id":65,"extended":1,"start":15,"bits":16,"scale":0.1,"order":"motorola"},{"name":"steering","id":65,"extended":1,"start":31,"bits":16,"signed":1,"scale":0.1,"order":"motorola"}]})";
    std::ofstream(packets) << "0 041 0200000000\n0.1 00000041 03007BFF85\n";
    VehicleInput extended("", big, "", packets);
    check(!extended.sampleAt(0).at(0, .5).valid, "isolate standard and extended CAN IDs");
    v = extended.sampleAt(.1).at(.1, .5);
    check(v.valid && v.gear == 'D' && std::abs(v.speed - 12.3) < 1e-4 && std::abs(v.steering + 12.3) < 1e-4,
          "signed Motorola and extended ID");
    auto csv = dir.path + "/vehicle.csv";
    std::ofstream(csv) << "time,gear,speed,steering,turn,avm,sonar0,sonar1,sonar2,sonar3,sonar4,sonar5,"
                          "sonar6,sonar7,blindLeft,blindRight\r\n"
                       << "0.1,R,5.4,-7.4,2,1,.4,-1,-1,-1,-1,-1,-1,-1,-1,1.5\r\n";
    VehicleInput replay(csv, "", "", "");
    check(!replay.sampleAt(0).at(0, .5).valid && replay.sampleAt(.1).at(.1, .5).valid &&
              !replay.sampleAt(.7).at(.7, .5).valid, "CSV time and expiry");
    std::ofstream(csv) << "time,gear,speed,steering,turn,avm,sonar0,sonar1,blindLeft,blindRight\n"
                       << "0.1,D,5,0,0,0,.8,-1,-1,-1\n";
    VehicleInput compact(csv, "", "", "");
    const auto sample = compact.sampleAt(.3);
    check(sample.sonarM.size() == 2 && sample.sonarM[0].seconds == .1 && sample.at(.3, .3).valid &&
              !sample.at(.3, .1).valid, "variable sonar columns and per-profile expiry");

    std::ofstream(big) << R"({"gearValues":{"P":4,"R":6,"N":8,"D":10},"signals":[
        {"name":"gear","id":65,"start":0,"bits":8},
        {"name":"speed","id":65,"start":8,"bits":8},
        {"name":"steering","id":65,"start":16,"bits":8},
        {"name":"sonar10","id":66,"start":0,"bits":8,"scale":0.01}]})";
    std::ofstream(packets) << "0 042 28\n0.1 041 0A0300\n0.3 042 50\n";
    VehicleInput mapped("", big, "", packets);
    auto decoded = mapped.sampleAt(.2);
    check(decoded.gear.value == Gear::Drive && decoded.sonarM.size() == 11 &&
              decoded.sonarM[10].seconds == 0 && decoded.at(.2, .15).sonar[10] < 0 &&
              decoded.at(.2, .25).sonar[10] == .4f, "per-signal timestamps, custom gear codes and sonar10");
    check(mapped.sampleAt(.3).sonarM[10].value == .8f, "later packet becomes available at its timestamp");
    mapped.rewind();
    check(!mapped.sampleAt(.05).gear.valid, "rewinding clears later samples");

    const auto profilePath = dir.path + "/vehicle.json";
    std::ofstream(profilePath) << R"({
        "vehicle":{"wheelbaseM":2.8,"bodyWidthM":1.9,"frontOverhangM":0.8,"rearOverhangM":0.9},
        "guides":{"frontRangeM":3,"rearRangeM":3,"bumperGapM":0.2,"sideMarginM":0.05,"lineWidthM":0.12,"rearMarkerM":1},
        "files":{"calibration":"rig.json","canMap":"big.json","surface":"bowl.bin.z","model":"car.glb"},
        "parking":{"sonar":[{"side":"left","xM":0,"yM":0.95,"yawDeg":90}],"nearM":0.9},
        "algorithms":{"balanceIntervalFrames":3,"maxSignalAgeSeconds":0.25,"laneSpeedKmh":62}})";
    const auto profile = readVehicleConfig(profilePath);
    check(profile.core.parking.sonar.size() == 1 && profile.core.parking.sonar[0].side == Left &&
              profile.core.parking.nearM == .9f && profile.core.assistance.laneSpeedKmh == 62 &&
              profile.core.balanceIntervalFrames == 3 && profile.core.maxSignalAgeSeconds == .25 &&
              profile.calibration == dir.path + "/rig.json" && profile.canMap == big &&
              profile.surface == dir.path + "/bowl.bin.z" && profile.rendering.model == dir.path + "/car.glb",
          "profile adapter assembles core parameters and resolves relative assets");
}
void calibrationStates(const std::string &directory) {
    CoreConfig config;
    config.cameras = readRig(directory + "/calibration.json");
    FrameSource source(config.cameras, FrameSource::replayPaths(directory, CameraFormat::Nv12),
                       "auto", 5, CameraFormat::Nv12);
    std::array<ImageSet, 10> frames{};
    for (auto &frame : frames)
        check(source.read(frame), "calibration fixture");
    const auto car = vehicle('D', 3.6f);
    OnlineCalibration engine(config.cameras, config.vehicle, true);
    using Status = CalibrationStatus;
    using State = ProjectionState;
    std::uint64_t revision = 0;
    const auto fit = [&]() {
        engine.reset();
        check(!engine.pending(), "reset invalidates preview");
        for (int i = 0; i < 5; ++i)
            check(!engine.observe(frames[i], car).changed(), "no updates while fitting");
        check(engine.pending() && engine.pending()->revision > revision, "unique preview generation");
        revision = engine.pending()->revision;
    };

    fit();
    for (int i = 5; i < 8; ++i) {
        auto report = engine.observe(frames[i], car, State::Pending);
        check(report.status == Status::Validating && !report.correctionDeg[Front],
              "do not accept an unprepared projection");
    }
    const auto expected = engine.pending()->rig[Front].opticalToWorld;
    auto accepted = engine.observe(frames[8], car, State::Ready);
    check(accepted.status == Status::Accepted && accepted.checkFrames == 4 &&
          !engine.pending() && engine.rig()[Front].opticalToWorld == expected, "late preview revalidated");
    fit();
    for (int i = 5; i < 9; ++i)
        check(!engine.observe(frames[i], car, State::Pending).changed(), "no premature switch");
    auto timeout = engine.observe(frames[9], car, State::Pending);
    check(timeout.status == Status::Rejected && timeout.reason == "projection_timeout" &&
          !engine.pending() && !timeout.correctionDeg[Front], "bounded preview lifetime");
    fit();
    check(engine.observe(frames[5], car, State::Failed).status == Status::Rejected && !engine.pending(),
          "failed preparation leaves current rig installed");
    fit();
    auto copy = frames[1];
    copy.exposureSeconds = frames[5].exposureSeconds;
    check(engine.observe(copy, car).status == Status::Repeated && !engine.pending(),
          "holdout cannot reuse an earlier fitting frame");
    fit();
    check(engine.observe(frames[5], vehicle('R', 3.6f)).fitFrames == 1 && !engine.pending(),
          "reversal cannot reuse the previous hypothesis");

    // Rewind with a build in flight. Withhold preparation in the next lap to
    // prove that a completed map from the previous lap cannot unlock it.
    CalibrationOptions options;
    options.mode = "auto";
    CalibrationSession session(config, options, true);
    Processor processor(config);
    CalibrationProjection projection(config, {});
    for (int lap = 0; lap < 2; ++lap) {
        session.reset();
        projection.reset(processor);
        processor.reset();
        for (int i = 0; i < (lap ? 10 : 5); ++i) {
            const auto &frame = frames[i];
            const auto signals = VehicleSignals::synchronized(car, frame.exposureSeconds);
            projection.observe(session, processor, frame, signals);
            processor.process(frame, signals);
            if (!lap)
                projection.prepare(session.pending(), View(Mode::Bird));
            check(processor.panorama().rig()[Front].opticalToWorld == config.cameras[Front].opticalToWorld,
                  "stale projection after rewind");
        }
        check(lap ? session.event().find("projection_timeout") != std::string::npos : session.pending() != nullptr,
              "preview lifecycle on rewind");
    }
}

void nv12Source() {
    TempDir dir;
    auto rig = demoRig();
    const auto paths = FrameSource::replayPaths(dir.path, CameraFormat::Nv12);
    for (int i = 0; i < 4; ++i) {
        rig[i].size = {8, 4};
        std::ofstream file(paths[i], std::ios::binary);
        for (int frame = 0; frame < 2; ++frame)
            file << std::string(32, char(45 + i + 4 * frame)) << std::string(16, char(128 + i));
    }
    ImageSet first, next;
    {
        FrameSource source(rig, paths, "auto", 25, CameraFormat::Nv12);
        check(source.read(first) && source.read(next) && first.frameId == 0 && next.frameId == 1 &&
              next.exposureSeconds == .04 && first.nv12[Front].y.data[0] == 45 &&
              next.nv12[Left].y.data[0] == 52 && next.nv12[Rear].uv.data[0] == 130,
              "four synchronized NV12 files and timestamps");
        check(!source.read(next), "NV12 recording end");
        source.rewind();
        check(source.read(next) && next.exposureSeconds == 0 && next.frameId == 0, "NV12 rewind");
    }
    check(first.nv12[Right].y.data[0] == 46, "NV12 frame outlives its source");
    {
        FrameSource source(rig, paths, "auto", 25, CameraFormat::Nv12);
        int allocated = 0;
        auto allocate = [&](size_t n, size_t pitch) {
            check(n == 48 && pitch == 8, "NV12 preload dimensions");
            ++allocated;
            return std::shared_ptr<void>(new uchar[n], std::default_delete<uchar[]>());
        };
        bool rejected = false;
        try {
            source.cacheNv12(allocate, 383);
        } catch (const std::invalid_argument &) {
            rejected = true;
        }
        check(rejected && !allocated, "check full replay budget before allocating");
        check(source.cacheNv12(allocate, 384) == 384 && allocated == 8, "preload each frame once");
        check(source.read(first) && source.read(next) && next.nv12[Left].y.data[0] == 52, "cached sequence");
        source.rewind();
        check(source.read(next) && next.nv12[Right].y.data == first.nv12[Right].y.data, "reuse cached planes");
    }
    check(next.nv12[Right].uv.data[0] == 129, "cached allocation outlives its source");
    for (int extra : {48, 1}) {
        std::ofstream(paths.back(), std::ios::binary | std::ios::app) << std::string(extra, 'a');
        bool failed = false;
        try {
            FrameSource source(rig, paths, "auto", 0, CameraFormat::Nv12);
            while (source.read(next)) {}
        } catch (const std::runtime_error &) {
            failed = true;
        }
        check(failed, "reject unequal or truncated NV12 files");
    }
}
void projectionCache(const Rig &rig, const ImageSet &frame) {
    TempDir directory;
    CoreConfig config;
    config.cameras = rig;
    config.terrainDetail = TerrainDetail::NearVehicle;
    config.projectionCacheDirectory = directory.path;
    const auto signals = VehicleSignals::synchronized(vehicle('D', 4), frame.exposureSeconds);
    const auto run = [&] {
        Processor processor(config);
        auto result = processor.processForDisplay(frame, signals, {true, true, true});
        result.bird = result.bird.clone();
        return result;
    };
    const auto cold = run();
    std::vector<cv::String> files;
    cv::glob(directory.path + "/osv-ground-*.bin", files);
    check(files.size() == 2, "one cache entry per calibrated floor");
    const auto verify = [&] {
        auto warm = run();
        check(!cv::norm(cold.bird, warm.bird, cv::NORM_INF) &&
              !cv::norm(cold.underbody, warm.underbody, cv::NORM_INF) &&
              !cv::norm(cold.scene.cells, warm.scene.cells, cv::NORM_INF), "cached and rebuilt projections must match");
    };
    verify();
    std::ofstream(files[0], std::ios::binary | std::ios::trunc) << "truncated";
    std::fstream bad(files[1], std::ios::binary | std::ios::in | std::ios::out);
    bad.seekp(-4, std::ios::end);
    bad.write("oops", 4);
    bad.close();
    verify();
    for (const auto &file : files)
        check(std::ifstream(file, std::ios::binary | std::ios::ate).tellg() > 1000, "replace damaged cache");
    const auto count = [&] {
        cv::glob(directory.path + "/osv-ground-*.bin", files);
        return files.size();
    };
    config.vehicle.wheelRadiusM += .01;
    config.vehicle.frontOverhangM -= .125;
    config.vehicle.rearOverhangM += .125;
    config.guides.lineWidthM += .01;
    config.vehicle.ground.sideShadowM += .1;
    verify();
    check(count() == 2, "axles, wheels, guides and history thresholds do not change ground maps");
    config.cameras[Front].groundBottom = {.45f};
    run();
    cv::glob(directory.path + "/osv-ground-*.bin", files);
    check(files.size() == 4, "visibility changes must invalidate both cached projections");
    config.cameras = rig;
    config.vehicle.ground.nearSideM += .25;
    run();
    check(count() == 5, "only the near map depends on the near crop");
    config.vehicle = VehicleGeometry{};
    config.vehicle.bodyWidthM -= .2;
    run();
    check(count() == 7, "body envelope changes both maps");
    config.vehicle = VehicleGeometry{};
    config.vehicle.outlineM = {{{2.4, 0}}, {{0, 1}}, {{-2.4, 0}}, {{0, -1}}};
    run();
    check(count() == 9, "polygon changes both maps");
    config.vehicle = VehicleGeometry{};
    config.vehicle.grid.pixelsPerMetre = 32;
    run();
    check(count() == 11, "metric pitch changes both maps");
    config.vehicle = VehicleGeometry{};
    config.vehicle.ground.edgeFeatherPx += 1;
    run();
    check(count() == 13, "optical weighting changes both maps");
    config.vehicle = VehicleGeometry{};
    verify();
    check(count() == 13, "switching profiles reuses the original cache");
}

void projection() {
    nv12Source();
    auto rig = demoRig();
    DemoSource source(rig, 30);
    Panorama pano(rig);
    ImageSet first{};
    check(source.read(first), "source");
    projectionCache(rig, first);
    auto &images = first.bgr;
    TempDir input;
    std::vector<std::string> paths;
    for (int side = 0; side < 4; ++side) {
        paths.push_back(input.path + "/" + std::to_string(side) + ".png");
        cv::Mat hd;
        cv::resize(images[side], hd, rig[side].size * (1 + side % 2));
        check(cv::imwrite(paths.back(), hd), "write HD fisheye");
    }
    FrameSource hdSource(rig, paths, "auto", 30);
    ImageSet capture{};
    check(hdSource.read(capture), "read native images");
    const auto &raw = capture.bgr;
    const auto calibrated = calibrationSize(raw, rig);
    for (int side = 0; side < 4; ++side)
        check(raw[side].size() == rig[side].size * (1 + side % 2) && calibrated[side].size() == rig[side].size,
              "HD display and calibrated analysis keep their own sizes");
    pano.update(images);
    EquidistantCamera wideLens;
    wideLens.fx = wideLens.fy = 80;
    wideLens.cx = wideLens.cy = 320;
    wideLens.image_width = wideLens.image_height = 640;
    for (float degrees : {89.f, 90.f, 95.f, 110.f}) {
        const float angle = degrees * Pi / 180;
        for (float sign : {-1.f, 1.f}) {
            float u, v;
            check(wideLens.ProjectRay({sign * std::sin(angle), 0, std::cos(angle)}, u, v) &&
                      std::abs(640 * u - 320 - sign * angle * 80) < .001 && std::abs(v - .5f) < .0001,
                  "equidistant azimuth stays on the same side past 90 degrees");
        }
    }
    const auto &vertices = pano.bowl();
    const auto &faces = pano.indices();
    BowlMesh street;
    street.build(BowlMesh::WallProfile::ExtendedWall);
    const auto &extended = street.vertices();
    const auto row = 3 * street.pointsPerRing();
    check(extended.size() == vertices.size() &&
              std::equal(extended.begin(), extended.begin() + (street.firstWallRing() + 1) * row,
                         vertices.begin()), "street and parking views share the metric ground");
    const auto firstRise = (street.firstWallRing() + 1) * row;
    check(extended[firstRise + 2] > 0 && extended[firstRise + 2] < .001 &&
              std::abs(extended[firstRise + row + 2] / extended[firstRise + 2] - 8.f) < .001,
          "the street wall has a smooth cubic rise at the floor");
    const auto foot = street.firstWallRing() * row;
    const auto rim = extended.size() - row;
    const auto middle = (foot + rim) / 2;
    check(extended[middle] - (extended[foot] + extended[rim]) * .5f > 1.5f &&
              std::abs(extended[rim] - vertices[rim] - 3.8f) < 1e-5f,
          "the low street wall extends along the road before returning to the calibrated rim");
    for (size_t i = firstRise; i <= rim; i += row)
        check(extended[i] > extended[i - row], "the longitudinal street wall never folds back");
    for (size_t i = extended.size() - row; i < extended.size(); i += 3) {
        cv::Vec3f point(extended[i], extended[i + 1], extended[i + 2]);
        cv::Point2f pixel;
        check(point[2] > vertices[i + 2] + 2.f &&
                  std::any_of(rig.begin(), rig.end(), [&](const Lens &lens) {
                      return lens.pixel(point - lens.origin, pixel);
                  }), "upper street wall adds height inside the four cameras' field of view");
    }
    size_t oriented = 0;
    for (size_t i = 0; i < faces.size(); i += 3) {
        const float *a = &vertices[3 * faces[i]], *b = &vertices[3 * faces[i + 1]],
                    *c = &vertices[3 * faces[i + 2]];
        const float area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        check(area >= -1e-7f, "bowl winding must face upward and inward across the seam");
        oriented += area > 1e-7f;
    }
    check(oriented > faces.size() / 3 * .95, "bowl includes nondegenerate surface triangles");
    for (const cv::Point2f &p : std::vector<cv::Point2f>{
             {HalfLength + 3, 0}, {-HalfLength - 3, 0}, {0, HalfWidth + 2}, {0, -HalfWidth - 2}})
        check(pano.coverage().at<uchar>(cv::Point(birdPixel(p.x, p.y))) != 0, "product ground range");
    for (int i = 0; i < 4; ++i) {
        auto old = pano.single(i, false), wide = pano.single(i, true);
        check(old.size() == cv::Size(640, 480) && cv::norm(old, wide, cv::NORM_L1) > 1e6,
              "rectified and wide maps");
        cv::Point2f center;
        check(rig[i].pixel(rig[i].opticalToWorld * cv::Vec3f(0, 0, 1), center) &&
                  cv::norm(center - cv::Point2f(319.5, 239.5)) < .01,
              "camera boresight");
    }
    Frames labelled;
    for (int i = 0; i < 4; ++i)
        labelled[i] = cv::Mat(960, 1280, CV_8UC3, cv::Scalar::all(35 + 48 * i));
    for (int side : {Front, Rear}) {
        const auto wide = pano.single(side, true, &labelled, {960, 600});
        for (int panel = 0; panel < 3; ++panel) {
            const int donor = (side + panel + 3) % 4;
            check(wide.at<cv::Vec3b>(300, 160 + 320 * panel)[0] == 35 + 48 * donor,
                  "wide side panels must sample the adjacent native-resolution lenses");
        }
    }
    CoreConfig config;
    config.cameras = rig;
    Processor processor(config);
    DiagnosticFrame display(config);
    auto v = vehicle('D', 7);
    std::uint64_t frame = 0;
    auto render = [&](View view, double yaw, double pitch) {
        const double seconds = .11 * frame;
        auto result = processor.process({images, seconds, frame++}, VehicleSignals::synchronized(v, seconds));
        return display.composeFrame(processor.panorama(), result, view, Guides::Off, yaw, pitch);
    };
    auto sideView = [&]() { return render({Mode::Orbit, Left}, .3, .35); };
    cv::Rect model(360, 200, 560, 340);
    auto before = sideView();
    auto rolling = sideView();
    v.steering = 28;
    auto steering = sideView();
    check(cv::norm(before(model), rolling(model), cv::NORM_L1) > 500, "rolling wheels in rendered vehicle");
    check(cv::norm(steering(model), rolling(model), cv::NORM_L1) > 1500, "rendered front wheel steering");
    v.sonar.assign(8, .35f);
    auto walls = render({Mode::Bird}, 0, .6);
    for (int i = 0; i < 8; ++i) {
        const float x = (i < 4 ? 1 : -1) * (HalfLength + .35f), y = HalfWidth * (.75f - .5f * (i % 4));
        const auto pos = birdPixel(x, y);
        cv::Point screen(cvRound(396 + pos.x * 488 / BirdWidth), cvRound(32 + pos.y * 650 / BirdHeight));
        const auto pixel = walls.at<cv::Vec3b>(screen);
        check(pixel[2] > 200 && pixel[1] < 90 && pixel[0] < 80, "eight projected sonar walls");
    }
    v.sonar.assign(8, .8f);
    for (const int side : {Front, Rear}) {
        const auto split = render({Mode::Split, side}, 0, .6);
        const float x = (side == Front ? 1 : -1) * (HalfLength + .8f);
        cv::Point2f pixel;
        check(sidePixel(rig, side, {x, .75f * HalfWidth, 0}, {PanelWidth, PanelHeight}, pixel),
              "sonar marker in the corrected camera view");
        if (side == Rear)
            pixel.x = PanelWidth - 1 - pixel.x;
        const cv::Point screen(cvRound(502 + pixel.x * 778 / PanelWidth), cvRound(65 + pixel.y * 584 / PanelHeight));
        const auto color = split.at<cv::Vec3b>(screen);
        check(color[2] > 200 && color[1] > 140 && color[0] < 75, "corrected front and mirrored rear sonar walls");
    }
    cv::Mat xyz(24, 24, CV_32FC3, cv::Scalar(5, -4, 0));
    BlendMap blend;
    blend.build(rig, xyz);
    for (int i = 0; i < 4; ++i)
        images[i].setTo(cv::Scalar::all(i == Right ? 150 : 90));
    auto gains = blend.balance(images);
    check(gains[Front][1] > 1 && gains[Right][1] < 1 &&
              std::abs(90 * gains[Front][1] - 150 * gains[Right][1]) < 6,
          "overlap exposure balancing");
}
void recording() {
    TempDir dir;
    check(isFinishedRecording("osv-dvr-123456-15-1.avi") &&
          !isFinishedRecording("osv-dvr-123456-15-1.partial.avi") &&
          !isFinishedRecording("osv-dvr-123456.avi"), "only completed DVR clips appear in the library");
    auto v = vehicle('R', 6);
    Frames raw;
    for (int i = 0; i < 4; ++i)
        raw[i] = cv::Mat(480, 640, CV_8UC3, cv::Scalar(32 + i * 48, 47 + 20 * i, 110));
    std::ofstream(dir.path + "/owner.txt") << "preserve";
    {
        Recorder rec(dir.path, 10, .2, 17000000);
        bool locked = false;
        try {
            Recorder other(dir.path, 10, 1, 17000000);
        } catch (const std::exception &) {
            locked = true;
        }
        check(locked, "exclusive volume lock");
        for (int i = 0; i < 5; ++i)
            rec.append(raw, v, i * .1);
        rec.finish();
    }
    std::vector<cv::String> files;
    cv::glob(dir.path + "/osv-dvr-*.avi", files);
    check(files.size() == 3 && bool(std::ifstream(dir.path + "/owner.txt")), "segment rotation");
    int count = 0;
    for (const auto &path : files) {
        cv::VideoCapture cap(path);
        cv::Mat f;
        while (cap.read(f)) {
            check(f.size() == cv::Size(1280, 720), "DVR resolution");
            for (int i = 0; i < 4; ++i) {
                auto color = f.at<cv::Vec3b>((i / 2) * 360 + 180, (i % 2) * 640 + 320);
                check(std::abs(color[0] - (32 + i * 48)) <= 5, "DVR raw quadrant order");
            }
            ++count;
        }
    }
    check(count == 5, "DVR complete frame sequence");
    {
        TempDir jitter;
        Recorder rec(jitter.path, 30, 2, 17000000);
        rec.append(raw, v, 2);
        raw[0].setTo(cv::Scalar(190, 47, 110));
        rec.append(raw, v, 2.2);
        rec.finish();
        std::vector<cv::String> segments;
        cv::glob(jitter.path + "/osv-dvr-*.avi", segments);
        check(segments.size() == 1, "irregular DVR segment");
        cv::VideoCapture cap(segments.front());
        cv::Mat image;
        int frames = 0;
        while (cap.read(image)) {
            const int expected = frames < 6 ? 32 : 190;
            check(std::abs(image.at<cv::Vec3b>(180, 320)[0] - expected) < 6,
                  "DVR holds the last exposure until the next input time");
            ++frames;
        }
        check(frames == 7, "irregular input retains its playback duration at 30 Hz");
    }
    {
        TempDir limited;
        constexpr uint64_t capacity = 17000000;
        Frames detailed;
        cv::RNG noise(1234);
        for (auto &frame : detailed) {
            frame.create(360, 640, CV_8UC3);
            noise.fill(frame, cv::RNG::UNIFORM, 0, 256);
        }
        Recorder rec(limited.path, 60, 60, capacity);
        rec.append(detailed, v, 0);
        rec.append(detailed, v, .99);
        rec.finish();
        std::vector<cv::String> retained;
        cv::glob(limited.path + "/osv-dvr-*.avi", retained);
        uint64_t total = 0;
        for (const auto &path : retained) {
            check(isFinishedRecording(path.substr(path.find_last_of('/') + 1)), "completed catch-up recording");
            std::ifstream clip(path, std::ios::binary | std::ios::ate);
            check(clip.good(), "retained catch-up clip is readable");
            total += uint64_t(clip.tellg());
        }
        check(total > 0 && total <= capacity, "frame catch-up respects DVR capacity");
    }
    auto expired = dir.path + "/osv-dvr-100000-1-0.avi", foreign = dir.path + "/osv-dvr-12345.avi";
    std::ofstream(expired).put('x');
    std::ofstream(foreign).put('x');
    check(truncate(expired.c_str(), 14 * 1024 * 1024) == 0, "stage expired recording");
    Recorder rotate(dir.path, 10, 1, 17000000);
    rotate.append(raw, v, 0);
    rotate.finish();
    check(!std::ifstream(expired) && bool(std::ifstream(foreign)), "quota retains unrelated recordings");
}
void diagnosticOutput() {
    TempDir dir;
    std::vector<std::string> args{"osv-avm", "--demo", "--view", "orbit-left", "--guides", "off",
                                  "--events", dir.path + "/events", "--snapshot", dir.path + "/view.png"};
    std::vector<char *> argv;
    for (auto &arg : args)
        argv.push_back(&arg[0]);
    check(runAvm(int(argv.size()), argv.data()) == 0, "render a single diagnostic frame without a display");
    std::ifstream file(dir.path + "/events");
    std::string status;
    std::getline(file, status);
    check(status.find("\"view\":\"orbit-left\"") != std::string::npos &&
              status.find("\"guides\":0") != std::string::npos, "diagnostic view and guides");
    check(cv::imread(args.back()).size() == cv::Size(1280, 720), "diagnostic snapshot size");
}
} // namespace
int main(int argc, char **argv) {
    try {
        cv::setNumThreads(2);
        if (argc != 3)
            return 2;
        std::string group = argv[1];
        if (group == "views")
            views();
        else if (group == "terrain")
            terrain();
        else if (group == "assistance")
            assistance();
        else if (group == "signals")
            signals(argv[2]);
        else if (group == "projection")
            projection();
        else if (group == "calibration")
            calibrationStates(argv[2]);
        else if (group == "recording")
            recording();
        else if (group == "diagnostic")
            diagnosticOutput();
        else
            return 2;
        std::cout << group << " passed\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
