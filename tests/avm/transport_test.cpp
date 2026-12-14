#include "app/avm_service/CameraBatch.h"
#include "adapters/transport/ServiceClient.h"
#include "adapters/transport/Channel.h"
#include "adapters/transport/BoardClient.h"
#include "adapters/avm/RigCalibration.h"
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

#include <iostream>
#include <stdexcept>

namespace {
using namespace avm;

void check(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}

template <typename F> void reject(F f) {
    try {
        f();
    } catch (const std::exception &) {
        return;
    }
    throw std::runtime_error("Expected invalid AVM data to be rejected");
}

CoreConfig rig() {
    CoreConfig config;
    config.vehicle.wheelbaseM = 2.8;
    config.guides.rearMarkerM = 1.3;
    config.parking.sonar = {{Rear, -2, .7, 180}};
    config.terrainDetail = TerrainDetail::NearVehicle;
    config.balanceIntervalFrames = 3;
    config.maxSignalAgeSeconds = .2;
    for (int i = 0; i < 4; ++i) {
        auto &lens = config.cameras[i];
        lens.size = {1920, 1080};
        lens.heading = -i * Pi / 2;
        lens.opticalToWorld = viewAxes(lens.heading, -.6f);
        lens.origin = {1.7f * std::cos(lens.heading), .7f * std::sin(lens.heading), .8f};
        lens.unified = i == Left;
        CameraCalibration &c = lens.unified ? static_cast<CameraCalibration &>(lens.mei)
                                            : static_cast<CameraCalibration &>(lens.equidistant);
        c.image_width = 1920;
        c.image_height = 1080;
        c.fx = c.fy = 525;
        c.cx = 959.5f;
        c.cy = 539.5f;
        c.xi = lens.unified ? .92f : 0;
    }
    return config;
}

ImageSet cameras() {
    ImageSet images;
    images.frameId = (std::uint64_t(1) << 59) + 7;
    images.exposureSeconds = .375;
    for (int i = 0; i < 4; ++i) {
        auto &frame = images.bgr[i];
        frame = cv::Mat(1080, 1936, CV_8UC3).colRange(1, 1921);
        frame.setTo(cv::Scalar(38 + 12 * i, 96, 153));
        cv::circle(frame, {910, 572}, 75, {42, 217, 68}, -1);
    }
    return images;
}

VehicleSignals samples() {
    VehicleSignals s;
    s.speedKmh = {4, .35};
    s.gear = {Gear::Reverse, .36};
    s.frontWheelDeg = {-16, .37};
    s.indicator = {Indicator::Left, .1}; // Expired independently of speed.
    s.avmButton = {true, .35};
    s.sonarM = {{.31f, .375}};
    s.blindM[0] = {1.5f, .37};
    return s;
}

ImageSet rawCameras() {
    ImageSet group({}, .375, 71);
    for (int i = 0; i < 4; ++i) {
        auto &image = group.nv12[i];
        image.y = cv::Mat(1080, 1944, CV_8U, cv::Scalar(75 + i * 12)).colRange(1, 1921);
        image.uv = cv::Mat(540, 960, CV_8UC2, cv::Scalar(91 + i, 169 - i));
        cv::circle(image.uv, {419, 244}, 80, {177, 83}, -1);
    }
    return group;
}

void rawProtocol() {
    const auto native = rig();
    const auto config = wire::analysisConfig(native, 640);
    auto images = rawCameras();
    const auto full = wire::prepareNv12(images, native.cameras, native.cameras);
    check(full[0].y.isContinuous() && full[1].uv.data == images.nv12[1].uv.data, "only pack padded planes");
    auto data = wire::encodeInput(images, samples(), native.cameras, config.cameras, {true, false}, false, true);
    const auto offset = data.size() - 4 * 640 * 360 * 3 / 2;
    Frames jpeg;
    auto frame = wire::parseInput(data.data(), data.size(), config.cameras, jpeg);
    check(offset % 128 == 0 && frame.images.isNv12() && frame.images.nv12[0].y.data == data.data() + offset &&
          frame.images.nv12[3].uv.data + 640 * 180 == data.data() + data.size() && jpeg[0].empty() &&
          frame.jpegLayers && frame.layers.wheels && !frame.layers.underbody, "borrowed NV12 packet");
    const auto decoded = wire::decodeInput(data, config.cameras);
    cv::Mat uv;
    cv::resize(images.nv12[Left].uv, uv, {320, 180}, 0, 0, cv::INTER_AREA);
    check(!cv::norm(uv, frame.images.nv12[Left].uv, cv::NORM_INF) && decoded.images.bgr[1].cols == 640 &&
          decoded.images.frameId == 71 && decoded.telemetry.gear.valid, "NV12 analysis scaling and signals");
    auto bad = data;
    bad[offset - 1] = 1;
    reject([&] { wire::decodeInput(bad, config.cameras); });
    bad = data;
    bad[18] |= 1; // Mixed JPEG and NV12 flags.
    reject([&] { wire::decodeInput(bad, config.cameras); });
    data.pop_back();
    reject([&] { wire::decodeInput(data, config.cameras); });
    const auto odd = wire::analysisConfig(native, 638);
    reject([&] { wire::prepareNv12(images, native.cameras, odd.cameras); });
}

void videoProtocol() {
    const auto config = rig();
    wire::Video video;
    video.frameId = (std::uint64_t(1) << 50) + 13;
    video.exposureSeconds = .25;
    video.captureUs = wire::monotonicUs();
    wire::SensorGroup group;
    group.frameId = video.frameId;
    group.exposureSeconds = video.exposureSeconds;
    group.sourceUs = video.captureUs - 1234;
    group.epoch = 7;
    group.h264 = true;
    group.telemetry = samples();
    auto sensor = wire::encodeSensor(group);
    auto input = wire::decodeSensor(sensor);
    check(input.epoch == 7 && input.sourceUs == group.sourceUs && input.frameId == video.frameId && input.h264 &&
          input.exposureSeconds == group.exposureSeconds && input.telemetry.gear.value == Gear::Reverse &&
          input.telemetry.gear.seconds == .36 && input.telemetry.sonarM.size() == 1, "sensor group round trip");
    sensor.pop_back();
    reject([&] { wire::decodeSensor(sensor); });
    video.sourceUs = group.sourceUs;
    video.epoch = group.epoch;
    video.resync = true;
    group.sourceUs = 0;
    reject([&] { wire::encodeSensor(group); });
    video.layers = {false, true, true};
    for (int i = 0; i < 4; ++i)
        video.packets[i] = {0, 0, 0, 1, 0x65, uchar(i)};
    const auto packet = wire::encodeVideo(video);
    wire::Video decoded;
    wire::decodeVideo(packet, config.cameras, decoded);
    check(decoded.frameId == video.frameId && decoded.exposureSeconds == video.exposureSeconds &&
          decoded.captureUs == video.captureUs && decoded.sourceUs == video.sourceUs && decoded.packets == video.packets &&
          !decoded.layers.wheels && decoded.layers.underbody && decoded.layers.scene, "video order and capture timestamps");
    auto invalid = packet;
    invalid.pop_back();
    reject([&] { wire::decodeVideo(invalid, config.cameras, decoded); });
    invalid = packet;
    invalid.push_back(0);
    reject([&] { wire::decodeVideo(invalid, config.cameras, decoded); });
    bool separate = false;
    const auto extended = wire::subscribe({false, false, true});
    check(wire::subscription(extended).scene && !wire::subscription({0, 0}).scene, "scene negotiation");
    auto sub = wire::subscribe({true, false}, true);
    check(wire::subscription(sub, &separate).wheels && separate, "split video negotiation");
    reject([&] { wire::subscription(sub); });
    reject([&] { wire::subscription({1, 1, 2}, &separate); });
    const auto header = wire::videoHeader(video);
    wire::decodeVideo(header, config.cameras, decoded, true);
    check(decoded.epoch == 7 && decoded.resync && decoded.sourceUs == video.sourceUs, "split video lost updates");
    video.epoch = 0;
    video.resync = false;
    video.sourceUs = 0;
    wire::decodeVideo(wire::videoHeader(video), config.cameras, decoded, true);
    check(!decoded.epoch && !decoded.resync && !decoded.sourceUs, "board-owned capture inherited updates");
    bool updates = false;
    wire::subscription(wire::subscribe({}, true, true), &separate, &updates);
    check(separate && updates, "stream update negotiation");
    wire::subscription(wire::subscribe({}, false, true), nullptr, &updates);
    check(updates, "clock refresh request");
    reject([&] { wire::decodeVideo(header, config.cameras, decoded); });
    auto part = wire::cameraTag(video.frameId, 1);
    part.insert(part.end(), video.packets[1].begin(), video.packets[1].end());
    wire::checkCameraPacket(part.data(), part.size(), video.frameId, 1);
    reject([&] { wire::checkCameraPacket(part.data(), part.size(), video.frameId, 2); });
    reject([&] { wire::checkCameraPacket(part.data(), part.size(), video.frameId + 1, 1); });
    reject([&] { wire::checkCameraPacket(part.data(), 12, video.frameId, 1); });
    video.packets[2][0] = 0xff;
    reject([&] { wire::encodeVideo(video); });
    reject([&] { wire::subscription({0, 2}); });
    reject([&] { wire::decodeClock(wire::encodeClock(-1)); });
}

void cameraViews() {
    auto listener = wire::Channel::listenOn("127.0.0.1:0");
    auto writer = wire::Channel::connectTo("127.0.0.1:" + std::to_string(listener->port()));
    auto reader = listener->acceptClient(1000);
    const unsigned char data[] = {0, 0, 0, 1, 9, 24};
    const PacketView parts[] = {{data, 3}, {data + 3, 3}};
    const PacketView tooLarge[] = {{data, wire::MaxCameraBytes}, {data, 1}};
    reject([&] { writer->sendCamera(42, 1, tooLarge, 2); });
    reject([&] { writer->sendCamera(42, 1, parts, 17); });
    reject([&] { writer->sendCamera(42, 1, nullptr, 1); });
    check(writer->sendCamera(42, 1, parts, 2) == wire::CameraTagSize + 6, "camera size");
    wire::Bytes actual;
    reader->receiveCamera(42, 1, [&](size_t n) { actual.resize(n); return actual.data(); });
    check(actual == wire::Bytes(data, data + 6), "borrowed camera fragments preserve byte order");
}

// Fixed v1 samples captured before splitting the encoder and decoder. A
// round trip alone would miss simultaneous layout changes on both ends.
void wireCompatibility() {
    const auto hex = [](const wire::Bytes &bytes) {
        const char digits[] = "0123456789abcdef";
        std::string text;
        for (const auto byte : bytes) {
            text += digits[byte >> 4];
            text += digits[byte & 15];
        }
        return text;
    };
    check(wire::subscribe({true, false}) == wire::Bytes{1, 0} &&
          wire::subscribe({true, false, true}, true, true) == wire::Bytes{1, 0, 7}, "subscription bytes");
    wire::SensorGroup sensor;
    sensor.frameId = 42;
    sensor.exposureSeconds = 1.25;
    sensor.sourceUs = 10000;
    const std::string sensorV1 = "2a00000000000000000000000000f43f1027000000000000000000000000000000000000";
    check(hex(wire::encodeSensor(sensor)) == sensorV1, "legacy sensor bytes");
    sensor.epoch = 7;
    check(hex(wire::encodeSensor(sensor)) == sensorV1 + "07000000", "epoch extension bytes");
    wire::Video video;
    video.frameId = 42;
    video.exposureSeconds = 1.25;
    video.captureUs = 10000;
    video.layers = {true, false, true};
    video.epoch = 7;
    check(hex(wire::videoHeader(video)) ==
        "2a00000000000000000000000000f43f102700000000000001001400000007000000", "video header bytes");
    check(hex(wire::nv12Header(ImageSet({}, 1.25, 42), {}, {true, false, true}, false)) ==
        "2a00000000000000000000000000f43f01000c0000000000000000000000000000000000000000000000000000"
        "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
        "0000000000000000000000000000000000000000000000000000000000000000000000000000", "NV12 input header bytes");
    RenderFrame result{};
    result.frameId = 42;
    result.exposureSeconds = 1.25;
    const std::string resultV1 =
        "2a00000000000000000000000000f43f0000000000000000000000000000000000000000000000000000000000"
        "00000000003f00000000000000000000000000000080bf000080bf000000000000000000000000000000000000"
        "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
        "01000000000000000000000080bf0000000000000000000000000000000000000000000000000000000000";
    check(hex(wire::encodeResult(result)) == resultV1, "legacy result bytes");
    result.hasScene = true;
    result.history.phase = HistoryPhase::Fading;
    result.history.idleSeconds = 22.5;
    result.scene.mode = SceneMode::Active;
    result.scene.cells = cv::Mat::zeros(sceneSize(), CV_8UC4);
    result.scene.cells.at<cv::Vec4b>(1, 3) = {0x12, 230, 20, 0};
    check(hex(wire::encodeResult(result)) == resultV1 +
        "010300000000000000008036400200000000000000630012e61400ffff", "scene extension bytes");
}

void cameraBatch() {
    CameraBatch batch;
    std::array<int, 4> calls{};
    for (int i = 0; i < 120; ++i) {
        const auto job = [&](int index) {
            ++calls[index];
            if (i % 5 == index)
                throw std::runtime_error("injected camera error");
        };
        if (i % 5 < 4)
            reject([&] { batch.run(job); });
        else
            batch.run(job);
        for (int n : calls)
            check(n == i + 1, "wait for every camera even on failure, then reuse workers");
    }
}

void protocol() {
    cameraBatch();
    wireCompatibility();
    cameraViews();
    rawProtocol();
    videoProtocol();
    auto native = rig();
    reject([&] { ServiceClient client("127.0.0.1:0", native); });
    reject([&] { ServiceClient client("no-port", native); });
    auto config = wire::analysisConfig(native, 640);
    auto masked = native;
    masked.cameras[Front].groundBottom = {.75f, .5f};
    const auto reduced = wire::decodeConfig(wire::encodeConfig(wire::analysisConfig(masked, 640)));
    const auto& lens = reduced.cameras[Front];
    check(lens.seesGround({100, 210}) && !lens.seesGround({500, 210}) && !lens.seesGround({100, 270}),
          "Vehicle occlusion limits must survive resizing and transport");
    masked.cameras[Front].groundBottom[0] = 1.01f;
    reject([&] { wire::encodeConfig(masked); });
    auto recording = config;
    recording.sceneMode = SceneMode::Observe;
    check(wire::decodeConfig(wire::encodeConfig(recording)).sceneMode == SceneMode::Observe,
          "analysis mode must survive configuration");
    auto encoded = wire::encodeConfig(config);
    const auto copy = wire::decodeConfig(encoded);
    check(wire::encodeConfig(copy) == encoded && copy.cameras[Left].mei.xi == .92f,
          "MEI, geometry or algorithm configuration lost");
    check(copy.cameras[0].size == cv::Size(640, 360) && copy.cameras[0].equidistant.fx == 175 &&
              copy.cameras[0].equidistant.cx == 319.5f && copy.cameras[Left].mei.cy == 179.5f,
          "scale lens intrinsics using pixel centers");
    encoded.pop_back();
    reject([&] { wire::decodeConfig(encoded); });
    auto original = cameras();
    auto data = wire::encodeInput(original, samples(), native.cameras, config.cameras);
    auto received = wire::decodeInput(data, config.cameras);
    check(received.images.frameId == original.frameId && received.images.exposureSeconds == original.exposureSeconds,
          "64-bit frame ID and exposure time");
    for (int i = 0; i < 4; ++i) {
        cv::Mat reference;
        cv::resize(original.bgr[i], reference, {640, 360}, 0, 0, cv::INTER_AREA);
        check(cv::norm(reference, received.images.bgr[i], cv::NORM_INF) == 0 &&
                  original.bgr[i].size() == cv::Size(1920, 1080),
              "only the analysis copy is resized");
    }
    check(received.telemetry.indicator.seconds == .1 && received.telemetry.blindM[0].valid &&
              !received.telemetry.blindM[1].valid && received.telemetry.avmButton.value,
          "individual signal clocks and validity");
    data.push_back(0);
    reject([&] { wire::decodeInput(data, config.cameras); });
    const auto full = wire::analysisConfig(native, 0);
    auto raw = wire::encodeInput(original, {}, native.cameras, full.cameras);
    auto exact = wire::decodeInput(raw, full.cameras);
    check(!original.bgr[0].isContinuous() && !cv::norm(original.bgr[0], exact.images.bgr[0], cv::NORM_INF),
          "packed transfer of padded camera rows");
    auto jpeg = wire::encodeInput(original, samples(), native.cameras, config.cameras, {false, false}, true);
    auto decoded = wire::decodeInput(jpeg, config.cameras);
    check(jpeg.size() < data.size() && !decoded.layers.wheels && !decoded.layers.underbody &&
              decoded.images.bgr[0].size() == cv::Size(640, 360), "compressed analysis input");
    Frames packets;
    auto request = wire::parseInput(jpeg.data(), jpeg.size(), config.cameras, packets);
    check(request.images.bgr[0].empty() && packets[0].data >= jpeg.data() &&
          packets[3].data + packets[3].total() == jpeg.data() + jpeg.size(), "JPEG views must alias the packet");
    reject([&] { wire::jpegHeader(original, {}, native.cameras, {}, false, packets); });
    jpeg.resize(jpeg.size() / 2);
    reject([&] { wire::decodeInput(jpeg, config.cameras); });
    auto custom = config;
    custom.sceneMode = SceneMode::Observe;
    const auto version = wire::encodeConfig(custom).size();
    custom.vehicle.grid.width = 320;
    custom.vehicle.grid.height = 400;
    custom.vehicle.grid.pixelsPerMetre = 32;
    custom.vehicle.ground.mountInsetM = .2f;
    custom.vehicle.outlineM = {{{2.4, 0}}, {{0, 1}}, {{-2.4, 0}}, {{0, -1}}};
    auto profilePacket = wire::encodeConfig(custom);
    auto profile = wire::decodeConfig(profilePacket);
    check(wire::encodeConfig(profile) == profilePacket && profile.vehicle.grid == custom.vehicle.grid &&
              profile.vehicle.ground == custom.vehicle.ground && profile.vehicle.outlineM == custom.vehicle.outlineM,
          "metric grid, projection policy and footprint survive transport");
    profilePacket.at(version) = 2;
    reject([&] { wire::decodeConfig(profilePacket); });
    profilePacket.at(version) = 1;
    profilePacket.pop_back();
    reject([&] { wire::decodeConfig(profilePacket); });
    Processor other(profile);
    auto display = other.processForDisplay(received.images, received.telemetry, {true, true, true});
    const auto bytesForProfile = wire::encodeResult(display);
    const auto decodedProfile = wire::decodeResult(bytesForProfile, profile.vehicle, original, {true, true, true});
    check(decodedProfile.grid == custom.vehicle.grid && decodedProfile.bird.size() == cv::Size(320, 400) &&
              decodedProfile.scene.cells.size() == cv::Size(80, 100) &&
              wire::encodeResult(decodedProfile) == bytesForProfile,
          "result dimensions and sparse scene follow the negotiated profile");
    reject([&] { wire::decodeResult(bytesForProfile, config.vehicle, original, {true, true, true}); });
    Processor processor(config);
    auto result = processor.processForDisplay(received.images, received.telemetry);
    check(result.vehicle.valid && !result.vehicle.turn && result.alerts.blindLeft &&
              result.parking.automatic.trigger == ParkingTrigger::Reverse && result.parking.sonar.size() == 1 &&
              !result.dynamicTrack.empty() && result.underbody.cols == result.underbodyArea.width * 2,
          "parking state and detailed terrain");
    received.images.exposureSeconds += .4;
    auto stale = processor.processForDisplay(received.images, received.telemetry, {false, false});
    check(!stale.vehicle.valid && !stale.pose.valid, "stale signals must invalidate pose");
    cv::randu(result.underbodyKnown, 0, 255);
    cv::threshold(result.underbodyKnown, result.underbodyKnown, 128, 255, cv::THRESH_BINARY);
    const auto lossy = wire::encodeResult(result, [](const cv::Mat &image, wire::Bytes &out) {
        check(cv::imencode(".jpg", image, out), "test color encoding");
    });
    const auto compressedResult = wire::decodeResult(lossy, config.vehicle, original);
    check(compressedResult.bird.size() == result.bird.size() &&
          compressedResult.underbody.size() == result.underbody.size() &&
          cv::norm(compressedResult.underbodyKnown, result.underbodyKnown, cv::NORM_INF) == 0,
          "lossless binary mask and compressed layers");
    result.alerts.moving.emplace_back(3, 5, 12, 13);
    auto bytes = wire::encodeResult(result);
    auto restored = wire::decodeResult(bytes, config.vehicle, original);
    check(wire::encodeResult(restored) == bytes && restored.alerts.moving == result.alerts.moving,
          "all display fields round trip");
    reject([&] { wire::decodeResult(bytes, config.vehicle, original, {false, true}); });
    auto extended = result;
    extended.hasScene = true;
    extended.history.phase = HistoryPhase::Fading;
    extended.history.idleSeconds = 22.5;
    extended.scene.mode = SceneMode::Active;
    extended.scene.invalid = 8;
    extended.scene.cells = cv::Mat::zeros(sceneSize(), CV_8UC4);
    extended.scene.cells.at<cv::Vec4b>(10, 12) = {0x12, 230, 20, 0};
    extended.scene.cells.at<cv::Vec4b>(127, 95) = {0, 0, 0, 255};
    auto packet = wire::encodeResult(extended);
    const RenderLayers all(true, true, true);
    auto scene = wire::decodeResult(packet, config.vehicle, original, all);
    check(scene.hasScene && scene.history.idleSeconds == 22.5 && scene.history.phase == HistoryPhase::Fading &&
          scene.scene.invalid == 8 && !cv::norm(extended.scene.cells, scene.scene.cells, cv::NORM_INF),
          "lossless ordered scene cells and core clock");
    reject([&] { wire::decodeResult(packet, config.vehicle, original); });
    reject([&] { wire::decodeResult(bytes, config.vehicle, original, all); });
    packet.pop_back();
    reject([&] { wire::decodeResult(packet, config.vehicle, original, all); });
    extended.scene.invalid = 1;
    reject([&] { wire::encodeResult(extended); });
    ++original.frameId;
    reject([&] { wire::decodeResult(bytes, config.vehicle, original); });
    --original.frameId;
    original.exposureSeconds += .01;
    reject([&] { wire::decodeResult(bytes, config.vehicle, original); });
    original.bgr[2] = cv::Mat(640, 480, CV_8UC3);
    reject([&] { wire::encodeInput(original, {}, native.cameras, config.cameras); });
}

void boardStream(const std::string &address, const std::string &path, bool nvdec) {
    CoreConfig config;
    config.cameras = readRig(path);
    auto mismatch = config;
    mismatch.vehicle.wheelbaseM += .1;
    reject([&] { BoardClient wrong(address, mismatch, {}); });
    for (int session = 0; session < 2; ++session) {
        BoardClient client(address, config, {false, false, session == 1}, nvdec ? 0 : -1);
        BoardFrame frame;
        bool sawLayers = false;
        for (int i = 0; i < 12; ++i) {
            check(client.next(frame, {i >= 2, i >= 2, session == 1}), "early stream end");
            check(frame.result.hasScene == bool(session), "board acknowledged the requested scene layer");
            check(frame.epoch == unsigned(i / 6), "file loop generation");
            if (i == 6)
                check(frame.result.pose.xM == 0 && frame.result.wheelAngleRad == 0,
                      "file loop must not inherit odometry");
            check(frame.images.frameId == unsigned(i) && frame.result.frameId == unsigned(i) &&
                  std::abs(frame.images.exposureSeconds - i / 30.) < 1e-6 &&
                  frame.images.exposureSeconds == frame.result.exposureSeconds &&
                  frame.result.vehicle.gear == (i % 6 < 3 ? 'R' : 'D'), "frame, exposure and vehicle pairing");
            for (int side = 0; side < 4; ++side) {
                check(bool(frame.gpu) == nvdec && frame.images.bgr[side].empty() == nvdec, "unexpected decoder");
                const auto image = nvdec ? frame.gpu.cameras[side].downloadBgr() : frame.images.bgr[side];
                const auto expected = (40 + 35 * side + 3 * (i % 6) - 16) * 255. / 219.;
                check(image.size() == cv::Size(320, 180) &&
                      std::abs(image.at<cv::Vec3b>(0, 0)[1] - expected) < 2, "camera order or stale pixels");
            }
            if (i < 2)
                check(frame.result.bird.empty() && frame.result.underbody.empty(), "unrequested layers");
            if (!frame.result.bird.empty() && !frame.result.underbody.empty())
                sawLayers = true;
        }
        check(sawLayers && !client.next(frame, {}), "layer change or missing end marker");
    }
}

void hilStream(const std::string &address, const std::string &path) {
    CoreConfig config;
    config.cameras = readRig(path);
    BoardClient client(address, config, {false, false});
    BoardFrame frame;
    std::uint64_t previous = 0;
    std::int64_t source = 0;
    int count = 0;
    while (client.next(frame, {false, false})) {
        const auto id = frame.images.frameId;
        check(frame.epoch == id / 3, "HIL epoch was lost");
        if (count && previous / 3 != id / 3)
            check(frame.result.pose.xM == 0 && frame.result.wheelAngleRad == 0, "HIL loop history was retained");
        check(id > previous && frame.result.frameId == id && frame.sourceUs > source &&
              std::abs(frame.result.exposureSeconds - id / 30.) < 1e-6 &&
              frame.result.vehicle.gear == (id % 2 ? 'R' : 'D'), "HIL camera and signal pairing");
        for (int side = 0; side < 4; ++side) {
            const int expected = 45 + 40 * side + 10 * (id % 2);
            const auto &image = frame.images.bgr[side];
            check(image.size() == cv::Size(320, 180) && std::abs(image.at<cv::Vec3b>(50, 50)[1] - expected) < 4,
                  "HIL camera order or stale image");
        }
        ++count;
        previous = id;
        source = frame.sourceUs;
    }
    check(count >= 2 && count <= 8, "missing HIL groups");
}

void service(const std::string &address) {
    const auto config = rig();
    auto images = cameras();
    ServiceClient client(address, config, 640);
    const auto samplesAtStart = samples();
    RenderFrame first;
    for (int i = 0; i < 2; ++i) {
        auto frame = images;
        const auto start = client.process(frame, samplesAtStart, {false, false});
        check(start.pose.valid && start.pose.xM == 0 && start.bird.empty() && start.underbody.empty() && start.parking.triggerChanged,
              "new session starts with clean history and no optional images");
        ++frame.frameId;
        frame.exposureSeconds += .05;
        auto next = client.process(frame, samplesAtStart);
        check(!next.parking.triggerChanged && !next.underbody.empty(), "continued history and view switching");
        check(next.pose.valid && next.pose.xM < 0 && next.pose.yawRad > 0, "remote reverse odometry");
        if (!i)
            first = next;
        else
            check(wire::encodeResult(first) == wire::encodeResult(next), "repeat after reconnect differs");
        if (i) {
            frame.exposureSeconds += .05;
            reject([&] { client.process(frame, samplesAtStart); }); // Same sequence number.
        }
        client.reset();
    }
    auto nv12 = rawCameras();
    Processor reference(wire::analysisConfig(config, 640));
    for (int i = 0; i < 5; ++i) {
        const RenderLayers layers(true, true, i % 2 == 0);
        const auto result = client.process(nv12, samplesAtStart, layers);
        check(result.hasScene == layers.scene, "service layer negotiation");
        auto reduced = nv12;
        reduced.nv12 = wire::prepareNv12(nv12, config.cameras, reference.panorama().rig());
        check(wire::encodeResult(reference.processForDisplay(reduced, samplesAtStart, layers)) ==
                  wire::encodeResult(result), "NV12 client/server parity after slot reuse");
        nv12.exposureSeconds += .03;
        ++nv12.frameId;
    }
    client.reset();
    ServiceClient compressed(address, config, 480, true);
    const auto result = compressed.process(images, samplesAtStart, {false, true});
    check(result.bird.empty() && !result.underbodyKnown.empty() && result.vehicle.gear == 'R',
          "compressed camera session after bad client");
    compressed.reset();

    // More requests than the service's three slots, with alternating views.
    ServiceClient pipe(address, config, 640, true, true);
    reject([&] { pipe.receive(); });
    auto encoded = wire::encodeInput(images, samplesAtStart, config.cameras,
                                     wire::analysisConfig(config, 640).cameras, {}, true);
    Frames packets;
    wire::parseInput(encoded.data(), encoded.size(), wire::analysisConfig(config, 640).cameras, packets);
    for (unsigned i = 0; i < ServiceClient::MaxPending; ++i) {
        ImageSet group({}, images.exposureSeconds + i * .01, images.frameId + i);
        pipe.submit(group, samplesAtStart, {bool(i % 2), bool(i % 3)}, &packets);
    }
    reject([&] { pipe.submit(images, samplesAtStart, {}); });
    check(pipe.pending() == ServiceClient::MaxPending, "bounded queue");
    for (unsigned i = 0; i < ServiceClient::MaxPending; ++i) {
        const auto frame = pipe.receive();
        check(frame.frameId == images.frameId + i && !frame.bird.empty() == bool(i % 2) &&
              !frame.underbody.empty() == bool(i % 3), "ordered reply and requested layers");
    }
    check(!pipe.pending(), "drained pipeline");
    pipe.submit(images, samplesAtStart, {}, &packets);
    pipe.reset();
    check(!pipe.pending(), "reset must discard outstanding frames");
}
} // namespace

int main(int argc, char **argv) {
    try {
        cv::setNumThreads(2);
        if (argc == 4 && std::string(argv[3]) == "--hil")
            hilStream(argv[1], argv[2]);
        else if (argc == 3 || (argc == 4 && std::string(argv[3]) == "--nvdec"))
            boardStream(argv[1], argv[2], argc == 4);
        else if (argc == 2)
            service(argv[1]);
        else
            protocol();
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
