#include "AvmApplication.h"
#include "app/AvmBackend.h"
#ifdef OSV_AVM_DEMO
#include "DemoSource.h"
#endif
#include "platform/sdl/AlertTone.h"
#include "DiagnosticFrame.h"
#include "CalibrationProjection.h"
#include "adapters/avm/RigCalibration.h"
#include "adapters/avm/CalibrationSession.h"
#include "adapters/avm/VehicleConfig.h"
#include "adapters/avm/Recorder.h"
#include "adapters/avm/VehicleInput.h"
#include "adapters/avm/FrameSource.h"
#include "adapters/avm/VideoOutput.h"
#include "avm/ParkingMode.h"
#include "avm/Processor.h"
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>

namespace avm {
namespace {
const char help[] =
    "osv-avm ["
#ifdef OSV_AVM_DEMO
    "--demo | "
#endif
    R"(--replay DIRECTORY [--loop] | --input FRONT RIGHT REAR LEFT --calibration rig.json]
  --input-format nv12          raw NV12 files or V4L2 cameras (default 30 FPS)
  --telemetry vehicle.csv | --can IFACE --can-map map.json | --can-replay frames.txt --can-map map.json
  --vehicle-config vehicle.json   vehicle geometry, sensors, algorithms and file paths
  --online-calibration off|monitor|candidate|auto  [--calibration-output new.json]
  --calibration-reference scene.bin | --calibration-reference-output new-scene.bin
  --view auto|bird|orbit-{front,right,rear,left}|front|right|rear|left|split-SIDE|split-orbit-SIDE|wide-SIDE|terrain
  --guides off|static|dynamic   --azimuth DEGREES   --elevation DEGREES   --lane-speed KM/H
  --controls cues.txt           timed lines with seconds, view, guides, relative azimuth in degrees
  --frames N  --fps N  --events status.jsonl  --output display.avi  --snapshot last.png
  --record DIR  --segment-seconds N  --capacity-mb N  --audio
  --capture-standard auto|pal|ntsc  --video-out /dev/videoN  --output-standard auto|pal|ntsc
  --output-size WIDTHxHEIGHT
)";
double parseNumber(const std::string &s, double min, double max) {
    size_t end = 0;
    double value = std::stod(s, &end);
    if (end != s.size() || !std::isfinite(value) || value < min || value > max)
        throw std::invalid_argument("Invalid numeric option: " + s);
    return value;
}
int parseInteger(const std::string &s, int min, int max) {
    double value = parseNumber(s, min, max);
    if (value != std::floor(value))
        throw std::invalid_argument("Expected integer: " + s);
    return int(value);
}
Guides parseGuideMode(const std::string &s) {
    if (s == "dynamic")
        return Guides::Dynamic;
    if (s == "static")
        return Guides::Static;
    if (s == "off")
        return Guides::Off;
    throw std::invalid_argument("Unknown guidelines: " + s);
}
struct Options {
    CalibrationOptions online;
    std::vector<std::string> inputs;
    CameraFormat format = CameraFormat::Bgr;
    std::string calibration, csv, bus, canMap, canReplay, output, snapshot, events, controls, record, port,
        replay, vehicleConfig;
    std::string inputStd = "auto", outputStd = "auto";
    bool withAudio = false, demo = false, loop = false;
    int frames = 0, capacity = 32000;
    double rate = 0, segment = 60, azimuth = 0, elevation = 34, laneSpeed = 0;
    View manual;
    Guides guides = Guides::Dynamic;
    cv::Size portSize;
};
Options parseOptions(int argc, char **argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto value = [&]() -> std::string {
            if (++i >= argc)
                throw std::invalid_argument("Missing value for " + arg);
            return argv[i];
        };
        if (arg == "--input")
            for (int c = 0; c < 4; ++c)
                o.inputs.push_back(value());
        else if (arg == "--input-format") {
            if (value() != "nv12")
                throw std::invalid_argument("Expected --input-format nv12");
            o.format = CameraFormat::Nv12;
        } else if (arg == "--demo")
            o.demo = true;
        else if (arg == "--replay")
            o.replay = value();
        else if (arg == "--loop")
            o.loop = true;
        else if (arg == "--calibration")
            o.calibration = value();
        else if (arg == "--online-calibration")
            o.online.mode = value();
        else if (arg == "--calibration-output")
            o.online.output = value();
        else if (arg == "--calibration-reference")
            o.online.reference = value();
        else if (arg == "--calibration-reference-output")
            o.online.referenceOutput = value();
        else if (arg == "--vehicle-config")
            o.vehicleConfig = value();
        else if (arg == "--telemetry")
            o.csv = value();
        else if (arg == "--can")
            o.bus = value();
        else if (arg == "--can-map")
            o.canMap = value();
        else if (arg == "--can-replay")
            o.canReplay = value();
        else if (arg == "--output")
            o.output = value();
        else if (arg == "--snapshot")
            o.snapshot = value();
        else if (arg == "--events")
            o.events = value();
        else if (arg == "--controls")
            o.controls = value();
        else if (arg == "--record")
            o.record = value();
        else if (arg == "--video-out")
            o.port = value();
        else if (arg == "--capture-standard")
            o.inputStd = value();
        else if (arg == "--output-standard")
            o.outputStd = value();
        else if (arg == "--output-size") {
            auto s = value();
            auto k = s.find('x');
            if (k == s.npos)
                throw std::invalid_argument("Expected WIDTHxHEIGHT");
            o.portSize = {parseInteger(s.substr(0, k), 2, 8192), parseInteger(s.substr(k + 1), 2, 8192)};
        } else if (arg == "--view")
            o.manual = parseView(value());
        else if (arg == "--guides")
            o.guides = parseGuideMode(value());
        else if (arg == "--azimuth")
            o.azimuth = parseNumber(value(), -3600, 3600);
        else if (arg == "--elevation")
            o.elevation = parseNumber(value(), 12, 78);
        else if (arg == "--lane-speed")
            o.laneSpeed = parseNumber(value(), 1, 250);
        else if (arg == "--frames")
            o.frames = parseInteger(value(), 1, 1000000000);
        else if (arg == "--fps")
            o.rate = parseNumber(value(), 1, 240);
        else if (arg == "--segment-seconds")
            o.segment = parseNumber(value(), 0.1, 86400);
        else if (arg == "--capacity-mb")
            o.capacity = parseInteger(value(), 17, 32000);
        else if (arg == "--headless")
            continue; // Existing batch invocations already specify this.
        else if (arg == "--audio")
            o.withAudio = true;
        else
            throw std::invalid_argument("Unknown option: " + arg);
    }
    o.online.validate(true);
    for (const auto &s : {o.inputStd, o.outputStd})
        if (s != "auto" && s != "pal" && s != "ntsc")
            throw std::invalid_argument("Unknown video standard: " + s);
    if (!o.replay.empty()) {
        if (o.demo || !o.inputs.empty() || !o.calibration.empty())
            throw std::invalid_argument("Choose a replay directory or separate camera inputs");
        o.inputs = FrameSource::replayPaths(o.replay, o.format);
        o.calibration = o.replay + "/calibration.json";
        if (o.csv.empty() && o.bus.empty() && o.canReplay.empty())
            o.csv = o.replay + "/vehicle.csv";
    }
    if (o.demo && (!o.inputs.empty() || o.format == CameraFormat::Nv12))
        throw std::invalid_argument("Choose demo or camera inputs");
    if (!o.demo && o.inputs.empty())
        throw std::invalid_argument("Missing camera source. See --help for available inputs");
    if (o.demo && !o.calibration.empty())
        throw std::invalid_argument("--demo uses its own camera calibration");
    if (o.portSize.empty())
        o.portSize = o.outputStd == "pal"
                         ? cv::Size(720, 576)
                         : (o.outputStd == "ntsc" ? cv::Size(720, 480) : cv::Size(1280, 720));
    if (o.portSize.width % 2 || o.portSize.height % 2)
        throw std::invalid_argument("Packed video dimensions must be even");
    return o;
}
struct Cue {
    double time;
    View view;
    Guides guides;
    double yaw;
};
std::vector<Cue> readCues(const std::string &path) {
    std::vector<Cue> cues;
    if (path.empty())
        return cues;
    std::ifstream f(path);
    if (!f)
        throw std::runtime_error("Cannot read control cues");
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream in(line);
        std::string t, v, g, y, extra;
        if (!(in >> t >> v >> g >> y) || in >> extra)
            throw std::runtime_error("Invalid control cue");
        Cue cue{parseNumber(t, 0, 1e9), parseView(v), parseGuideMode(g), parseNumber(y, -3600, 3600)};
        if (!cues.empty() && cue.time < cues.back().time)
            throw std::runtime_error("Unordered control cues");
        cues.push_back(cue);
    }
    return cues;
}
} // namespace
int runAvm(int argc, char **argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "--help") {
            std::cout << help;
            return 0;
        }
        auto opt = parseOptions(argc, argv);
        auto profile = readVehicleConfig(opt.vehicleConfig);
        auto &config = profile.core;
        if (opt.canMap.empty())
            opt.canMap = profile.canMap;
        if (opt.laneSpeed > 0)
            config.assistance.laneSpeedKmh = opt.laneSpeed;
        if (opt.calibration.empty())
            opt.calibration = profile.calibration;
        if (!opt.demo && opt.calibration.empty())
            throw std::invalid_argument("Four inputs require camera calibration");
        cv::setNumThreads(std::min(4, std::max(1, cv::getNumberOfCPUs())));
        const auto &geometry = config.vehicle;
        std::unique_ptr<ImageSource> source;
        profile.verifyOverride(profile.canMap, opt.canMap);
        if (opt.demo) {
#ifdef OSV_AVM_DEMO
            config.cameras = demoRig(geometry);
            source.reset(new DemoSource(config.cameras, opt.rate));
#else
            throw std::invalid_argument("This build excludes the AVM demo");
#endif
        } else {
            profile.verifyOverride(profile.calibration, opt.calibration);
            config.cameras = readRig(opt.calibration);
            source.reset(new FrameSource(config.cameras, opt.inputs, opt.inputStd, opt.rate, opt.format));
        }
        if (opt.loop && (opt.demo || source->live() || source->still() || !opt.bus.empty()))
            throw std::invalid_argument("--loop requires recorded video and offline vehicle signals");
        if (!opt.frames && (opt.demo || source->still()))
            opt.frames = 1;
        VehicleInput signals(opt.csv, opt.canMap, opt.bus, opt.canReplay);
        const auto cues = readCues(opt.controls);
        const Cue initialControls{0, opt.manual, opt.guides, opt.azimuth};
        const auto applyCue = [&opt](const Cue &cue) {
            opt.manual = cue.view;
            opt.guides = cue.guides;
            opt.azimuth = cue.yaw;
        };
        size_t nextCue = 0;
        CalibrationSession calibration(config, opt.online, true);
        const auto backend = applicationRemapBackend();
        Processor processor(config, backend);
        CalibrationProjection projection(config, backend);
        DiagnosticFrame display(config);
        AlertTone sound;
        if (opt.withAudio && !sound.open())
            std::cerr << "AVM audio unavailable\n";
        std::unique_ptr<Recorder> recorder;
        if (!opt.record.empty())
            recorder.reset(
                new Recorder(opt.record, source->fps(), opt.segment, uint64_t(opt.capacity) * 1000000));
        std::unique_ptr<VideoOutput> port;
        if (!opt.port.empty())
            port.reset(new VideoOutput(opt.port, opt.outputStd, opt.portSize));
        cv::VideoWriter output;
        if (!opt.output.empty() && !output.open(opt.output, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'),
                                                source->fps(), {1280, 720}))
            throw std::runtime_error("Cannot open display recording: " + opt.output);
        std::ofstream events;
        if (!opt.events.empty()) {
            events.open(opt.events);
            if (!events)
                throw std::runtime_error("Cannot open event output");
        }
        ImageSet images{};
        cv::Mat image;
        int count = 0;
        enum class AvmOverride { None, Bird };
        auto avmOverride = AvmOverride::None;
        double lapStart = 0, lastTime = -1;
        const bool offlineReplay = !opt.demo && !source->live() && opt.bus.empty() && opt.port.empty();
        const auto framePeriod = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1. / source->fps()));
        while (!opt.frames || count < opt.frames) {
            if (!source->read(images)) {
                if (!opt.loop || !count)
                    break;
                source->rewind();
                if (!source->read(images))
                    throw std::runtime_error("Empty video replay");
                signals.rewind();
                calibration.reset();
                projection.reset(processor);
                processor.reset();
                nextCue = 0;
                if (!cues.empty())
                    applyCue(initialControls);
                avmOverride = AvmOverride::None;
                lapStart = lastTime + 1 / source->fps();
            }
            const double time = images.exposureSeconds;
            lastTime = lapStart + time;
            const auto tick = std::chrono::steady_clock::now();
            auto telemetry = signals.sampleAt(time, source->captureEpochSeconds());
#ifdef OSV_AVM_DEMO
            if (opt.demo && !signals.configured())
                telemetry = DemoSource::vehicleSignals(time);
#endif
            projection.observe(calibration, processor, images, telemetry);
            if (recorder && images.isNv12())
                images = images.asBgr();
            const auto result = processor.process(images, telemetry);
            const auto &v = result.vehicle;
            const auto &parking = result.parking;
            const auto &warnings = result.alerts;
            if (!v.valid || parking.automatic.trigger == ParkingTrigger::Reverse ||
                parking.automatic.view.mode == Mode::Standby)
                avmOverride = AvmOverride::None;
            else if (parking.buttonPressed)
                avmOverride = avmOverride == AvmOverride::Bird ? AvmOverride::None : AvmOverride::Bird;
            while (nextCue < cues.size() && cues[nextCue].time <= time + 1e-7)
                applyCue(cues[nextCue++]);
            const View automatic = avmOverride == AvmOverride::Bird ? View(Mode::Bird) : parking.automatic.view;
            const View view = opt.manual.mode == Mode::Auto ? automatic : opt.manual;
            projection.prepare(calibration.pending(), view);
            if (port || output.isOpened() || !opt.snapshot.empty())
                image = display.composeFrame(processor.panorama(), result, view, opt.guides,
                                             opt.azimuth * Pi / 180, opt.elevation * Pi / 180);
            const bool sounded = opt.withAudio && sound.play(warnings.audible(), lastTime);
            if (port)
                port->send(image);
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tick).count();
            if (output.isOpened())
                output.write(image);
            if (recorder)
                recorder->append(images.bgr, v, lastTime);
            if (events.is_open()) {
                events << std::fixed << std::setprecision(6) << "{\"frame\":" << count << ",\"time\":" << lastTime
                       << ",\"view\":\"" << viewName(view) << "\",\"gear\":\"" << v.gear << "\",\"valid\":" << v.valid
                       << ",\"speed\":" << v.speed << ",\"steer\":" << v.steering
                       << ",\"wheel\":" << result.wheelAngleRad << ",\"poseXM\":" << result.pose.xM
                       << ",\"poseYM\":" << result.pose.yM << ",\"yawRad\":" << result.pose.yawRad
                       << ",\"buttonPressed\":" << parking.buttonPressed << ",\"guides\":" << int(opt.guides)
                       << ",\"underbodyKnown\":" << display.knownUnderbody(result)
                       << ",\"moving\":" << warnings.moving.size() << ",\"lane\":" << warnings.lane
                       << ",\"blindLeft\":" << warnings.blindLeft << ",\"blindRight\":" << warnings.blindRight
                       << ",\"audioQueued\":" << sounded << ",\"processingMs\":" << ms;
                if (!calibration.event().empty())
                    events << ",\"calibration\":" << calibration.event();
                events << "}\n";
            }
            ++count;
            // Fast file playback can exhaust the validation window before the
            // projection worker finishes. Give it only the unused frame time.
            if (offlineReplay && calibration.pending())
                projection.waitForReplay(tick + framePeriod);
        }
        if (recorder)
            recorder->finish();
        if (!count)
            throw std::runtime_error("No complete four-camera frames");
        if (!opt.snapshot.empty() && !image.empty() && !cv::imwrite(opt.snapshot, image))
            throw std::runtime_error("Failed to write snapshot");
        if (events.is_open()) {
            events.close();
            if (!events)
                throw std::runtime_error("Event output write failed");
        }
        std::cout << "Processed " << count << " synchronized frame sets at source rate " << source->fps()
                  << " fps\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "OpenSurroundView AVM: " << e.what() << '\n';
        return 1;
    }
}
} // namespace avm
