#include "adapters/avm/FrameSource.h"
#include "adapters/avm/RigCalibration.h"
#include "adapters/avm/VehicleConfig.h"
#include "adapters/avm/VehicleInput.h"
#include "app/AvmBackend.h"
#include "adapters/transport/ServiceClient.h"
#include "adapters/transport/BoardClient.h"
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <thread>

namespace {
using namespace avm;
using Clock = std::chrono::steady_clock;

struct Timing {
    std::vector<double> samples;

    void record(Clock::time_point start) {
        samples.push_back(std::chrono::duration<double, std::milli>(Clock::now() - start).count());
    }
    void report(const char *name) {
        // Lazy terrain and view maps are built on first use. Still check the first image.
        std::cout << name << " first_ms=" << samples.front();
        if (samples.size() > 1) {
            std::sort(samples.begin() + 1, samples.end());
            const auto n = samples.size() - 1;
            std::cout << " mean_ms=" << std::accumulate(samples.begin() + 1, samples.end(), 0.) / n
                      << " p50_ms=" << samples[1 + (n - 1) / 2] << " p95_ms=" << samples[n - n / 20]
                      << " p99_ms=" << samples[n - n / 100]
                      << " over_33ms=" << std::count_if(samples.begin() + 1, samples.end(),
                                                        [](double ms) { return ms > 1000. / 30; });
        }
        std::cout << '\n';
    }
};

struct Run {
    Processor processor;
    FrameResult result;
    cv::Mat single, wide, atlas;
    Timing core, views;

    Run(const CoreConfig &config, std::shared_ptr<RemapBackend> backend) : processor(config, backend) {}

    void process(const ImageSet &images, const VehicleSignals &signals, bool extraViews) {
        const auto start = Clock::now();
        result = processor.process(images, signals);
        core.record(start);
        if (extraViews) {
            auto &p = processor.panorama();
            const auto viewStart = Clock::now();
            single = p.single(Front, false, &images.bgr, {960, 600});
            wide = p.single(Rear, true, &images.bgr, {960, 600});
            atlas = p.atlas();
            views.record(viewStart);
        }
    }
};

void compare(const Run &cpu, const Run &device) {
    const auto &a = cpu.result, &b = device.result;
    const auto frame = std::to_string(a.frameId);
    const auto check = [&](const char *name, const cv::Mat &ref, const cv::Mat &actual) {
        if (ref.empty() && actual.empty())
            return;
        const auto diff = cv::norm(ref, actual, cv::NORM_INF);
        if (diff)
            throw std::runtime_error("Frame " + frame + " " + name + " max error " + std::to_string(diff));
    };
    check("bird", a.bird, b.bird);
    check("coverage", a.coverage, b.coverage);
    check("terrain", a.terrain, b.terrain);
    check("known", a.terrainKnown, b.terrainKnown);
    check("scene", a.scene.cells, b.scene.cells);
    if (a.scene.invalid != b.scene.invalid || a.history.phase != b.history.phase ||
        a.history.idleSeconds != b.history.idleSeconds)
        throw std::runtime_error("Frame " + frame + " scene state differs");
    check("single", cpu.single, device.single);
    check("wide", cpu.wide, device.wide);
    check("atlas", cpu.atlas, device.atlas);
    if (a.alerts.moving != b.alerts.moving || a.alerts.lane != b.alerts.lane ||
        a.alerts.blindLeft != b.alerts.blindLeft || a.alerts.blindRight != b.alerts.blindRight ||
        a.alerts.proximity != b.alerts.proximity || a.parking.automatic.trigger != b.parking.automatic.trigger ||
        a.parking.automatic.view.mode != b.parking.automatic.view.mode ||
        a.parking.automatic.view.side != b.parking.automatic.view.side)
        throw std::runtime_error("Frame " + frame + " alerts or parking view differ");
}
// Compare both policies on exactly the same pair of motion-compensated
// ground cells. Exclude dynamic, elevated and ambiguous multi-donor cells.
struct SwitchCounts {
    cv::Mat previous;
    VehiclePose pose;
    double last = -1;
    uint64_t pairs = 0, instantaneous = 0, stabilized = 0;

    void add(const RenderFrame &frame, const cv::Mat &raw) {
        if (raw.empty())
            return;
        cv::Mat current = cv::Mat::zeros(raw.size(), CV_8UC2);
        for (int y = 0; y < raw.rows; ++y)
            for (int x = 0; x < raw.cols; ++x) {
                const auto v = frame.scene.cells.at<cv::Vec4b>(y, x);
                const int a = raw.at<uchar>(y, x), b = v[0] >> 4;
                if (a && b && !(a & (a - 1)) && !(b & (b - 1)) && !v[2] && !v[3])
                    current.at<cv::Vec2b>(y, x) = {uchar(a), uchar(b)};
            }
        if (!previous.empty() && pose.valid && frame.pose.valid && frame.exposureSeconds - last <= .5) {
            const double dx = frame.pose.xM - pose.xM, dy = frame.pose.yM - pose.yM;
            const double c = std::cos(pose.yawRad), s = std::sin(pose.yawRad);
            Motion motion;
            motion.x = c * dx + s * dy;
            motion.y = -s * dx + c * dy;
            motion.yaw = frame.pose.yawRad - pose.yawRad;
            cv::Mat aligned;
            cv::warpAffine(previous, aligned, sceneTransform(previousToCurrent(motion)), raw.size(), cv::INTER_NEAREST);
            for (int y = 0; y < raw.rows; ++y)
                for (int x = 0; x < raw.cols; ++x) {
                    const auto a = aligned.at<cv::Vec2b>(y, x), b = current.at<cv::Vec2b>(y, x);
                    if (!a[0] || !b[0])
                        continue;
                    ++pairs;
                    instantaneous += a[0] != b[0];
                    stabilized += a[1] != b[1];
                }
        }
        previous = current;
        pose = frame.pose;
        last = frame.exposureSeconds;
    }
};

// Same boundary as the board publisher. Decode before measuring, inspect
// diagnostics afterwards, and charge deferred work to the full call.
void benchmarkScene(FrameSource &source, VehicleInput &input, const CoreConfig &config, int limit) {
    const auto begin = Clock::now();
    Processor processor(config, applicationRemapBackend());
    Timing ready, post, total;
    SwitchCounts switches;
    const auto setup = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
    ImageSet images;
    int count = 0;
    uint64_t seams = 0, moving = 0, elevated = 0, known = 0, bodyPixels = 0, bytes = 0;
    const auto footprint = carFootprint(config.vehicle);
    const auto outline = outlineMask(config.vehicle, config.terrainDetail == TerrainDetail::NearVehicle ? 2 : 1);
    const auto outlinePixels = outline.empty() ? 0 : cv::countNonZero(outline);
    while ((!limit || count < limit) && source.read(images)) {
        const auto color = images.asBgr();
        const auto signals = input.sampleAt(images.exposureSeconds);
        RenderFrame result;
        Clock::time_point published;
        const auto start = Clock::now();
        processor.publishForDisplay(color, signals, {false, true, true}, [&](RenderFrame frame) {
            published = Clock::now();
            result = std::move(frame);
        }, true);
        const auto end = Clock::now();
        ready.samples.push_back(std::chrono::duration<double, std::milli>(published - start).count());
        post.samples.push_back(std::chrono::duration<double, std::milli>(end - published).count());
        total.samples.push_back(std::chrono::duration<double, std::milli>(end - start).count());
        switches.add(result, processor.panorama().instantaneousDonors());
        if (!result.scene.cells.empty()) {
            cv::Mat channel;
            cv::extractChannel(result.scene.cells, channel, 0);
            seams += cv::countNonZero(channel);
            cv::extractChannel(result.scene.cells, channel, 2);
            elevated += cv::countNonZero(channel);
            cv::extractChannel(result.scene.cells, channel, 3);
            moving += cv::countNonZero(channel);
        }
        const auto scale = result.underbody.cols / result.underbodyArea.width;
        const cv::Rect crop((footprint.tl() - result.underbodyArea.tl()) * scale, footprint.size() * scale);
        if (outline.empty()) {
            known += cv::countNonZero(result.underbodyKnown(crop));
            bodyPixels += crop.area();
        } else {
            known += cv::countNonZero(result.underbodyKnown(crop) & outline);
            bodyPixels += outlinePixels;
        }
        const auto packet = wire::encodeResult(result);
        result.hasScene = false;
        bytes += packet.size() - wire::encodeResult(result).size();
        ++count;
    }
    if (!count || (limit && count < limit))
        throw std::runtime_error("Replay did not contain enough frames");
    std::cout << std::fixed << std::setprecision(3) << "frames=" << count << " threads=" << cv::getNumThreads()
              << " setup_ms=" << setup << " seam_cells=" << seams << " elevated_cells=" << elevated
              << " motion_cells=" << moving << " observed_percent=" << (bodyPixels ? 100. * known / bodyPixels : 0.)
              << " scene_bytes_per_frame=" << double(bytes) / count << '\n';
    if (switches.pairs)
        std::cout << "static_pairs=" << switches.pairs << " raw_switches=" << switches.instantaneous
                  << " stabilized_switches=" << switches.stabilized << '\n';
    ready.report("ready");
    post.report("post");
    total.report("total");
}

void benchmarkBoard(const std::string &address, const CoreConfig &config, bool allLayers, int limit, bool nvdec) {
    const RenderLayers layers(allLayers, allLayers, allLayers);
    const auto begin = wire::monotonicUs();
    BoardClient client(address, config, layers, nvdec ? 0 : -1);
    Timing latency, decode;
    std::int64_t first = 0, last = 0;
    std::uint64_t count = 0, missing = 0, previous = 0;
    BoardFrame frame;
    while ((!limit || count < unsigned(limit)) && client.next(frame, layers)) {
        last = wire::monotonicUs();
        if (nvdec && !frame.gpu)
            throw std::runtime_error("Expected NVDEC hardware frames");
        if (count)
            missing += frame.images.frameId - previous - 1;
        else
            first = last;
        previous = frame.images.frameId;
        latency.samples.push_back((last - frame.captureUs) / 1000.);
        decode.samples.push_back(frame.decodeMs);
        ++count;
    }
    if (!count || (limit && count < unsigned(limit)))
        throw std::runtime_error("Incomplete board stream");
    std::cout << "frames=" << count << " gaps=" << missing << " codec="
              << (client.codec() == wire::VideoCodec::H264 ? "H264" : "JPEG")
              << " decoder=" << (frame.gpu ? "NVDEC" : "CPU")
              << " size=" << (frame.gpu ? frame.gpu.cameras[0].size : frame.images.bgr[0].size())
              << " clock_rtt_ms=" << client.clockRttMs()
              << " overall_fps=" << count * 1e6 / (last - begin);
    if (count > 1)
        std::cout << " steady_fps=" << (count - 1) * 1e6 / (last - first);
    std::cout << '\n';
    latency.report("capture_to_decoded_result");
    decode.report(nvdec ? "camera_receive_and_decode" : "decode");
}

// Measure all returns (including queueing) independently of the frame rate.
// Throughput uses wall time and includes reads and packet preparation.
void benchmarkService(FrameSource &source, VehicleInput &input, const CoreConfig &config,
                      const std::string &address, unsigned width, int limit, bool compareLocal,
                      bool jpeg, bool allLayers, int depth, bool passthrough, bool jpegLayers,
                      int repeats, int targetFps) {
    ServiceClient client(address, config, width, jpeg, jpegLayers);
    const RenderLayers layers(allLayers, allLayers, allLayers);
    const auto analysis = wire::analysisConfig(config, width);
    std::unique_ptr<Processor> reference;
    if (compareLocal)
        reference.reset(new Processor(analysis));
    struct Pending {
        ImageSet images;
        VehicleSignals signals;
        Clock::time_point start;
    };
    std::deque<Pending> queue;
    Timing timing;
    int count = 0;
    Clock::time_point first, last;
    const auto begin = Clock::now();
    bool eof = false;
    double offset = 0, previous = -1;
    std::uint64_t sequence = 0;
    auto next = begin;
    while (!eof || !queue.empty()) {
        while (!eof && queue.size() < size_t(depth)) {
            Pending p;
            Frames packets;
            if (limit && count + int(queue.size()) == limit) {
                eof = true;
                break;
            }
            if (!(passthrough ? source.readMjpeg(p.images, packets) : source.read(p.images))) {
                if (--repeats <= 0 || previous < 0) {
                    eof = true;
                    break;
                }
                source.rewind();
                input.rewind();
                offset = previous + 1.0 / source.fps();
                continue;
            }
            p.signals = input.sampleAt(p.images.exposureSeconds);
            p.images.exposureSeconds += offset;
            p.images.frameId = sequence++;
            previous = p.images.exposureSeconds;
            shiftSignals(p.signals, offset);
            if (targetFps) {
                std::this_thread::sleep_until(next);
                const auto period = std::chrono::nanoseconds(1000000000 / targetFps);
                next = std::max(next + period, Clock::now());
            }
            p.start = Clock::now();
            client.submit(p.images, p.signals, layers, passthrough ? &packets : nullptr);
            if (!reference)
                p.images = ImageSet({}, p.images.exposureSeconds, p.images.frameId);
            queue.push_back(std::move(p));
        }
        if (queue.empty())
            break;
        const auto remote = client.receive();
        auto &p = queue.front();
        timing.record(p.start);
        last = Clock::now();
        if (!count) {
            first = last;
            next = std::max(next, first);
        }
        if (reference) {
            ImageSet reduced = p.images;
            if (p.images.isNv12())
                reduced.nv12 = wire::prepareNv12(p.images, config.cameras, analysis.cameras);
            else
                for (int i = 0; i < 4; ++i) {
                    const auto size = analysis.cameras[i].size;
                    if (size != p.images.bgr[i].size())
                        cv::resize(p.images.bgr[i], reduced.bgr[i], size, 0, 0, cv::INTER_AREA);
                }
            const auto local = reference->processForDisplay(reduced, p.signals, layers);
            if (wire::encodeResult(local) != wire::encodeResult(remote))
                throw std::runtime_error("Service result differs at frame " + std::to_string(p.images.frameId));
        }
        queue.pop_front();
        ++count;
    }
    if (!count || (limit && count < limit))
        throw std::runtime_error("Replay did not contain enough frames");
    std::cout << "frames=" << count << " analysis=";
    for (const auto &lens : analysis.cameras)
        std::cout << lens.size.width << "x" << lens.size.height << " ";
    std::cout << (reference ? "matched=true" : "") << '\n';
    std::cout << "pipeline=" << depth << " overall_fps=" << count / std::chrono::duration<double>(last - begin).count();
    if (count > 1)
        std::cout << " steady_fps=" << (count - 1) / std::chrono::duration<double>(last - first).count();
    std::cout << std::endl;
    timing.report("service_round_trip");
}
} // namespace

int main(int argc, char **argv) {
    try {
        if (argc < 2 || std::string(argv[1]) == "--help") {
            std::cout << "osv-avm-benchmark DIRECTORY [--board-stream IPv4:port [--video-decoder cpu|nvdec]] [--input-format nv12 [--fps N]] [--compare] [--views] [--near] [--scene-mode off|observe|active] [--frames N] "
                         "[--vehicle-config FILE] [--avm-service IPv4:port [--analysis-width PIXELS] "
                         "[--analysis-jpeg | --mjpeg-passthrough] [--pipeline N] [--repeat N] [--target-fps N] [--all-layers] [--jpeg-layers]]\n";
            return argc < 2;
        }
        const std::string directory = argv[1];
        std::string profile, service, board, scene;
        int width = -1, depth = 1, repeats = 1, targetFps = 0;
        bool jpeg = false, allLayers = false, passthrough = false, jpegLayers = false;
        bool nv12 = false, nvdec = false;
        int fps = 0;
        bool checkDevice = false, views = false, near = false;
        int limit = 0;
        for (int i = 2; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--input-format" && i + 1 < argc) {
                if (std::string(argv[++i]) != "nv12")
                    throw std::invalid_argument("Expected --input-format nv12");
                nv12 = true;
            } else if (arg == "--scene-mode" && i + 1 < argc) {
                scene = argv[++i];
                if (scene != "off" && scene != "observe" && scene != "active")
                    throw std::invalid_argument("Expected off, observe or active");
            } else if (arg == "--compare")
                checkDevice = true;
            else if (arg == "--views")
                views = true;
            else if (arg == "--analysis-jpeg")
                jpeg = true;
            else if (arg == "--mjpeg-passthrough")
                passthrough = jpeg = true;
            else if (arg == "--jpeg-layers")
                jpegLayers = allLayers = true;
            else if ((arg == "--repeat" || arg == "--target-fps" || arg == "--fps") && i + 1 < argc) {
                const std::string value = argv[++i];
                size_t parsed;
                int &n = arg == "--repeat" ? repeats : (arg == "--fps" ? fps : targetFps);
                n = std::stoi(value, &parsed);
                if (value.size() != parsed || n < 1 || n > (arg == "--repeat" ? 10000 : 240))
                    throw std::invalid_argument("Invalid replay count or target FPS");
            } else if (arg == "--pipeline" && i + 1 < argc) {
                const std::string value = argv[++i];
                size_t parsed;
                depth = std::stoi(value, &parsed);
                if (value.size() != parsed || depth < 1 || depth > int(ServiceClient::MaxPending))
                    throw std::invalid_argument("Invalid pipeline depth");
            } else if (arg == "--all-layers")
                allLayers = true;
            else if (arg == "--near")
                near = true;
            else if (arg == "--frames" && i + 1 < argc) {
                const std::string number = argv[++i];
                size_t parsed = 0;
                limit = std::stoi(number, &parsed);
                if (limit <= 0 || parsed != number.size())
                    throw std::invalid_argument("Frame count must be positive");
            } else if (arg == "--video-decoder" && i + 1 < argc) {
                const std::string mode = argv[++i];
                nvdec = mode == "nvdec";
                if (!nvdec && mode != "cpu")
                    throw std::invalid_argument("Expected --video-decoder cpu or nvdec");
            } else if (arg == "--board-stream" && i + 1 < argc) {
                board = argv[++i];
                wire::Channel::validateAddress(board);
            } else if (arg == "--avm-service" && i + 1 < argc) {
                service = argv[++i];
                if (service.empty())
                    throw std::invalid_argument("Missing service address");
            } else if (arg == "--analysis-width" && i + 1 < argc) {
                const std::string value = argv[++i];
                size_t parsed = 0;
                width = std::stoi(value, &parsed);
                if (parsed != value.size() || width < 0 || width == 1 || width > 8192)
                    throw std::invalid_argument("Invalid analysis width");
            } else if (arg == "--vehicle-config" && i + 1 < argc)
                profile = argv[++i];
            else
                throw std::invalid_argument("Invalid argument " + arg);
        }
        cv::setNumThreads(std::min(4, std::max(1, cv::getNumberOfCPUs())));
        auto vehicle = readVehicleConfig(profile);
        vehicle.verifyOverride(vehicle.calibration, directory + "/calibration.json");
        auto &config = vehicle.core;
        if (!scene.empty()) {
            if (!board.empty() || !service.empty() || views || checkDevice)
                throw std::invalid_argument("--scene-mode measures local display publication only");
            config.sceneMode = scene == "off" ? SceneMode::Off : scene == "observe" ? SceneMode::Observe : SceneMode::Active;
            near = true;
        }
        if (near)
            config.terrainDetail = TerrainDetail::NearVehicle;
        config.cameras = readRig(directory + "/calibration.json");
        if (!board.empty()) {
            if (!service.empty() || nv12 || fps || jpeg || jpegLayers || passthrough || checkDevice || views || width >= 0 ||
                depth != 1 || repeats != 1 || targetFps || near)
                throw std::invalid_argument("Configure camera, timing and processing options on the board");
            benchmarkBoard(board, config, allLayers, limit, nvdec);
            return 0;
        }
        if (nvdec)
            throw std::invalid_argument("NVDEC requires --board-stream");
        if ((nv12 && passthrough) || (fps && !nv12))
            throw std::invalid_argument("Use --fps for NV12 and --mjpeg-passthrough only for MJPEG");
        const auto format = nv12 ? CameraFormat::Nv12 : passthrough ? CameraFormat::Mjpeg : CameraFormat::Bgr;
        FrameSource source(config.cameras, FrameSource::replayPaths(directory, format), "auto", fps, format);
        VehicleInput input(directory + "/vehicle.csv", "", "", "");
        if (!service.empty()) {
            if (views)
                throw std::invalid_argument("Service measurements exclude locally rendered --views");
            if (passthrough && width > 0)
                throw std::invalid_argument("MJPEG passthrough requires native resolution");
            if (checkDevice && (jpeg || jpegLayers))
                throw std::invalid_argument("Exact comparison requires uncompressed analysis frames");
            benchmarkService(source, input, config, service, width < 0 ? (passthrough || nv12 ? 0 : 640) : width, limit, checkDevice,
                             jpeg, allLayers || checkDevice, depth, passthrough, jpegLayers, repeats, targetFps);
            return 0;
        }
        if (width >= 0 || jpeg || allLayers || depth != 1 || repeats != 1 || targetFps)
            throw std::invalid_argument("Analysis options require --avm-service");
        if (!scene.empty()) {
            benchmarkScene(source, input, config, limit);
            return 0;
        }
        auto backend = applicationRemapBackend();
        if (checkDevice && !backend)
            throw std::runtime_error("--compare requires an active hardware backend");
        Run run(config, backend);
        std::unique_ptr<Run> reference;
        if (checkDevice)
            reference.reset(new Run(config, nullptr));
        ImageSet images;
        int count = 0;
        while ((!limit || count < limit) && source.read(images)) {
            if (views && nv12)
                images = images.asBgr();
            const auto signals = input.sampleAt(images.exposureSeconds);
            // Alternate order so neither backend always receives warm inputs.
            if (reference && count % 2)
                reference->process(images, signals, views);
            run.process(images, signals, views);
            if (reference) {
                if (count % 2 == 0)
                    reference->process(images, signals, views);
                compare(*reference, run);
            }
            ++count;
        }
        if (!count || (limit && count < limit))
            throw std::runtime_error("Replay did not contain enough frames");
        std::cout << std::fixed << std::setprecision(3) << "frames=" << count << " threads=" << cv::getNumThreads()
                  << '\n';
        if (reference) {
            reference->core.report("cpu_core");
            if (views)
                reference->views.report("cpu_views");
        }
        run.core.report(backend ? "ascend_core" : "cpu_core");
        if (views)
            run.views.report(backend ? "ascend_views" : "cpu_views");
#ifdef OSV_HAS_ASCEND
        if (auto ascend = std::dynamic_pointer_cast<AscendRemap>(backend)) {
            const auto stats = ascend->stats();
            std::cout << "prepared=" << stats.prepared << " completed=" << stats.completed
                      << " rejected=" << stats.rejected << " failed=" << stats.failed << '\n';
            if (checkDevice && (!stats.completed || stats.failed || stats.rejected))
                throw std::runtime_error("Not all projections used DVPP");
        }
#endif
        if (reference)
            std::cout << "max_error=0\n";
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
