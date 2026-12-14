#include <chrono>
#include <cmath>
#include <condition_variable>
#include <iostream>
#include <mutex>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <thread>

#include "SensorInput.h"
#include "CameraBatch.h"
#include "adapters/avm/FrameSource.h"
#include "adapters/avm/RigCalibration.h"
#include "adapters/avm/VehicleConfig.h"
#include "adapters/avm/VehicleInput.h"
#include "app/AvmBackend.h"

namespace avm {
void CaptureOptions::validate() const
{
    online.validate(false);
    if (int(!inputs.empty()) + int(!replay.empty()) + int(!sensors.empty()) != 1
        || (!inputs.empty() && !FrameSource::usesDevices(inputs)))
        throw std::invalid_argument("Choose four --input devices, --replay or --sensor-listen");
    if (replayCacheMiB && replay.empty())
        throw std::invalid_argument("--replay-cache-mib requires --replay");
    if (relayAvc && sensors.empty())
        throw std::invalid_argument("--relay-avc requires --sensor-listen");
    if (!sensors.empty() && (!can.empty() || !telemetry.empty() || frames || memory != "auto"))
        throw std::invalid_argument("Supply telemetry and frame limit on the HIL sender");
    if ((memory != "auto" && memory != "userptr" && memory != "mmap") || (!replay.empty() && memory != "auto"))
        throw std::invalid_argument("Use --capture-memory auto|userptr|mmap with V4L2 devices");
    if (fps < 1 || fps > 120 || kbps < 128 || kbps > 50000 || repeats > 10000)
        throw std::invalid_argument("Expected 1..120 fps, 128..50000 kbps per camera and at most 10000 loops");
    if (replay.empty() && (repeats != 1 || unpaced))
        throw std::invalid_argument("--repeat and --unpaced require --replay");
    if (!can.empty() && (!telemetry.empty() || !replay.empty()))
        throw std::invalid_argument("Use SocketCAN with live inputs only, without CSV");
    if (can.empty() && !canMap.empty())
        throw std::invalid_argument("--can-map requires --can");
}

namespace {
using wire::Kind;
using Clock = std::chrono::steady_clock;

// Only drop BEFORE encoding. Once a P-frame has been encoded all consumers
// must see it, even if the display later skips painting the group.
class Capture
{
public:
    Capture(FrameSource* source, SensorInput* sensors, VehicleInput& input, const CaptureOptions& options)
        : source(source),
          sensors(sensors),
          input(input),
          options(options),
          worker(&Capture::run, this)
    {}

    ~Capture()
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stopping = true;
        }
        ready.notify_all();
        if (sensors)
            sensors->interrupt();
        worker.join();
    }

    bool next(Exposure& frame, const SensorInput::Relay& relay)
    {
        std::unique_lock<std::mutex> lock(mutex);
        ready.wait(lock, [&] { return full || finished || transfer; });
        if (transfer) {
            // The producer can finish VDEC and run VPC while we relay this
            // group. The lock prevents reusing or destroying its stream buffers.
            transfer(relay);
            transfer = {};
            ready.notify_one();
            ready.wait(lock, [&] { return full || finished; });
        }
        if (error)
            std::rethrow_exception(error);
        if (!full)
            return false;
        frame = std::move(pending);
        full = false;
        ready.notify_one();
        return true;
    }

    std::uint64_t dropped = 0;

private:
    void run()
    {
        try {
            if (sensors)
                sensors->start();
            SensorInput::Relay publish;
            if (options.relayAvc) {
                publish = [&](const wire::SensorGroup& group, std::int64_t captureUs,
                              const std::array<PacketView, 4>& packets) {
                    std::lock_guard<std::mutex> lock(mutex);
                    if (stopping)
                        return;
                    // Copy only metadata and borrowed packet views. The next
                    // read is gated on consuming the matching decoded frame.
                    transfer = [group, captureUs, packets](const SensorInput::Relay& relay) {
                        relay(group, captureUs, packets);
                    };
                    ready.notify_one();
                };
            }
            unsigned loops = options.repeats;
            std::uint64_t sequence = 0;
            double offset = 0;
            std::uint32_t epoch = 0;
            auto next = Clock::now();
            const auto period = std::chrono::nanoseconds(1000000000 / options.fps);
            while (!options.frames || sequence < options.frames) {
                {
                    std::unique_lock<std::mutex> lock(mutex);
                    ready.wait(lock, [&] { return stopping || !full || (sensors ? !options.relayAvc : source->live()); });
                    if (!sensors && !source->live() && !options.unpaced)
                        ready.wait_until(lock, next, [&] { return stopping; });
                    if (stopping)
                        break; // Destroy any VDEC channels on this capture thread.
                }
                Exposure frame;
                if (sensors) {
                    if (!sensors->read(frame, publish))
                        break;
                    ++sequence;
                } else {
                    frame.captureUs = wire::monotonicUs();
                    if (!source->read(frame.images)) {
                        if (--loops == 0)
                            break;
                        source->rewind();
                        input.rewind();
                        ++epoch;
                        offset = sequence / source->fps();
                        continue;
                    }
                    if (source->live())
                        frame.captureUs = std::int64_t(source->captureMonotonicSeconds() * 1e6);
                    frame.signals = input.sampleAt(frame.images.exposureSeconds, source->captureEpochSeconds());
                    frame.epoch = epoch;
                    frame.images.frameId = sequence++;
                    frame.images.exposureSeconds += offset;
                    shiftSignals(frame.signals, offset);
                    // Prevent a slow receiver from building an unbounded replay backlog.
                    next = std::max(next + period, Clock::now());
                }
                std::lock_guard<std::mutex> lock(mutex);
                dropped += full;
                pending = std::move(frame);
                full = true;
                ready.notify_one();
            }
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex);
            transfer = {}; // Never relay after a failure releases the VDEC buffers.
            error = std::current_exception();
        }
        if (sensors)
            sensors->finish();
        std::lock_guard<std::mutex> lock(mutex);
        finished = true;
        ready.notify_all();
    }

    FrameSource* source;
    SensorInput* sensors;
    VehicleInput& input;
    const CaptureOptions& options;
    std::mutex mutex;
    std::condition_variable ready;
    Exposure pending;
    std::function<void(const SensorInput::Relay&)> transfer;
    bool stopping = false, full = false, finished = false;
    std::exception_ptr error;
    std::thread worker;
};

// A single worker owns all four hardware channels. While VPC and the stateful
// processor consume the same exposure, transmit its four access units early.
class VideoSender
{
public:
    VideoSender(wire::Channel& channel, const Rig& rig, unsigned fps, unsigned bitrate, bool hardware, bool separate)
        : channel(channel),
          rig(rig),
          fps(fps),
          bitrate(bitrate),
          hardware(hardware),
          separate(hardware && separate),
          worker(&VideoSender::run, this)
    {}

    ~VideoSender()
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stopping = true;
        }
        ready.notify_all();
        worker.join();
    }

    void submit(const Exposure& frame, const InputSlot& input, RenderLayers layers, bool resync)
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (error)
            std::rethrow_exception(error);
        packet.frameId = frame.images.frameId;
        packet.exposureSeconds = frame.images.exposureSeconds;
        packet.captureUs = frame.captureUs;
        packet.sourceUs = frame.sourceUs;
        packet.epoch = frame.epoch;
        packet.resync = resync;
        packet.layers = layers;
        slot = &input;
        ready.notify_one();
    }

    void wait()
    {
        std::unique_lock<std::mutex> lock(mutex);
        ready.wait(lock, [&] { return error || (initialized && !slot); });
        if (error)
            std::rethrow_exception(error);
    }

    double encodeMs = 0;
    std::uint64_t bytes = 0;

private:
    void run()
    {
        try {
#ifdef OSV_HAS_ASCEND
            std::unique_ptr<AscendVideoEncoder> encoder;
            if (hardware)
                encoder.reset(new AscendVideoEncoder(rig, fps, bitrate));
#endif
            // Hardware channels remain serialized on the device's owner thread.
            std::unique_ptr<CameraBatch> software;
            if (!hardware)
                software.reset(new CameraBatch);
            packet.codec = hardware ? wire::VideoCodec::H264 : wire::VideoCodec::Jpeg;
            std::unique_lock<std::mutex> lock(mutex);
            initialized = true;
            ready.notify_one();
            for (;;) {
                ready.wait(lock, [&] { return stopping || slot; });
                if (stopping)
                    return;
                lock.unlock();
                const auto start = wire::monotonicUs();
#ifdef OSV_HAS_ASCEND
                if (separate) {
                    const auto header = wire::videoHeader(packet);
                    bytes += header.size();
                    channel.send(Kind::Video, header);
                    encoder->encode(slot->storage, packet.frameId, packet.packets,
                                    [&](int side, const PacketView* parts, size_t count) {
                                        bytes += channel.sendCamera(packet.frameId, side, parts, count);
                                    });
                } else if (encoder)
                    encoder->encode(slot->storage, packet.frameId, packet.packets);
                else
#endif
                    software->run([&](int i) {
                        if (!cv::imencode(".jpg", slot->color[i], packet.packets[i], {cv::IMWRITE_JPEG_QUALITY, 90}))
                            throw std::runtime_error("Software camera encoding failed");
                    });
                encodeMs = (wire::monotonicUs() - start) / 1000.;
                if (!separate) {
                    const auto data = wire::encodeVideo(packet);
                    bytes += data.size();
                    channel.send(Kind::Video, data);
                }
                lock.lock();
                slot = nullptr;
                ready.notify_one();
            }
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex);
            error = std::current_exception();
            ready.notify_all();
        }
    }

    wire::Channel& channel;
    const Rig& rig;
    const unsigned fps, bitrate;
    const bool hardware, separate;
    const InputSlot* slot = nullptr;
    wire::Video packet;
    bool stopping = false, initialized = false;
    std::exception_ptr error;
    std::mutex mutex;
    std::condition_variable ready;
    std::thread worker;
};

#ifdef OSV_HAS_ASCEND
// Prime NVDEC with a separate neutral IDR for each camera before opening
// capture devices. Fresh live encoders start their own GOP at exposure zero.
void primeDecoders(
    wire::Channel& channel,
    const Rig& rig,
    const CaptureOptions& options,
    AscendDecoder& converter,
    InputSlots& slots
)
{
    Nv12Frames neutral;
    for (int i = 0; i < 4; ++i) {
        const auto size = rig[i].size;
        cv::Mat packed(size.height * 3 / 2, size.width, CV_8U, cv::Scalar(128));
        neutral[i] = Nv12Image::fromPacked(packed);
    }
    // Preallocate the buffers used by the real pipeline. Live USERPTR input
    // borrows the camera buffers, so it needs no extra staging slots.
    auto& slot = slots.front()->storage;
    const auto& planes = slot.stage(neutral);
    AscendVideoEncoder encoder(rig, options.fps, options.kbps);
    std::array<wire::Bytes, 4> packets;
    encoder.encode(slot, 0, packets);
    channel.send(Kind::Ready, {1});
    for (int i = 0; i < 4; ++i)
        channel.send(Kind::Camera, wire::cameraTag(wire::PrimingId, i), packets[i]);
    // Overlap first-use VPC buffer allocation with decoder/GL setup on the receiver.
    converter.convertNv12(slot, planes, slots.front()->color);
    if ((!options.replay.empty() && !options.replayCacheMiB) || options.memory == "mmap")
        for (std::size_t i = 1; i < slots.size(); ++i) {
            auto& next = *slots[i];
            converter.convertNv12(next.storage, next.storage.stage(neutral), next.color);
        }
    wire::Bytes ack;
    channel.receive(Kind::Ready, ack, 10000);
    if (!ack.empty())
        throw std::runtime_error("Invalid decoder initialization acknowledgment");
}
#endif

void warmup(Processor& processor, const Rig& rig)
{
    ImageSet images;
    for (int i = 0; i < 4; ++i)
        images.bgr[i] = cv::Mat(rig[i].size, CV_8UC3, cv::Scalar::all(128));
    Vehicle vehicle;
    vehicle.valid = true;
    vehicle.gear = 'P';
    processor.processForDisplay(images, VehicleSignals::synchronized(vehicle, 0), {false, false});
    processor.reset();
}
} // namespace

void streamBoard(
    wire::Channel& channel,
    unsigned width,
    bool softwareCodec,
    const CaptureOptions& options,
    wire::Channel* sensorListener
)
{
    wire::Bytes data;
    channel.receive(Kind::Subscribe, data, 5000);
    bool separate = false, sessionUpdates = false;
    auto layers = wire::subscription(data, &separate, &sessionUpdates);
    auto profile = readVehicleConfig(options.profile);
    auto& native = profile.core;
    native.terrainDetail = TerrainDetail::NearVehicle;
    const bool replay = !options.replay.empty();
    std::string calibration = options.calibration;
    if (calibration.empty())
        calibration = replay ? options.replay + "/calibration.json" : profile.calibration;
    if (calibration.empty())
        throw std::invalid_argument("Board capture requires --calibration or a calibrated vehicle profile");
    profile.verifyOverride(profile.calibration, calibration);
    profile.verifyOverride(profile.canMap, options.canMap);
    native.cameras = readRig(calibration);
    const auto config = wire::analysisConfig(native, width);
    CalibrationSession online(config, options.online, false, &native.cameras);
    channel.send(Kind::Configure, wire::encodeConfig(native));
    const auto syncClock = [&]() {
        for (int i = 0; i < wire::ClockSamples; ++i) {
            channel.receive(Kind::Clock, data, 3000);
            if (!data.empty())
                throw std::runtime_error("Invalid clock probe");
            channel.send(Kind::Clock, wire::encodeClock(wire::monotonicUs()));
        }
    };
    syncClock();

    auto backend = applicationRemapBackend();
    const bool hardware = backend && !softwareCodec;
    Processor processor(config, backend);
    ResultEncoder output(hardware);
    InputSlots slots;
    for (auto& slot : slots)
        slot = std::make_shared<InputSlot>();
#ifdef OSV_HAS_ASCEND
    auto ascend = std::dynamic_pointer_cast<AscendRemap>(backend);
    std::unique_ptr<AscendDecoder> converter;
    if (hardware)
        converter.reset(new AscendDecoder(native.cameras, config.cameras));
#endif
    warmup(processor, config.cameras);
#ifdef OSV_HAS_ASCEND
    const auto initial = ascend ? ascend->stats().completed : 0;
    if (hardware && separate)
        primeDecoders(channel, native.cameras, options, *converter, slots);
#endif
    auto csv = options.telemetry;
    if (csv.empty() && replay)
        csv = options.replay + "/vehicle.csv";
    const auto mapping = options.canMap.empty() ? profile.canMap : options.canMap;
    if (!options.can.empty() && mapping.empty())
        throw std::invalid_argument("--can requires a CAN mapping");
    VehicleInput input(csv, mapping, options.can, "");
    const auto paths = replay ? FrameSource::replayPaths(options.replay, CameraFormat::Nv12) : options.inputs;
    std::unique_ptr<FrameSource> capture;
    if (options.replayCacheMiB && !hardware)
        throw std::invalid_argument("DVPP replay cache requires the Ascend hardware backend");
    if (options.memory == "userptr" && !hardware)
        throw std::invalid_argument("USERPTR capture requires the Ascend hardware backend");
#ifdef OSV_HAS_ASCEND
    AscendCapturePool pool;
    if (hardware && !replay && !sensorListener && options.memory != "mmap") {
        try {
            capture.reset(new FrameSource(
                native.cameras,
                paths,
                "auto",
                options.fps,
                CameraFormat::Nv12,
                [&](std::size_t bytes, std::size_t pitch) { return pool.allocate(bytes, pitch); }
            ));
        } catch (const std::exception& e) {
            if (options.memory == "userptr")
                throw;
            std::cerr << "DVPP USERPTR unavailable, reopening all cameras with MMAP: " << e.what() << '\n';
        }
    }
#endif
    const bool userptr = bool(capture);
    std::unique_ptr<SensorInput> sensors;
    if (sensorListener)
        sensors.reset(new SensorInput(
            *sensorListener, native, options.fps, hardware, slots, options.relayAvc ? &config.cameras : nullptr
        ));
    else if (!capture)
        capture.reset(new FrameSource(native.cameras, paths, "auto", options.fps, CameraFormat::Nv12));
#ifdef OSV_HAS_ASCEND
    if (options.replayCacheMiB) {
        const auto begin = wire::monotonicUs();
        const auto bytes = capture->cacheNv12(
            [&](size_t size, size_t pitch) { return pool.allocate(size, pitch); },
            std::uint64_t(options.replayCacheMiB) << 20
        );
        std::cout << "Replay cache bytes=" << bytes << " preload_ms=" << (wire::monotonicUs() - begin) / 1000.
                  << std::endl;
    }
#endif
    const auto fps = capture ? capture->fps() : options.fps;
    std::unique_ptr<VideoSender> video;
    if (options.relayAvc) {
        if (!hardware || !separate || !sensors || !sensors->compressed())
            throw std::invalid_argument("--relay-avc requires Ascend, H.264 sensors and separate camera packets");
    } else {
        video.reset(new VideoSender(channel, native.cameras, unsigned(std::lround(fps)), options.kbps, hardware, separate));
        video->wait();
    }
    channel.send(Kind::Ready, {});
    std::cout << "Board NV12 "
              << (sensors  ? (sensors->compressed() ? "HIL-AVC" : "HIL-NV12")
                  : replay ? "replay"
                           : "V4L2")
              << " fps=" << fps << " codec=" << (hardware ? "H264" : "software-JPEG") << " memory="
              << (sensors   ? (hardware ? "DVPP" : "CPU")
                  : options.replayCacheMiB ? "DVPP-CACHE"
                  : userptr ? "DVPP-USERPTR"
                            : "MMAP")
              << " relay_avc=" << options.relayAvc << " prior_terrain=" << options.priorTerrain
              << " separate_cameras=" << (separate && hardware) << " source=" << native.cameras[0].size
              << " processing=" << config.cameras[0].size << std::endl;
    // Capture can submit the next VDEC group during the previous terrain commit.
    // The main thread still owns every write on the display connection.
    Capture camera(capture.get(), sensors.get(), input, options);
    Exposure frame;
    std::uint64_t count = 0, direct = 0, relayedBytes = 0, earlyPatches = 0;
    std::int64_t first = 0, last = 0;
    double stage = 0, encode = 0, core = 0, history = 0, total = 0;
    std::uint32_t epoch = 0;
    for (;;) {
        bool resync = false;
        if (channel.readable()) {
            if (!channel.receive(Kind::Subscribe, data, 2000, true))
                return;
            layers = wire::subscription(data, nullptr, sessionUpdates ? &resync : nullptr);
        }
        cv::Mat patch, mask;
        wire::Bytes prepared;
        const auto relay = [&](const wire::SensorGroup& group, std::int64_t captureUs,
                               const std::array<PacketView, 4>& units) {
            wire::Video packet;
            packet.frameId = group.frameId;
            packet.exposureSeconds = group.exposureSeconds;
            packet.sourceUs = group.sourceUs;
            packet.captureUs = captureUs;
            packet.epoch = sessionUpdates ? group.epoch : 0;
            packet.layers = layers;
            packet.resync = resync;
            const auto header = wire::videoHeader(packet);
            channel.send(Kind::Video, header);
            relayedBytes += header.size();
            for (unsigned i = 0; i < units.size(); ++i)
                relayedBytes += channel.sendCamera(group.frameId, i, &units[i], 1);
            // Use the VDEC wait for the current pose and JPEGE. No history
            // can cross an epoch reset. Publication still requires valid VDEC
            // outputs, the current alarms, and the matching frame ID.
            if (options.priorTerrain && layers.underbody && epoch == group.epoch) {
                processor.priorTerrain(group.exposureSeconds, group.telemetry, patch, mask);
                const auto state = group.telemetry.at(group.exposureSeconds, config.maxSignalAgeSeconds);
                output.compressColor(patch, prepared, state.valid && state.speed == 0, mask);
                ++earlyPatches;
            }
        };
        if (!camera.next(frame, relay))
            break;
        // Compare at consumption, since the first exposure after a discontinuity
        // might already have been replaced by a newer pending HIL group.
        if (frame.epoch != epoch) {
            epoch = frame.epoch;
            processor.reset();
            online.reset();
            output.previousPatch.release();
            std::cout << "AVM history reset epoch=" << epoch << " frame=" << frame.images.frameId << std::endl;
        }
        if (!sessionUpdates)
            frame.epoch = 0;
        auto& slot = frame.slot ? *frame.slot : *slots[count % slots.size()];
        const auto start = wire::monotonicUs();
        ImageSet color({}, frame.images.exposureSeconds, frame.images.frameId);
#ifdef OSV_HAS_ASCEND
        if (converter) {
            if (options.relayAvc) {
                color.bgr = slot.color;
                direct += frame.direct;
            } else {
                const auto& planes = frame.slot ? slot.planes
                    : (userptr || options.replayCacheMiB) ? slot.storage.borrow(frame.images.nv12, pool)
                                                         : slot.storage.stage(frame.images.nv12);
                frame.images.nv12 = {}; // USERPTR leases stay in the slot until VENC and VPC finish.
                video->submit(frame, slot, layers, resync);
                direct += converter->convertNv12(slot.storage, planes, color.bgr);
            }
            ascend->bind(&slot.storage);
        } else
#endif
        {
            if (frame.images.isNv12()) {
                for (int i = 0; i < 4; ++i) {
                    const auto& planes = frame.images.nv12[i];
                    cv::cvtColorTwoPlane(planes.y, planes.uv, slot.converted[i], cv::COLOR_YUV2BGR_NV12);
                }
                slot.color = slot.converted;
            } else {
                slot.color = frame.images.bgr;
            }
            frame.images.nv12 = {};
            video->submit(frame, slot, layers, resync);
            for (int i = 0; i < 4; ++i) {
                if (config.cameras[i].size != slot.color[i].size()) {
                    cv::resize(slot.color[i], slot.analysis[i], config.cameras[i].size, 0, 0, cv::INTER_AREA);
                    color.bgr[i] = slot.analysis[i];
                } else
                    color.bgr[i] = slot.color[i];
            }
        }
        online.observe(color, frame.signals);
        const auto begin = wire::monotonicUs();
        std::int64_t calculated = 0;
        const RenderLayers required(layers.wheels, layers.underbody && prepared.empty(), layers.scene);
        processor.publishForDisplay(color, frame.signals, required, [&](RenderFrame result) {
            calculated = wire::monotonicUs();
            if (!prepared.empty()) {
                result.underbody = std::move(patch);
                result.underbodyKnown = std::move(mask);
                result.underbodyArea = underbodyArea(config.vehicle);
            }
            auto bytes = output.encode(std::move(result), true, std::move(prepared));
            if (video)
                video->wait(); // Finish this group's video before sending its paired result.
#ifdef OSV_HAS_ASCEND
            if (userptr || options.replayCacheMiB)
                slot.storage.releaseCapture();
#endif
            channel.send(Kind::Result, bytes);
            last = wire::monotonicUs();
        }, options.priorTerrain);
#ifdef OSV_HAS_ASCEND
        if (ascend)
            ascend->bind(nullptr);
#endif
        if (count) {
            stage += (frame.vpcUs + begin - start) / 1000.;
            if (video)
                encode += video->encodeMs;
            core += (calculated - begin) / 1000.;
            history += (wire::monotonicUs() - last) / 1000.;
            total += (last - frame.captureUs) / 1000.;
        } else
            first = last;
        ++count;
        // The client probes only after consuming this complete group. This
        // keeps codec packets contiguous and excludes frame wait time from RTT.
        if (resync)
            syncClock();
    }
    channel.send(Kind::Video, {}); // Explicit replay end. Unexpected EOF is a disconnect.
    if (sensors)
        sensors->report();
    std::cout << "Streamed frames=" << count << " dropped_before_encode=" << camera.dropped
              << " userptr_frames=" << (userptr ? 4 * count : 0) << " H264=" << (hardware ? 4 * count : 0)
              << " direct_nv12=" << direct << " JPEGE=" << output.encoded << " patch_reuse=" << output.reused
              << " early_patches=" << earlyPatches << " video_bytes=" << (video ? video->bytes : relayedBytes);
    if (count > 1) {
        const double n = count - 1;
        std::cout << " fps=" << n * 1e6 / (last - first) << " import_vpc_ms=" << stage / n << " venc_ms=" << encode / n
                  << " core_ready_ms=" << core / n << " post_send_ms=" << history / n << " board_ms=" << total / n;
    }
#ifdef OSV_HAS_ASCEND
    if (ascend) {
        const auto stats = ascend->stats();
        std::cout << " remaps=" << stats.completed - initial << " direct_inputs=" << stats.directInputs
                  << " rejected=" << stats.rejected << " failed=" << stats.failed;
    }
#endif
    std::cout << std::endl;
}
} // namespace avm
