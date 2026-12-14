#include "LinuxSource.h"
#include "SteeringAssist.h"
#ifdef OSV_AVC_ARCHIVE
#  include "AvcArchive.h"
#endif
#include <GL/gl.h>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>

#include "adapters/avm/FrameSource.h"
#include "adapters/avm/Recorder.h"
#include "adapters/avm/RigCalibration.h"
#include "adapters/avm/VehicleConfig.h"
#include "adapters/avm/VehicleInput.h"
#include "adapters/transport/BoardClient.h"
#include "rendering/avm/ChassisMask.h"
#include "rendering/avm/Underbody.h"
#include "rendering/avm/Nv12Textures.h"

namespace osv {
namespace {
using namespace std::chrono;
using Clock = steady_clock;
using Group = avm::BoardFrame;

std::string setting(const char* name)
{
    auto v = std::getenv(name);
    return v ? v : "";
}

using ChassisMasks = std::array<cockpit::ChassisCoverage, 2>;

void prepare(Overlay& out, cv::Mat& pixels, const avm::RenderFrame& f, OsvState& s, const avm::Rig& cameras,
             ChassisMasks& masks)
{
    out = {};
    out.spin = f.wheelAngleRad;
    out.steering = f.vehicle.steering * avm::Pi / 180;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 3; j++)
            out.gains[i * 3 + j] = f.gains[i][2 - j];
    if (f.scene.mode == avm::SceneMode::Active && !f.scene.cells.empty()) {
        auto cells = f.scene.cells;
        if (!cells.isContinuous())
            cells = cells.clone();
        out.sceneWidth = cells.cols;
        out.sceneHeight = cells.rows;
        out.gridScale[0] = f.grid.pixelsPerMetre / f.grid.width;
        out.gridScale[1] = f.grid.pixelsPerMetre / f.grid.height;
        out.cells.assign(cells.data, cells.data + cells.total() * cells.elemSize());
        out.invalid = f.scene.invalid;
    }
    out.lines.resize(2);
    if (f.vehicle.valid) {
        for (const auto& p : f.dynamicTrack)
            for (int i = 0; i < 2; ++i) {
                const auto a = p.rails[i];
                out.lines[i].insert(out.lines[i].end(), {a.x, a.y - .028f, a.x, a.y + .028f});
            }
        out.trackSide = int(f.trackEnd);
        const cv::Size size(Assets::panelWidth, Assets::panelHeight);
        const avm::PanelProjection panel(cameras[f.trackEnd], size, f.trackEnd == avm::Front);
        for (int rail = 0; rail < 2; ++rail) {
            const auto& strip = out.lines[rail];
            auto& screen = out.cameraLines[rail];
            for (size_t i = 0; i + 3 < strip.size(); i += 4) {
                cv::Point2f a, b;
                if (!panel.pixel({strip[i], strip[i + 1], 0}, a) || !panel.pixel({strip[i + 2], strip[i + 3], 0}, b))
                    continue;
                for (auto p : {a, b}) {
                    float x = (p.x + .5f) * 2 / size.width - 1;
                    screen.insert(screen.end(), {f.trackEnd == avm::Rear ? -x : x, 1 - (p.y + .5f) * 2 / size.height});
                }
            }
        }
        for (const auto& m : f.parking.sonar) {
            if (m.zone == avm::SonarZone::Clear)
                continue;
            const auto a = m.from, b = m.to, d = b - a;
            const auto n = cv::Point2f(-d.y, d.x) * (.035f / std::max(.001f, float(cv::norm(d))));
            out.lines.push_back({a.x - n.x, a.y - n.y, a.x + n.x, a.y + n.y, b.x - n.x, b.y - n.y, b.x + n.x, b.y + n.y}
            );
        }
    }
    s.coverage = 0;
    const auto area = f.underbodyArea;
    if (area.empty() || f.underbodyKnown.empty() || f.underbody.empty() || !f.vehicle.valid
        || f.history.phase == avm::HistoryPhase::Expired)
        return;
    out.visibility = cockpit::historyVisibility(f.history.idleSeconds);
    if (out.visibility <= 0)
        return;
    const int scale = f.underbody.rows / area.height;
    if ((scale != 1 && scale != 2) || f.underbody.size() != f.underbodyKnown.size())
        return;
    auto alpha = cockpit::underbodyAlpha(f.underbodyKnown, scale, f.grid);
    s.coverage = masks[scale - 1].fraction(alpha, area);
    if (!s.coverage)
        return;
    const auto center = avm::birdPixel(0, 0, f.grid);
    out.mapping[0] = (center.x - area.x + .5f) / area.width;
    out.mapping[1] = (center.y - area.y + .5f) / area.height;
    out.mapping[2] = f.grid.pixelsPerMetre / area.width;
    out.mapping[3] = f.grid.pixelsPerMetre / area.height;
    cv::cvtColor(f.underbody, pixels, cv::COLOR_BGR2RGBA);
    cv::insertChannel(alpha, pixels, 3);
    cv::cvtColor(pixels, pixels, cv::COLOR_RGBA2mRGBA);
    out.history = pixels.data;
    out.width = pixels.cols;
    out.height = pixels.rows;
}
} // namespace

struct LinuxSource::Impl
{
    const Assets& assets;
    const std::string dir, board = setting("OSV_BOARD_STREAM"), files = setting("OSV_REPLAY_DIR");
    int device = -1;
    SteeringAssist steeringAssist;
    Nv12Textures nv12;
    avm::Rig cameras;
    std::atomic<bool> done{false}, uploadFailed{false};
    std::thread worker;
    std::mutex mutex;
    std::shared_ptr<Group> latest, current, shown;
    Clock::time_point received{}, started{}, lastRead{};
    std::string error;
    std::vector<std::string> clips;
    std::unique_ptr<avm::Recorder> writer;
    cv::VideoCapture player;
#ifdef OSV_AVC_ARCHIVE
    std::atomic<bool> captureAvc{false}, rescan{false}, recordError{false};
    std::unique_ptr<AvcPlayer> avc;
#endif
    int movie = -1, frame = -1, capture = -1;
    float position = 0;
    cv::Mat history;
    ChassisMasks masks;
    avm::Frames samples;

    bool external() const
    {
        return !board.empty() || !files.empty();
    }

    void scan(OsvState& s)
    {
        clips.clear();
        if (!dir.empty()) {
            for (auto& entry : std::filesystem::directory_iterator(dir)) {
                auto name = entry.path().filename().string();
                if (entry.is_symlink() || !entry.is_regular_file())
                    continue;
                if (avm::isFinishedRecording(name))
                    clips.push_back(name);
#ifdef OSV_AVC_ARCHIVE
                else if (AvcWriter::recognizes(name))
                    clips.push_back(name);
#endif
            }
            std::sort(clips.begin(), clips.end(), [&](const auto& a, const auto& b) {
                return std::filesystem::last_write_time(dir + "/" + a)
                       > std::filesystem::last_write_time(dir + "/" + b);
            });
        }
        s.clips = clips.size();
        s.clip = 0;
        std::snprintf(s.clip_name, sizeof s.clip_name, "%s", clips.empty() ? "" : clips.front().c_str());
    }

    Impl(const Assets& a, std::string d, OsvState& s)
        : assets(a),
          dir(std::move(d))
    {
        if (!dir.empty())
            std::filesystem::create_directories(dir);
        scan(s);
        if (!dir.empty())
            s.features |= OSV_RECORDER;
        if (!external()) {
            if (a.h.external)
                throw std::runtime_error("OSV_REPLAY_DIR or OSV_BOARD_STREAM is required");
            s.source = OSV_DEMO;
            return;
        }
        if (!files.empty() && !board.empty())
            throw std::runtime_error("Select only one camera input");
        const auto profile = setting("OSV_VEHICLE_CONFIG");
        auto vehicle = avm::readVehicleConfig(profile);
        steeringAssist.enterDeg = vehicle.rendering.turnAssistSteeringDeg;
        if (!vehicle.manifest.empty()) {
            std::ifstream input(vehicle.calibration, std::ios::binary);
            if (!input || std::string(std::istreambuf_iterator<char>(input), {}) != a.calibration)
                throw std::runtime_error("Scene calibration differs from vehicle manifest");
        }
        auto& config = vehicle.core;
        config.cameras = avm::readRig(a.calibration, true);
        cameras = config.cameras;
        if (std::abs(config.vehicle.halfLength() - a.h.halfSize[0]) > .001
            || std::abs(config.vehicle.halfWidth() - a.h.halfSize[1]) > .001)
            throw std::runtime_error("Vehicle geometry differs from scene");
        // Read the exact depth mask used by the GPU once for both possible
        // ground densities. No mesh parsing or projection on incoming frames.
        const cv::Mat depth(a.h.maskHeight, a.h.maskWidth, CV_8U, const_cast<char*>(a.mask));
        for (int scale : {1, 2})
            masks[scale - 1] = cockpit::ChassisCoverage(depth, config.vehicle, scale);
        if (!files.empty()) {
            std::ifstream input(files + "/calibration.json", std::ios::binary);
            if (!input || std::string(std::istreambuf_iterator<char>(input), {}) != a.calibration)
                throw std::runtime_error("Replay calibration differs from scene");
        }
        auto decoder = setting("OSV_VIDEO_DECODER");
        if (!decoder.empty() && decoder != "cpu" && decoder != "auto" && decoder != "nvdec")
            throw std::runtime_error("OSV_VIDEO_DECODER must be auto, cpu or nvdec");
        if (!board.empty() && decoder != "cpu")
            device = Nv12Textures::cudaDevice();
        if (decoder == "nvdec" && device < 0)
            throw std::runtime_error("NVDEC unavailable on current GL device");
        s.source = OSV_CONNECTING;
        s.valid = 0;
        s.gear = '?';
        worker = std::thread([this, config, decoder] {
            while (!done) {
                try {
                    if (uploadFailed.exchange(false) && decoder != "nvdec")
                        device = -1;
                    run(config);
                } catch (const std::exception& e) {
                    std::lock_guard guard(mutex);
                    if (dynamic_cast<const avm::HardwareVideoError*>(&e) && decoder != "nvdec")
                        device = -1;
                    latest.reset();
                    error = e.what();
#ifdef OSV_AVC_ARCHIVE
                    if (captureAvc.exchange(false))
                        rescan = true;
#endif
                }
                for (int i = 0; !done && i < 20; i++)
                    std::this_thread::sleep_for(milliseconds(50));
            }
        });
    }

    ~Impl()
    {
        done = true;
        if (worker.joinable())
            worker.join();
    }

    void publish(std::shared_ptr<Group> g)
    {
        std::lock_guard guard(mutex);
        latest = std::move(g);
        received = Clock::now();
        error.clear();
    }

    void run(const avm::CoreConfig& config)
    {
        avm::RenderLayers layers(false, true, true);
        if (!board.empty()) {
            avm::BoardClient client(board, config, layers, device);
#ifdef OSV_AVC_ARCHIVE
            AvcWriter archive(dir);
#endif
            while (!done) {
                auto g = std::make_shared<Group>();
                if (!client.next(*g, layers))
                    throw std::runtime_error("End of AVM stream");
                if (uploadFailed)
                    throw avm::HardwareVideoError("CUDA texture upload failed");
#ifdef OSV_AVC_ARCHIVE
                if (g->gpu) {
                    try {
                        if (captureAvc) {
                            if (archive.append(client.accessUnits(), g->images.exposureSeconds, g->gpu.cameras[0].size))
                                rescan = true;
                        } else if (archive.finish())
                            rescan = true;
                    } catch (const std::exception& e) {
                        std::fprintf(stderr, "AVC recording: %s\n", e.what());
                        captureAvc = false;
                        recordError = true;
                    }
                }
#endif
                publish(std::move(g));
            }
        } else {
            auto paths = avm::FrameSource::replayPaths(files, avm::CameraFormat::Bgr);
            avm::FrameSource input(config.cameras, paths, "", 30);
            avm::VehicleInput signals(files + "/vehicle.csv", "", "", "");
            avm::Processor processor(config);
            while (!done) {
                auto start = Clock::now();
                auto g = std::make_shared<Group>();
                if (!input.read(g->images)) {
                    processor.reset();
                    input.rewind();
                    signals.rewind();
                    continue;
                }
                for (auto& bgr : g->images.bgr)
                    bgr = bgr.clone();
                g->result = processor.processForDisplay(g->images, signals.sampleAt(g->images.exposureSeconds), layers);
                g->result.underbody = g->result.underbody.clone();
                g->result.underbodyKnown = g->result.underbodyKnown.clone();
                publish(std::move(g));
                std::this_thread::sleep_until(start + microseconds(33333));
            }
        }
    }

    int poll(OsvState& s)
    {
        if (!external())
            return -1;
        {
            std::lock_guard guard(mutex);
            current = latest;
            if (current && Clock::now() - received > milliseconds(500)) {
                current.reset();
                error = "Camera timeout";
            }
            if (!current) {
                steeringAssist.reset();
                s.source = error.empty() ? OSV_CONNECTING : OSV_UNAVAILABLE;
                s.gear = '?';
                s.valid = s.alert = s.recording = 0;
                s.coverage = s.steering_deg = s.speed_kmh = 0;
                s.nearest_m = -1;
                s.features &= ~(OSV_HISTORY | OSV_LIVE | OSV_NVDEC | OSV_RECORDER);
                std::snprintf(s.message, sizeof s.message, "%s", error.c_str());
                shown.reset();
                return -1;
            }
        }
        if (s.source == OSV_UNAVAILABLE || s.source == OSV_CONNECTING)
            s.message[0] = 0;
        s.source = board.empty() ? OSV_FILE : OSV_STREAM;
        if (!board.empty())
            s.features |= OSV_LIVE;
        if (current->gpu) {
            if (!dir.empty())
                s.features |= OSV_RECORDER;
            s.features |= OSV_NVDEC;
#ifndef OSV_AVC_ARCHIVE
            s.features &= ~OSV_RECORDER;
            s.recording = 0;
#endif
        } else {
            s.features &= ~OSV_NVDEC;
            if (!dir.empty())
                s.features |= OSV_RECORDER;
        }
        // Board replay keeps the camera clock increasing across laps.
        if (shown && current->epoch != shown->epoch)
            steeringAssist.reset();
        const auto& r = current->result;
        s.frame_id = r.frameId;
        s.exposure_us = uint64_t(r.exposureSeconds * 1e6);
        s.gear = r.vehicle.gear;
        s.valid = r.vehicle.valid;
        s.speed_kmh = r.vehicle.speed;
        s.steering_deg = r.vehicle.steering;
        s.nearest_m = r.parking.nearestM;
        s.alert = r.parking.automatic.trigger == avm::ParkingTrigger::Obstacle || r.alerts.proximity;
        if (!s.alert && r.vehicle.turn == 0 && r.parking.automatic.view.mode != avm::Mode::Standby)
            return steeringAssist.update(s);
        steeringAssist.reset();
        if (s.alert)
            return int(r.parking.nearestSide);
        if (r.parking.automatic.trigger == avm::ParkingTrigger::Indicator)
            return r.parking.automatic.view.side;
        return -1;
    }

    void record(OsvState& s)
    {
#ifdef OSV_AVC_ARCHIVE
        if (rescan.exchange(false) && s.view != OSV_REPLAY)
            scan(s);
        if (recordError.exchange(false)) {
            s.recording = 0;
            std::snprintf(s.message, sizeof s.message, "DVR storage unavailable");
        }
        captureAvc = current && current->gpu && s.recording;
        if (current && current->gpu)
            return;
#endif
        auto now = Clock::now();
        if (!s.recording) {
            if (writer) {
                auto active = std::move(writer);
                active->finish();
                scan(s);
            }
            return;
        }
        if (!writer) {
            writer = std::make_unique<avm::Recorder>(dir, 30, 60, 1024ull * 1024 * 1024);
            started = now;
        }
        if (!current && capture != int(s.capture)) {
            capture = s.capture;
            const int w = assets.h.imageWidth, h = assets.h.imageHeight;
            for (int i = 0; i < 4; i++) {
                cv::Mat image(h, w, CV_8UC3, const_cast<char*>(assets.images[capture]) + 3ull * w * h * i);
                cv::cvtColor(image, samples[i], cv::COLOR_RGB2BGR);
            }
        }
        avm::Vehicle v;
        v.valid = s.valid;
        v.gear = s.gear;
        v.speed = s.speed_kmh;
        if (!current || current != shown || now == started)
            writer->append(current ? current->images.bgr : samples, v, duration<double>(now - started).count());
    }

    void upload(Scene& scene, Frame& f, const avm::Frames& bgr)
    {
        avm::Frames packed;
        f.bgr = true;
        f.width = bgr[0].cols;
        f.height = bgr[0].rows;
        for (int i = 0; i < 4; i++) {
            if (bgr[i].empty() || bgr[i].size() != bgr[0].size())
                throw std::runtime_error("Invalid camera group");
            if (bgr[i].type() != CV_8UC3)
                throw std::runtime_error("Expected BGR8 camera group");
            if (bgr[i].step[0] % 3 != 0) {
                packed[i] = bgr[i].clone();
                f.rgb[i] = packed[i].data;
            } else {
                f.rgb[i] = bgr[i].data;
                f.rowPixels[i] = int(bgr[i].step[0] / 3);
            }
        }
        scene.upload(f);
    }

    void playback(Scene& scene, OsvState& s)
    {
        auto now = Clock::now();
        if (movie != int(s.clip)) {
            const auto& name = clips.at(s.clip);
#ifdef OSV_AVC_ARCHIVE
            avc.reset();
            if (AvcWriter::recognizes(name))
                avc = std::make_unique<AvcPlayer>(dir + "/" + name);
            else
#endif
                if (!player.open(dir + "/" + name))
                throw std::runtime_error("Cannot open clip");
            std::snprintf(s.clip_name, sizeof s.clip_name, "%s", name.c_str());
            movie = s.clip;
            frame = -1;
            lastRead = now;
        }
#ifdef OSV_AVC_ARCHIVE
        if (avc) {
            s.duration = avc->duration();
            if (s.playing && position == s.position)
                s.position += duration<float>(now - lastRead).count();
            lastRead = now;
            if (s.position >= s.duration) {
                s.position = s.duration;
                s.playing = 0;
            }
            position = s.position;
            avm::Frames bgr;
            if (avc->read(position, bgr)) {
                Frame f;
                upload(scene, f, bgr);
            }
            return;
        }
#endif
        const double fps = player.get(cv::CAP_PROP_FPS);
        int count = int(player.get(cv::CAP_PROP_FRAME_COUNT));
        if (!(fps > 0) || count < 1)
            throw std::runtime_error("Invalid recording");
        s.duration = count / fps;
        if (s.playing && position == s.position)
            s.position += duration<float>(now - lastRead).count();
        lastRead = now;
        if (s.position >= s.duration) {
            s.position = s.duration;
            s.playing = 0;
        }
        position = s.position;
        int next = std::min(count - 1, int(s.position * fps));
        if (next == frame)
            return;
        if (next != frame + 1)
            player.set(cv::CAP_PROP_POS_FRAMES, next);
        cv::Mat mosaic;
        if (!player.read(mosaic) || mosaic.size() != cv::Size(1280, 720))
            throw std::runtime_error("Invalid DVR frame");
        avm::Frames bgr;
        for (int i = 0; i < 4; i++)
            bgr[i] = mosaic(cv::Rect(i % 2 * 640, i / 2 * 360, 640, 360));
        Frame f;
        upload(scene, f, bgr);
        frame = next;
    }

    void present(Scene& scene, OsvState& s, Overlay& overlay)
    {
        record(s);
        if (s.view == OSV_REPLAY) {
            shown.reset();
            overlay = {};
            s.coverage = 0;
            s.features &= ~OSV_HISTORY;
            playback(scene, s);
            return;
        }
        if (movie >= 0) {
#ifdef OSV_AVC_ARCHIVE
            avc.reset();
#endif
            player.release();
            movie = -1;
            scene.upload({});
        }
        if (!current || current == shown)
            return;
        Frame f;
        prepare(f.overlay, history, current->result, s, cameras, masks);
        if (s.coverage > 0)
            s.features |= OSV_HISTORY;
        else
            s.features &= ~OSV_HISTORY;
        if (current->gpu) {
            glActiveTexture(GL_TEXTURE11);
            try {
                auto planes = nv12.upload(current->gpu);
                f.y = planes.y;
                f.uv = planes.uv;
            } catch (const avm::HardwareVideoError&) {
                uploadFailed = true;
                nv12.reset();
                throw;
            }
            scene.upload(f);
        } else
            upload(scene, f, current->images.bgr);
        overlay = std::move(f.overlay);
        shown = current;
    }
};

LinuxSource::LinuxSource(const Assets& a, const std::string& dir, OsvState& s)
    : input(new Impl(a, dir, s))
{}

LinuxSource::~LinuxSource() = default;

int LinuxSource::poll(OsvState& s)
{
    return input->poll(s);
}

void LinuxSource::present(Scene& scene, OsvState& s, Overlay& o)
{
    input->present(scene, s, o);
}
} // namespace osv
