#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "bindings/osv_api.h"
#include "rendering/avm/Scene.h"
#include "runtime/CameraRig.h"
#define GL_GLEXT_PROTOTYPES
#include <EGL/egl.h>
#include <GL/glx.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <thread>
#include <vector>

#define CHECK(x)                          \
    do {                                  \
        if (!(x))                         \
            throw std::runtime_error(#x); \
    } while (0)
int main(int argc, char** argv)
try {
    CHECK(argc == 2 || argc == 3);
    osv::CameraRig rig;
    rig.select(OSV_BIRD);
    for (int i = 0; i < 120; i++)
        rig.advance(1.f / 60);
    CHECK(!rig.moving() && rig.top.x == 1);
    auto* d = XOpenDisplay(nullptr);
    if (!d)
        return 77;
    // Filament queries the shared context's FBConfig ID. The legacy
    // glXCreateContext path can leave it unset on Mesa/Xvfb.
    const int flags[] = {GLX_DRAWABLE_TYPE, GLX_WINDOW_BIT, GLX_RENDER_TYPE, GLX_RGBA_BIT,
                         GLX_RED_SIZE, 8, GLX_GREEN_SIZE, 8, GLX_BLUE_SIZE, 8, GLX_DEPTH_SIZE, 24, None};
    int count = 0;
    auto configs = glXChooseFBConfig(d, DefaultScreen(d), flags, &count);
    if (!configs || !count)
        return 77;
    auto* visual = glXGetVisualFromFBConfig(d, configs[0]);
    auto context = glXCreateNewContext(d, configs[0], GLX_RGBA_TYPE, nullptr, True);
    XFree(configs);
    CHECK(visual && context);
    void* shared = context;
    EGLDisplay display = EGL_NO_DISPLAY;
    EGLContext es = EGL_NO_CONTEXT;
    EGLSurface surface = EGL_NO_SURFACE;
    constexpr int w = 1024, h = 512;
    auto root = RootWindow(d, visual->screen);
    XSetWindowAttributes attr{};
    attr.colormap = XCreateColormap(d, root, visual->visual, AllocNone);
    auto window = XCreateWindow(d, root, 0, 0, w, h, 0, visual->depth, InputOutput, visual->visual, CWColormap, &attr);
    if (std::getenv("OSV_TEST_EGL")) {
        display = eglGetDisplay(d);
        CHECK(eglInitialize(display, nullptr, nullptr));
        const EGLint attrs[] = {
            EGL_RENDERABLE_TYPE,
            EGL_OPENGL_ES3_BIT,
            EGL_SURFACE_TYPE,
            EGL_PBUFFER_BIT,
            EGL_RED_SIZE,
            8,
            EGL_GREEN_SIZE,
            8,
            EGL_BLUE_SIZE,
            8,
            EGL_NONE
        };
        EGLint found = 0;
        EGLConfig config = nullptr;
        CHECK(eglChooseConfig(display, attrs, &config, 1, &found) && found);
        const EGLint gl[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
        es = eglCreateContext(display, config, EGL_NO_CONTEXT, gl);
        shared = es;
        const EGLint size[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
        surface = eglCreatePbufferSurface(display, config, size);
        CHECK(eglMakeCurrent(display, surface, surface, es));
    } else
        CHECK(glXMakeCurrent(d, window, context));
    GLuint fbo, rgba, depth;
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glGenRenderbuffers(1, &rgba);
    glBindRenderbuffer(GL_RENDERBUFFER, rgba);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, w, h);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rgba);
    glGenRenderbuffers(1, &depth);
    glBindRenderbuffer(GL_RENDERBUFFER, depth);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    std::cerr << glGetString(GL_RENDERER) << std::endl;
    std::ifstream file(argv[1], std::ios::binary);
    std::vector<char> bytes(std::istreambuf_iterator<char>(file), {});
    CHECK(!bytes.empty());
    std::string dir = (std::filesystem::temp_directory_path()
                       / ("osv-test-" + std::to_string(window) + "-"
                          + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())))
                          .string();
    OsvState s{};
    auto* host = osv_create(dir.c_str());
    CHECK(osv_version() == OSV_ABI && !osv_snapshot(host, &s, 1));
    CHECK(!osv_command(host, OSV_ZOOM, NAN, 0));
    CHECK(!osv_command(host, OSV_FINISH, 4, 0));
    CHECK(!osv_command(host, OSV_FINISH, .5, 0));
    CHECK(!osv_command(host, OSV_DEMO_TURN, -1, 0));
    CHECK(!osv_command(host, OSV_DEMO_TURN, 1.5, 0));
    CHECK(!osv_command(host, OSV_DEMO_TURN, 4, 0));
    CHECK(!osv_command(host, OSV_SET_TURN_CAMERA, 2, 0));
    CHECK(!osv_attach(host, bytes.data(), 16, context));
    CHECK(osv_attach(host, bytes.data(), bytes.size(), shared));
    auto cmd = [&](int id, double x, double y = 0) { CHECK(osv_command(host, id, x, y)); };
    auto tick = [&]() {
        CHECK(osv_draw(host, fbo, w, h));
        CHECK(osv_snapshot(host, &s, sizeof s));
        static std::string error;
        if (error != s.message) {
            error = s.message;
            if (!error.empty())
                std::cerr << error << std::endl;
        }
    };
    auto snapshot = [&](std::string name) {
        cv::Mat rgba(h, w, CV_8UC4), frame;
        glBindFramebuffer(GL_FRAMEBUFFER, fbo);
        glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data);
        cv::cvtColor(rgba, frame, cv::COLOR_RGBA2BGR);
        cv::flip(frame, frame, 0);
        cv::Scalar m, sd;
        cv::meanStdDev(frame, m, sd);
        std::cerr << name << " src=" << s.source << " frame=" << s.frame_id << " stddev=" << sd
                  << " coverage=" << s.coverage << std::endl;
        if (argc > 2)
            cv::imwrite(std::string(argv[2]) + "/" + name + ".png", frame);
        CHECK(sd[0] + sd[1] + sd[2] > 12);
        return frame;
    };
    tick();
    tick();
    CHECK(s.features & OSV_FILAMENT);
    auto first = snapshot("home");
    cmd(OSV_DRAG, 60, 0);
    tick();
    auto other = snapshot("drag");
    CHECK(cv::norm(first, other, cv::NORM_L1) > 100000);
    if (s.source != OSV_DEMO) {
        cmd(OSV_VIEW, OSV_ORBIT);
        cmd(OSV_UNDERBODY, .35);
        bool sawGroup = false, disconnected = false, recovered = false, sawHistory = false;
        const bool reconnect = std::getenv("OSV_TEST_RECONNECT");
        for (int i = 0; i < (reconnect ? 420 : 220); i++) {
            tick();
            if (s.source == OSV_STREAM || s.source == OSV_FILE) {
                CHECK(bool(s.features & OSV_HISTORY) == (s.coverage > 0));
                CHECK(s.coverage >= 0 && s.coverage <= 1);
                if (!sawHistory && s.coverage > .5f) {
                    snapshot("underbody-motion");
                    sawHistory = true;
                }
                if (!sawGroup || i == 219)
                    snapshot("group" + std::to_string(i));
                if (disconnected)
                    recovered = true;
                sawGroup = true;
            } else if (sawGroup && s.source == OSV_UNAVAILABLE) {
                CHECK(!s.valid && s.coverage == 0 && !(s.features & OSV_HISTORY) && !s.recording);
                disconnected = true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
        CHECK(sawGroup);
        if (reconnect)
            CHECK(disconnected && recovered);
    } else {
        for (int v :
             {OSV_ORBIT, OSV_BIRD, OSV_FRONT_WHEELS, OSV_REAR_WHEELS, OSV_CAMERA, OSV_WIDE, OSV_RAW, OSV_QUAD, OSV_SPLIT
             }) {
            cmd(OSV_VIEW, v, 2);
            tick();
            if (v == OSV_FRONT_WHEELS || v == OSV_REAR_WHEELS) {
                CHECK(s.view == v);
                snapshot(std::to_string(v) + "-enter");
            }
            if (v < 5 || v == OSV_SPLIT)
                for (int i = 0; i < 6; i++) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(80));
                    tick();
                }
            if (v < OSV_CAMERA || v == OSV_SPLIT) {
                // Compare the same stationary camera, including the static
                // capture path shared with Android. Preview must not set history.
                for (int i = 0; i < 20 && s.animating; ++i) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(70));
                    tick();
                }
                CHECK(!s.animating);
            }
            const auto blue = snapshot(std::to_string(v));
            if (v == OSV_ORBIT || v == OSV_BIRD || v == OSV_SPLIT) {
                cmd(OSV_UNDERBODY, .42);
                tick();
                CHECK(std::abs(s.opacity - .42f) < .001f && !s.coverage && !(s.features & OSV_HISTORY));
                const auto preview = snapshot(std::to_string(v) + "-preview");
                CHECK(cv::norm(blue, preview, cv::NORM_L1) > 100000);
                const int right = v == OSV_SPLIT ? w / 2 : w * 4 / 5;
                CHECK(cv::norm(blue.colRange(right, w), preview.colRange(right, w), cv::NORM_INF) == 0);
                cmd(OSV_UNDERBODY, 0);
                tick();
                CHECK(s.opacity == 0 && !(s.features & OSV_HISTORY));
                cmd(OSV_UNDERBODY, 1);
                tick();
                CHECK(cv::norm(blue, snapshot(std::to_string(v) + "-opaque"), cv::NORM_INF) == 0);
            }
#ifdef OSV_TEST_NAMED_FINISH
            if (v == OSV_ORBIT || v == OSV_FRONT_WHEELS || v == OSV_REAR_WHEELS) {
                cmd(OSV_FINISH, 3);
                tick();
                const auto red = snapshot(std::to_string(v) + "-red");
                cv::Mat delta, mask;
                cv::absdiff(blue, red, delta);
                cv::extractChannel(delta, mask, 0);
                cv::threshold(mask, mask, 12, 255, cv::THRESH_BINARY);
                CHECK(cv::countNonZero(mask) > w * h / 500);
                CHECK(cv::countNonZero(mask.colRange(0, w / 5)) == 0);
                CHECK(cv::countNonZero(mask.colRange(w * 4 / 5, w)) == 0);
                if (v != OSV_ORBIT) {
                    // In a near-overhead close-up the wheel well makes a shallow
                    // notch in each painted fender. A steep side view exposes the rim.
                    for (int i = 0; i < 2; ++i) {
                        const auto pane = mask.colRange(i * w / 2, (i + 1) * w / 2);
                        const auto body = cv::boundingRect(pane);
                        const auto arch = cv::boundingRect(pane.rowRange(2 * h / 5, 3 * h / 5));
                        CHECK(body.height > .85 * h && body.width < .2 * h);
                        CHECK(arch.width > .6 * body.width && arch.width < .9 * body.width);
                    }
                }
                cmd(OSV_FINISH, 0);
                tick();
            }
#endif
        }
        // Opposite indicators must switch only the right pane, including
        // when the signal changes without an intervening neutral frame.
        const auto rear = snapshot("split-rear");
        const int divider = std::min(int(h * 8.f / 11.f), int(w * .4f));
        cmd(OSV_DEMO_GEAR, 'D');
        cmd(OSV_DEMO_TURN, 1);
        tick();
        CHECK(s.view == OSV_SPLIT && s.side == 3 && (s.features & OSV_TURN_ASSIST));
        const auto leftTurn = snapshot("turn-left");
        cmd(OSV_VIEW, OSV_BIRD);
        cmd(OSV_DEMO_TURN, 2);
        tick();
        CHECK(s.view == OSV_SPLIT && s.side == 1 && (s.features & OSV_TURN_ASSIST));
        const auto rightTurn = snapshot("turn-right");
        CHECK(cv::norm(leftTurn.colRange(0, divider), rightTurn.colRange(0, divider), cv::NORM_INF) == 0);
        CHECK(cv::norm(leftTurn.colRange(divider, w), rightTurn.colRange(divider, w), cv::NORM_L1) > 100000);
        cmd(OSV_DEMO_OBSTACLE, 1, .6);
        tick();
        CHECK(s.side == 1 && s.alert && !(s.features & OSV_TURN_ASSIST));
        const auto sideCamera = snapshot("obstacle-right");
        CHECK(cv::norm(sideCamera, rightTurn, cv::NORM_L1) > 100000);
        cmd(OSV_DEMO_GEAR, 'R');
        tick();
        CHECK(s.side == 2 && !(s.features & OSV_TURN_ASSIST));
        CHECK(cv::norm(rear, snapshot("turn-reverse"), cv::NORM_INF) == 0);
        cmd(OSV_DEMO_OBSTACLE, 0);
        cmd(OSV_DEMO_GEAR, 'D');
        tick();
        CHECK(cv::norm(rightTurn, snapshot("turn-resume"), cv::NORM_INF) == 0);
        cmd(OSV_SET_TURN_CAMERA, 1);
        tick();
        CHECK((s.features & OSV_TURN_CAMERA) && (s.features & OSV_TURN_ASSIST));
        CHECK(cv::norm(sideCamera, snapshot("turn-camera"), cv::NORM_INF) == 0);
        cmd(OSV_DEMO_TURN, 3);
        tick();
        CHECK(!(s.features & OSV_TURN_ASSIST) && s.side == 2);
        CHECK(cv::norm(rear, snapshot("turn-hazards"), cv::NORM_INF) == 0);
        cmd(OSV_SET_TURN_CAMERA, 0);
        cmd(OSV_DEMO_GEAR, 'P');
        cmd(OSV_DEMO_TURN, 0);
        tick();
        cmd(OSV_RECORD, 1);
        tick();
        cmd(OSV_CAPTURE, 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        tick();
        cmd(OSV_RECORD, 0);
        tick();
        CHECK(s.clips == 1);
        cmd(OSV_CLIP, 0);
        tick();
        CHECK(s.view == OSV_REPLAY && s.duration > 0);
        snapshot("dvr");
        cmd(OSV_DEMO_GEAR, 'R');
        tick();
        CHECK(s.view == OSV_SPLIT && s.side == 2 && !s.playing);
        cmd(OSV_VIEW, OSV_HOME);
        tick();
        CHECK(s.view == OSV_SPLIT);
        cmd(OSV_DEMO_GEAR, 'P');
        tick();
        CHECK(s.view == OSV_HOME);
        // Queued view commands during a warning must not replace the user's
        // previous camera or change what is shown when the last signal clears.
        cmd(OSV_VIEW, OSV_WIDE, 3);
        tick();
        cmd(OSV_DEMO_OBSTACLE, 1, .6);
        tick();
        CHECK(s.view == OSV_SPLIT && s.side == 1 && s.alert);
        cmd(OSV_DEMO_GEAR, 'R');
        cmd(OSV_VIEW, OSV_CAMERA, 0);
        cmd(OSV_UNDERBODY, .35);
        tick();
        CHECK(s.view == OSV_SPLIT && s.side == 2 && s.alert);
        cmd(OSV_DEMO_GEAR, 'P');
        tick();
        CHECK(s.view == OSV_SPLIT && s.side == 1 && s.alert);
        cmd(OSV_DEMO_OBSTACLE, 0, 0);
        tick();
        CHECK(s.view == OSV_WIDE && s.side == 3 && !s.alert && s.opacity == .35f);
        cmd(OSV_VIEW, OSV_BIRD, 1);
        tick();
        cmd(OSV_DEMO_GEAR, 'D', .6);
        tick();
        CHECK(s.view == OSV_SPLIT && s.side == 0 && s.alert);
        cmd(OSV_DEMO_GEAR, 'P');
        tick();
        CHECK(s.view == OSV_BIRD && s.side == 1 && !s.alert);
    }
    if (auto* seconds = std::getenv("OSV_STRESS_SECONDS")) {
        using namespace std::chrono;
        const auto start = steady_clock::now();
        const int limit = std::clamp(std::atoi(seconds), 1, 86400);
        std::vector<double> ms;
        int slow = 0;
        while (duration<double>(steady_clock::now() - start).count() < limit) {
            auto begin = steady_clock::now();
            if (ms.size() % 60 == 0)
                cmd(OSV_VIEW, (ms.size() / 60) % 9, 2);
            if (ms.size() % 300 == 0)
                cmd(OSV_THEME, (ms.size() / 300) % 2);
            tick();
            glFinish();
            const double cost = duration<double, std::milli>(steady_clock::now() - begin).count();
            ms.push_back(cost);
            if (cost > 33)
                ++slow;
            std::this_thread::sleep_until(begin + microseconds(16667));
        }
        std::sort(ms.begin(), ms.end());
        std::cerr << "offscreen render incl glFinish, ms n=" << ms.size() << " p50=" << ms[ms.size() / 2]
                  << " p95=" << ms[ms.size() * 95 / 100] << " p99=" << ms[ms.size() * 99 / 100] << " >33=" << slow
                  << std::endl;
    }
    osv_detach(host);
    if (!std::getenv("OSV_BOARD_STREAM")) {
        CHECK(osv_attach(host, bytes.data(), bytes.size(), shared));
        cmd(OSV_VIEW, OSV_HOME);
        tick();
        tick();
        snapshot("restored");
    }
    osv_destroy(host);
    if (s.source == OSV_DEMO) {
        // A fixed pose and a known colour make the real history path testable
        // without racing the video worker. Only the front half was observed.
        osv::Assets assets;
        assets.load(bytes.data(), bytes.size());
        osv::Scene scene;
        scene.load(assets);
        cv::Mat patch(128, 64, CV_8UC4, cv::Scalar::all(0));
        patch.rowRange(0, patch.rows / 2).setTo(cv::Scalar(0, 255, 0, 255));
        osv::Frame input;
        auto& overlay = input.overlay;
        overlay.width = patch.cols;
        overlay.height = patch.rows;
        overlay.history = patch.data;
        overlay.visibility = 1;
        overlay.mapping[0] = overlay.mapping[1] = .5f;
        overlay.mapping[2] = .5f / assets.h.halfSize[1];
        overlay.mapping[3] = .5f / assets.h.halfSize[0];
        scene.upload(input);
        s.source = OSV_STREAM;
        s.view = OSV_BIRD;
        s.valid = 1;
        s.opacity = 1;
        s.features = OSV_HISTORY;
        s.coverage = .5f;
        auto render = [&](const char* label) {
            glBindFramebuffer(GL_FRAMEBUFFER, fbo);
            scene.draw(w, h, s, {180, 90, 1, 1, 0}, overlay);
            return snapshot(label);
        };
        const auto opaque = render("mask-off");
        s.opacity = .35f;
        const auto visible = render("mask-front");
        const auto front = cv::Point(w / 2, h / 2 - h / 12);
        CHECK(visible.at<cv::Vec3b>(front)[1] > opaque.at<cv::Vec3b>(front)[1] + 60);
        CHECK(cv::norm(opaque.rowRange(h / 2 + 4, h), visible.rowRange(h / 2 + 4, h), cv::NORM_INF) == 0);
        overlay.visibility = 0;
        CHECK(cv::norm(opaque, render("mask-expired"), cv::NORM_INF) == 0);
        overlay.visibility = 1;
        s.valid = 0;
        CHECK(cv::norm(opaque, render("mask-invalid"), cv::NORM_INF) == 0);
        s.valid = 1;
        s.features = 0;
        s.coverage = 0;
        CHECK(cv::norm(opaque, render("mask-waiting"), cv::NORM_INF) == 0);
        // Subtract the same pose over two ground colours. This measures light
        // transmitted through the rendered layers, independently of the paint.
        s.features = OSV_HISTORY;
        s.coverage = 1;
        auto transmission = [&](float opacity) {
            s.opacity = opacity;
            patch.setTo(cv::Scalar(0, 255, 0, 255));
            scene.upload(input);
            const auto lit = render("history-green");
            patch.setTo(cv::Scalar(0, 0, 0, 255));
            scene.upload(input);
            cv::Mat diff, green;
            cv::subtract(lit, render("history-black"), diff);
            cv::extractChannel(diff, green, 1);
            return green;
        };
        const auto layers = transmission(.35f);
        const auto wheels = transmission(0);
        CHECK(std::abs(layers.at<uchar>(front) - 166) <= 2);
        CHECK(wheels.at<uchar>(front) == 255);
#ifdef OSV_TEST_NAMED_FINISH
        for (const auto& hub : assets.h.hubs) {
            const int x = cvRound(w / 2 - hub[1] * h / 11);
            const int y = cvRound(h / 2 - hub[0] * h / 11);
            const cv::Rect tread(x - 2, y - 4, 4, 8);
            // Wheels pass 45% of the ground (115/255) before contact
            // shadows. The body above them passes 65% of that light.
            const double wheel = cv::mean(wheels(tread))[0];
            const double both = cv::mean(layers(tread))[0];
            CHECK(wheel > 66 && wheel <= 117);
            CHECK(std::abs(both - .65 * wheel) <= 3);
        }
#endif
        scene.release();
    }
    if (display) {
        eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        eglDestroyContext(display, es);
        eglDestroySurface(display, surface);
        eglTerminate(display);
    }
    glXMakeCurrent(d, None, nullptr);
    glXDestroyContext(d, context);
    XDestroyWindow(d, window);
    XFreeColormap(d, attr.colormap);
    XFree(visual);
    XCloseDisplay(d);
    std::filesystem::remove_all(dir);
    return 0;
} catch (const std::exception& e) {
    std::cerr << "FAIL " << e.what() << std::endl;
    return 1;
}
