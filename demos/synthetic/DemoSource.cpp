#include "DemoSource.h"
#include <cmath>

namespace avm {
namespace {
const float headings[] = {0, -Pi / 2, Pi, Pi / 2};
void buildDemoGroundMap(const Rig &rig, Frames &ground) {
    for (int c = 0; c < 4; ++c) {
        const auto &l = rig[c];
        auto &map = ground[c];
        map.create(l.size, CV_32FC2);
        for (int y = 0; y < map.rows; ++y)
            for (int x = 0; x < map.cols; ++x) {
                float u = (x - l.equidistant.cx) / l.equidistant.fx,
                      v = (y - l.equidistant.cy) / l.equidistant.fy;
                float theta = std::hypot(u, v), ratio = theta > 0 ? std::sin(theta) / theta : 1;
                auto ray = l.opticalToWorld * cv::Vec3f(u * ratio, v * ratio, std::cos(theta));
                cv::Vec2f hit(0, 10000);
                if (ray[2] < -.025f) {
                    float depth = -l.origin[2] / ray[2];
                    hit = {l.origin[0] + depth * ray[0], l.origin[1] + depth * ray[1]};
                }
                map.at<cv::Vec2f>(y, x) = hit;
            }
    }
}
void renderDemoFrames(const Frames &ground, double time, Frames &frames) {
    const float distance = float(time * 1.2);
    for (int c = 0; c < 4; ++c) {
        auto &image = frames[c];
        image.create(ground[c].size(), CV_8UC3);
        for (int y = 0; y < image.rows; ++y) {
            const auto *p = ground[c].ptr<cv::Vec2f>(y);
            auto *out = image.ptr<cv::Vec3b>(y);
            for (int x = 0; x < image.cols; ++x) {
                float wx = p[x][0] + distance, wy = p[x][1];
                if (wy > 9999) {
                    out[x] = {176, 145, 105};
                    continue;
                }
                const int tile = (cvFloor(wx * 1.3) + cvFloor(wy * 1.3)) & 1;
                const uchar gray = uchar(66 + tile * 16 + c * 5);
                out[x] = {gray, gray, gray};
                if (std::abs(std::abs(wy) - 1.85f) < .07f)
                    out[x] = {205, 235, 240};
                if (std::abs(wy) > 3.6f)
                    out[x] = {53, 95, 70};
                if (std::abs(std::remainder(wx, 8.0f) - 2.5f) < .46f && std::abs(wy - .2f) < .3f)
                    out[x] = {38, 118, 220};
                if (std::abs(wx - distance - 3.8f) < .3f && std::abs(wy - 2 * std::sin(time)) < .25f)
                    out[x] = {20, 180, 50};
            }
        }
    }
}
} // namespace

Rig demoRig(const VehicleGeometry &vehicle) {
    Rig rig;
    const VehicleGeometry reference;
    const float xScale = vehicle.length() / reference.length();
    const float yScale = vehicle.bodyWidthM / reference.bodyWidthM;
    const cv::Vec3f centers[] = {
        {2.35f, 0, 0.85f}, {0.5f, -1.05f, 1.12f}, {-2.35f, 0, 0.85f}, {0.5f, 1.05f, 1.12f}};
    for (int i = 0; i < 4; ++i) {
        auto &l = rig[i];
        l.size = {640, 480};
        l.heading = headings[i];
        l.origin = {centers[i][0] * xScale, centers[i][1] * yScale, centers[i][2]};
        l.opticalToWorld = viewAxes(l.heading, -32 * Pi / 180);
        auto &c = l.equidistant;
        c.image_width = l.size.width;
        c.image_height = l.size.height;
        c.fx = c.image_width / (200 * Pi / 180);
        c.fy = c.image_height / (134 * Pi / 180);
        c.cx = (c.image_width - 1) * 0.5f;
        c.cy = (c.image_height - 1) * 0.5f;
    }
    return rig;
}

DemoSource::DemoSource(const Rig &rig, double rate) {
    m_rate = rate > 0 ? rate : 30;
    buildDemoGroundMap(rig, m_ground);
}

VehicleSignals DemoSource::vehicleSignals(double time) {
    VehicleSignals result;
    result.gear = {Gear::Drive, time};
    result.speedKmh = {4.32f, time};
    result.frontWheelDeg = {0, time};
    return result;
}

bool DemoSource::read(ImageSet &images) {
    images.frameId = m_frame++;
    images.exposureSeconds = images.frameId / m_rate;
    renderDemoFrames(m_ground, images.exposureSeconds, images.bgr);
    return true;
}
} // namespace avm
