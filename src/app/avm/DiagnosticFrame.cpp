#include "DiagnosticFrame.h"
#include "adapters/avm/VideoCanvas.h"
#include "avm/ParkingMode.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace avm {
using namespace canvas;
std::string viewName(View v) {
    switch (v.mode) {
    case Mode::Auto:
        return "auto";
    case Mode::Bird:
        return "bird";
    case Mode::Orbit:
        return std::string("orbit-") + sideName(v.side);
    case Mode::Single:
        return sideName(v.side);
    case Mode::Split:
        return std::string("split-") + sideName(v.side);
    case Mode::SplitOrbit:
        return std::string("split-orbit-") + sideName(v.side);
    case Mode::Wide:
        return std::string("wide-") + sideName(v.side);
    case Mode::Terrain:
        return "terrain";
    case Mode::Standby:
        return "standby";
    }
    throw std::logic_error("Invalid view");
}
View parseView(const std::string &value) {
    if (value == "orbit")
        return {Mode::Orbit, Rear};
    if (value == "wide")
        return {Mode::Wide, Front};
    for (Mode mode : {Mode::Auto, Mode::Bird, Mode::Orbit, Mode::Single, Mode::Split, Mode::SplitOrbit,
                      Mode::Wide, Mode::Terrain, Mode::Standby}) {
        for (int side = 0; side < 4; ++side) {
            View view(mode, side);
            if (viewName(view) == value)
                return view;
        }
    }
    throw std::invalid_argument("Unknown AVM view: " + value);
}
namespace {
using V = cv::Vec3f;
using P = cv::Point;
const cv::Scalar amber(35, 190, 255), red(55, 65, 235), green(125, 210, 90), white(245, 245, 245);

template <class Project>
void drawSonar(cv::Mat &image, const std::vector<SonarMarker> &sonar, int side,
               Project project) {
    const cv::Scalar colors[] = {green, amber, red};
    for (const auto &marker : sonar) {
        if (side >= 0 && side != marker.side)
            continue;
        cv::Point2f a, b;
        if (project(marker.from, a) && project(marker.to, b))
            cv::line(image, a, b, colors[int(marker.zone)], 5, cv::LINE_AA);
    }
}

struct OrbitCamera {
    V eye, right, down, forward;
    OrbitCamera(double yaw, double elevation) {
        eye = V(float(11 * std::cos(yaw) * std::cos(elevation)),
                float(11 * std::sin(yaw) * std::cos(elevation)), float(11 * std::sin(elevation) + 1));
        forward = V(0, 0, 0.45f) - eye;
        forward *= 1.0f / cv::norm(forward);
        right = forward.cross(V(0, 0, 1));
        right *= 1.0f / cv::norm(right);
        down = forward.cross(right);
    }
    V project(V p) const {
        V delta = p - eye;
        const float z = delta.dot(forward);
        return {PanelWidth * 0.5f + 470 * delta.dot(right) / z,
                PanelHeight * 0.52f + 470 * delta.dot(down) / z, z};
    }
};
struct Face {
    std::vector<V> p;
    cv::Scalar color;
};
void drawVehicleModel(cv::Mat &out, const OrbitCamera &camera, float wheel, float steer, const VehicleGeometry &vehicle) {
    const VehicleGeometry reference;
    const float bumper = reference.halfLength();
    const float lengthScale = vehicle.length() / reference.length();
    const float widthScale = vehicle.bodyWidthM / reference.bodyWidthM;
    std::vector<Face> faces;
    auto body = [&](float lo, float hi, float w, float bottom, float top, float inset, cv::Scalar paint) {
        V p[] = {{lo, -w, bottom},
                 {hi, -w, bottom},
                 {hi, w, bottom},
                 {lo, w, bottom},
                 {lo + inset, -w * .91f, top},
                 {hi - inset, -w * .91f, top},
                 {hi - inset, w * .91f, top},
                 {lo + inset, w * .91f, top}};
        for (int i = 0; i < 4; ++i) {
            int j = (i + 1) % 4;
            faces.push_back({{p[i], p[j], p[j + 4], p[i + 4]}, paint * (.65 + i * .08)});
        }
        faces.push_back({{p[4], p[5], p[6], p[7]}, paint});
    };
    body(-bumper, bumper, reference.halfWidth() * .95f, .38f, 1.02f, .12f, {165, 174, 180});
    body(-1.4f, 1.13f, .92f, 1.0f, 1.63f, .38f, {85, 114, 130});
    auto windshield = [&](float base, float top) {
        faces.push_back(
            {{{base, -.83f, 1.08f}, {base, .83f, 1.08f}, {top, .74f, 1.56f}, {top, -.74f, 1.56f}},
             {77, 65, 53}});
    };
    windshield(1.10f, .82f);
    windshield(-1.37f, -1.09f);
    for (int side : {-1, 1}) {
        float y = float(side);
        auto glass = [&](float a, float b, float atop, float btop) {
            faces.push_back({{{a, y * .918f, 1.09f},
                              {b, y * .918f, 1.09f},
                              {btop, y * .857f, 1.55f},
                              {atop, y * .857f, 1.55f}},
                             {74, 63, 52}});
        };
        glass(-1.30f, -.19f, -1.06f, -.19f);
        glass(-.11f, 1.03f, -.11f, .76f);
        for (int end : {-1, 1}) {
            float e = float(end);
            faces.push_back({{{e * (bumper - .07f), y * .55f, .77f},
                              {e * (bumper - .07f), y * .95f, .77f},
                              {e * (bumper - .096f), y * .90f, .91f},
                              {e * (bumper - .096f), y * .58f, .91f}},
                             end > 0 ? cv::Scalar(208, 235, 247) : cv::Scalar(42, 46, 220)});
        }
    }
    for (auto &face : faces)
        for (auto &point : face.p) {
            point[0] *= lengthScale;
            point[1] *= widthScale;
        }
    const float tyreScale = vehicle.wheelRadiusM / reference.wheelRadiusM;
    for (int axle : {-1, 1})
        for (int side : {-1, 1}) {
            const float angle = axle > 0 ? steer * Pi / 180 : 0;
            V center(axle > 0 ? vehicle.frontAxleX() : vehicle.rearAxleX(),
                     side * (vehicle.halfWidth() - .065f), .38f * tyreScale);
            V along(std::cos(angle), std::sin(angle), 0),
                across(-std::sin(angle) * side, std::cos(angle) * side, 0);
            auto rim = [&](float phase, float radius, float offset) -> V {
                radius *= tyreScale;
                return center + along * (radius * std::cos(phase)) + V(0, 0, radius * std::sin(phase)) +
                       across * offset;
            };
            std::vector<V> disc;
            for (int i = 0; i < 16; ++i) {
                const float a = i * Pi / 8, b = (i + 1) * Pi / 8;
                disc.push_back(rim(a, .35f, .09f));
                faces.push_back(
                    {{rim(a, .35f, -.13f), rim(b, .35f, -.13f), rim(b, .35f, .09f), rim(a, .35f, .09f)},
                     {39, 42, 44}});
            }
            faces.push_back({disc, {50, 52, 55}});
            for (int i = 0; i < 5; ++i) {
                float a = wheel + i * 2 * Pi / 5;
                faces.push_back(
                    {{rim(a, 0, .10f), rim(a, .24f, .105f), rim(a + .23f, .24f, .105f)}, {205, 210, 212}});
            }
        }
    struct Polygon {
        float depth;
        std::vector<P> points;
        cv::Scalar color;
    };
    std::vector<Polygon> polygons;
    for (const auto &f : faces) {
        Polygon polygon{0, {}, f.color};
        for (const auto &p : f.p) {
            auto q = camera.project(p);
            polygon.depth += q[2];
            polygon.points.emplace_back(cvRound(q[0]), cvRound(q[1]));
        }
        polygon.depth /= polygon.points.size();
        polygons.push_back(polygon);
    }
    std::stable_sort(polygons.begin(), polygons.end(),
                     [](const Polygon &a, const Polygon &b) { return a.depth > b.depth; });
    for (const auto &p : polygons)
        cv::fillConvexPoly(out, p.points, p.color, cv::LINE_AA);
}
void overlayGuides(cv::Mat &image, const Rig &rig, const FrameResult &result, Guides mode, bool rear,
                   const ParkingGuideConfig &config) {
    if (result.trackEnd != Rear)
        return;

    const PanelProjection panel(rig[Rear], image.size(), false);
    const auto &samples = result.track(mode);
    const double middle = config.rearMarkerM + .4 * (config.rearRangeM - config.rearMarkerM);
    std::array<cv::Point2f, 2> previous;
    std::array<bool, 2> visibleBefore{};
    double lastDistance = config.bumperGapM;
    for (const auto &sample : samples) {
        std::array<cv::Point2f, 2> pixels;
        std::array<bool, 2> visible;
        const cv::Scalar color = sample.distanceM <= config.rearMarkerM ? red : (lastDistance < middle ? amber : green);
        for (size_t side = 0; side < 2; ++side) {
            const auto p = sample.rails[side];
            if (rear)
                visible[side] = panel.pixel({p.x, p.y, 0}, pixels[side]);
            else {
                pixels[side] = birdPixel(p.x, p.y, result.grid);
                visible[side] = true;
            }
            if (visible[side] && visibleBefore[side])
                cv::line(image, previous[side], pixels[side], color, 2, cv::LINE_AA);
        }
        const bool marker = sample.distanceM == config.rearMarkerM || sample.distanceM == config.rearRangeM ||
                            (lastDistance < middle && sample.distanceM >= middle);
        if (marker && visible[0] && visible[1])
            cv::line(image, pixels[0], pixels[1], color, 1, cv::LINE_AA);
        previous = pixels;
        visibleBefore = visible;
        lastDistance = sample.distanceM;
    }
}
cv::Mat renderBirdView(const Rig &rig, const FrameResult &result, Guides guides, bool terrain,
                       const ParkingGuideConfig &config, const VehicleGeometry &vehicle, const cv::Mat &outline) {
    cv::Mat out = (terrain ? result.terrain : result.bird).clone();
    const cv::Rect body = carFootprint(vehicle);
    std::vector<cv::Point> polygonPixels;
    for (const auto &point : vehicle.outlineM)
        polygonPixels.emplace_back(birdPixel(point[0], point[1], vehicle.grid));
    if (terrain) {
        cv::Mat car = out(body);
        // Distinguish unseen terrain from real dark pavement and markings.
        const auto known = result.terrainKnown(body);
        for (int y = 0; y < car.rows; ++y) {
            auto *row = car.ptr<cv::Vec3b>(y);
            const auto *valid = known.ptr<uchar>(y);
            for (int x = 0; x < car.cols; ++x)
                if (!valid[x] && (outline.empty() || outline.at<uchar>(y, x)))
                    row[x] = (x + y) % 12 < 2 ? cv::Vec3b(150, 144, 136) : cv::Vec3b(126, 121, 115);
        }
    } else if (!outline.empty()) {
        out(body).setTo(cv::Scalar(167, 177, 182), outline);
        cv::polylines(out, polygonPixels, true, {195, 200, 202}, 1, cv::LINE_AA);
    } else {
        const VehicleGeometry reference;
        const double lengthScale = vehicle.length() / reference.length();
        const double widthScale = vehicle.bodyWidthM / reference.bodyWidthM;
        const auto carPixel = [&](double x, double y) {
            return birdPixel(x * lengthScale, y * widthScale, vehicle.grid);
        };
        auto polygon = [&](std::initializer_list<cv::Point2f> carPoints, cv::Scalar color) {
            std::vector<P> points;
            for (auto p : carPoints)
                points.emplace_back(carPixel(p.x, p.y));
            cv::fillConvexPoly(out, points, color, cv::LINE_AA);
        };
        polygon({{2.46f, .69f},
                 {2.32f, .96f},
                 {1.55f, 1.05f},
                 {-1.75f, 1.05f},
                 {-2.39f, .89f},
                 {-2.46f, .66f},
                 {-2.46f, -.66f},
                 {-2.39f, -.89f},
                 {-1.75f, -1.05f},
                 {1.55f, -1.05f},
                 {2.32f, -.96f},
                 {2.46f, -.69f}},
                {167, 177, 182});
        polygon({{1.31f, .91f}, {.78f, .76f}, {.78f, -.76f}, {1.31f, -.91f}}, {79, 73, 63});
        polygon({{-1.43f, .89f}, {-1.09f, .74f}, {-1.09f, -.74f}, {-1.43f, -.89f}}, {77, 69, 58});
        for (int sign : {-1, 1}) {
            float s = float(sign);
            polygon({{1.20f, s * .91f}, {.66f, s * .77f}, {-1.0f, s * .77f}, {-1.32f, s * .92f}},
                    {72, 65, 55});
            cv::line(out, carPixel(2.32, s * .58), carPixel(2.22, s * .90), {211, 241, 250}, 2,
                     cv::LINE_AA);
            cv::line(out, carPixel(-2.32, s * .60), carPixel(-2.25, s * .91), red, 2, cv::LINE_AA);
        }
    }
    if (terrain) {
        if (outline.empty())
            cv::rectangle(out, body, {195, 200, 202}, 1, cv::LINE_AA);
        else
            cv::polylines(out, polygonPixels, true, {195, 200, 202}, 1, cv::LINE_AA);
        cv::arrowedLine(out, {body.x + body.width / 2, body.y + 18}, {body.x + body.width / 2, body.y + 4},
                        white, 2);
    }
    drawSonar(out, result.parking.sonar, -1, [&](cv::Point2f ground, cv::Point2f &pixel) {
        pixel = birdPixel(ground.x, ground.y, vehicle.grid);
        return true;
    });
    for (auto box : result.alerts.moving)
        cv::rectangle(out, box, amber, 2);
    overlayGuides(out, rig, result, guides, false, config);
    return out;
}
} // namespace
cv::Mat DiagnosticFrame::renderOrbit(Panorama &pano, const Vehicle &v, double wheel, double yaw, double pitch) {
    const OrbitCamera cam(yaw, pitch);
    const auto &atlas = pano.atlas();
    if (m_orbitMap.empty() || yaw != m_yaw || pitch != m_pitch) {
        m_yaw = yaw;
        m_pitch = pitch;
        cv::Mat map(PanelHeight, PanelWidth, CV_32FC2, cv::Scalar(-1, -1));
        cv::Mat depth(map.size(), CV_32F, cv::Scalar(0));
        const auto &mesh = pano.bowl();
        const auto &indices = pano.indices();
        const int cols = pano.columns();
        std::vector<V> points(mesh.size() / 3);
        for (size_t i = 0; i < points.size(); ++i)
            points[i] = cam.project({mesh[3 * i], mesh[3 * i + 1], mesh[3 * i + 2]});
        const float us = float(atlas.cols) / cols, vs = float(atlas.rows - 1) / (points.size() / cols - 1);
        for (size_t i = 0; i < indices.size(); i += 3) {
            unsigned ids[] = {indices[i], indices[i + 1], indices[i + 2]};
            V a = points[ids[0]], b = points[ids[1]], c = points[ids[2]];
            if (std::min({a[2], b[2], c[2]}) <= .05f)
                continue;
            const float det = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1]);
            if (std::abs(det) < .001f)
                continue;
            float u[3], vv[3];
            for (int j = 0; j < 3; ++j) {
                u[j] = float(ids[j] % cols) * us;
                vv[j] = float(ids[j] / cols) * vs;
            }
            if (*std::max_element(u, u + 3) - *std::min_element(u, u + 3) > atlas.cols / 2)
                for (auto &val : u)
                    if (val < atlas.cols / 2)
                        val += atlas.cols;
            int x0 = std::max(0, cvFloor(std::min({a[0], b[0], c[0]}))),
                x1 = std::min(map.cols - 1, cvCeil(std::max({a[0], b[0], c[0]})));
            int y0 = std::max(0, cvFloor(std::min({a[1], b[1], c[1]}))),
                y1 = std::min(map.rows - 1, cvCeil(std::max({a[1], b[1], c[1]})));
            for (int y = y0; y <= y1; ++y)
                for (int x = x0; x <= x1; ++x) {
                    float l = ((b[1] - c[1]) * (x + .5f - c[0]) + (c[0] - b[0]) * (y + .5f - c[1])) / det;
                    float m = ((c[1] - a[1]) * (x + .5f - c[0]) + (a[0] - c[0]) * (y + .5f - c[1])) / det;
                    float n = 1 - l - m;
                    if (std::min({l, m, n}) < -.0001f)
                        continue;
                    l /= a[2];
                    m /= b[2];
                    n /= c[2];
                    float z = l + m + n;
                    if (z <= depth.at<float>(y, x))
                        continue;
                    depth.at<float>(y, x) = z;
                    map.at<cv::Point2f>(y, x) = {
                        std::fmod((l * u[0] + m * u[1] + n * u[2]) / z, float(atlas.cols)),
                        (l * vv[0] + m * vv[1] + n * vv[2]) / z};
                }
        }
        cv::convertMaps(map, cv::noArray(), m_orbitMap, m_fraction, CV_16SC2);
    }
    cv::Mat padded, out;
    cv::copyMakeBorder(atlas, padded, 0, 0, 0, 1, cv::BORDER_WRAP);
    cv::remap(padded, out, m_orbitMap, m_fraction, cv::INTER_LINEAR, cv::BORDER_CONSTANT, {27, 32, 36});
    drawVehicleModel(out, cam, float(wheel), v.steering, m_vehicle);
    return out;
}
double DiagnosticFrame::knownUnderbody(const FrameResult &result) const {
    const auto known = result.terrainKnown(carFootprint(m_vehicle));
    if (m_outline.empty())
        return double(cv::countNonZero(known)) / known.total();
    return cv::mean(known, m_outline)[0] / 255.;
}

cv::Mat DiagnosticFrame::composeFrame(Panorama &pano, const FrameResult &result, View view, Guides guides,
                                 double azimuth, double elevation) {
    const auto &rig = pano.rig();
    const auto &v = result.vehicle;
    const auto &alerts = result.alerts;
    cv::Mat out(720, 1280, CV_8UC3, cv::Scalar(24, 28, 30));
    const bool split = view.mode == Mode::Split || view.mode == Mode::SplitOrbit;
    cv::Rect full(0, 32, 1280, 650), primary = split ? cv::Rect(0, 32, 498, 650) : full;
    if (split || view.mode == Mode::Bird || view.mode == Mode::Terrain) {
        fit(renderBirdView(rig, result, guides, view.mode == Mode::Terrain, m_guideConfig, m_vehicle, m_outline), out,
            primary);
    }
    cv::Rect secondary = split ? cv::Rect(502, 32, 778, 650) : full;
    if (view.mode == Mode::Orbit || view.mode == Mode::SplitOrbit) {
        const double anchors[] = {0, -Pi / 2, Pi, Pi / 2};
        double yaw = anchors[view.side] + azimuth;
        if (view.mode == Mode::SplitOrbit && (view.side == Left || view.side == Right))
            yaw += (view.side == Left ? 1 : -1) * Pi / 4;
        fit(renderOrbit(pano, v, result.wheelAngleRad, yaw, elevation), out, secondary);
    } else if (view.mode == Mode::Single || view.mode == Mode::Split || view.mode == Mode::Wide ||
               view.mode == Mode::Standby) {
        const bool wide = view.mode == Mode::Wide;
        const int side = view.mode == Mode::Standby ? Front : view.side;
        cv::Mat image = pano.single(side, wide);
        if (!wide) {
            if (side == Rear)
                overlayGuides(image, rig, result, guides, true, m_guideConfig);
            const PanelProjection panel(rig[side], image.size(), side == Front);
            drawSonar(image, result.parking.sonar, side, [&](cv::Point2f ground, cv::Point2f &pixel) {
                return panel.pixel({ground.x, ground.y, 0}, pixel);
            });
        }
        if (side == Rear)
            cv::flip(image, image, 1);
        fit(image, out, secondary);
    }
    text(out, viewName(view), {18, 24}, .68);
    text(out, speedLabel(v), {970, 24}, .62);
    std::string warnings;
    if (!alerts.moving.empty())
        warnings += "MOVING OBJECT   ";
    if (alerts.lane)
        warnings += alerts.lane < 0 ? "LANE LEFT   " : "LANE RIGHT   ";
    if (alerts.blindLeft)
        warnings += "BLIND LEFT   ";
    if (alerts.blindRight)
        warnings += "BLIND RIGHT";
    if (!warnings.empty()) {
        cv::rectangle(out, {255, 0, 700, 32}, {25, 38, 96}, cv::FILLED);
        text(out, warnings, {266, 23}, .59, amber);
    } else if (view.mode == Mode::Terrain)
        text(out, "Floor history   /   Hatched areas are unobserved", {266, 23}, .54);
    return out;
}
} // namespace avm
