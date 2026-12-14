#include "avm/Types.h"
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <stdexcept>

namespace avm {
Nv12Image Nv12Image::fromPacked(const cv::Mat &rows) {
    if (rows.empty() || rows.type() != CV_8UC1 || rows.rows % 3 || rows.cols % 2)
        throw std::invalid_argument("Expected even-sized NV12 Y and UV rows");
    const int h = rows.rows / 3 * 2;
    return {rows.rowRange(0, h), rows.rowRange(h, rows.rows).reshape(2), {}};
}

void Nv12Image::validate() const {
    if (y.empty() || uv.empty() || y.type() != CV_8UC1 || uv.type() != CV_8UC2 ||
        y.cols % 2 || y.rows % 2 || uv.cols != y.cols / 2 || uv.rows != y.rows / 2 ||
        y.step < size_t(y.cols) || uv.step < size_t(y.cols))
        throw std::invalid_argument("Invalid NV12 dimensions, stride or plane type");
}

bool ImageSet::isNv12() const {
    for (const auto &image : nv12)
        if (!image.y.empty() || !image.uv.empty()) {
            for (size_t i = 0; i < nv12.size(); ++i) {
                if (!bgr[i].empty())
                    throw std::invalid_argument("Cannot mix NV12 and BGR cameras");
                nv12[i].validate();
            }
            return true;
        }
    return false;
}

ImageSet ImageSet::asBgr() const {
    if (!isNv12())
        return *this;
    ImageSet result({}, exposureSeconds, frameId);
    for (size_t i = 0; i < nv12.size(); ++i)
        cv::cvtColorTwoPlane(nv12[i].y, nv12[i].uv, result.bgr[i], cv::COLOR_YUV2BGR_NV12);
    return result;
}

const char *sideName(int side) {
    static const char *names[] = {"front", "right", "rear", "left"};
    return names[side];
}
cv::Point2f birdPixel(double x, double y, const BirdGrid &grid) {
    return {float((grid.width - 1) * 0.5 - y * grid.pixelsPerMetre),
            float((grid.height - 1) * 0.5 - x * grid.pixelsPerMetre)};
}
cv::Point2f groundPoint(double col, double row, const BirdGrid &grid) {
    return {float(((grid.height - 1) * 0.5 - row) / grid.pixelsPerMetre),
            float(((grid.width - 1) * 0.5 - col) / grid.pixelsPerMetre)};
}
namespace {
using Point = VehicleGeometry::Point;
double cross(const Point &a, const Point &b, const Point &p) {
    return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
}
bool onEdge(const Point &a, const Point &b, const Point &p) {
    return cross(a, b, p) == 0 && p[0] >= std::min(a[0], b[0]) && p[0] <= std::max(a[0], b[0]) &&
           p[1] >= std::min(a[1], b[1]) && p[1] <= std::max(a[1], b[1]);
}
bool intersects(const Point &a, const Point &b, const Point &c, const Point &d) {
    return onEdge(a, b, c) || onEdge(a, b, d) || onEdge(c, d, a) || onEdge(c, d, b) ||
           (cross(a, b, c) * cross(a, b, d) < 0 && cross(c, d, a) * cross(c, d, b) < 0);
}
} // namespace

bool insideCar(double x, double y, const VehicleGeometry &vehicle) {
    if (std::abs(x) > vehicle.halfLength() || std::abs(y) > vehicle.halfWidth())
        return false;
    const auto &points = vehicle.outlineM;
    if (points.empty())
        return true;
    const Point p{{x, y}};
    bool in = false;
    for (size_t i = 0, j = points.size() - 1; i < points.size(); j = i++) {
        const auto &a = points[j], &b = points[i];
        if (onEdge(a, b, p))
            return true;
        if ((a[1] > y) != (b[1] > y) && (cross(a, b, p) > 0) == (b[1] > a[1]))
            in = !in;
    }
    return in;
}
bool validVehicleSignals(const Vehicle &vehicle) {
    return std::string("PRND").find(vehicle.gear) != std::string::npos &&
           vehicle.speed >= 0 && vehicle.speed <= 300 && std::abs(vehicle.steering) <= 60 &&
           vehicle.turn >= 0 && vehicle.turn <= 3;
}
VehicleSignals VehicleSignals::synchronized(const Vehicle &v, double time) {
    VehicleSignals result;
    if (!v.valid)
        return result;
    result.gear = {Gear(v.gear), time};
    result.speedKmh = {v.speed, time};
    result.frontWheelDeg = {v.steering, time};
    result.indicator = {Indicator(v.turn), time};
    result.avmButton = {v.button, time};
    result.sonarM.reserve(v.sonar.size());
    for (float range : v.sonar)
        result.sonarM.emplace_back(range, time);
    for (size_t i = 0; i < v.blind.size(); ++i)
        result.blindM[i] = {v.blind[i], time};
    return result;
}

Vehicle VehicleSignals::at(double time, double maxAge) const {
    Vehicle v;
    if (!gear.fresh(time, maxAge) || !speedKmh.fresh(time, maxAge) || !frontWheelDeg.fresh(time, maxAge))
        return v;
    v.gear = char(gear.value);
    v.speed = speedKmh.value;
    v.steering = frontWheelDeg.value;
    if (!validVehicleSignals(v))
        return {};
    v.valid = true;
    if (indicator.fresh(time, maxAge) && indicator.value >= Indicator::Off && indicator.value <= Indicator::Hazard)
        v.turn = int(indicator.value);
    v.button = avmButton.fresh(time, maxAge) && avmButton.value;
    const auto range = [&](const SignalSample<float> &sample) {
        return sample.fresh(time, maxAge) && std::isfinite(sample.value) && sample.value >= 0 ? sample.value : -1.f;
    };
    v.sonar.resize(sonarM.size());
    for (size_t i = 0; i < sonarM.size(); ++i)
        v.sonar[i] = range(sonarM[i]);
    for (size_t i = 0; i < blindM.size(); ++i)
        v.blind[i] = range(blindM[i]);
    return v;
}

cv::Rect carFootprint(const VehicleGeometry &vehicle) {
    const auto lo = birdPixel(vehicle.halfLength(), vehicle.halfWidth(), vehicle.grid);
    const auto hi = birdPixel(-vehicle.halfLength(), -vehicle.halfWidth(), vehicle.grid);
    return {cv::Point(cvCeil(lo.x), cvCeil(lo.y)), cv::Point(cvFloor(hi.x) + 1, cvFloor(hi.y) + 1)};
}
cv::Mat outlineMask(const VehicleGeometry &vehicle, int scale) {
    if (scale != 1 && scale != 2)
        throw std::invalid_argument("Expected standard or double-density ground");
    if (vehicle.outlineM.empty())
        return {};
    validateVehicleGeometry(vehicle);
    const auto area = carFootprint(vehicle);
    cv::Mat mask(area.size() * scale, CV_8U);
    for (int y = 0; y < mask.rows; ++y) {
        auto *row = mask.ptr<uchar>(y);
        for (int x = 0; x < mask.cols; ++x) {
            const auto p = groundPoint(area.x + (x + .5) / scale - .5, area.y + (y + .5) / scale - .5, vehicle.grid);
            row[x] = insideCar(p.x, p.y, vehicle) ? 255 : 0;
        }
    }
    return mask;
}
void validateGrid(const BirdGrid &grid) {
    // Version 1 scene packets use uint16 indices with 65535 reserved as the end marker.
    if (grid.width < 4 || grid.width > 2048 || grid.height < 4 || grid.height > 2048 || grid.width % SceneScale ||
        grid.height % SceneScale || sceneSize(grid).area() > 65535 ||
        !(grid.pixelsPerMetre >= 1 && grid.pixelsPerMetre <= 128))
        throw std::invalid_argument("Invalid bird grid size, density or scene index range");
}
void validateVehicleGeometry(const VehicleGeometry &vehicle) {
    const auto &grid = vehicle.grid;
    validateGrid(grid);
    if (!(vehicle.wheelbaseM > 0 && vehicle.wheelRadiusM > 0 && std::isfinite(vehicle.wheelRadiusM) &&
          vehicle.bodyWidthM > 0 && vehicle.frontOverhangM > 0 && vehicle.rearOverhangM > 0 &&
          vehicle.length() * grid.pixelsPerMetre < grid.height &&
          vehicle.bodyWidthM * grid.pixelsPerMetre < grid.width) ||
        carFootprint(vehicle).empty())
        throw std::invalid_argument("Vehicle geometry must be positive and fit the bird's-eye grid");
    const auto &g = vehicle.ground;
    if (!(g.nearSideM >= 0 && g.nearEndM >= 0 && g.sideShadowM >= 0 && g.bumperShadowM >= 0 && g.mountInsetM >= 0 &&
          g.edgeFeatherPx > 0 && std::isfinite(g.edgeFeatherPx) && std::isfinite(g.mountInsetM) &&
          std::max(g.nearSideM, g.sideShadowM) <= 2048 && std::max(g.nearEndM, g.bumperShadowM) <= 2048))
        throw std::invalid_argument("Invalid ground projection or shadow margins");
    const auto &p = vehicle.outlineM;
    const auto n = p.size();
    if (!n)
        return;
    if (n < 3 || n > 64)
        throw std::invalid_argument("Expected 3 to 64 vehicle outline vertices");
    double twiceArea = 0;
    for (size_t i = 0; i < n; ++i) {
        const auto &a = p[i], &b = p[(i + 1) % n], &c = p[(i + 2) % n];
        if (!(std::abs(a[0]) <= vehicle.halfLength() && std::abs(a[1]) <= vehicle.halfWidth()) || a == b ||
            onEdge(a, b, c) || onEdge(b, c, a))
            throw std::invalid_argument("Invalid vehicle outline vertex or overlapping edge");
        twiceArea += a[0] * b[1] - a[1] * b[0];
        for (size_t j = i + 2; j < n; ++j)
            if ((j + 1) % n != i && intersects(a, b, p[j], p[(j + 1) % n]))
                throw std::invalid_argument("Self-intersecting vehicle outline");
    }
    if (std::abs(twiceArea) < 1e-8 || !insideCar(0, 0, vehicle))
        throw std::invalid_argument("Vehicle outline must enclose the vehicle centre");
}
cv::Mat sceneTransform(const cv::Mat &birdTransform) {
    cv::Mat warp = birdTransform.clone();
    for (int i = 0; i < 2; ++i)
        warp.at<double>(i, 2) = (warp.at<double>(i, 2) + .5 * (SceneScale - 1) *
            (warp.at<double>(i, 0) + warp.at<double>(i, 1) - 1.)) / SceneScale;
    return warp;
}

cv::Mat previousToCurrent(const Motion &m, const BirdGrid &grid) {
    const double c = std::cos(m.yaw), s = std::sin(m.yaw);
    const cv::Point2f center = birdPixel(0, 0, grid);
    const double u = (c * m.y - s * m.x) * grid.pixelsPerMetre, v = (c * m.x + s * m.y) * grid.pixelsPerMetre;
    return (cv::Mat_<double>(2, 3) << c, -s, center.x * (1 - c) + s * center.y + u, s, c,
            center.y * (1 - c) - s * center.x + v);
}
} // namespace avm
