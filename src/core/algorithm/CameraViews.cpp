#include "avm/CameraViews.h"
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <stdexcept>

namespace avm {
namespace {
constexpr float sideFov = 100 * Pi / 180, sidePitch = -16 * Pi / 180;
cv::Rect panelArea(cv::Size size, int panels, int panel) {
    const int begin = panel * size.width / panels, end = (panel + 1) * size.width / panels;
    return {begin, 0, end - begin, size.height};
}

int panelCamera(int side, bool wide, int panel) {
    return wide ? (side + panel + 3) % 4 : side;
}
} // namespace

// Panini projection keeps verticals straight in the virtual camera and
// limits horizontal stretching. At d=0 this reduces to a pinhole camera.
PanelProjection::PanelProjection(const Lens &lens, cv::Size size, bool front, bool wide, int panel)
    : origin(lens.origin), centre((size.width - 1) * .5f, (size.height - 1) * .5f), d(front && !wide ? .8f : 0.f) {
    const float half = (wide ? 64 * Pi / 180 : (front ? 120 * Pi / 180 : sideFov)) * .5f;
    focal = .5f * size.width * (d + std::cos(half)) / std::sin(half);
    const float pitch = wide ? -31 * Pi / 180 : sidePitch;
    axes = viewAxes(lens.heading + (wide ? (1 - panel) * 60 * Pi / 180 : 0), pitch);
    if (d > 0) {
        // A 16:9 sensor can crop the top of a down-facing fisheye.
        // Shift the principal point instead of tilting the virtual camera
        // further down, which would make verticals lean at the edges.
        const auto covered = [&](float cy) {
            cv::Point2f p;
            return lens.pixel(axes * cv::Vec3f(0, -(cy + 2.f) * (1.f + d) / focal, 1), p);
        };
        if (!covered(centre.y) && covered(0.f)) {
            float low = 0, high = centre.y;
            for (int i = 0; i < 10; ++i) {
                const float mid = .5f * (low + high);
                if (covered(mid))
                    low = mid;
                else
                    high = mid;
            }
            centre.y = low;
        }
    }
}
cv::Vec3f PanelProjection::rayAt(float u, float v) const {
    const float x = (u - centre.x) / focal, y = (v - centre.y) / focal;
    if (d == 0)
        return axes * cv::Vec3f(x, y, 1);
    const float scale = (d + std::sqrt(1.f + (1.f - d * d) * x * x)) / (1.f + x * x);
    return axes * cv::Vec3f(x * scale, y * scale, scale - d);
}
bool PanelProjection::project(const cv::Vec3f &world, cv::Point2f &pixel) const {
    const auto ray = axes.t() * world;
    if (ray[2] <= .01f)
        return false;
    const float scale = focal / (ray[2] + d * std::hypot(ray[0], ray[2]));
    pixel = centre + cv::Point2f(ray[0], ray[1]) * scale;
    return true;
}

void RemapPlan::execute(std::unique_ptr<RemapPlan> &plan, const cv::Mat &source, cv::Mat destination,
                        const cv::Mat &coordinates, const cv::Mat &fractions) {
    if (plan) {
        if (plan->apply(source, destination))
            return;
        plan.reset();
    }
    cv::remap(source, destination, coordinates, fractions, cv::INTER_LINEAR);
}

cv::Matx33f viewAxes(float heading, float pitch) {
    const cv::Vec3f forward(std::cos(heading) * std::cos(pitch), std::sin(heading) * std::cos(pitch),
                            std::sin(pitch));
    const cv::Vec3f right(std::sin(heading), -std::cos(heading), 0), down = forward.cross(right);
    return {right[0], down[0], forward[0], right[1], down[1], forward[1], right[2], down[2], forward[2]};
}
bool Lens::uv(const cv::Vec3f &ray, cv::Point2f &result) const {
    const auto p = opticalToWorld.t() * ray;
    result = {};
    const glm::vec3 optical(p[0], p[1], p[2]);
    if (unified && p[2] + mei.xi * cv::norm(p) <= 0)
        return false;
    return unified ? mei.ProjectRay(optical, result.x, result.y) : equidistant.ProjectRay(optical, result.x, result.y);
}
bool Lens::pixel(const cv::Vec3f &ray, cv::Point2f &result) const {
    if (!uv(ray, result))
        return false;
    result.x *= size.width;
    result.y *= size.height;
    return result.x >= 0 && result.y >= 0 && result.x < size.width - 1 &&
           result.y < size.height - 1;
}
cv::Point2f sidePixel(const Rig &rig, int side, cv::Point3f point, cv::Size size) {
    cv::Point2f pixel(-10000, -10000);
    sidePixel(rig, side, point, size, pixel);
    return pixel;
}
bool sidePixel(const Rig &rig, int side, cv::Point3f point, cv::Size size, cv::Point2f &pixel) {
    const auto &l = rig[side];
    return PanelProjection(l, size, side == Front).pixel(point, pixel);
}

void validateLens(const Lens &lens) {
    if (lens.groundBottom.size() > 8192)
        throw std::invalid_argument("Too many ground visibility bins");
    for (float y : lens.groundBottom)
        if (!(y >= 0 && y <= 1))
            throw std::invalid_argument("Invalid ground visibility limit");
    const auto &c = lens.unified ? static_cast<const CameraCalibration &>(lens.mei)
                                 : static_cast<const CameraCalibration &>(lens.equidistant);
    const auto &rotation = lens.opticalToWorld;
    if (lens.size.width < 2 || lens.size.height < 2 || lens.size.width > 8192 || lens.size.height > 8192 ||
        c.image_width != lens.size.width || c.image_height != lens.size.height || !(c.fx > 0 && c.fy > 0) ||
        !cv::checkRange(cv::Mat(lens.origin)) || !cv::checkRange(cv::Mat(rotation)) ||
        cv::norm(rotation.t() * rotation - cv::Matx33f::eye()) > .015 || cv::determinant(rotation) < .99)
        throw std::invalid_argument("Invalid camera geometry");
    for (float value : {c.fx, c.fy, c.cx, c.cy, c.xi, c.distortion1, c.distortion2, c.distortion3, c.distortion4,
                        c.distortion5, lens.heading})
        if (!std::isfinite(value))
            throw std::invalid_argument("Non-finite camera parameter");
}

void validateRig(const Rig &rig) {
    for (const auto &lens : rig)
        validateLens(lens);
}
Frames calibrationSize(const Frames &native, const Rig &rig) {
    Frames frames = native;
    for (int i = 0; i < 4; ++i) {
        if (native[i].empty() || native[i].type() != CV_8UC3)
            throw std::invalid_argument("Expected four nonempty BGR8 camera frames");
        const cv::Size size = rig[i].size;
        if (native[i].size() == size)
            continue;
        if (int64_t(native[i].cols) * size.height != int64_t(native[i].rows) * size.width)
            throw std::runtime_error("Camera aspect ratio differs from calibration");
        cv::resize(native[i], frames[i], size, 0, 0, cv::INTER_AREA);
    }
    return frames;
}

void CameraViews::prepareSingle(int side, bool wide, const Frames &sources, cv::Size size) {
    const int index = side + (wide ? 4 : 0);
    const int panels = wide ? 3 : 1;
    std::array<cv::Size, 4> shapes;
    // A display can precompute these maps during connection setup, before
    // any pixels arrive. The first actual size change still invalidates them.
    for (int i = 0; i < 4; ++i)
        shapes[i] = sources[i].empty() ? m_rig[i].size : sources[i].size();
    if (m_sideMaps[index].size() != size || m_sideSourceSize[index] != shapes) {
        cv::Mat map(size, CV_32FC2, cv::Scalar(-1, -1));
        for (int panel = 0; panel < panels; ++panel) {
            const auto &lens = m_rig[panelCamera(side, wide, panel)];
            const auto &source = shapes[panelCamera(side, wide, panel)];
            const auto area = panelArea(size, panels, panel);
            const auto sz = area.size();
            const PanelProjection projection(m_rig[side], sz, side == Front, wide, panel);
            const float scaleX = float(source.width) / lens.size.width;
            const float scaleY = float(source.height) / lens.size.height;
            cv::parallel_for_(cv::Range(0, sz.height), [&](const cv::Range &rows) {
                for (int y = rows.start; y < rows.end; ++y) {
                    auto *row = map.ptr<cv::Point2f>(y) + area.x;
                    for (int x = 0; x < sz.width; ++x) {
                        cv::Point2f pixel;
                        if (lens.pixel(projection.rayAt(x, y), pixel))
                            row[x] = {(pixel.x + .5f) * scaleX - .5f, (pixel.y + .5f) * scaleY - .5f};
                    }
                }
            });
        }
        cv::convertMaps(map, cv::noArray(), m_sideMaps[index], m_sideFractions[index], CV_16SC2);
        if (m_backend)
            for (int panel = 0; panel < panels; ++panel) {
                const auto area = panelArea(size, panels, panel);
                auto &plan = m_sidePlans[index][panel];
                plan.reset();
                plan = m_backend->prepare(shapes[panelCamera(side, wide, panel)],
                                                       m_sideMaps[index](area), m_sideFractions[index](area));
            }
        m_sideSourceSize[index] = shapes;
    }
}
cv::Mat CameraViews::textureMap(int side, bool wide, cv::Size size) {
    prepareSingle(side, wide, {}, size);
    const int index = side + (wide ? 4 : 0);
    const int panels = wide ? 3 : 1;
    cv::Mat xy, unused, map(size, CV_32FC3);
    cv::convertMaps(m_sideMaps[index], m_sideFractions[index], xy, unused, CV_32FC2);
    for (int panel = 0; panel < panels; ++panel) {
        const auto area = panelArea(size, panels, panel);
        const auto camera = panelCamera(side, wide, panel);
        const auto sensor = m_rig[camera].size;
        for (int y = 0; y < size.height; ++y) {
            const auto *source = xy.ptr<cv::Point2f>(y);
            auto *row = map.ptr<cv::Vec3f>(y);
            for (int x = area.x; x < area.br().x; ++x)
                row[x] = {(source[x].x + .5f) / sensor.width, (source[x].y + .5f) / sensor.height, float(camera)};
        }
    }
    return map;
}

cv::Mat CameraViews::single(int side, bool wide, const Frames &sources, cv::Size size) {
    prepareSingle(side, wide, sources, size);
    const int index = side + (wide ? 4 : 0);
    const int panels = wide ? 3 : 1;
    cv::Mat output(size, CV_8UC3);
    for (int panel = 0; panel < panels; ++panel) {
        const auto area = panelArea(size, panels, panel);
        RemapPlan::execute(m_sidePlans[index][panel], sources[panelCamera(side, wide, panel)], output(area),
                           m_sideMaps[index](area), m_sideFractions[index](area));
    }
    if (wide)
        for (int i : {1, 2})
            cv::line(output, {size.width * i / 3, 0}, {size.width * i / 3, size.height - 1},
                     {40, 40, 40}, 2);
    return output;
}
} // namespace avm
