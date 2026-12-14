#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "../scene/GroundScene.h"
#include "ExposureBalance.h"
#include "SeamSelection.h"
#include "avm/Projection.h"

namespace avm {
Panorama::Panorama(
    const Rig& rig,
    const VehicleGeometry& vehicle,
    unsigned balanceInterval,
    std::shared_ptr<RemapBackend> backend,
    const std::string& cacheDirectory
)
    : m_rig(rig),
      m_vehicle(vehicle),
      m_balanceInterval(balanceInterval),
      m_cacheDirectory(cacheDirectory),
      m_backend(backend),
      m_table(new projection_detail::GainTable),
      m_views(rig, backend),
      m_ground(backend),
      m_surface(backend),
      m_near(backend)
{
    if (!balanceInterval)
        throw std::invalid_argument("Balance interval must be positive");
    validateVehicleGeometry(vehicle);
    cv::Mat ground(vehicle.grid.height, vehicle.grid.width, CV_32FC3);
    for (int y = 0; y < ground.rows; ++y)
        for (int x = 0; x < ground.cols; ++x) {
            auto p = groundPoint(x, y, vehicle.grid);
            ground.at<cv::Vec3f>(y, x) = {p.x, p.y, 0};
        }
    m_ground.buildFloor(rig, ground, vehicle, {}, m_cacheDirectory);
    m_bowl.build(BowlMesh::WallProfile::RaisedTransition, vehicle);
    m_bowl.buildIndices(m_indices);
    m_columns = int(m_bowl.pointsPerRing());
}

Panorama::~Panorama() = default;
Panorama::Panorama(Panorama&&) noexcept = default;
Panorama& Panorama::operator=(Panorama&&) noexcept = default;

SceneObservation Panorama::observation()
{
    return SceneObservation(m_scene);
}

void Panorama::validateReplacement(const Rig& original, const VehicleGeometry& vehicle, unsigned interval) const
{
    if (m_vehicle.halfLength() != vehicle.halfLength() || m_vehicle.halfWidth() != vehicle.halfWidth()
        || m_balanceInterval != interval || !(m_vehicle.grid == vehicle.grid) || !(m_vehicle.ground == vehicle.ground)
        || m_vehicle.outlineM != vehicle.outlineM)
        throw std::invalid_argument("Mismatched panorama profile");
    validateRig(rig());
    for (int i = 0; i < 4; ++i) {
        const auto& lens = rig()[i];
        if (lens.size != original[i].size || lens.origin != original[i].origin)
            throw std::invalid_argument("Online projection requires the original sensors and mounts");
    }
}

void Panorama::attachBackend(std::shared_ptr<RemapBackend> backend)
{
    if (m_frame || m_backend || !m_surface.coverage().empty())
        throw std::logic_error("Backend attachment requires an unused CPU projection");
    m_views = CameraViews(m_rig, backend);
    m_surface = BlendMap(backend);
    m_backend = backend;
    m_ground.bind(backend);
    m_near.bind(backend);
}

void Panorama::prepareSurface()
{
    if (!m_surface.coverage().empty())
        return;
    const auto& vertices = m_bowl.vertices();
    const int rings = int(vertices.size() / (3 * m_columns));
    const int sub = 2;
    cv::Mat surface((rings - 1) * sub + 1, m_columns * sub, CV_32FC3);
    auto at = [&](int r, int c) {
        const float* v = vertices.data() + 3 * (r * m_columns + c % m_columns);
        return cv::Vec3f(v[0], v[1], v[2]);
    };
    for (int y = 0; y < surface.rows; ++y)
        for (int x = 0; x < surface.cols; ++x) {
            const int r = std::min(y / sub, rings - 2), c = x / sub;
            const float a = float(y - r * sub) / sub, b = float(x % sub) / sub;
            const auto corner = a >= b ? at(r + 1, c) : at(r, c + 1);
            surface.at<cv::Vec3f>(y, x) =
                at(r, c) * (1 - std::max(a, b)) + at(r + 1, c + 1) * std::min(a, b) + corner * std::abs(a - b);
        }
    m_surface.build(m_rig, surface);
}

void Panorama::update(const Frames& frames)
{
    prepareFrame(frames);
    renderBird();
}

void Panorama::resetBalance()
{
    m_frame = 0;
    m_frames = {};
    m_scene = {};
    m_prior.release();
    m_instantaneous.release();
    m_coverage.release();
    m_table->valid = false;
}

void Panorama::prepareNear(const std::array<cv::Size, 4>& sizes)
{
    auto native = sizes;
    for (int i = 0; i < 4; ++i)
        if (native[i].empty())
            native[i] = m_rig[i].size;
    if (native == m_nearSizes)
        return;
    const int side = cvCeil(m_vehicle.ground.nearSideM * m_vehicle.grid.pixelsPerMetre),
              end = cvCeil(m_vehicle.ground.nearEndM * m_vehicle.grid.pixelsPerMetre);
    const auto body = carFootprint(m_vehicle);
    const auto area = cv::Rect(body.x - side, body.y - end, body.width + 2 * side, body.height + 2 * end)
                      & cv::Rect(0, 0, m_vehicle.grid.width, m_vehicle.grid.height);
    cv::Mat xyz(area.size() * 2, CV_32FC3);
    for (int y = 0; y < xyz.rows; ++y)
        for (int x = 0; x < xyz.cols; ++x) {
            const auto p = groundPoint(area.x + (x + .5) / 2 - .5, area.y + (y + .5) / 2 - .5, m_vehicle.grid);
            xyz.at<cv::Vec3f>(y, x) = {p.x, p.y, 0};
        }
    BlendMap prepared(m_backend);
    prepared.buildFloor(m_rig, xyz, m_vehicle, native, m_cacheDirectory);
    m_near = std::move(prepared);
    m_nearArea = area;
    m_nearSizes = native;
}

void Panorama::prepareFrame(const Frames& frames, SceneMode mode, const cv::Mat& motion)
{
    m_frames = frames;
    m_prior.release();
    m_instantaneous.release();
    if (!motion.empty() && !m_scene.cells.empty() && mode == m_scene.mode) {
        const auto warp = sceneTransform(motion);
        cv::warpAffine(m_scene.cells, m_prior, warp, sceneSize(m_vehicle.grid), cv::INTER_NEAREST);
    }
    m_scene = {};
    m_scene.mode = mode;
    for (int i = 0; i < 4; ++i)
        if (projection_detail::clippedFrame(frames[i]))
            m_scene.invalid |= 1u << i;
    if (m_frame % m_balanceInterval == 0) {
        const auto gains = m_ground.balance(frames, m_scene.invalid);
        for (int i = 0; i < 4; ++i)
            m_gains[i] = m_frame == 0 ? gains[i] : 0.8f * m_gains[i] + 0.2f * gains[i];
        m_table->update(m_gains);
    }
    ++m_frame;
    m_atlasDirty = true;
}

void Panorama::renderBird()
{
    projection_detail::Selection selection;
    selection.invalid = m_scene.invalid;
    if (m_scene.mode != SceneMode::Off) {
        m_scene.cells = cv::Mat::zeros(sceneSize(m_vehicle.grid), CV_8UC4);
        selection.scene = &m_scene;
        selection.prior = m_prior;
        if (m_scene.mode == SceneMode::Observe) {
            m_instantaneous = cv::Mat::zeros(sceneSize(m_vehicle.grid), CV_8U);
            selection.instantaneous = m_instantaneous;
        }
    }
    m_ground.render(m_frames, *m_table, m_bird, &m_coverage, selection);
}

void Panorama::sampleNear(const Frames& frames, cv::Mat& image, cv::Mat& coverage)
{
    std::array<cv::Size, 4> sizes;
    for (int i = 0; i < 4; ++i)
        sizes[i] = frames[i].size();
    prepareNear(sizes);
    projection_detail::Selection selection;
    selection.invalid = m_scene.invalid;
    selection.nearArea = m_nearArea;
    if (m_scene.mode == SceneMode::Active)
        selection.scene = &m_scene;
    m_near.render(frames, *m_table, image, &coverage, selection);
}

const cv::Mat& Panorama::atlas()
{
    if (m_atlasDirty) {
        prepareSurface();
        projection_detail::Selection selection;
        selection.invalid = m_scene.invalid;
        m_surface.render(m_frames, *m_table, m_atlas, nullptr, selection);
        m_atlasDirty = false;
    }
    return m_atlas;
}
} // namespace avm
