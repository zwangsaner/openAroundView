#pragma once
#include "CameraViews.h"
#include "avm/geometry/BowlMesh.h"

namespace avm {
enum class BlendMode { Feathered, AdaptiveGround };

namespace projection_detail {
class ProjectionExecutor;
struct GainTable;
struct Selection;
} // namespace projection_detail

class BlendMap {
  public:
    explicit BlendMap(std::shared_ptr<RemapBackend> backend = {});
    ~BlendMap();
    BlendMap(BlendMap &&) noexcept;
    BlendMap &operator=(BlendMap &&) noexcept;
    void build(const Rig &rig, const cv::Mat &xyz, const VehicleGeometry *maskVehicle = nullptr,
               const std::array<cv::Size, 4> &sourceSizes = {}, BlendMode mode = BlendMode::Feathered);
    // Terrain callers request a per-exposure mask. Never modify calibrated coverage.
    void sample(const Frames &frames, const std::array<cv::Vec3f, 4> &gains, cv::Mat &image,
                cv::Mat *appliedWeights = nullptr, cv::Mat *terrainCoverage = nullptr);
    std::array<cv::Vec3f, 4> balance(const Frames &frames, unsigned invalid = 0) const;
    const cv::Mat &coverage() const;

  private:
    friend class Panorama;
    void buildFloor(const Rig &rig, const cv::Mat &xyz, const VehicleGeometry &vehicle,
                    const std::array<cv::Size, 4> &sizes, const std::string &directory);
    void bind(std::shared_ptr<RemapBackend> backend);
    void render(const Frames &frames, const projection_detail::GainTable &table, cv::Mat &image,
                cv::Mat *coverage, const projection_detail::Selection &selection);
    std::unique_ptr<projection_detail::ProjectionExecutor> m_executor;
    std::unique_ptr<projection_detail::GainTable> m_localTable;
};

class SceneObservation;
class Panorama {
  public:
    explicit Panorama(const Rig &rig, const VehicleGeometry &vehicle = {}, unsigned balanceInterval = 10,
                      std::shared_ptr<RemapBackend> backend = {}, const std::string &cacheDirectory = {});
    ~Panorama();
    Panorama(Panorama &&) noexcept;
    Panorama &operator=(Panorama &&) noexcept;
    void update(const Frames &frames);
    void resetBalance();
    void prepareNear(const std::array<cv::Size, 4> &sizes = {});
    const cv::Rect &nearArea() const { return m_nearArea; }
    const std::array<cv::Size, 4> &nearSizes() const { return m_nearSizes; }
    const GroundScene &scene() const { return m_scene; }
    // Observe mode only, one donor bit per camera before temporal voting.
    const cv::Mat &instantaneousDonors() const { return m_instantaneous; }
    const Rig &rig() const { return m_rig; }
    const cv::Mat &bird() const { return m_bird; }
    const cv::Mat &coverage() const { return m_ground.coverage(); }
    const cv::Mat &frameCoverage() const { return m_coverage.empty() ? coverage() : m_coverage; }
    const std::array<cv::Vec3f, 4> &gains() const { return m_gains; }
    const cv::Mat &atlas();
    // Finish a newly built CPU projection on the backend's owner thread.
    void attachBackend(std::shared_ptr<RemapBackend> backend);
    void prepareSurface();
    void prepareSingle(int side, bool wide, const Frames &sources, cv::Size size) {
        m_views.prepareSingle(side, wide, sources, size);
    }
    cv::Mat single(int side, bool wide, const Frames *originals = nullptr, cv::Size size = {PanelWidth, PanelHeight}) {
        return m_views.single(side, wide, originals ? *originals : m_frames, size);
    }
    const std::vector<float> &bowl() const { return m_bowl.vertices(); }
    const std::vector<unsigned int> &indices() const { return m_indices; }
    int columns() const { return m_columns; }

  private:
    friend class Processor;
    void prepareFrame(const Frames &frames, SceneMode mode = SceneMode::Off, const cv::Mat &motion = {});
    void sampleNear(const Frames &frames, cv::Mat &image, cv::Mat &coverage);
    void renderBird();
    SceneObservation observation();
    void validateReplacement(const Rig &original, const VehicleGeometry &vehicle, unsigned interval) const;
    void releaseInputs() { m_frames = {}; }
    Rig m_rig;
    VehicleGeometry m_vehicle;
    unsigned m_balanceInterval;
    std::string m_cacheDirectory;
    std::shared_ptr<RemapBackend> m_backend;
    std::unique_ptr<projection_detail::GainTable> m_table;
    CameraViews m_views;
    Frames m_frames;
    BlendMap m_ground, m_surface, m_near;
    cv::Rect m_nearArea;
    std::array<cv::Size, 4> m_nearSizes{};
    GroundScene m_scene;
    cv::Mat m_prior, m_coverage, m_instantaneous;
    BowlMesh m_bowl;
    std::vector<unsigned int> m_indices;
    int m_columns;
    cv::Mat m_bird, m_atlas;
    bool m_atlasDirty = true;
    std::array<cv::Vec3f, 4> m_gains;
    unsigned int m_frame = 0;
};
} // namespace avm
