#pragma once
#include <array>
#include <string>
#include <vector>

#include "bindings/osv_api.h"
#include "CameraPose.h"

namespace osv {
// Private little-endian format for pack_cockpit and the native renderers.
struct SceneHeader
{
    uint32_t version = 0x3356534f;
    uint32_t mapWidth, mapHeight, imageWidth, imageHeight;
    uint32_t paintWidth, paintHeight, maskWidth, maskHeight;
    uint32_t bowlVertices, exteriorIndices, totalIndices, carVertices, carIndices;
    float transition[2], halfSize[2], hubs[4][3];
    uint32_t nearWidth, nearHeight, slices;
    float margin, steeringLimit;
    uint32_t external = 0;
    float origins[4][3]{};
};

struct Reader
{
    const char* p;
    size_t left;
    const char* take(size_t n);
    std::string block();
};

struct Assets
{
    SceneHeader h{};
    std::vector<char> bytes;
    const char *road = nullptr, *indices = nullptr, *body = nullptr, *faces = nullptr, *maps = nullptr,
               *paint = nullptr, *mask = nullptr, *nearUV = nullptr, *weights = nullptr;
    const char* images[2]{};
    const char* cameras = nullptr;
    const char* studio = nullptr;
    static constexpr int studioWidth = 1792, studioHeight = 896;
    static constexpr int panelWidth = 640, panelHeight = 360;
    std::string shaders[8], calibration, material;
    void load(const void* data, size_t size);
};

struct Overlay
{
    float spin = 0, steering = 0, visibility = 0;
    float gains[12]{1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1}, mapping[4]{};
    int width = 0, height = 0;
    const void* history = nullptr;
    int sceneWidth = 0, sceneHeight = 0;
    float gridScale[2]{};
    std::vector<unsigned char> cells;
    int invalid = 0;
    std::vector<std::vector<float>> lines;
    std::array<std::vector<float>, 2> cameraLines;
    int trackSide = -1;
};

struct Frame
{
    int width = 0, height = 0;
    const void* rgb[4]{};
    bool bgr = false;
    int rowPixels[4]{};
    uint32_t y = 0, uv = 0;
    Overlay overlay;
};

// GL objects live exclusively in the host's dedicated render context.
class Scene
{
public:
    void load(const Assets& assets);
    void setFinish(uint32_t finish);
    void upload(const Frame& frame);
    void draw(int w, int h, const OsvState& state, const CameraPose& pose, const Overlay& overlay);
    void showTexture(uint32_t texture, bool night, const CameraPose& rig);
    void release();

private:
    void drawView(const float* vp, const float* eye, const float* hub, bool liftSurface = false);
    void drawSurround(const CameraPose& pose, float aspect, bool liftSurface);
    void panel(int x, int y, int w, int h, int view, int side);
    const Overlay* current = nullptr;
    const OsvState* state = nullptr;
    SceneHeader info{};
    uint32_t lineProgram = 0, buffers[4]{}, wheelIndices = 0;
    std::vector<uint32_t> textures;
    uint32_t bowl = 0, car = 0, ground = 0, vehicle = 0, images[2]{}, panelProgram = 0, lines = 0, guides = 0,
             stream = 0, history = 0, videoY = 0, videoUV = 0;
    int videoWidth = 0, videoHeight = 0;
    int sceneWidth = 0, sceneHeight = 0, patchWidth = 0, patchHeight = 0;
    bool bgr = false;
};
} // namespace osv
