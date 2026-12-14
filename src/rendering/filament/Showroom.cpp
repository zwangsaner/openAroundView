#include "Showroom.h"
#include "Framing.h"
#include "../VehicleFinish.h"
#ifndef __ANDROID__
#  include "DesktopEgl.h"
#endif
#include <cmath>
#include <cstdio>
#include <filament/Camera.h>
#include <filament/Engine.h>
#include <filament/IndexBuffer.h>
#include <filament/IndirectLight.h>
#include <filament/LightManager.h>
#include <filament/Material.h>
#include <filament/MaterialInstance.h>
#include <filament/RenderTarget.h>
#include <filament/RenderableManager.h>
#include <filament/Renderer.h>
#include <filament/Scene.h>
#include <filament/SwapChain.h>
#include <filament/Texture.h>
#include <filament/VertexBuffer.h>
#include <filament/View.h>
#include <filament/Viewport.h>
#include <math/mat3.h>
#include <memory>
#include <utils/EntityManager.h>
#include <vector>

#ifdef __ANDROID__
#  include <jni.h>
// Filament's Android backend needs the VM when creating EGL platform helpers.
// Native SDK 1.68 exports this entry point but omits the private header.
extern "C" void filament_vm_init(JavaVM*) asm("_ZN8filament17VirtualMachineEnv10JNI_OnLoadEP7_JavaVM");

extern "C" void showroom_set_vm(JavaVM* vm)
{
    filament_vm_init(vm);
}
#endif
namespace {
using namespace filament;
using namespace filament::math;

struct Vertex
{
    float3 p;
    quatf frame;
    float4 color;
};

// Analytical HDR studio. Broaden the soft boxes at each roughness level.
Texture* makeEnvironment(Engine& engine)
{
    auto* env = Texture::Builder()
                    .width(128)
                    .height(128)
                    .levels(8)
                    .sampler(Texture::Sampler::SAMPLER_CUBEMAP)
                    .format(Texture::InternalFormat::RGBA16F)
                    .build(engine);
    for (int l = 0; l < 8; ++l) {
        const int n = 128 >> l;
        auto* data = new float4[6 * n * n];
        const float k = .035f + .028f * l * l;
        for (int y = 0; y < n; ++y)
            for (int x = 0; x < n; ++x) {
                float u = (2 * x + 1.f) / n - 1.f, v = (2 * y + 1.f) / n - 1.f;
                const float3 faces[] = {{1, -v, -u}, {-1, -v, u}, {u, 1, v}, {u, -1, -v}, {u, -v, 1}, {-u, -v, -1}};
                for (int f = 0; f < 6; ++f) {
                    auto d = normalize(faces[f]);
                    float strip = std::exp(-std::abs(d.z - .32f) / k) * (.35f + std::abs(d.x));
                    float roof = std::exp(-std::abs(d.x + .2f) / k) * std::max(0.f, d.z);
                    float horizon = std::max(0.f, .31f + .76f * d.z);
                    float edge = std::exp(-std::abs(d.z - .09f) / k) * std::max(0.f, -d.x);
                    float3 light = float3(.63f, .76f, 1.f) * horizon
                                   + float3(1.f, .92f, .87f) * ((strip + .58f * roof) * 4.8f / (1.f + l))
                                   + float3(.78f, .84f, 1.f) * (edge * 7.f / (1.f + l));
                    data[(f * n + y) * n + x] = float4(light, 1.f);
                }
            }
        env->setImage(
            engine,
            l,
            0,
            0,
            0,
            n,
            n,
            6,
            Texture::PixelBufferDescriptor(
                data,
                6 * n * n * sizeof(float4),
                Texture::Format::RGBA,
                Texture::Type::FLOAT,
                [](void* p, size_t, void*) { delete[] static_cast<float4*>(p); }
            )
        );
    }
    return env;
}

struct Room
{
#ifndef __ANDROID__
    std::unique_ptr<DesktopEgl> egl;
#endif
    Engine* engine = nullptr;
    Renderer* renderer = nullptr;
    Scene* scene = nullptr;
    View* view = nullptr;
    Camera* camera = nullptr;
    SwapChain* swap = nullptr;
    IndirectLight* light = nullptr;
    Texture *color = nullptr, *depth = nullptr, *env = nullptr;
    RenderTarget* target = nullptr;
    Material* paint = nullptr;
    IndexBuffer* ib = nullptr;
    VertexBuffer* vb = nullptr;
    utils::Entity body{}, lamp{}, eye{};
    uint32_t current = 0;
    std::vector<Vertex> vertices;

    void setup(
        const void* material,
        uint32_t bytes,
        const float* packed,
        uint32_t count,
        const uint32_t* indices,
        uint32_t elements
    )
    {
        auto& e = *engine;
        auto& em = utils::EntityManager::get();
        body = em.create();
        lamp = em.create();
        eye = em.create();
        renderer = e.createRenderer();
        Renderer::ClearOptions clear;
        clear.clear = true;
        clear.clearColor = {0, 0, 0, 0};
        renderer->setClearOptions(clear);
        scene = e.createScene();
        view = e.createView();
        view->setScene(scene);
        View::MultiSampleAntiAliasingOptions msaa;
        msaa.enabled = true;
        msaa.sampleCount = 4;
        view->setMultiSampleAntiAliasingOptions(msaa);
        view->setBlendMode(View::BlendMode::TRANSLUCENT);
        camera = e.createCamera(eye);
        view->setCamera(camera);
        swap = e.createSwapChain(1, 1);
        paint = Material::Builder().package(material, bytes).build(e);
        vertices.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            auto p = packed + i * 12;
            const float3 normal = normalize(float3(p[3], p[4], p[5]));
            auto axis = std::abs(normal.z) < .99f ? float3(0, 0, 1) : float3(0, 1, 0);
            auto t = normalize(cross(axis, normal));
            auto q = mat3f::packTangentFrame(mat3f(t, cross(normal, t), normal));
            auto c = p[9] >= 0 ? float3(.014f) : float3(p[6], p[7], p[8]);
            // This opaque material uses the fourth channel for the named GLB
            // finish. Textured and pre-role models retain the color fallback.
            const float finish = p[9] < 0 ? p[10] / 16.f : 0.f;
            vertices.push_back({{p[0], p[1], p[2]}, q, {c, finish}});
        }
        using Type = VertexBuffer::AttributeType;
        vb = VertexBuffer::Builder()
                 .vertexCount(count)
                 .bufferCount(1)
                 .attribute(VertexAttribute::POSITION, 0, Type::FLOAT3, offsetof(Vertex, p), sizeof(Vertex))
                 .attribute(VertexAttribute::TANGENTS, 0, Type::FLOAT4, offsetof(Vertex, frame), sizeof(Vertex))
                 .attribute(VertexAttribute::COLOR, 0, Type::FLOAT4, offsetof(Vertex, color), sizeof(Vertex))
                 .build(e);
        vb->setBufferAt(e, 0, VertexBuffer::BufferDescriptor(vertices.data(), vertices.size() * sizeof(Vertex)));
        ib = IndexBuffer::Builder().indexCount(elements).bufferType(IndexBuffer::IndexType::UINT).build(e);
        ib->setBuffer(e, IndexBuffer::BufferDescriptor(indices, 4ull * elements));
        RenderableManager::Builder(1)
            .boundingBox({{0, 0, 1}, {4, 2, 2}})
            .geometry(0, RenderableManager::PrimitiveType::TRIANGLES, vb, ib)
            .material(0, paint->getDefaultInstance())
            .castShadows(false)
            .receiveShadows(false)
            .build(e, body);
        scene->addEntity(body);
        env = makeEnvironment(e);
        const float3 sh{.48f, .54f, .62f};
        light = IndirectLight::Builder().reflections(env).irradiance(1, &sh).intensity(32000).build(e);
        scene->setIndirectLight(light);
        LightManager::Builder(LightManager::Type::DIRECTIONAL)
            .direction({-.52f, .38f, -1.f})
            .color({1, .965f, .93f})
            .intensity(75000.f)
            .build(e, lamp);
        scene->addEntity(lamp);
    }

    void dropTarget()
    {
        if (!target)
            return;
        view->setRenderTarget(nullptr);
        engine->destroy(target);
        engine->destroy(depth);
        engine->destroy(color);
        target = nullptr;
    }

    bool draw(uint32_t texture, uint32_t w, uint32_t h, float yaw, float elevation, float zoom, bool night, uint32_t finish)
    {
        auto& e = *engine;
        if (texture != current) {
            dropTarget();
            uint32_t image = texture;
#ifndef __ANDROID__
            if (egl)
                image = egl->importTarget(texture, w, h);
            if (!image)
                return false;
#endif
            color = Texture::Builder()
                        .width(w)
                        .height(h)
                        .format(Texture::InternalFormat::RGBA8)
                        .usage(Texture::Usage::COLOR_ATTACHMENT | Texture::Usage::SAMPLEABLE)
                        .import(image)
                        .build(e);
            depth = Texture::Builder()
                        .width(w)
                        .height(h)
                        .format(Texture::InternalFormat::DEPTH24)
                        .usage(Texture::Usage::DEPTH_ATTACHMENT)
                        .build(e);
            target = RenderTarget::Builder()
                         .texture(RenderTarget::AttachmentPoint::COLOR, color)
                         .texture(RenderTarget::AttachmentPoint::DEPTH, depth)
                         .build(e);
            view->setRenderTarget(target);
            view->setViewport({0, 0, w, h});
            current = texture;
        }
        const auto& c = osv::vehicleFinishes[finish];
        paint->getDefaultInstance()->setParameter("finishColor", float3(c[0], c[1], c[2]));
        const float a = yaw * .0174532925f, b = elevation * .0174532925f;
        const double3 center{0, 0, .77};
        const auto pos = center + double3(cos(b) * cos(a), cos(b) * sin(a), sin(b)) * (8.4 / zoom);
        camera->lookAt(pos, center, {0, 0, 1});
        const auto frame = osv::showroomFraming(float(w) / h, zoom);
        constexpr double nearPlane = .1;
        const double sizeY = 2 * nearPlane * frame.halfHeight, sizeX = sizeY * w / h;
        camera->setProjection(Camera::Projection::PERSPECTIVE,
                              -frame.x * sizeX, (1. - frame.x) * sizeX,
                              -frame.y * sizeY, (1. - frame.y) * sizeY, nearPlane, 50.);
        auto& lights = engine->getLightManager();
        lights.setColor(lights.getInstance(lamp), night ? float3(.54f,.64f,1.f) : float3(1.f,.947f,.905f));
        camera->setExposure(16.f, night ? 1.f / 235 : 1.f / 125, 100.f);
        if (!renderer->beginFrame(swap))
            return false;
        renderer->render(view);
        renderer->endFrame();
        e.flushAndWait();
        return true;
    }

    ~Room()
    {
        if (!engine)
            return;
        auto& e = *engine;
        dropTarget();
        e.destroy(view);
        e.destroy(scene);
        e.destroy(body);
        e.destroy(lamp);
        e.destroyCameraComponent(eye);
        e.destroy(ib);
        e.destroy(vb);
        e.destroy(paint);
        e.destroy(light);
        e.destroy(env);
        e.destroy(renderer);
        e.destroy(swap);
        for (auto id : {body, eye, lamp})
            utils::EntityManager::get().destroy(id);
        Engine::destroy(&engine);
    }
};
} // namespace

void* showroom_create(
    void* shared,
    const void* material,
    uint32_t bytes,
    const float* v,
    uint32_t n,
    const uint32_t* idx,
    uint32_t count
)
try {
    if (!shared)
        return nullptr;
    auto room = std::make_unique<Room>();
    filament::backend::Platform* platform = nullptr;
#ifndef __ANDROID__
    if (eglGetCurrentContext() != EGL_NO_CONTEXT) {
        room->egl = std::make_unique<DesktopEgl>();
        platform = room->egl.get();
    }
#endif
    room->engine = Engine::create(Engine::Backend::OPENGL, platform, shared);
    if (!room->engine)
        return nullptr;
    room->setup(material, bytes, v, n, idx, count);
    return room.release();
} catch (const std::exception& ex) {
    std::fprintf(stderr, "Filament: %s\n", ex.what());
    return nullptr;
}

bool showroom_draw(void* r, uint32_t tex, uint32_t w, uint32_t h, float a, float b, float z, bool night, uint32_t finish)
try {
    return r && static_cast<Room*>(r)->draw(tex, w, h, a, b, z, night, finish);
} catch (const std::exception& ex) {
    std::fprintf(stderr, "Filament: %s\n", ex.what());
    return false;
}

void showroom_destroy(void* r)
{
    delete static_cast<Room*>(r);
}
