#pragma once
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GL/gl.h>
#include <backend/platforms/OpenGLPlatform.h>
#include <cstdio>

// Filament 1.68's desktop archive contains GLX only. Flutter on Linux owns an
// EGL display. Use Filament's normal GL driver with an offscreen EGL context
// in Flutter's share group. Never take ownership of Flutter's display.
namespace bluegl {
int bind();
void unbind();
} // namespace bluegl

class DesktopEgl final : public filament::backend::OpenGLPlatform
{
    EGLDisplay display = eglGetCurrentDisplay();
    EGLContext context = EGL_NO_CONTEXT;
    EGLSurface surface = EGL_NO_SURFACE;
    SwapChain headless{};
    EGLContext bridge = EGL_NO_CONTEXT;
    EGLSurface scratch = EGL_NO_SURFACE;
    GLuint backing = 0;
    bool bound = false;

public:
    int getOSVersion() const noexcept override
    {
        return 0;
    }

    filament::backend::Driver* createDriver(void* shared, const DriverConfig& config) override
    {
        const EGLint attributes[] = {
            EGL_RENDERABLE_TYPE,
            EGL_OPENGL_BIT,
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
        EGLConfig fb = nullptr;
        if (!eglBindAPI(EGL_OPENGL_API) || !eglChooseConfig(display, attributes, &fb, 1, &found) || !found)
            return nullptr;
        const EGLint gl[] = {
            EGL_CONTEXT_MAJOR_VERSION,
            4,
            EGL_CONTEXT_MINOR_VERSION,
            1,
            EGL_CONTEXT_OPENGL_PROFILE_MASK,
            EGL_CONTEXT_OPENGL_CORE_PROFILE_BIT,
            EGL_NONE
        };
        context = eglCreateContext(display, fb, shared, gl);
        const EGLint size[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
        // Some drivers (notably NVIDIA) disallow context sharing between
        // desktop GL and ES. Share only the final color storage via EGLImage.
        if (!context) {
            eglGetError();
            bridge = eglCreateContext(display, fb, EGL_NO_CONTEXT, gl);
            scratch = eglCreatePbufferSurface(display, fb, size);
            if (bridge && scratch)
                context = eglCreateContext(display, fb, bridge, gl);
        }
        surface = eglCreatePbufferSurface(display, fb, size);
        if (!context || !surface || !eglMakeCurrent(display, surface, surface, context) || bluegl::bind() != 0) {
            std::fprintf(stderr, "Filament: EGL setup failed (%x)\n", eglGetError());
            terminate();
            return nullptr;
        }
        bound = true;
        return createDefaultDriver(this, bridge ? bridge : shared, config);
    }

    GLuint importTarget(GLuint texture, int w, int h)
    {
        if (!bridge)
            return texture;
        auto attach = reinterpret_cast<void (*)(GLenum, void*)>(eglGetProcAddress("glEGLImageTargetTexture2DOES"));
        if (!attach)
            return 0;
        auto prior = eglGetCurrentContext();
        auto draw = eglGetCurrentSurface(EGL_DRAW), read = eglGetCurrentSurface(EGL_READ);
        auto api = eglQueryAPI();
        eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        eglBindAPI(EGL_OPENGL_API);
        EGLImage image = EGL_NO_IMAGE;
        if (eglMakeCurrent(display, scratch, scratch, bridge)) {
            auto old = backing;
            glGenTextures(1, &backing);
            glBindTexture(GL_TEXTURE_2D, backing);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
            if (old)
                glDeleteTextures(1, &old);
            glFinish();
            image = eglCreateImage(
                display,
                bridge,
                EGL_GL_TEXTURE_2D,
                reinterpret_cast<EGLClientBuffer>(uintptr_t(backing)),
                nullptr
            );
            eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        }
        eglBindAPI(api);
        if (!eglMakeCurrent(display, draw, read, prior) || !image) {
            std::fprintf(stderr, "Filament: EGLImage failed (%x)\n", eglGetError());
            return 0;
        }
        glBindTexture(GL_TEXTURE_2D, texture);
        attach(GL_TEXTURE_2D, image);
        eglDestroyImage(display, image);
        return glGetError() == GL_NO_ERROR ? backing : 0;
    }

    void terminate() noexcept override
    {
        if (bound) {
            bluegl::unbind();
            bound = false;
        }
        eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (surface)
            eglDestroySurface(display, surface);
        if (context)
            eglDestroyContext(display, context);
        if (scratch)
            eglDestroySurface(display, scratch);
        if (bridge)
            eglDestroyContext(display, bridge);
        surface = scratch = EGL_NO_SURFACE;
        context = bridge = EGL_NO_CONTEXT;
        eglReleaseThread();
    }

    SwapChain* createSwapChain(void*, uint64_t) override
    {
        return nullptr;
    }

    SwapChain* createSwapChain(uint32_t, uint32_t, uint64_t) override
    {
        return &headless;
    }

    void destroySwapChain(SwapChain*) noexcept override {}

    bool makeCurrent(ContextType, SwapChain*, SwapChain*) override
    {
        return true;
    }

    void commit(SwapChain*) noexcept override {}
};
