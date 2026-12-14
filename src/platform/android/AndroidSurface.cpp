#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <android/asset_manager_jni.h>
#include <android/log.h>
#include <android/native_window_jni.h>
#include <jni.h>
#include <memory>

#include "bindings/osv_api.h"

bool androidRecordGroup(OsvRuntime*);
void androidMediaStatus(OsvRuntime*, int, float, float, bool, int);

extern "C" void showroom_set_vm(JavaVM*);

extern "C" JNIEXPORT jint JNICALL JNI_OnLoad(JavaVM* vm, void*)
{
    showroom_set_vm(vm);
    return JNI_VERSION_1_6;
}

namespace {
struct Host
{
    OsvRuntime* core = osv_create(nullptr);
    EGLDisplay display = EGL_NO_DISPLAY;
    EGLContext context = EGL_NO_CONTEXT;
    EGLSurface surface = EGL_NO_SURFACE;
    EGLConfig config{};
    ANativeWindow* window = nullptr;
    bool attached = false;
    EGLSurface encoder = EGL_NO_SURFACE;
    ANativeWindow* input = nullptr;

    void closeCodec()
    {
        if (encoder)
            eglDestroySurface(display, encoder);
        if (input)
            ANativeWindow_release(input);
        input = nullptr;
        encoder = EGL_NO_SURFACE;
    }

    bool encode(ANativeWindow* next, jlong time)
    {
        if (next != input) {
            closeCodec();
            input = next;
            if (!input)
                return true;
            encoder = eglCreateWindowSurface(display, config, input, nullptr);
        } else if (next)
            ANativeWindow_release(next);
        if (!encoder || !eglMakeCurrent(display, encoder, encoder, context))
            return false;
        auto stamp =
            reinterpret_cast<PFNEGLPRESENTATIONTIMEANDROIDPROC>(eglGetProcAddress("eglPresentationTimeANDROID"));
        if (stamp)
            stamp(display, encoder, time);
        bool ok = androidRecordGroup(core) && eglSwapBuffers(display, encoder);
        return eglMakeCurrent(display, surface, surface, context) && ok;
    }

    void closeSurface()
    {
        if (surface != EGL_NO_SURFACE) {
            eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
            eglDestroySurface(display, surface);
            surface = EGL_NO_SURFACE;
        }
        if (window) {
            ANativeWindow_release(window);
            window = nullptr;
        }
    }

    ~Host()
    {
        if (context != EGL_NO_CONTEXT && surface == EGL_NO_SURFACE)
            eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, context);
        closeCodec();
        osv_destroy(core);
        closeSurface();
        if (context != EGL_NO_CONTEXT) {
            eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
            eglDestroyContext(display, context);
        }
        eglReleaseThread();
    }

    bool start(ANativeWindow* next, AAssetManager* manager)
    {
        closeSurface();
        window = next;
        if (!window || !core)
            return false;
        if (context == EGL_NO_CONTEXT) {
            display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
            if (display == EGL_NO_DISPLAY || !eglInitialize(display, nullptr, nullptr))
                return false;
            // Prefer the lowest available multisample count for the AVM edges.
            // Some recordable window formats only support a single sample.
            const EGLint attrs[] = {
                EGL_SAMPLES,
                2,
                EGL_SURFACE_TYPE,
                EGL_WINDOW_BIT,
                EGL_RENDERABLE_TYPE,
                EGL_OPENGL_ES3_BIT,
                EGL_RED_SIZE,
                8,
                EGL_GREEN_SIZE,
                8,
                EGL_BLUE_SIZE,
                8,
                EGL_ALPHA_SIZE,
                8,
                EGL_DEPTH_SIZE,
                24,
                EGL_RECORDABLE_ANDROID,
                EGL_TRUE,
                EGL_NONE
            };
            EGLint found = 0;
            if (!eglChooseConfig(display, attrs, &config, 1, &found) || !found)
                eglChooseConfig(display, attrs + 2, &config, 1, &found);
            if (!found) {
                const EGLint fallback[] = {
                    EGL_SURFACE_TYPE,
                    EGL_WINDOW_BIT,
                    EGL_RENDERABLE_TYPE,
                    EGL_OPENGL_ES3_BIT,
                    EGL_DEPTH_SIZE,
                    24,
                    EGL_NONE
                };
                if (!eglChooseConfig(display, fallback, &config, 1, &found) || !found)
                    return false;
            }
            const EGLint gl[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
            context = eglCreateContext(display, config, EGL_NO_CONTEXT, gl);
            if (context == EGL_NO_CONTEXT)
                return false;
        }
        surface = eglCreateWindowSurface(display, config, window, nullptr);
        if (!surface || !eglMakeCurrent(display, surface, surface, context))
            return false;
        EGLint width = 0, height = 0, samples = 0;
        eglQuerySurface(display, surface, EGL_WIDTH, &width);
        eglQuerySurface(display, surface, EGL_HEIGHT, &height);
        eglGetConfigAttrib(display, config, EGL_SAMPLES, &samples);
        __android_log_print(ANDROID_LOG_INFO, "OSV", "Scene surface %dx%d, MSAA samples %d", width, height, samples);
        if (!attached) {
            std::unique_ptr<AAsset, decltype(&AAsset_close)> asset(
                AAssetManager_open(manager, "scene.bin", AASSET_MODE_BUFFER),
                AAsset_close
            );
            if (!asset)
                return false;
            attached = osv_attach(core, AAsset_getBuffer(asset.get()), AAsset_getLength64(asset.get()), context);
        }
        return attached;
    }

    int render(bool force)
    {
        if (!attached || !surface)
            return -1;
        OsvState s{};
        osv_snapshot(core, &s, sizeof s);
        if (!force && !s.dirty && !s.animating)
            return 0;
        EGLint w = 0, h = 0;
        eglQuerySurface(display, surface, EGL_WIDTH, &w);
        eglQuerySurface(display, surface, EGL_HEIGHT, &h);
        if (!osv_draw(core, 0, w, h))
            return -1;
        const GLenum depth = GL_DEPTH;
        glInvalidateFramebuffer(GL_FRAMEBUFFER, 1, &depth);
        if (!eglSwapBuffers(display, surface))
            return -1;
        return 1;
    }
};

Host* host(jlong h)
{
    return reinterpret_cast<Host*>(h);
}
} // namespace

#define OSV_JNI(name) Java_org_opensurroundview_osv_1cockpit_MainActivity_##name

extern "C" JNIEXPORT jlong JNICALL OSV_JNI(createHost)(JNIEnv*, jobject)
{
    return reinterpret_cast<jlong>(new (std::nothrow) Host());
}

extern "C" JNIEXPORT jlong JNICALL OSV_JNI(attachHost)(JNIEnv* env, jobject, jlong h, jobject surface, jobject assets)
{
    auto* p = host(h);
    if (!p || !p->start(ANativeWindow_fromSurface(env, surface), AAssetManager_fromJava(env, assets))
        || p->render(true) < 0) {
        OsvState s{};
        if (p)
            osv_snapshot(p->core, &s, sizeof s);
        __android_log_print(ANDROID_LOG_ERROR, "OSV", "Failed to attach EGL: %x %s", eglGetError(), s.message);
        return 0;
    }
    return reinterpret_cast<jlong>(p->core);
}

extern "C" JNIEXPORT jint JNICALL OSV_JNI(tickHost)(JNIEnv* env, jobject, jlong h, jfloatArray media)
{
    auto* p = host(h);
    int rc = p->render(false);
    if (rc > 0) {
        OsvState s{};
        osv_snapshot(p->core, &s, sizeof s);
        const jfloat values[] =
            {float(s.recording), s.view == OSV_REPLAY ? float(s.clip) : -1.f, float(s.playing), s.position};
        env->SetFloatArrayRegion(media, 0, 4, values);
    }
    return rc;
}

extern "C" JNIEXPORT jboolean JNICALL OSV_JNI(encodeHost)(JNIEnv* env, jobject, jlong h, jobject surface, jlong time)
{
    auto* p = host(h);
    if (!surface) {
        p->closeCodec();
        return true;
    }
    return p->encode(ANativeWindow_fromSurface(env, surface), time);
}

extern "C" JNIEXPORT void JNICALL OSV_JNI(mediaHost)(
    JNIEnv*,
    jobject,
    jlong h,
    jint clips,
    jfloat position,
    jfloat duration,
    jboolean playing,
    jint status
)
{
    androidMediaStatus(host(h)->core, clips, position, duration, playing, status);
}

extern "C" JNIEXPORT void JNICALL OSV_JNI(pauseHost)(JNIEnv*, jobject, jlong h)
{
    host(h)->closeSurface();
}

extern "C" JNIEXPORT void JNICALL OSV_JNI(destroyHost)(JNIEnv*, jobject, jlong h)
{
    delete host(h);
}
