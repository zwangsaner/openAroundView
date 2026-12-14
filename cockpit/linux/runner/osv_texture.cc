#include <EGL/egl.h>
#include <GLES3/gl3.h>
#include <algorithm>
#include <cstring>
#include <flutter_linux/flutter_linux.h>
#include <string>

#include "bindings/osv_api.h"

namespace {
struct Texture
{
    FlTextureGL parent;
    EGLDisplay display;
    EGLContext context;
    EGLSurface surface;
    FlTextureRegistrar* registry;
    FlMethodChannel* channel;
    OsvRuntime* runtime;
    guint tick;
    uint64_t notified;
    gint64 lastRequest;
    GLuint fbo, depth, color;
    int width, height;
    bool ready, failed;
};

struct TextureClass
{
    FlTextureGLClass parent;
};
G_DEFINE_TYPE(Texture, osv_texture, fl_texture_gl_get_type())

bool load(Texture* t, GError** error)
{
    g_autofree char* path = g_file_read_link("/proc/self/exe", error);
    if (!path)
        return false;
    g_autofree char* bin = g_path_get_dirname(path);
    g_autofree char* file = g_build_filename(bin, "data", "scene.bin", nullptr);
    const char* custom = g_getenv("OSV_SCENE");
    g_autoptr(GMappedFile) scene = g_mapped_file_new(custom ? custom : file, FALSE, error);
    if (!scene) {
        osv_attach(t->runtime, nullptr, 0, nullptr);
        return false;
    }
    auto shared = eglGetCurrentContext();
    if (!osv_attach(t->runtime, g_mapped_file_get_contents(scene), g_mapped_file_get_length(scene), shared)) {
        OsvState s{};
        osv_snapshot(t->runtime, &s, sizeof s);
        g_set_error_literal(error, G_FILE_ERROR, G_FILE_ERROR_FAILED, s.message);
        return false;
    }
    glGenFramebuffers(1, &t->fbo);
    glGenRenderbuffers(1, &t->depth);
    glGenTextures(1, &t->color);
    return true;
}

bool resize(Texture* t, int w, int h)
{
    glActiveTexture(GL_TEXTURE11);
    glBindTexture(GL_TEXTURE_2D, t->color);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindRenderbuffer(GL_RENDERBUFFER, t->depth);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
    glBindFramebuffer(GL_FRAMEBUFFER, t->fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t->color, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, t->depth);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
        return false;
    t->width = w;
    t->height = h;
    return true;
}

// Both contexts execute on Flutter's raster thread. Wait in both directions
// before reusing a texture. No blocking glReadPixels or CPU image transfer.
bool create_context(Texture* t, EGLContext share)
{
    EGLint id = 0, count = 0;
    t->display = eglGetCurrentDisplay();
    if (!eglQueryContext(t->display, share, EGL_CONFIG_ID, &id))
        return false;
    EGLConfig config = nullptr;
    const EGLint attrs[] = {EGL_CONFIG_ID, id, EGL_NONE};
    if (!eglChooseConfig(t->display, attrs, &config, 1, &count) || !count)
        return false;
    const EGLint context[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
    t->context = eglCreateContext(t->display, config, share, context);
    if (!t->context)
        return false;
    const EGLint size[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
    t->surface = eglCreatePbufferSurface(t->display, config, size);
    return t->surface != EGL_NO_SURFACE;
}

bool switch_context(EGLDisplay display, EGLSurface draw, EGLSurface read, EGLContext next)
{
    auto fence = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
    glFlush();
    bool ok = eglMakeCurrent(display, draw, read, next);
    if (fence) {
        glWaitSync(fence, 0, GL_TIMEOUT_IGNORED);
        glDeleteSync(fence);
    }
    return ok;
}

gboolean
populate(FlTextureGL* texture, uint32_t* target, uint32_t* name, uint32_t* width, uint32_t* height, GError** error)
{
    auto* t = reinterpret_cast<Texture*>(texture);
    auto previous = eglGetCurrentContext();
    auto draw = eglGetCurrentSurface(EGL_DRAW);
    auto read = eglGetCurrentSurface(EGL_READ);
    OsvState s{};
    osv_snapshot(t->runtime, &s, sizeof s);
    int w = *width > 16 ? std::min(*width, 2560u) : 1280;
    int h = *height > 16 ? int(*height * float(w) / std::max(*width, 1u)) : 720;
    h = std::clamp(h, 16, 2160);
    if (!t->failed && (!t->ready || w != t->width || h != t->height || s.animating || s.dirty)) {
        const bool switched = (t->context || create_context(t, previous))
                              && switch_context(t->display, t->surface, t->surface, t->context);
        if (switched && !t->ready)
            t->ready = load(t, error);
        bool good = switched && t->ready && ((w == t->width && h == t->height) || resize(t, w, h));
        if (good)
            osv_draw(t->runtime, t->fbo, w, h);
        if (switched)
            switch_context(t->display, draw, read, previous);
        if (!good) {
            t->failed = true;
            g_warning("OSV could not render: %s", error && *error ? (*error)->message : "framebuffer");
            // Flutter requires a valid texture even when loading assets failed.
            if (error)
                g_clear_error(error);
            GLint old;
            glGetIntegerv(GL_TEXTURE_BINDING_2D, &old);
            glGenTextures(1, &t->color);
            glBindTexture(GL_TEXTURE_2D, t->color);
            const unsigned pixel = 0xff1d1610;
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, &pixel);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glBindTexture(GL_TEXTURE_2D, old);
            t->width = t->height = 1;
            if (!switched)
                osv_attach(t->runtime, nullptr, 0, nullptr);
        }
    }
    *target = GL_TEXTURE_2D;
    *name = t->color;
    *width = t->width;
    *height = t->height;
    return TRUE;
}

void finalize(GObject* object)
{
    auto* t = reinterpret_cast<Texture*>(object);
    auto previous = eglGetCurrentContext();
    auto display = eglGetCurrentDisplay();
    auto draw = eglGetCurrentSurface(EGL_DRAW), read = eglGetCurrentSurface(EGL_READ);
    bool switched = t->context && eglMakeCurrent(t->display, t->surface, t->surface, t->context);
    osv_destroy(t->runtime);
    if (switched) {
        if (t->color)
            glDeleteTextures(1, &t->color);
        if (previous)
            eglMakeCurrent(display, draw, read, previous);
        else
            eglMakeCurrent(t->display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    }
    if (t->surface)
        eglDestroySurface(t->display, t->surface);
    if (t->context)
        eglDestroyContext(t->display, t->context);
    G_OBJECT_CLASS(osv_texture_parent_class)->finalize(object);
}

void osv_texture_class_init(TextureClass* klass)
{
    FL_TEXTURE_GL_CLASS(klass)->populate = populate;
    G_OBJECT_CLASS(klass)->finalize = finalize;
}

void osv_texture_init(Texture*) {}

void call(FlMethodChannel*, FlMethodCall* method, gpointer data)
{
    auto* t = static_cast<Texture*>(data);
    if (std::strcmp(fl_method_call_get_name(method), "start")) {
        fl_method_call_respond_not_implemented(method, nullptr);
        return;
    }
    if (!t->runtime) {
        fl_method_call_respond_error(method, "gl", "GL context unavailable", nullptr, nullptr);
        return;
    }
    g_autoptr(FlValue) items = fl_value_new_list();
    fl_value_append_take(items, fl_value_new_int(fl_texture_get_id(FL_TEXTURE(t))));
    fl_value_append_take(items, fl_value_new_int(reinterpret_cast<intptr_t>(t->runtime)));
    fl_method_call_respond_success(method, items, nullptr);
}

gboolean pulse(GtkWidget*, GdkFrameClock* clock, gpointer data)
{
    auto* t = static_cast<Texture*>(data);
    OsvState s{};
    if (!osv_snapshot(t->runtime, &s, sizeof s) || !(s.animating || s.dirty || (!s.rendered && !s.message[0])))
        return G_SOURCE_CONTINUE;
    // A slow raster thread must leave room for Flutter to update the turn
    // label. Retry a dropped request after a hidden window is shown again.
    if (s.source != OSV_DEMO) {
        const auto now = gdk_frame_clock_get_frame_time(clock);
        if (t->notified == s.rendered && now - t->lastRequest < 200000)
            return G_SOURCE_CONTINUE;
        t->notified = s.rendered;
        t->lastRequest = now;
    }
    fl_texture_registrar_mark_texture_frame_available(t->registry, FL_TEXTURE(t));
    return G_SOURCE_CONTINUE;
}

void close_view(GtkWidget* widget, gpointer data)
{
    auto* t = static_cast<Texture*>(data);
    if (t->tick)
        gtk_widget_remove_tick_callback(widget, t->tick);
    fl_method_channel_set_method_call_handler(t->channel, nullptr, nullptr, nullptr);
    g_object_unref(t->channel);
    if (t->runtime)
        fl_texture_registrar_unregister_texture(t->registry, FL_TEXTURE(t));
    g_object_unref(t->registry);
    g_object_unref(t);
}
} // namespace

void register_osv(FlView* view)
{
    auto* engine = fl_view_get_engine(view);
    auto* t = static_cast<Texture*>(g_object_new(osv_texture_get_type(), nullptr));
    auto* registrar = fl_engine_get_texture_registrar(engine);
    t->registry = FL_TEXTURE_REGISTRAR(g_object_ref(registrar));
    g_autoptr(FlStandardMethodCodec) codec = fl_standard_method_codec_new();
    t->channel = fl_method_channel_new(fl_engine_get_binary_messenger(engine), "osv/host", FL_METHOD_CODEC(codec));
    fl_method_channel_set_method_call_handler(t->channel, call, t, nullptr);
    g_signal_connect(view, "destroy", G_CALLBACK(close_view), t);
    if (!fl_texture_registrar_register_texture(registrar, FL_TEXTURE(t)))
        return;
    const char* dir = g_getenv("OSV_RECORD_DIR");
    g_autofree char* records = g_build_filename(g_get_user_data_dir(), "osv-cockpit", "recordings", nullptr);
    t->runtime = osv_create(dir ? dir : records);
    // Synchronize texture notifications to the display clock. Hidden views do not poll.
    t->tick = gtk_widget_add_tick_callback(GTK_WIDGET(view), pulse, t, nullptr);
}
