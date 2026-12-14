#include "Scene.h"
#include "rendering/VehicleFinish.h"
#include "rendering/filament/Framing.h"

#include <GLES3/gl3.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <stdexcept>
#include <string>

namespace osv {
namespace {
GLuint program(const std::string* stages)
{
    const GLuint id = glCreateProgram();
    char error[2048]{};
    for (GLenum stage : {GL_VERTEX_SHADER, GL_FRAGMENT_SHADER}) {
        std::string src = *stages++;
        if (std::strstr(reinterpret_cast<const char*>(glGetString(GL_VERSION)), "OpenGL ES"))
            src.replace(
                0,
                src.find('\n'),
                "#version 300 es\nprecision highp float;\nprecision highp int;\nprecision highp sampler2D;\nprecision highp sampler3D;\nprecision highp sampler2DArray;"
            );
        const GLint length = src.size();
        const char* text = src.c_str();
        const GLuint shader = glCreateShader(stage);
        glShaderSource(shader, 1, &text, &length);
        glCompileShader(shader);
        GLint ok;
        glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            glGetShaderInfoLog(shader, sizeof error, nullptr, error);
            throw std::runtime_error(error);
        }
        glAttachShader(id, shader);
        glDeleteShader(shader);
    }
    glLinkProgram(id);
    GLint ok;
    glGetProgramiv(id, GL_LINK_STATUS, &ok);
    if (!ok) {
        glGetProgramInfoLog(id, sizeof error, nullptr, error);
        throw std::runtime_error(error);
    }
    return id;
}

GLuint mesh(const char* data, const char* faces, size_t vertices, size_t indices, bool car, GLuint* buffers)
{
    GLuint array;
    glGenVertexArrays(1, &array);
    glBindVertexArray(array);
    glGenBuffers(2, buffers);
    const int stride = (car ? 12 : 5) * sizeof(float);
    glBindBuffer(GL_ARRAY_BUFFER, buffers[0]);
    glBufferData(GL_ARRAY_BUFFER, stride * vertices, data, GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buffers[1]);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, 4 * indices, faces, GL_STATIC_DRAW);
    const int components[] = {3, car ? 3 : 2, 3, 2, 1};
    size_t offset = 0;
    for (int i = 0; i < (car ? 5 : 2); ++i) {
        glEnableVertexAttribArray(i);
        glVertexAttribPointer(i, components[i], GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(offset));
        offset += sizeof(float) * components[i];
    }
    return array;
}

GLuint newTexture(int unit, GLenum target, bool wrap = false)
{
    GLuint id;
    glGenTextures(1, &id);
    glActiveTexture(GL_TEXTURE0 + unit);
    glBindTexture(target, id);
    glTexParameteri(target, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(target, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(target, GL_TEXTURE_WRAP_S, wrap ? GL_REPEAT : GL_CLAMP_TO_EDGE);
    glTexParameteri(target, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    return id;
}

void checkGl(const char* stage)
{
    const auto error = glGetError();
    if (error != GL_NO_ERROR)
        throw std::runtime_error(std::string(stage) + " GL error " + std::to_string(error));
}
} // namespace

void Scene::load(const Assets& asset)
{
    auto texture = [this](int unit, GLenum target, bool wrap = false) {
        auto id = newTexture(unit, target, wrap);
        textures.push_back(id);
        return id;
    };
    info = asset.h;
    ground = mesh(asset.road, asset.indices, info.bowlVertices, info.totalIndices, false, buffers);
    // Group the two layers once, without depending on the GLB mesh order.
    // The packed scene and the showroom keep their original index layout.
    {
        if (info.carIndices % 3)
            throw std::runtime_error("Invalid car triangle count");
        std::vector<uint32_t> wheels, body;
        body.reserve(info.carIndices);
        for (size_t i = 0; i < info.carIndices; i += 3) {
            uint32_t tri[3];
            std::memcpy(tri, asset.faces + i * sizeof(uint32_t), sizeof tri);
            if (std::max({tri[0], tri[1], tri[2]}) >= info.carVertices)
                throw std::runtime_error("Invalid car vertex index");
            float wheel;
            std::memcpy(&wheel, asset.body + (size_t(tri[0]) * 12 + 11) * sizeof(float), sizeof wheel);
            auto& batch = wheel >= 0 ? wheels : body;
            batch.insert(batch.end(), tri, tri + 3);
        }
        wheelIndices = wheels.size();
        body.insert(body.end(), wheels.begin(), wheels.end());
        vehicle = mesh(
            asset.body, reinterpret_cast<const char*>(body.data()), info.carVertices, info.carIndices, true, buffers + 2
        );
    }
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    texture(0, GL_TEXTURE_2D_ARRAY, true);
    glTexImage3D(
        GL_TEXTURE_2D_ARRAY,
        0,
        GL_RGBA16F,
        info.mapWidth,
        info.mapHeight,
        4,
        0,
        GL_RGBA,
        GL_HALF_FLOAT,
        asset.maps
    );
    texture(2, GL_TEXTURE_2D);
    glTexImage2D(
        GL_TEXTURE_2D,
        0,
        GL_SRGB8_ALPHA8,
        info.paintWidth,
        info.paintHeight,
        0,
        GL_RGBA,
        GL_UNSIGNED_BYTE,
        asset.paint
    );
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    texture(3, GL_TEXTURE_2D);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, info.maskWidth, info.maskHeight, 0, GL_RED, GL_UNSIGNED_BYTE, asset.mask);
    for (auto& capture : images) {
        capture = texture(1, GL_TEXTURE_2D_ARRAY);
        glTexImage3D(
            GL_TEXTURE_2D_ARRAY,
            0,
            GL_RGB8,
            info.imageWidth,
            info.imageHeight,
            4,
            0,
            GL_RGB,
            GL_UNSIGNED_BYTE,
            asset.images[&capture - images]
        );
    }
    texture(4, GL_TEXTURE_2D_ARRAY);
    glTexImage3D(
        GL_TEXTURE_2D_ARRAY,
        0,
        GL_RGB16F,
        Assets::panelWidth,
        Assets::panelHeight,
        8,
        0,
        GL_RGB,
        GL_HALF_FLOAT,
        asset.cameras
    );
    texture(5, GL_TEXTURE_2D_ARRAY);
    texture(6, GL_TEXTURE_3D);
    if (info.slices) {
        glTexImage3D(
            GL_TEXTURE_3D,
            0,
            GL_RGBA8,
            info.nearWidth,
            info.nearHeight,
            info.slices,
            0,
            GL_RGBA,
            GL_UNSIGNED_BYTE,
            asset.weights
        );
        glActiveTexture(GL_TEXTURE5);
        glTexImage3D(
            GL_TEXTURE_2D_ARRAY,
            0,
            GL_RG16F,
            info.nearWidth,
            info.nearHeight,
            4,
            0,
            GL_RG,
            GL_HALF_FLOAT,
            asset.nearUV
        );
    }
    texture(12, GL_TEXTURE_2D_ARRAY);
    glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_RGB8, Assets::studioWidth, Assets::studioHeight, 2,
                 0, GL_RGB, GL_UNSIGNED_BYTE, asset.studio);
    texture(10, GL_TEXTURE_2D);
    history = texture(7, GL_TEXTURE_2D);
    stream = texture(8, GL_TEXTURE_2D_ARRAY);
    glGenBuffers(1, &guides);
    glGenVertexArrays(1, &lines);
    glBindVertexArray(lines);
    glBindBuffer(GL_ARRAY_BUFFER, guides);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 8, nullptr);
    glEnableVertexAttribArray(0);
    bowl = program(asset.shaders);
    car = program(asset.shaders + 2);
    panelProgram = program(asset.shaders + 4);
    glUseProgram(panelProgram);
    glUniform1i(glGetUniformLocation(panelProgram, "lookup"), 4);
    glUniform1i(glGetUniformLocation(panelProgram, "luma"), 1);
    glUniform1i(glGetUniformLocation(panelProgram, "chroma"), 8);
    glUniform1i(glGetUniformLocation(panelProgram, "studio"), 12);
    glUniform1i(glGetUniformLocation(panelProgram, "flatImage"), 9);
    lineProgram = program(asset.shaders + 6);
    for (GLuint id : {bowl, car}) {
        glUseProgram(id);
        glUniform1i(glGetUniformLocation(id, "chassisDepth"), 3);
        glUniform1i(glGetUniformLocation(id, "terrain"), 7);
        glUniform2fv(glGetUniformLocation(id, "vehicleHalfExtent"), 1, info.halfSize);
    }
    glUseProgram(bowl);
    glUniform1i(glGetUniformLocation(bowl, "images"), 1);
    glUniform1i(glGetUniformLocation(bowl, "chroma"), 8);
    glUniform1i(glGetUniformLocation(bowl, "sceneCells"), 10);
    glUniform3fv(glGetUniformLocation(bowl, "cameraOrigin[0]"), 4, info.origins[0]);
    glUniform1i(glGetUniformLocation(bowl, "nearUV"), 5);
    glUniform1i(glGetUniformLocation(bowl, "nearWeights"), 6);
    glUniform1f(glGetUniformLocation(bowl, "groundMargin"), info.margin);
    glUniform1i(glGetUniformLocation(bowl, "maps"), 0);
    glUniform2fv(glGetUniformLocation(bowl, "transition"), 1, info.transition);
    glUniform1f(glGetUniformLocation(bowl, "historyFeather"), .25f);
    glUniform1f(glGetUniformLocation(bowl, "roadGrey"), .36f);
    glUniform1f(glGetUniformLocation(bowl, "shadowStrength"), .36f);
    const float gains[] = {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
    glUniform3fv(glGetUniformLocation(bowl, "gain[0]"), 4, gains);
    glUseProgram(car);
    glUniform3fv(glGetUniformLocation(car, "hubs[0]"), 4, info.hubs[0]);
    glUniform1i(glGetUniformLocation(car, "paint"), 2);
    glUniform2f(glGetUniformLocation(car, "bodyWheelOpacity"), 1, 1);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    checkGl("load");
}

void Scene::setFinish(uint32_t finish)
{
    const auto& c = vehicleFinishes[finish];
    glUseProgram(car);
    glUniform4f(glGetUniformLocation(car, "bodyFinish"), c[0], c[1], c[2], 1.f);
}

void Scene::release()
{
    if (!ground && !vehicle && textures.empty())
        return;
    glUseProgram(0);
    glBindVertexArray(0);
    for (auto id : {bowl, car, panelProgram, lineProgram})
        if (id)
            glDeleteProgram(id);
    const GLuint arrays[] = {ground, vehicle, lines};
    glDeleteVertexArrays(3, arrays);
    glDeleteBuffers(4, buffers);
    glDeleteBuffers(1, &guides);
    glDeleteTextures(textures.size(), textures.data());
    *this = {};
}

void Scene::upload(const Frame& frame)
{
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    videoY = frame.y;
    videoUV = frame.uv;
    if (!frame.y && frame.rgb[0]) {
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D_ARRAY, stream);
        if (frame.width != videoWidth || frame.height != videoHeight) {
            videoWidth = frame.width;
            videoHeight = frame.height;
            glTexImage3D(
                GL_TEXTURE_2D_ARRAY,
                0,
                GL_RGB8,
                videoWidth,
                videoHeight,
                4,
                0,
                GL_RGB,
                GL_UNSIGNED_BYTE,
                nullptr
            );
        }
        // Sample BGR as RGB directly, including strided camera rows.
        if (bgr != frame.bgr) {
            bgr = frame.bgr;
            glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_SWIZZLE_R, bgr ? GL_BLUE : GL_RED);
            glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_SWIZZLE_B, bgr ? GL_RED : GL_BLUE);
        }
        for (int i = 0; i < 4; i++) {
            glPixelStorei(GL_UNPACK_ROW_LENGTH, frame.rowPixels[i]);
            glTexSubImage3D(
                GL_TEXTURE_2D_ARRAY,
                0,
                0,
                0,
                i,
                videoWidth,
                videoHeight,
                1,
                GL_RGB,
                GL_UNSIGNED_BYTE,
                frame.rgb[i]
            );
        }
        glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
        videoY = stream;
    }
    // Only reallocate textures on a dimension change.
    const auto rgba = [](int& width, int& height, int w, int h, const void* data) {
        if (w != width || h != height) {
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, data);
            width = w;
            height = h;
        } else {
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, data);
        }
    };
    const auto& overlay = frame.overlay;
    if (!overlay.cells.empty()) {
        if (overlay.sceneWidth <= 0 || overlay.sceneHeight <= 0
            || overlay.cells.size() != size_t(overlay.sceneWidth) * overlay.sceneHeight * 4)
            throw std::runtime_error("Invalid AVM scene grid");
        glActiveTexture(GL_TEXTURE10);
        rgba(sceneWidth, sceneHeight, overlay.sceneWidth, overlay.sceneHeight, overlay.cells.data());
    }
    if (overlay.history) {
        glActiveTexture(GL_TEXTURE7);
        glBindTexture(GL_TEXTURE_2D, history);
        rgba(patchWidth, patchHeight, overlay.width, overlay.height, overlay.history);
    }
    checkGl("upload");
}

void Scene::drawView(const float* vp, const float* eye, const float* hub, bool liftSurface)
{
    const auto& o = *current;
    // A/B captures are stationary. Allow a vehicle preview over the
    // neutral floor without claiming any camera history. External feeds
    // must always keep unobserved or expired ground behind an opaque car.
    const bool enabled = state->opacity < 1 && state->view != OSV_HOME;
    const bool preview = enabled && state->source == OSV_DEMO && !info.external;
    const bool useHistory = enabled && (state->source == OSV_STREAM || state->source == OSV_FILE)
                            && state->valid && (state->features & OSV_HISTORY) && o.history && o.visibility > 0;
    const bool transparent = preview || useHistory;
    const bool partial = useHistory && state->coverage < 1;
    for (GLuint id : {car, bowl}) {
        glUseProgram(id);
        glUniformMatrix4fv(glGetUniformLocation(id, "viewProjection"), 1, GL_FALSE, vp);
        glUniform4fv(glGetUniformLocation(id, "historyMapping"), 1, o.mapping);
        glUniform1i(glGetUniformLocation(id, "useHistory"), id == bowl ? useHistory : partial);
        glUniform1f(glGetUniformLocation(id, "historyVisibility"), o.visibility);
    }
    glUniform3fv(glGetUniformLocation(bowl, "gain[0]"), 4, o.gains);
    glUniform2fv(glGetUniformLocation(bowl, "gridScale"), 1, o.gridScale);
    glUniform1i(glGetUniformLocation(bowl, "useScene"), !o.cells.empty());
    glUniform1i(glGetUniformLocation(bowl, "liftSurface"), !o.cells.empty() && liftSurface);
    glUniform1i(glGetUniformLocation(bowl, "invalidCameras"), o.invalid);
    glUniform1f(
        glGetUniformLocation(bowl, "steerFraction"),
        info.slices ? std::clamp(o.steering / info.steeringLimit, -1.f, 1.f) : 0
    );
    glUniform1i(glGetUniformLocation(bowl, "nv12Video"), videoUV != 0);
    glUniform3fv(glGetUniformLocation(bowl, "wheelContact"), 1, hub);
    glBindVertexArray(ground);
    const GLint inboard = glGetUniformLocation(bowl, "inboard");
    glUniform1i(inboard, 0);
    glDrawElements(GL_TRIANGLES, info.exteriorIndices, GL_UNSIGNED_INT, nullptr);
    glUniform1i(inboard, 1);
    glDrawElements(
        GL_TRIANGLES,
        info.totalIndices - info.exteriorIndices,
        GL_UNSIGNED_INT,
        reinterpret_cast<void*>(size_t(info.exteriorIndices) * 4)
    );
    glUseProgram(lineProgram);
    glUniformMatrix4fv(glGetUniformLocation(lineProgram, "vp"), 1, GL_FALSE, vp);
    glBindVertexArray(lines);
    glBindBuffer(GL_ARRAY_BUFFER, guides);
    glDisable(GL_CULL_FACE);
    for (size_t i = 0; i < o.lines.size(); ++i) {
        const auto& strip = o.lines[i];
        if (i < 2 && !state->guides)
            continue;
        glUniform4f(glGetUniformLocation(lineProgram, "tint"), 1, i < 2 ? 1 : .35f, i < 2 ? 1 : .04f, 1);
        glBufferData(GL_ARRAY_BUFFER, strip.size() * sizeof(float), strip.data(), GL_STREAM_DRAW);
        glDrawArrays(GL_TRIANGLE_STRIP, 0, strip.size() / 2);
    }
    glEnable(GL_CULL_FACE);
    glUseProgram(car);
    if (partial) {
        // Moving in clip-space depth keeps the same screen pixel. Intersect
        // this line with z=0 for both perspective and overhead cameras.
        const glm::vec4 ray = glm::inverse(glm::make_mat4(vp))[2];
        glUniform4fv(glGetUniformLocation(car, "groundRay"), 1, glm::value_ptr(ray));
    }
    glUniform3fv(glGetUniformLocation(car, "eye"), 1, eye);
    glUniform2f(glGetUniformLocation(car, "wheelPose"), o.spin, o.steering);
    // At full coverage the entire shell, including mirrors and bumpers,
    // should fade uniformly. During a partial observation the shader gates
    // both layers by the ground mask and applies the parked fade per pixel.
    const float reveal = !transparent ? 0.f : (useHistory && !partial ? o.visibility : 1.f);
    const float body = 1.f - (1.f - state->opacity) * reveal;
    const float tyre = 1.f - (1.f - std::max(.55f, state->opacity)) * reveal;
    glUniform2f(glGetUniformLocation(car, "bodyWheelOpacity"), body, tyre);
    glBindVertexArray(vehicle);
    if (!transparent) {
        glDrawElements(GL_TRIANGLES, info.carIndices, GL_UNSIGNED_INT, nullptr);
        return;
    }
    // Blend only the nearest surface of each layer. Drawing the wheels first
    // lets them remain visible through the body while retaining real depth.
    const auto layer = [](uint32_t first, uint32_t count) {
        if (!count)
            return;
        const auto* offset = reinterpret_cast<const void*>(size_t(first) * sizeof(uint32_t));
        glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
        glDrawElements(GL_TRIANGLES, count, GL_UNSIGNED_INT, offset);
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        glDepthFunc(GL_EQUAL);
        glEnable(GL_BLEND);
        glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
        glDrawElements(GL_TRIANGLES, count, GL_UNSIGNED_INT, offset);
        glDisable(GL_BLEND);
        glDepthFunc(GL_LESS);
    };
    const uint32_t bodyIndices = info.carIndices - wheelIndices;
    layer(bodyIndices, wheelIndices);
    if (body > 0 || partial)
        layer(0, bodyIndices);
}

void Scene::panel(int x, int y, int w, int h, int view, int side)
{
    if (view != OSV_HOME) {
        const float aspect =
            view == OSV_RAW
                ? (videoY && videoHeight ? float(videoWidth) / videoHeight : float(info.imageWidth) / info.imageHeight)
                : float(Assets::panelWidth) / Assets::panelHeight;
        int frameW = std::min(w, int(h * aspect)), frameH = std::min(h, int(w / aspect));
        x += (w - frameW) / 2;
        y += (h - frameH) / 2;
        w = frameW;
        h = frameH;
    }
    glViewport(x, y, w, h);
    glDisable(GL_DEPTH_TEST);
    glUseProgram(panelProgram);
    glUniform1i(glGetUniformLocation(panelProgram, "side"), side);
    glUniform1i(glGetUniformLocation(panelProgram, "mode"), view);
    glUniform1i(glGetUniformLocation(panelProgram, "mirror"), side == 2 && view != OSV_RAW);
    glUniform1i(glGetUniformLocation(panelProgram, "nv12"), videoUV != 0);
    glBindVertexArray(ground);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    if ((view == OSV_CAMERA || view == OSV_SPLIT) && state->guides && current->trackSide == side) {
        glUseProgram(lineProgram);
        const glm::mat4 identity(1);
        glUniformMatrix4fv(glGetUniformLocation(lineProgram, "vp"), 1, GL_FALSE, glm::value_ptr(identity));
        glUniform4f(glGetUniformLocation(lineProgram, "tint"), 1, .92f, .4f, 1);
        glBindVertexArray(lines);
        glBindBuffer(GL_ARRAY_BUFFER, guides);
        glDisable(GL_CULL_FACE);
        for (const auto& strip : current->cameraLines) {
            glBufferData(GL_ARRAY_BUFFER, strip.size() * sizeof(float), strip.data(), GL_STREAM_DRAW);
            glDrawArrays(GL_TRIANGLE_STRIP, 0, strip.size() / 2);
        }
        glEnable(GL_CULL_FACE);
    }
    glEnable(GL_DEPTH_TEST);
}

void Scene::showTexture(uint32_t texture, bool night, const CameraPose& rig)
{
    GLint v[4];
    glGetIntegerv(GL_VIEWPORT, v);
    glActiveTexture(GL_TEXTURE9);
    glBindTexture(GL_TEXTURE_2D, texture);
    glUseProgram(panelProgram);
    const auto frame = showroomFraming(float(v[2]) / v[3], rig.zoom);
    glUniform3f(glGetUniformLocation(panelProgram, "framing"), frame.x, frame.y, frame.halfHeight);
    glUniform1i(glGetUniformLocation(panelProgram, "night"), night);
    glUniform2fv(glGetUniformLocation(panelProgram, "footprint"), 1, info.halfSize);
    glUniform3fv(glGetUniformLocation(panelProgram, "wheelCenters"), 4, &info.hubs[0][0]);
    glUniform4f(
        glGetUniformLocation(panelProgram, "camera"),
        glm::radians(rig.yaw),
        glm::radians(rig.elevation),
        8.4f / rig.zoom,
        float(v[2]) / v[3]
    );
    panel(0, 0, v[2], v[3], OSV_HOME, 0);
    checkGl("showroom");
}

void Scene::drawSurround(const CameraPose& pose, float aspect, bool liftSurface)
{
    const glm::vec3 forward(1, 0, 0), up(0, 0, 1);
    const float noContact[3]{};
    const float t = pose.top;
    const float a = glm::radians(pose.yaw), e = glm::radians(glm::mix(std::max(pose.elevation, 20.f), 90.f, t));
    const glm::vec3 target(0, 0, .8f * (1 - t));
    const auto offset = glm::vec3(cosf(e) * cosf(a), cosf(e) * sinf(a), sinf(e));
    const auto eye = target + glm::mix(8.25f / pose.zoom, 16.f, t) * offset;
    const float y = std::max(5.5f, 4.f / aspect), x = y * aspect;
    const auto p = glm::perspective(glm::radians(52.f), aspect, .08f, 60.f);
    const auto o = glm::ortho(-x, x, -y, y, .1f, 60.f);
    const auto vp = ((1 - t) * p * (1.f / 8.25f) + t * o) * glm::lookAt(eye, target, glm::mix(up, forward, t));
    drawView(glm::value_ptr(vp), glm::value_ptr(eye), noContact, liftSurface);
}

void Scene::draw(int w, int h, const OsvState& s, const CameraPose& pose, const Overlay& overlay)
{
    current = &overlay;
    state = &s;
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D_ARRAY, videoY ? videoY : images[s.capture]);
    glActiveTexture(GL_TEXTURE8);
    glBindTexture(GL_TEXTURE_2D_ARRAY, videoUV ? videoUV : images[0]);
    glClearColor(.04f, .06f, .08f, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    int view = s.view;
    if (view == OSV_QUAD || view == OSV_REPLAY) {
        if (s.side < 4 && view == OSV_REPLAY)
            panel(0, 0, w, h, OSV_RAW, s.side);
        else
            for (int i = 0; i < 4; ++i)
                panel(i % 2 * w / 2, (1 - i / 2) * h / 2, w / 2 - 1, h / 2 - 1, OSV_RAW, i);
    } else if (view >= OSV_CAMERA && view <= OSV_RAW) {
        panel(0, 0, w, h, view, s.side);
    } else {
        if (view == OSV_SPLIT) {
            const int left = std::min(int(h * 8.f / 11.f), int(w * .4f));
            const int right = w - left - 2;
            if ((s.features & OSV_TURN_ASSIST) && !(s.features & OSV_TURN_CAMERA)) {
                // The overhead pane stays fixed while the other eye moves to
                // the selected rear quarter (+Y left, -Y right).
                glViewport(left + 2, 0, right, h);
                const float aspect = float(right) / h;
                const float yaw = s.side == 3 ? 135.f : -135.f;
                drawSurround({yaw, 32, std::min(1.12f, aspect), 0, 0}, aspect, true);
            } else
                panel(left + 2, 0, right, h, view, s.side);
            w = left;
        }
        glViewport(0, 0, w, h);
        if (view == OSV_FRONT_WHEELS || view == OSV_REAR_WHEELS) {
            const glm::vec3 forward(1, 0, 0);
            const int divider = std::clamp(h / 35, 4, w / 4);
            const int pane = (w - divider) / 2;
            const float paneAspect = float(pane) / h;
            const int axle = view == OSV_FRONT_WHEELS ? 0 : 2;
            // Measured from vertical. A slight tilt keeps the tyre edge visible.
            const float tilt = glm::radians(9.f);
            for (int i = 0; i < 2; ++i) {
                glViewport(i == 0 ? 0 : w - pane, 0, pane, h);
                const float side = i == 0 ? 1.f : -1.f;
                const auto* hub = info.hubs[axle + i];
                auto target = glm::make_vec3(hub);
                if (target.z <= 0.f) {
                    // Legacy scenes with a single rigid mesh have no hub metadata.
                    target = {
                        (axle == 0 ? .55f : -.55f) * info.halfSize[0],
                        side * info.halfSize[1],
                        .3f * info.halfSize[1]
                    };
                }
                const float radius = target.z;
                // Frame three tyre diameters vertically. Even on entry, reserve
                // most of each pane for the road outside this wheel.
                const float len = radius * std::max(3.f + .5f * (1.f - pose.wheels), 2.4f / paneAspect);
                const float x = len * paneAspect;
                // Rigid models use the outer body edge as a proxy for the hub.
                const float inset = std::abs(target.y) >= info.halfSize[1] ? .85f : .45f;
                const float shift = side * (x - inset * radius);
                const auto eye = target + 16.f * glm::vec3(0, side * std::sin(tilt), std::cos(tilt));
                const auto vp =
                    glm::ortho(-x - shift, x - shift, -len, len, .1f, 50.f) * glm::lookAt(eye, target, forward);
                drawView(glm::value_ptr(vp), glm::value_ptr(eye), hub);
            }
            glViewport(0, 0, w, h);
        } else
            drawSurround(pose, float(w) / h, view == OSV_ORBIT);
    }
    checkGl("AVM");
}
} // namespace osv
