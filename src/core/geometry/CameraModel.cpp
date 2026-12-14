// SPDX-License-Identifier: Apache-2.0
// Derived from src/Bowl/AVMCamera.cpp in Jack-long1996/TinyAroundViewMonitor.
// Created by longyaowei on 2022/5/4.
// Modified for OpenSurroundView to separate camera transforms from ray projection.

#include "avm/geometry/CameraModel.h"

#include <glm/gtc/matrix_transform.hpp>
#include <cmath>

glm::mat4 opticalFromBody(const CameraCalibration& camera)
{
    const glm::mat4 identity(1.0f);
    const auto yaw = glm::rotate(identity, camera.rotation.yaw, glm::vec3(0, 0, 1));
    const auto pitch = glm::rotate(identity, camera.rotation.pitch, glm::vec3(0, 1, 0));
    const auto roll = glm::rotate(identity, camera.rotation.roll, glm::vec3(1, 0, 0));
    const auto& t = camera.translation;
    return glm::translate(glm::inverse(yaw * pitch * roll), glm::vec3(-t.x, -t.y, -t.z));
}

namespace {

bool ImageToUV(const CameraCalibration& camera, const glm::vec2& image, float& u, float& v)
{
    const float imageU = (camera.fx * image.x + camera.cx) / camera.image_width;
    const float imageV = (camera.fy * image.y + camera.cy) / camera.image_height;
    if (imageU >= 0.0f && imageU <= 1.0f && imageV >= 0.0f && imageV <= 1.0f) {
        u = imageU;
        v = imageV;
        return true;
    }
    u = v = 0.0f;
    return false;
}

glm::vec2 DistortRadialTangential(const CameraCalibration& camera, float x, float y)
{
    const double x2 = static_cast<double>(x) * x;
    const double y2 = static_cast<double>(y) * y;
    const float r2 = static_cast<float>(x2 + y2);
    const double r4 = static_cast<double>(r2) * r2;
    const double scale = 1.0f + camera.distortion1 * r2 + camera.distortion2 * r4;
    const glm::vec2 radial(x * scale, y * scale);
    const glm::vec2 tangential(
        2.0 * camera.distortion3 * x * y + camera.distortion4 * (r2 + 2.0 * x2),
        2.0 * camera.distortion4 * x * y + camera.distortion3 * (r2 + 2.0 * y2));
    return radial + tangential;
}

}

bool MEICamera::ProjectRay(const glm::vec3& p, float& u, float& v) const
{
    const float depth = p.z + glm::length(p) * xi;
    return ImageToUV(*this, DistortRadialTangential(*this, p.x / depth, p.y / depth), u, v);
}

bool PinholeCamera::ProjectRay(const glm::vec3& p, float& u, float& v) const
{
    return ImageToUV(*this, DistortRadialTangential(*this, p.x / p.z, p.y / p.z), u, v);
}

bool EquidistantCamera::ProjectRay(const glm::vec3& p, float& u, float& v) const
{
    const glm::vec2 xy(p.x, p.y);
    const float radius = std::hypot(xy.x, xy.y);
    if (!std::isfinite(radius) || !std::isfinite(p.z) || (radius == 0.0f && p.z <= 0.0f)) {
        u = v = 0.0f;
        return false;
    }

    // Preserve azimuth and the full incident angle for rays beyond 90 degrees.
    const glm::vec2 direction = radius > 0.0f ? xy / radius : glm::vec2(0.0f);
    const float theta = std::atan2(radius, p.z);
    const float theta2 = theta * theta;
    const float theta4 = theta2 * theta2;
    const float theta6 = theta4 * theta2;
    const float theta8 = theta4 * theta4;
    const float k1 = distortion1 * theta2;
    const float k2 = distortion2 * theta4;
    const float k3 = distortion3 * theta6;
    const float k4 = distortion4 * theta8;
    const float scale = 1.0f + k1 + k2 + k3 + k4;
    const float slope = 1.0f + 3.0f * k1 + 5.0f * k2 + 7.0f * k3 + 9.0f * k4;

    // A decreasing distortion curve would fold out-of-view rays back into the image.
    if (!(scale > 0.0f && slope > 0.0f)) {
        u = v = 0.0f;
        return false;
    }
    return ImageToUV(*this, direction * (theta * scale), u, v);
}
