// SPDX-License-Identifier: Apache-2.0
// Derived from src/Bowl/AVMCamera.h in Jack-long1996/TinyAroundViewMonitor.
// Created by longyaowei on 2022/5/4.
// Modified for OpenSurroundView to share calibration fields across camera models.

#pragma once

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>
#include <string>

struct Rotation {
    float yaw;
    float pitch;
    float roll;
};

struct Translation {
    float x;
    float y;
    float z;
};

struct CameraCalibration {
    std::string name;
    float xi = 0.0f;
    float fx = 0.0f;
    float fy = 0.0f;
    float cx = 0.0f;
    float cy = 0.0f;
    float distortion1 = 0.0f;
    float distortion2 = 0.0f;
    float distortion3 = 0.0f;
    float distortion4 = 0.0f;
    float distortion5 = 0.0f;
    float image_width = 0.0f;
    float image_height = 0.0f;
    Rotation rotation{};
    Translation translation{};
    std::string cameraModel;
    std::string orientation;

protected:
    explicit CameraCalibration(const char* model) : cameraModel(model) {}
};

struct MEICamera : CameraCalibration {
    MEICamera() : CameraCalibration("MEI") {}
    bool ProjectRay(const glm::vec3& optical, float& u, float& v) const;
};

struct PinholeCamera : CameraCalibration {
    PinholeCamera() : CameraCalibration("PINHOLE") {}
    bool ProjectRay(const glm::vec3& optical, float& u, float& v) const;
};

struct EquidistantCamera : CameraCalibration {
    EquidistantCamera() : CameraCalibration("EQUIDISTANT") {}
    bool ProjectRay(const glm::vec3& optical, float& u, float& v) const;
};

glm::mat4 opticalFromBody(const CameraCalibration& camera);
