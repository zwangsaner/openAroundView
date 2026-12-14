#version 330 core
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in vec3 albedo;
layout(location=3) in vec2 uv;
layout(location=4) in float wheel;
uniform vec3 hubs[4];
uniform vec2 wheelPose;
uniform vec2 bodyWheelOpacity;
flat out float opacity;
out vec2 paintUV;
uniform mat4 viewProjection;
out vec3 n;
out vec3 p;
out vec3 base;
void main() {
    paintUV = uv;
    opacity = wheel >= 0.0 ? bodyWheelOpacity.y : bodyWheelOpacity.x;
    n = normal;
    p = position;
    if (wheel >= 0.0) {
        int id = int(wheel + .5);
        // The caliper follows the steering knuckle, not the revolving disc.
        bool caliper = uv.x < 0.0 && uv.y == 9.0;
        float spin = caliper ? 0.0 : wheelPose.x, turn = id < 2 ? wheelPose.y : 0.0;
        mat2 roll = mat2(cos(spin), -sin(spin), sin(spin), cos(spin));
        mat2 steer = mat2(cos(turn), sin(turn), -sin(turn), cos(turn));
        p -= hubs[id];
        p.xz = roll * p.xz;
        p.xy = steer * p.xy;
        p += hubs[id];
        n.xz = roll * n.xz;
        n.xy = steer * n.xy;
    }
    base = albedo;
    gl_Position = viewProjection * vec4(p, 1.0);
}
