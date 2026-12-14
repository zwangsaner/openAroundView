#version 330 core
layout(location=0) in vec3 position;
layout(location=1) in vec2 coords;
uniform mat4 viewProjection;
uniform sampler2DArray images;
uniform bool nv12Video;
uniform float roadGrey;
uniform bool inboard;
uniform sampler2DArray sceneCells;
uniform vec2 gridScale;
uniform bool liftSurface;
uniform vec3 cameraOrigin[4];
out vec2 st;
out vec2 ground;
out float roadTone;

void main() {
    st = coords;
    ground = position.xy;
    roadTone = roadGrey;
    if (inboard && nv12Video) {
        // The GPU video path has no CPU camera image for the neutral shadow.
        float y = 0.0;
        for (int i = 0; i < 4; ++i)
            y += 0.25 * textureLod(images, vec3(.5, .68, i), 0.0).r;
        roadTone = clamp(1.164384 * (y - 16.0 / 255.0), 0.0, 1.0);
    }
    vec3 surface = position;
    vec2 uv = vec2(.5) - ground.yx * gridScale;
    if (liftSurface && !inboard && position.z == 0. && all(greaterThan(uv, vec2(0.))) &&
        all(lessThan(uv, vec2(1.)))) {
        // Keep the measured donor ray. Bound the deformation to half a cell.
        // Never displace metric views, unseen ground or a moving observation.
        ivec4 cell = ivec4(round(textureLod(sceneCells, vec3(uv, 0.), 0.) * 255.));
        int donor = cell.x >> 4;
        if (cell.z > 0 && cell.w == 0 && donor > 0 && (donor & (donor - 1)) == 0) {
            for (int i = 0; i < 4; ++i) {
                if (donor != (1 << i) || cameraOrigin[i].z <= .08) continue;
                vec3 delta = (cameraOrigin[i] - position) * (.01 * float(cell.z) / cameraOrigin[i].z);
                surface += delta * min(1., .05 / max(length(delta), 1e-6));
            }
        }
    }
    gl_Position = viewProjection * vec4(surface, 1.0);
}
