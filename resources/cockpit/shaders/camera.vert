#version 330 core
out vec2 tex;
uniform bool mirror;
void main() {
    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    tex = vec2(mirror ? 1.0 - p.x : p.x, 1.0 - p.y);
    gl_Position = vec4(2.0 * p - 1.0, 0.0, 1.0);
}
