#version 330 core
layout(location=0) in vec2 position;
uniform mat4 vp;
void main(){gl_Position=vp*vec4(position,.016,1.);}
