#version 460 core

layout(location = 0) in vec3 position;

uniform mat4 model;
uniform mat4 view;
uniform mat4 proj;

uniform float pointSize = 12.0;

void main() {
    gl_Position = proj * view * model * vec4(position, 1.0);
    gl_PointSize = pointSize;
}
