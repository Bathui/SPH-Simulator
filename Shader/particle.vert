#version 330 core
layout (location = 0) in vec3 aPos;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;
uniform float pointSize;

out vec3 fragPos;

void main() {
    vec4 viewPos = view * model * vec4(aPos, 1.0);
    gl_Position = projection * viewPos;

    // Scale point size by distance from camera for perspective effect
    float dist = length(viewPos.xyz);
    gl_PointSize = pointSize * (50.0 / dist);

    fragPos = vec3(model * vec4(aPos, 1.0));
}
