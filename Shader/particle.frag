#version 330 core
out vec4 FragColor;

in vec3 fragPos;

uniform vec3 particleColor;
uniform vec3 lightDir;

void main() {
    // Make square points look like circles/spheres
    vec2 coord = gl_PointCoord * 2.0 - 1.0;  // Map to [-1, 1]
    float r2 = dot(coord, coord);
    if (r2 > 1.0) discard;  // Discard pixels outside the circle

    // Simple sphere-like shading: fake normal from point coord
    vec3 normal = vec3(coord, sqrt(1.0 - r2));
    vec3 lightDirNorm = normalize(-lightDir);

    // Ambient
    float ambient = 0.3;

    // Diffuse
    float diff = max(dot(normal, lightDirNorm), 0.0);

    // Specular
    vec3 viewDir = vec3(0.0, 0.0, 1.0);
    vec3 reflectDir = reflect(-lightDirNorm, normal);
    float spec = pow(max(dot(viewDir, reflectDir), 0.0), 32.0) * 0.5;

    vec3 result = (ambient + 0.6 * diff) * particleColor + spec * vec3(1.0);
    FragColor = vec4(result, 0.85);
}
