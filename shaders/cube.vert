#version 330 core

// Per-vertex attributes (cube geometry)
layout(location = 0) in vec3 vertexPosition;
layout(location = 1) in vec3 vertexNormal;

// Per-instance attributes (point cloud data)
layout(location = 2) in vec3 instancePosition;
layout(location = 3) in float instanceIntensity;

// Outputs to fragment shader
out vec3 fragNormal;
out vec3 fragColor;
out vec3 fragWorldPos;
out vec3 fragLocalPos;

// Uniforms
uniform mat4 projection;
uniform mat4 view;
uniform float objectScale;

void main() {
    // Scale the cube geometry and position it at the instance location
    vec3 scaledVertex = vertexPosition * objectScale;
    vec3 worldPos = instancePosition + scaledVertex;
    
    // Transform to clip space
    gl_Position = projection * view * vec4(worldPos, 1.0);
    
    // Pass data to fragment shader
    fragNormal = vertexNormal;  // Normal is already in world space for unit cube
    fragColor = vec3(instanceIntensity);
    fragWorldPos = worldPos;
    fragLocalPos = vertexPosition;
}