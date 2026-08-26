#version 330 core

in vec3 fragNormal;
in vec3 fragColor;
in vec3 fragWorldPos;
in vec3 fragLocalPos;

out vec4 finalColor;

// Lighting uniforms
uniform vec3 lightDirection = vec3(0.3, 0.5, 0.8);
uniform vec3 ambientColor = vec3(0.5, 0.5, 0.5);
uniform float ambientStrength = 0.6;
uniform float diffuseStrength = 0.8;

void main() {
    // Normalize the interpolated normal
    vec3 normal = normalize(fragNormal);
    vec3 lightDir = normalize(lightDirection);
    
    // Calculate diffuse lighting
    float diffuse = max(dot(normal, lightDir), 0.0);
    
    // Calculate gradient color from local position (-0.5 to 0.5 -> 0.0 to 1.0)
    vec3 gradientColor = fragLocalPos + 0.5;

    // Combine ambient and diffuse using the gradient color
    vec3 ambient = gradientColor * ambientColor * ambientStrength;
    vec3 diffuseColor = gradientColor * diffuse * diffuseStrength;
    
    vec3 finalRGB = ambient + diffuseColor;
    
    // Output final color with full opacity
    finalColor = vec4(finalRGB, 1.0);
}