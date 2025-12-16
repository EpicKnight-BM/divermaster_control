#ifndef GEOMETRY_GENERATOR_H
#define GEOMETRY_GENERATOR_H

#include <vector>
#include <cmath>

namespace GeometryGenerator {

// Mesh data structure containing vertices and indices
struct Mesh {
    std::vector<float> vertices;  // Interleaved: x,y,z,nx,ny,nz per vertex
    std::vector<unsigned int> indices;
    int vertexCount;
    int indexCount;
    
    Mesh() : vertexCount(0), indexCount(0) {}
};

/*
 * Sphere generation removed from runtime build.
 * The project no longer uses procedural sphere geometry for rendering.
 * Documentation (.md/.tex) still references sphere support for historical reasons.
 *
 * If you need to re-enable sphere generation later, restore the implementation here.
 */

// Generate a unit cube centered at origin
// Returns cube with 24 vertices (4 per face for proper normals)
inline Mesh generateCube() {
    Mesh mesh;
    
    // Cube vertices with normals (4 vertices per face, 6 faces)
    // Each face has its own vertices to have correct per-face normals
    
    // Front face (Z+)
    mesh.vertices.insert(mesh.vertices.end(), {
        -0.5f, -0.5f,  0.5f,  0.0f,  0.0f,  1.0f,  // bottom-left
         0.5f, -0.5f,  0.5f,  0.0f,  0.0f,  1.0f,  // bottom-right
         0.5f,  0.5f,  0.5f,  0.0f,  0.0f,  1.0f,  // top-right
        -0.5f,  0.5f,  0.5f,  0.0f,  0.0f,  1.0f   // top-left
    });
    
    // Back face (Z-)
    mesh.vertices.insert(mesh.vertices.end(), {
         0.5f, -0.5f, -0.5f,  0.0f,  0.0f, -1.0f,
        -0.5f, -0.5f, -0.5f,  0.0f,  0.0f, -1.0f,
        -0.5f,  0.5f, -0.5f,  0.0f,  0.0f, -1.0f,
         0.5f,  0.5f, -0.5f,  0.0f,  0.0f, -1.0f
    });
    
    // Right face (X+)
    mesh.vertices.insert(mesh.vertices.end(), {
         0.5f, -0.5f,  0.5f,  1.0f,  0.0f,  0.0f,
         0.5f, -0.5f, -0.5f,  1.0f,  0.0f,  0.0f,
         0.5f,  0.5f, -0.5f,  1.0f,  0.0f,  0.0f,
         0.5f,  0.5f,  0.5f,  1.0f,  0.0f,  0.0f
    });
    
    // Left face (X-)
    mesh.vertices.insert(mesh.vertices.end(), {
        -0.5f, -0.5f, -0.5f, -1.0f,  0.0f,  0.0f,
        -0.5f, -0.5f,  0.5f, -1.0f,  0.0f,  0.0f,
        -0.5f,  0.5f,  0.5f, -1.0f,  0.0f,  0.0f,
        -0.5f,  0.5f, -0.5f, -1.0f,  0.0f,  0.0f
    });
    
    // Top face (Y+)
    mesh.vertices.insert(mesh.vertices.end(), {
        -0.5f,  0.5f,  0.5f,  0.0f,  1.0f,  0.0f,
         0.5f,  0.5f,  0.5f,  0.0f,  1.0f,  0.0f,
         0.5f,  0.5f, -0.5f,  0.0f,  1.0f,  0.0f,
        -0.5f,  0.5f, -0.5f,  0.0f,  1.0f,  0.0f
    });
    
    // Bottom face (Y-)
    mesh.vertices.insert(mesh.vertices.end(), {
        -0.5f, -0.5f, -0.5f,  0.0f, -1.0f,  0.0f,
         0.5f, -0.5f, -0.5f,  0.0f, -1.0f,  0.0f,
         0.5f, -0.5f,  0.5f,  0.0f, -1.0f,  0.0f,
        -0.5f, -0.5f,  0.5f,  0.0f, -1.0f,  0.0f
    });
    
    // Indices (2 triangles per face, 6 faces)
    for (int face = 0; face < 6; ++face) {
        int baseVertex = face * 4;
        
        // First triangle
        mesh.indices.push_back(baseVertex + 0);
        mesh.indices.push_back(baseVertex + 1);
        mesh.indices.push_back(baseVertex + 2);
        
        // Second triangle
        mesh.indices.push_back(baseVertex + 0);
        mesh.indices.push_back(baseVertex + 2);
        mesh.indices.push_back(baseVertex + 3);
    }
    
    mesh.vertexCount = 24;  // 4 vertices per face * 6 faces
    mesh.indexCount = mesh.indices.size();
    
    return mesh;
}

// Generate an icosphere (more evenly distributed triangles than UV sphere)
// subdivisions = number of times to subdivide the base icosahedron (0-3 recommended)
inline Mesh generateIcosphere(int subdivisions = 1) {
    Mesh mesh;
    
    const float PI = 3.14159265358979323846f;
    const float H_ANGLE = PI / 180.0f * 72.0f;    // 72 degree = 360 / 5
    const float V_ANGLE = std::atan(0.5f);         // elevation = 26.565 degree
    
    // Generate 12 vertices of icosahedron
    std::vector<float> vertices;
    std::vector<unsigned int> indices;
    
    float radius = 1.0f;
    float z, xy;
    float hAngle1 = -PI / 2.0f - H_ANGLE / 2.0f;  // start from -126 deg
    float hAngle2 = -PI / 2.0f;
    
    // Top vertex (0, 0, r)
    vertices.insert(vertices.end(), {0.0f, radius, 0.0f, 0.0f, 1.0f, 0.0f});
    
    // 10 vertices at 2 rows
    for (int i = 1; i <= 5; ++i) {
        z = radius * std::sin(V_ANGLE);
        xy = radius * std::cos(V_ANGLE);
        
        vertices.push_back(xy * std::cos(hAngle1));
        vertices.push_back(z);
        vertices.push_back(xy * std::sin(hAngle1));
        // Normal
        float len = std::sqrt(vertices[vertices.size()-3] * vertices[vertices.size()-3] +
                             vertices[vertices.size()-2] * vertices[vertices.size()-2] +
                             vertices[vertices.size()-1] * vertices[vertices.size()-1]);
        vertices.push_back(vertices[vertices.size()-3] / len);
        vertices.push_back(vertices[vertices.size()-2] / len);
        vertices.push_back(vertices[vertices.size()-1] / len);
        
        hAngle1 += H_ANGLE;
    }
    
    for (int i = 6; i <= 10; ++i) {
        z = -radius * std::sin(V_ANGLE);
        xy = radius * std::cos(V_ANGLE);
        
        vertices.push_back(xy * std::cos(hAngle2));
        vertices.push_back(z);
        vertices.push_back(xy * std::sin(hAngle2));
        // Normal
        float len = std::sqrt(vertices[vertices.size()-3] * vertices[vertices.size()-3] +
                             vertices[vertices.size()-2] * vertices[vertices.size()-2] +
                             vertices[vertices.size()-1] * vertices[vertices.size()-1]);
        vertices.push_back(vertices[vertices.size()-3] / len);
        vertices.push_back(vertices[vertices.size()-2] / len);
        vertices.push_back(vertices[vertices.size()-1] / len);
        
        hAngle2 += H_ANGLE;
    }
    
    // Bottom vertex
    vertices.insert(vertices.end(), {0.0f, -radius, 0.0f, 0.0f, -1.0f, 0.0f});
    
    // Create 20 triangles of icosahedron
    indices.insert(indices.end(), {
        0, 1, 2,   0, 2, 3,   0, 3, 4,   0, 4, 5,   0, 5, 1,    // top 5
        1, 6, 2,   2, 7, 3,   3, 8, 4,   4, 9, 5,   5, 10, 1,   // middle 5
        6, 7, 2,   7, 8, 3,   8, 9, 4,   9, 10, 5,  10, 6, 1,   // middle 5
        6, 11, 7,  7, 11, 8,  8, 11, 9,  9, 11, 10, 10, 11, 6   // bottom 5
    });
    
    // For simplicity, we'll use the base icosahedron without subdivision for now
    // Full subdivision implementation would be more complex
    mesh.vertices = vertices;
    mesh.indices = indices;
    mesh.vertexCount = 12;
    mesh.indexCount = indices.size();
    
    return mesh;
}

} // namespace GeometryGenerator

#endif // GEOMETRY_GENERATOR_H