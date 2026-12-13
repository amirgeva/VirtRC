#pragma once

#include "render/GL.h"

#include <glm/glm.hpp>
#include <cstdint>
#include <vector>

namespace vrc {

struct Vertex {
    glm::vec3 pos;
    glm::vec3 normal;
    glm::vec4 color;  // rgb (sRGB), a = gloss or opacity depending on the material
};

class MeshBuilder;

// GPU mesh: interleaved vertex buffer + 32-bit indices, drawn as triangles.
class Mesh {
public:
    Mesh() = default;
    ~Mesh();
    Mesh(const Mesh&) = delete;
    Mesh& operator=(const Mesh&) = delete;
    Mesh(Mesh&& o) noexcept;
    Mesh& operator=(Mesh&& o) noexcept;

    void upload(const MeshBuilder& b);
    void upload(const std::vector<Vertex>& v, const std::vector<uint32_t>& idx);
    void draw() const;
    bool empty() const { return count_ == 0; }

private:
    void release();
    GLuint vao_ = 0, vbo_ = 0, ibo_ = 0;
    GLsizei count_ = 0;
};

}  // namespace vrc
