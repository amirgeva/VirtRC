// CPU-side mesh construction helpers used to build every model procedurally.
#pragma once

#include "render/Mesh.h"

#include <glm/glm.hpp>
#include <functional>
#include <vector>

namespace vrc {

class MeshBuilder {
public:
    std::vector<Vertex> verts;
    std::vector<uint32_t> idx;
    glm::vec4 color{1.0f};  // current colour for new vertices

    void setColor(const glm::vec3& c, float a = 0.0f) { color = glm::vec4(c, a); }

    uint32_t vertex(const glm::vec3& p, const glm::vec3& n);
    uint32_t vertex(const glm::vec3& p, const glm::vec3& n, const glm::vec4& c);
    void tri(uint32_t a, uint32_t b, uint32_t c) { idx.insert(idx.end(), {a, b, c}); }
    void quad(uint32_t a, uint32_t b, uint32_t c, uint32_t d) { tri(a, b, c); tri(a, c, d); }

    // Flat-shaded polygons (counter-clockwise seen from the front).
    void triFlat(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c);
    void quadFlat(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, const glm::vec3& d);

    // Oriented box: centre, half extents, and local axes.
    void box(const glm::vec3& c, const glm::vec3& half, const glm::mat3& axes = glm::mat3(1.0f));
    // Truncated cone between two points (smooth sides).
    void cylinder(const glm::vec3& p0, const glm::vec3& p1, float r0, float r1, int segments, bool caps = true);
    // Ellipsoid (smooth).
    void ellipsoid(const glm::vec3& c, const glm::vec3& radii, int segments, int rings,
                   const glm::mat3& axes = glm::mat3(1.0f));
    // Lumpy flat-shaded blob (foliage), displaced icosphere.
    void blob(const glm::vec3& c, const glm::vec3& radii, float lumpiness, uint32_t seed, int subdiv,
              const std::function<glm::vec3(const glm::vec3&, float)>& colorFn);
    // Surface of revolution around an axis from (x along axis, radius) profile.
    void lathe(const std::vector<glm::vec2>& profile, const glm::vec3& origin, const glm::vec3& axis,
               int segments);
    // Flat disc facing +normal.
    void disc(const glm::vec3& c, const glm::vec3& normal, float radius, int segments,
              const std::function<glm::vec4(float)>& colorAtRadius = nullptr);

    void append(const MeshBuilder& o, const glm::mat4& xform = glm::mat4(1.0f));
    void clear() { verts.clear(); idx.clear(); }
};

// An orthonormal basis whose third column is 'axis'.
glm::mat3 basisFromAxis(const glm::vec3& axis);

}  // namespace vrc
