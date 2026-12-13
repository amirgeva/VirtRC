#include "render/MeshBuilder.h"

#include "sim/Noise.h"

#include <cmath>
#include <map>

namespace vrc {

namespace {
constexpr float kPiF = 3.14159265358979f;
}

glm::mat3 basisFromAxis(const glm::vec3& axis) {
    glm::vec3 w = glm::normalize(axis);
    glm::vec3 t = std::fabs(w.y) < 0.9f ? glm::vec3(0, 1, 0) : glm::vec3(1, 0, 0);
    glm::vec3 u = glm::normalize(glm::cross(t, w));
    glm::vec3 v = glm::cross(w, u);
    return glm::mat3(u, v, w);
}

uint32_t MeshBuilder::vertex(const glm::vec3& p, const glm::vec3& n) { return vertex(p, n, color); }

uint32_t MeshBuilder::vertex(const glm::vec3& p, const glm::vec3& n, const glm::vec4& c) {
    verts.push_back({p, n, c});
    return static_cast<uint32_t>(verts.size() - 1);
}

void MeshBuilder::triFlat(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c) {
    glm::vec3 n = glm::cross(b - a, c - a);
    float l = glm::length(n);
    n = l > 1e-12f ? n / l : glm::vec3(0, 1, 0);
    uint32_t i0 = vertex(a, n), i1 = vertex(b, n), i2 = vertex(c, n);
    tri(i0, i1, i2);
}

void MeshBuilder::quadFlat(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, const glm::vec3& d) {
    glm::vec3 n = glm::cross(c - a, d - b);
    float l = glm::length(n);
    n = l > 1e-12f ? n / l : glm::vec3(0, 1, 0);
    uint32_t i0 = vertex(a, n), i1 = vertex(b, n), i2 = vertex(c, n), i3 = vertex(d, n);
    quad(i0, i1, i2, i3);
}

void MeshBuilder::box(const glm::vec3& c, const glm::vec3& h, const glm::mat3& ax) {
    const glm::vec3 X = ax[0] * h.x, Y = ax[1] * h.y, Z = ax[2] * h.z;
    auto P = [&](float sx, float sy, float sz) { return c + X * sx + Y * sy + Z * sz; };
    quadFlat(P(1, -1, -1), P(1, 1, -1), P(1, 1, 1), P(1, -1, 1));      // +X
    quadFlat(P(-1, -1, 1), P(-1, 1, 1), P(-1, 1, -1), P(-1, -1, -1));  // -X
    quadFlat(P(-1, 1, -1), P(-1, 1, 1), P(1, 1, 1), P(1, 1, -1));      // +Y
    quadFlat(P(-1, -1, 1), P(-1, -1, -1), P(1, -1, -1), P(1, -1, 1));  // -Y
    quadFlat(P(-1, -1, 1), P(1, -1, 1), P(1, 1, 1), P(-1, 1, 1));      // +Z
    quadFlat(P(1, -1, -1), P(-1, -1, -1), P(-1, 1, -1), P(1, 1, -1));  // -Z
}

void MeshBuilder::cylinder(const glm::vec3& p0, const glm::vec3& p1, float r0, float r1, int seg, bool caps) {
    glm::vec3 a = p1 - p0;
    float len = glm::length(a);
    if (len < 1e-6f) return;
    glm::mat3 B = basisFromAxis(a);
    glm::vec3 w = B[2];
    uint32_t base = static_cast<uint32_t>(verts.size());
    for (int i = 0; i <= seg; ++i) {
        float t = 2.0f * kPiF * i / seg;
        glm::vec3 radial = B[0] * std::cos(t) + B[1] * std::sin(t);
        glm::vec3 n = glm::normalize(radial * len + w * (r0 - r1));
        vertex(p0 + radial * r0, n);
        vertex(p1 + radial * r1, n);
    }
    for (int i = 0; i < seg; ++i) {
        uint32_t k = base + i * 2;
        quad(k, k + 2, k + 3, k + 1);
    }
    if (caps) {
        if (r1 > 0.0f) disc(p1, w, r1, seg);
        if (r0 > 0.0f) disc(p0, -w, r0, seg);
    }
}

void MeshBuilder::ellipsoid(const glm::vec3& c, const glm::vec3& r, int seg, int rings, const glm::mat3& ax) {
    uint32_t base = static_cast<uint32_t>(verts.size());
    for (int i = 0; i <= rings; ++i) {
        float phi = -kPiF * 0.5f + kPiF * i / rings;
        for (int j = 0; j <= seg; ++j) {
            float th = 2.0f * kPiF * j / seg;
            glm::vec3 d(std::cos(phi) * std::cos(th), std::sin(phi), std::cos(phi) * std::sin(th));
            glm::vec3 p = c + ax * (d * r);
            glm::vec3 n = glm::normalize(ax * (d / r));
            vertex(p, n);
        }
    }
    for (int i = 0; i < rings; ++i)
        for (int j = 0; j < seg; ++j) {
            uint32_t a = base + i * (seg + 1) + j;
            uint32_t b = a + seg + 1;
            quad(a, b, b + 1, a + 1);
        }
}

void MeshBuilder::blob(const glm::vec3& c, const glm::vec3& radii, float lump, uint32_t seed, int subdiv,
                       const std::function<glm::vec3(const glm::vec3&, float)>& colorFn) {
    // Icosahedron
    const float t = (1.0f + std::sqrt(5.0f)) * 0.5f;
    std::vector<glm::vec3> v = {{-1, t, 0}, {1, t, 0}, {-1, -t, 0}, {1, -t, 0}, {0, -1, t}, {0, 1, t},
                                {0, -1, -t}, {0, 1, -t}, {t, 0, -1}, {t, 0, 1}, {-t, 0, -1}, {-t, 0, 1}};
    for (auto& p : v) p = glm::normalize(p);
    std::vector<glm::uvec3> f = {{0, 11, 5}, {0, 5, 1},  {0, 1, 7},   {0, 7, 10}, {0, 10, 11}, {1, 5, 9}, {5, 11, 4},
                                 {11, 10, 2}, {10, 7, 6}, {7, 1, 8},   {3, 9, 4},  {3, 4, 2},   {3, 2, 6}, {3, 6, 8},
                                 {3, 8, 9},  {4, 9, 5},  {2, 4, 11},  {6, 2, 10}, {8, 6, 7},   {9, 8, 1}};
    for (int s = 0; s < subdiv; ++s) {
        std::map<std::pair<uint32_t, uint32_t>, uint32_t> mid;
        auto midpoint = [&](uint32_t a, uint32_t b) {
            auto key = std::make_pair(std::min(a, b), std::max(a, b));
            auto it = mid.find(key);
            if (it != mid.end()) return it->second;
            v.push_back(glm::normalize(v[a] + v[b]));
            uint32_t i = static_cast<uint32_t>(v.size() - 1);
            mid[key] = i;
            return i;
        };
        std::vector<glm::uvec3> nf;
        for (auto& tr : f) {
            uint32_t a = midpoint(tr.x, tr.y), b = midpoint(tr.y, tr.z), cc = midpoint(tr.z, tr.x);
            nf.push_back({tr.x, a, cc});
            nf.push_back({tr.y, b, a});
            nf.push_back({tr.z, cc, b});
            nf.push_back({a, b, cc});
        }
        f.swap(nf);
    }
    Noise noise(seed);
    std::vector<glm::vec3> pos(v.size());
    for (size_t i = 0; i < v.size(); ++i) {
        const glm::vec3& d = v[i];
        float n = static_cast<float>(noise.perlin(d.x * 1.9 + seed * 0.37, d.y * 1.9, d.z * 1.9));
        float n2 = static_cast<float>(noise.perlin(d.x * 4.3, d.y * 4.3 + 7.1, d.z * 4.3));
        float r = 1.0f + lump * (n * 0.8f + n2 * 0.35f);
        pos[i] = c + d * radii * r;
    }
    for (auto& tr : f) {
        glm::vec3 a = pos[tr.x], b = pos[tr.y], cc = pos[tr.z];
        glm::vec3 centre = (a + b + cc) / 3.0f;
        glm::vec3 dir = glm::normalize((v[tr.x] + v[tr.y] + v[tr.z]));
        float shadeVar = static_cast<float>(noise.perlin(centre.x * 1.7, centre.y * 1.7, centre.z * 1.7));
        color = glm::vec4(colorFn(dir, shadeVar), 0.0f);
        triFlat(a, b, cc);
    }
}

void MeshBuilder::lathe(const std::vector<glm::vec2>& prof, const glm::vec3& origin, const glm::vec3& axis,
                        int seg) {
    glm::mat3 B = basisFromAxis(axis);
    glm::vec3 w = B[2];
    uint32_t base = static_cast<uint32_t>(verts.size());
    const int np = static_cast<int>(prof.size());
    for (int k = 0; k < np; ++k) {
        glm::vec2 d = prof[std::min(k + 1, np - 1)] - prof[std::max(k - 1, 0)];
        for (int i = 0; i <= seg; ++i) {
            float t = 2.0f * kPiF * i / seg;
            glm::vec3 radial = B[0] * std::cos(t) + B[1] * std::sin(t);
            glm::vec3 n = radial * d.x - w * d.y;
            float l = glm::length(n);
            n = l > 1e-8f ? n / l : radial;
            vertex(origin + w * prof[k].x + radial * prof[k].y, n);
        }
    }
    for (int k = 0; k + 1 < np; ++k)
        for (int i = 0; i < seg; ++i) {
            uint32_t a = base + k * (seg + 1) + i;
            uint32_t b = a + seg + 1;
            quad(a, a + 1, b + 1, b);
        }
}

void MeshBuilder::disc(const glm::vec3& c, const glm::vec3& normal, float radius, int seg,
                       const std::function<glm::vec4(float)>& colorAtRadius) {
    glm::mat3 B = basisFromAxis(normal);
    glm::vec3 n = B[2];
    if (!colorAtRadius) {
        uint32_t ci = vertex(c, n);
        uint32_t base = static_cast<uint32_t>(verts.size());
        for (int i = 0; i <= seg; ++i) {
            float t = 2.0f * kPiF * i / seg;
            vertex(c + (B[0] * std::cos(t) + B[1] * std::sin(t)) * radius, n);
        }
        for (int i = 0; i < seg; ++i) tri(ci, base + i, base + i + 1);
        return;
    }
    // Rings with a radial colour profile.
    const int rings = 12;
    uint32_t base = static_cast<uint32_t>(verts.size());
    for (int r = 0; r <= rings; ++r) {
        float f = static_cast<float>(r) / rings;
        glm::vec4 col = colorAtRadius(f);
        for (int i = 0; i <= seg; ++i) {
            float t = 2.0f * kPiF * i / seg;
            vertex(c + (B[0] * std::cos(t) + B[1] * std::sin(t)) * (radius * f), n, col);
        }
    }
    for (int r = 0; r < rings; ++r)
        for (int i = 0; i < seg; ++i) {
            uint32_t a = base + r * (seg + 1) + i, b = a + seg + 1;
            quad(a, b, b + 1, a + 1);
        }
}

void MeshBuilder::append(const MeshBuilder& o, const glm::mat4& xf) {
    uint32_t base = static_cast<uint32_t>(verts.size());
    glm::mat3 nm = glm::transpose(glm::inverse(glm::mat3(xf)));
    for (const auto& v : o.verts) {
        Vertex t = v;
        t.pos = glm::vec3(xf * glm::vec4(v.pos, 1.0f));
        t.normal = glm::normalize(nm * v.normal);
        verts.push_back(t);
    }
    for (uint32_t i : o.idx) idx.push_back(base + i);
}

}  // namespace vrc
