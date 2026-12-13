#include "render/Scenery.h"

#include "render/MeshBuilder.h"
#include "sim/MathUtil.h"

#include <glm/gtc/matrix_transform.hpp>
#include <cmath>

namespace vrc {

namespace {

// Grid coordinates: 2.5 m spacing near the field, growing geometrically out
// to the horizon.
std::vector<double> axisCoords() {
    std::vector<double> pos;
    const double fine = 2.5, fineHalf = 420.0, far = 9000.0;
    std::vector<double> outer;
    double x = fineHalf, step = fine;
    while (x < far) {
        step *= 1.075;
        x += step;
        outer.push_back(x);
    }
    for (auto it = outer.rbegin(); it != outer.rend(); ++it) pos.push_back(-*it);
    for (double v = -fineHalf; v <= fineHalf + 1e-6; v += fine) pos.push_back(v);
    for (double v : outer) pos.push_back(v);
    return pos;
}

glm::vec3 leafColor(float var) {
    glm::vec3 base(0.26f, 0.40f, 0.13f);
    glm::vec3 yellow(0.42f, 0.46f, 0.15f);
    glm::vec3 dark(0.15f, 0.28f, 0.10f);
    return var > 0 ? glm::mix(base, yellow, var * 0.6f) : glm::mix(base, dark, -var * 0.7f);
}

void addTree(MeshBuilder& mb, const Tree& t, uint32_t seed) {
    const glm::vec3 base(t.pos);
    const float h = static_cast<float>(t.height), cr = static_cast<float>(t.canopyRadius);
    const float cb = static_cast<float>(t.canopyBase), tr = static_cast<float>(t.trunkRadius);
    const float ch = h - cb;
    mb.setColor({0.33f, 0.25f, 0.18f}, 0.0f);
    mb.cylinder(base, base + glm::vec3(0, cb + ch * (t.kind == TreeKind::Conifer ? 0.15f : 0.35f), 0), tr, tr * 0.55f, 7, false);
    const glm::vec3 leaf = leafColor(t.colorVar);
    if (t.kind == TreeKind::Conifer) {
        const glm::vec3 c(0.13f, 0.25f, 0.13f);
        const glm::vec3 col = t.colorVar > 0 ? glm::mix(c, glm::vec3(0.18f, 0.30f, 0.14f), t.colorVar) : c;
        const int tiers = 4;
        for (int i = 0; i < tiers; ++i) {
            float f0 = static_cast<float>(i) / tiers;
            float y0 = cb + ch * f0 * 0.85f;
            float y1 = cb + ch * (f0 * 0.85f + 0.42f);
            if (i == tiers - 1) y1 = h;
            float r = cr * (1.0f - f0 * 0.72f);
            mb.setColor(col * (0.9f + 0.06f * i), 0.0f);
            mb.cylinder(base + glm::vec3(0, y0, 0), base + glm::vec3(0, y1, 0), r, 0.0f, 9, true);
        }
        return;
    }
    auto colorFn = [leaf](const glm::vec3& dir, float var) {
        return leaf * (0.78f + 0.28f * (dir.y * 0.5f + 0.5f) + 0.25f * var);
    };
    if (t.kind == TreeKind::Poplar) {
        mb.blob(base + glm::vec3(0, cb + ch * 0.5f, 0), glm::vec3(cr, ch * 0.5f, cr), 0.12f, seed, 2, colorFn);
        return;
    }
    Rng rng(seed);
    mb.blob(base + glm::vec3(0, cb + ch * 0.5f, 0), glm::vec3(cr * 0.85f, ch * 0.42f, cr * 0.85f), 0.2f, seed, 2, colorFn);
    const int extra = 3;
    for (int i = 0; i < extra; ++i) {
        float a = t.rotation + static_cast<float>(i) * 2.1f;
        float rr = cr * static_cast<float>(rng.uniform(0.35, 0.5));
        glm::vec3 off(std::cos(a) * cr * 0.45f, ch * static_cast<float>(rng.uniform(0.35, 0.62)), std::sin(a) * cr * 0.45f);
        mb.blob(base + glm::vec3(0, cb, 0) + off, glm::vec3(rr * 1.1f, rr * 0.9f, rr * 1.1f), 0.22f, seed + 17 * (i + 1), 2, colorFn);
    }
}

void addBush(MeshBuilder& mb, const Bush& b, uint32_t seed) {
    const glm::vec3 leaf = leafColor(b.colorVar) * 0.9f;
    auto colorFn = [leaf](const glm::vec3& dir, float var) {
        return leaf * (0.75f + 0.3f * (dir.y * 0.5f + 0.5f) + 0.25f * var);
    };
    mb.blob(glm::vec3(b.pos) + glm::vec3(0, static_cast<float>(b.height) * 0.42f, 0),
            glm::vec3(static_cast<float>(b.radius), static_cast<float>(b.height) * 0.58f, static_cast<float>(b.radius)),
            0.25f, seed, 2, colorFn);
}

void addHouse(MeshBuilder& out, const House& h) {
    MeshBuilder mb;
    const float w = static_cast<float>(h.width) * 0.5f, d = static_cast<float>(h.depth) * 0.5f;
    const float H = static_cast<float>(h.wallHeight), R = static_cast<float>(h.roofHeight);
    const float oh = 0.45f;
    mb.setColor(h.wallColor, 0.0f);
    mb.box(glm::vec3(0, H * 0.5f, 0), glm::vec3(w, H * 0.5f, d));
    // windows and doors on the long (Z facing) walls
    const glm::vec3 glass(0.16f, 0.2f, 0.26f), frame(0.92f, 0.92f, 0.9f), door(0.36f, 0.22f, 0.12f);
    const bool barn = h.style == HouseStyle::Barn;
    for (int side = -1; side <= 1; side += 2) {
        const float z = side * (d + 0.03f);
        const int nWin = std::max(1, static_cast<int>(h.width / 3.2));
        for (int i = 0; i < nWin; ++i) {
            const float x = -w + (i + 0.5f) * (2.0f * w / nWin);
            if (side > 0 && i == nWin / 2 && !barn) {
                mb.setColor(door, 0.1f);
                mb.quadFlat({x - 0.5f, 0.0f, z}, {x + 0.5f, 0.0f, z}, {x + 0.5f, 2.1f, z}, {x - 0.5f, 2.1f, z});
                if (side < 0) continue;
                continue;
            }
            auto window = [&](float y0, float y1) {
                const float hw = barn ? 0.4f : 0.55f;
                glm::vec3 a(x - hw - 0.08f, y0 - 0.08f, z), b(x + hw + 0.08f, y1 + 0.08f, z);
                mb.setColor(frame, 0.0f);
                if (side > 0)
                    mb.quadFlat({a.x, a.y, z}, {b.x, a.y, z}, {b.x, b.y, z}, {a.x, b.y, z});
                else
                    mb.quadFlat({b.x, a.y, z}, {a.x, a.y, z}, {a.x, b.y, z}, {b.x, b.y, z});
                const float z2 = z + side * 0.01f;
                mb.setColor(glass, 0.9f);
                if (side > 0)
                    mb.quadFlat({x - hw, y0, z2}, {x + hw, y0, z2}, {x + hw, y1, z2}, {x - hw, y1, z2});
                else
                    mb.quadFlat({x + hw, y0, z2}, {x - hw, y0, z2}, {x - hw, y1, z2}, {x + hw, y1, z2});
            };
            if (H > 2.4f) window(barn ? 2.6f : 1.0f, barn ? 3.4f : 2.1f);
            if (H > 4.6f && !barn) window(3.1f, 4.1f);
        }
    }
    if (barn) {  // big doors on the gable end
        mb.setColor({0.32f, 0.08f, 0.05f}, 0.0f);
        const float x = w + 0.03f;
        mb.quadFlat({x, 0.0f, -1.8f}, {x, 0.0f, 1.8f}, {x, 3.8f, 1.8f}, {x, 3.8f, -1.8f});
        mb.setColor({0.92f, 0.92f, 0.88f}, 0.0f);
        mb.box({x + 0.02f, 1.9f, 0.0f}, {0.02f, 1.9f, 0.08f});
        mb.box({x + 0.02f, 3.85f, 0.0f}, {0.02f, 0.08f, 1.9f});
    }
    // roof
    if (h.style == HouseStyle::Shed) {
        mb.setColor(h.wallColor, 0.0f);
        // raise the back (-Z) wall and fill the side triangles
        mb.quadFlat({w, H, -d}, {-w, H, -d}, {-w, H + R, -d}, {w, H + R, -d});
        mb.triFlat({w, H, d}, {w, H, -d}, {w, H + R, -d});
        mb.triFlat({-w, H, -d}, {-w, H, d}, {-w, H + R, -d});
        mb.setColor(h.roofColor, 0.15f);
        mb.quadFlat({-w - oh, H + R + 0.05f, -d - oh}, {-w - oh, H - 0.05f, d + oh}, {w + oh, H - 0.05f, d + oh},
                    {w + oh, H + R + 0.05f, -d - oh});
    } else {
        mb.setColor(h.wallColor, 0.0f);
        mb.triFlat({w, H, -d}, {w, H + R, 0.0f}, {w, H, d});
        mb.triFlat({-w, H, d}, {-w, H + R, 0.0f}, {-w, H, -d});
        mb.setColor(h.roofColor, 0.15f);
        const float drop = oh * R / d;
        mb.quadFlat({-w - oh, H - drop, d + oh}, {w + oh, H - drop, d + oh}, {w + oh, H + R, 0.0f}, {-w - oh, H + R, 0.0f});
        mb.quadFlat({w + oh, H - drop, -d - oh}, {-w - oh, H - drop, -d - oh}, {-w - oh, H + R, 0.0f}, {w + oh, H + R, 0.0f});
        if (!barn) {
            mb.setColor({0.55f, 0.3f, 0.22f}, 0.0f);
            mb.box({w * 0.45f, H + R * 0.75f, -d * 0.3f}, {0.35f, R * 0.5f, 0.35f});
        }
    }
    glm::mat4 xf = glm::translate(glm::mat4(1.0f), glm::vec3(h.pos)) *
                   glm::rotate(glm::mat4(1.0f), static_cast<float>(h.yaw), glm::vec3(0, 1, 0));
    out.append(mb, xf);
}

void addPilot(MeshBuilder& mb, const glm::vec3& feet) {
    // Standing pilot facing north (-Z), holding a transmitter.
    const glm::vec3 jeans(0.18f, 0.24f, 0.4f), jacket(0.75f, 0.12f, 0.1f), skin(0.85f, 0.65f, 0.5f), cap(0.1f, 0.1f, 0.12f);
    mb.setColor(jeans, 0.0f);
    mb.cylinder(feet + glm::vec3(-0.11f, 0, 0), feet + glm::vec3(-0.1f, 0.88f, 0), 0.075f, 0.085f, 8, true);
    mb.cylinder(feet + glm::vec3(0.11f, 0, 0), feet + glm::vec3(0.1f, 0.88f, 0), 0.075f, 0.085f, 8, true);
    mb.setColor(jacket, 0.05f);
    mb.ellipsoid(feet + glm::vec3(0, 1.22f, 0), glm::vec3(0.21f, 0.36f, 0.13f), 12, 8);
    mb.cylinder(feet + glm::vec3(-0.22f, 1.45f, 0), feet + glm::vec3(-0.18f, 1.15f, -0.22f), 0.055f, 0.05f, 6, true);
    mb.cylinder(feet + glm::vec3(0.22f, 1.45f, 0), feet + glm::vec3(0.18f, 1.15f, -0.22f), 0.055f, 0.05f, 6, true);
    mb.setColor(skin, 0.0f);
    mb.ellipsoid(feet + glm::vec3(0, 1.68f, 0), glm::vec3(0.1f, 0.12f, 0.1f), 10, 8);
    mb.setColor(cap, 0.0f);
    mb.ellipsoid(feet + glm::vec3(0, 1.75f, 0), glm::vec3(0.105f, 0.05f, 0.105f), 10, 6);
    mb.box(feet + glm::vec3(0, 1.73f, -0.12f), glm::vec3(0.08f, 0.012f, 0.06f));
    mb.setColor({0.12f, 0.12f, 0.12f}, 0.4f);
    mb.box(feet + glm::vec3(0, 1.13f, -0.28f), glm::vec3(0.1f, 0.06f, 0.035f));
    mb.cylinder(feet + glm::vec3(0.06f, 1.18f, -0.28f), feet + glm::vec3(0.12f, 1.45f, -0.25f), 0.004f, 0.003f, 4, false);
}

}  // namespace

void Scenery::build(const Airfield& field) {
    // --- terrain ---
    {
        const std::vector<double> c = axisCoords();
        const size_t n = c.size();
        std::vector<double> h(n * n);
        for (size_t j = 0; j < n; ++j)
            for (size_t i = 0; i < n; ++i) h[j * n + i] = field.terrainHeight(c[i], c[j]);
        std::vector<Vertex> v(n * n);
        for (size_t j = 0; j < n; ++j)
            for (size_t i = 0; i < n; ++i) {
                const size_t i0 = i > 0 ? i - 1 : i, i1 = i + 1 < n ? i + 1 : i;
                const size_t j0 = j > 0 ? j - 1 : j, j1 = j + 1 < n ? j + 1 : j;
                const double dx = (h[j * n + i1] - h[j * n + i0]) / (c[i1] - c[i0]);
                const double dz = (h[j1 * n + i] - h[j0 * n + i]) / (c[j1] - c[j0]);
                Vertex& vt = v[j * n + i];
                vt.pos = glm::vec3(static_cast<float>(c[i]), static_cast<float>(h[j * n + i]), static_cast<float>(c[j]));
                vt.normal = glm::normalize(glm::vec3(static_cast<float>(-dx), 1.0f, static_cast<float>(-dz)));
                vt.color = glm::vec4(1.0f);
            }
        std::vector<uint32_t> idx;
        idx.reserve((n - 1) * (n - 1) * 6);
        for (size_t j = 0; j + 1 < n; ++j)
            for (size_t i = 0; i + 1 < n; ++i) {
                uint32_t a = static_cast<uint32_t>(j * n + i), b = a + 1, cc = a + static_cast<uint32_t>(n), d = cc + 1;
                idx.insert(idx.end(), {a, cc, b, b, cc, d});
            }
        terrain.upload(v, idx);
    }

    // --- water ---
    if (field.lake().present) {
        const Lake& L = field.lake();
        MeshBuilder w;
        const float y = static_cast<float>(L.waterLevel);
        const float x0 = static_cast<float>(L.center.x - L.radii.x * 1.6), x1 = static_cast<float>(L.center.x + L.radii.x * 1.6);
        const float z0 = static_cast<float>(L.center.y - L.radii.y * 1.6), z1 = static_cast<float>(L.center.y + L.radii.y * 1.6);
        w.quadFlat({x0, y, z1}, {x1, y, z1}, {x1, y, z0}, {x0, y, z0});
        water.upload(w);
    } else {
        water = Mesh();
    }

    // --- objects ---
    MeshBuilder ob;
    uint32_t seed = 11;
    for (const auto& t : field.trees()) addTree(ob, t, seed++);
    for (const auto& b : field.bushes()) addBush(ob, b, seed++);
    for (const auto& h : field.houses()) addHouse(ob, h);
    {
        const glm::vec3 base(field.windsockBase());
        const float H = static_cast<float>(field.windsockHeight());
        for (int i = 0; i < 5; ++i) {
            ob.setColor(i % 2 ? glm::vec3(0.85f, 0.15f, 0.1f) : glm::vec3(0.92f, 0.92f, 0.92f), 0.3f);
            ob.cylinder(base + glm::vec3(0, H * i / 5.0f, 0), base + glm::vec3(0, H * (i + 1) / 5.0f, 0), 0.045f, 0.04f, 8, i == 4);
        }
        ob.setColor({0.5f, 0.5f, 0.5f}, 0.3f);
        ob.cylinder(base + glm::vec3(0, H - 0.05f, 0), base + glm::vec3(0.12f, H - 0.05f, 0), 0.015f, 0.015f, 6, true);
        sockPivot_ = base + glm::vec3(0.0f, H - 0.05f, 0.0f);
        sockAgl_ = H;
    }
    const glm::dvec3 pe = field.pilotEye();
    addPilot(ob, glm::vec3(static_cast<float>(pe.x) + 0.6f, static_cast<float>(field.terrainHeight(pe.x + 0.6, pe.z)),
                           static_cast<float>(pe.z) + 0.4f));
    // flight line: a few marker cones along the edge of the runway area
    for (int i = -2; i <= 2; ++i) {
        const float x = i * 12.0f, z = 12.0f;
        const glm::vec3 b(x, static_cast<float>(field.terrainHeight(x, z)), z);
        ob.setColor({1.0f, 0.45f, 0.05f}, 0.3f);
        ob.cylinder(b, b + glm::vec3(0, 0.45f, 0), 0.15f, 0.02f, 10, true);
        ob.setColor({0.95f, 0.95f, 0.95f}, 0.3f);
        ob.cylinder(b + glm::vec3(0, 0.18f, 0), b + glm::vec3(0, 0.28f, 0), 0.1f, 0.08f, 10, false);
    }
    objects.upload(ob);

    // --- windsock (along +X, mouth at the origin) ---
    {
        MeshBuilder s;
        const int bands = 5;
        const float L = 1.5f, r0 = 0.2f, r1 = 0.08f;
        for (int i = 0; i < bands; ++i) {
            const float a = static_cast<float>(i) / bands, b = static_cast<float>(i + 1) / bands;
            s.setColor(i % 2 ? glm::vec3(0.95f, 0.95f, 0.95f) : glm::vec3(1.0f, 0.35f, 0.05f), 0.1f);
            s.cylinder(glm::vec3(L * a + 0.12f, 0, 0), glm::vec3(L * b + 0.12f, 0, 0), glm::mix(r0, r1, a), glm::mix(r0, r1, b), 14, false);
        }
        sock.upload(s);
    }
}

glm::mat4 Scenery::sockTransform(const Atmosphere& atmo, double time) const {
    const glm::dvec3 w = atmo.wind(glm::dvec3(sockPivot_), sockAgl_);
    const double speed = glm::length(glm::dvec2(w.x, w.z));
    const double yaw = std::atan2(-w.z, w.x);  // rotation about +Y taking +X to the wind direction
    // A sock hangs limp in calm air and fills out at ~8 m/s.
    const double droop = deg2rad(85.0) * (1.0 - smoothstep(0.3, 8.0, speed));
    const double flutter = std::sin(time * 7.3) * 0.04 + std::sin(time * 11.1 + 1.0) * 0.025;
    glm::mat4 m = glm::translate(glm::mat4(1.0f), sockPivot_);
    m = glm::rotate(m, static_cast<float>(yaw + flutter * (0.3 + speed * 0.05)), glm::vec3(0, 1, 0));
    m = glm::rotate(m, static_cast<float>(-droop + flutter * 0.5), glm::vec3(0, 0, 1));
    return m;
}

}  // namespace vrc
