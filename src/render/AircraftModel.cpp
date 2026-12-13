#include "render/AircraftModel.h"

#include "render/MeshBuilder.h"
#include "sim/MathUtil.h"
#include "sim/SurfaceGeom.h"

#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <set>

namespace vrc {

namespace {

constexpr float kGlossPaint = 0.55f;

struct AirfoilShape {
    double t = 0.12, m = 0.0, p = 0.4;
    double yt(double x) const {
        x = clampv(x, 0.0, 1.0);
        return 5.0 * t * (0.2969 * std::sqrt(x) - 0.1260 * x - 0.3516 * x * x + 0.2843 * x * x * x - 0.1036 * x * x * x * x);
    }
    double yc(double x) const {
        if (m <= 0.0) return 0.0;
        if (x < p) return m / (p * p) * (2.0 * p * x - x * x);
        return m / ((1 - p) * (1 - p)) * ((1 - 2 * p) + 2 * p * x - x * x);
    }
    double y(double x, bool upper) const { return yc(x) + (upper ? yt(x) : -yt(x)); }
};

std::vector<double> chordSamples(double x0, double x1, int n) {
    std::vector<double> xs{x0};
    for (int i = 1; i < n; ++i) {
        double x = 0.5 * (1.0 - std::cos(kPi * i / n));
        if (x > x0 + 1e-4 && x < x1 - 1e-4) xs.push_back(x);
    }
    xs.push_back(x1);
    return xs;
}

glm::vec3 V(const glm::dvec3& v) { return glm::vec3(v); }

// Lofts one spanwise segment [e0,e1] of a surface between chord fractions [x0,x1].
void loftSurface(MeshBuilder& mb, const SurfaceDef& s, bool left, const AirfoilShape& af, double e0, double e1,
                 double x0, double x1, bool capRoot, bool capTip) {
    const std::vector<double> xs = chordSamples(x0, x1, 22);
    const SurfaceFrame fm = surfaceFrame(s, left, 0.5 * (e0 + e1));
    auto P = [&](double eta, double xi, bool up) { return surfacePoint(s, left, eta, xi, af.y(xi, up)); };
    auto C = [&](double eta, double xi) { return surfacePoint(s, left, eta, xi, af.yc(xi)); };

    for (int side = 0; side < 2; ++side) {
        const bool up = side == 0;
        uint32_t base = static_cast<uint32_t>(mb.verts.size());
        for (double xi : xs) {
            for (double eta : {e0, e1}) {
                const glm::dvec3 p = P(eta, xi, up);
                const double h = 1e-3;
                glm::dvec3 dxi = P(eta, std::min(xi + h, 1.0), up) - P(eta, std::max(xi - h, 0.0), up);
                glm::dvec3 deta = P(std::min(eta + h, 1.0), xi, up) - P(std::max(eta - h, 0.0), xi, up);
                glm::dvec3 n = glm::cross(dxi, deta);
                const double nl = glm::length(n);
                n = nl > 1e-12 ? n / nl : fm.normal;
                glm::dvec3 ref = (up ? fm.normal : -fm.normal) + fm.chord * (2.0 * (1.0 - smoothstep(0.0, 0.08, xi)));
                if (glm::dot(n, ref) < 0.0) n = -n;
                (void)C;
                mb.vertex(V(p), V(n));
            }
        }
        for (size_t k = 0; k + 1 < xs.size(); ++k) {
            uint32_t a = base + static_cast<uint32_t>(k * 2);
            if (up)
                mb.quad(a, a + 2, a + 3, a + 1);
            else
                mb.quad(a, a + 1, a + 3, a + 2);
        }
    }
    // Faces closing the section at the hinge cut(s).
    auto closeChord = [&](double xi) {
        mb.quadFlat(V(P(e0, xi, true)), V(P(e1, xi, true)), V(P(e1, xi, false)), V(P(e0, xi, false)));
    };
    if (x0 > 1e-4) closeChord(x0);
    if (x1 < 1.0 - 1e-4) closeChord(x1);
    // Root / tip caps as a fan around the section outline.
    auto cap = [&](double eta) {
        std::vector<glm::vec3> ring;
        for (double xi : xs) ring.push_back(V(P(eta, xi, true)));
        for (auto it = xs.rbegin(); it != xs.rend(); ++it) ring.push_back(V(P(eta, *it, false)));
        glm::vec3 c(0.0f);
        for (auto& p : ring) c += p;
        c /= static_cast<float>(ring.size());
        for (size_t i = 0; i + 1 < ring.size(); ++i) mb.triFlat(c, ring[i], ring[i + 1]);
    };
    if (capRoot) cap(e0);
    if (capTip) cap(e1);
}

void buildFuselage(MeshBuilder& mb, const AircraftDef& d) {
    const auto& S = d.fuselage;
    if (S.size() < 2) return;
    auto ring = [&](const FuselageSection& s, double th) {
        const double c = std::cos(th), sn = std::sin(th);
        const double e = 2.0 / s.exponent;
        const double y = s.yCenter + s.halfHeight * (sn < 0 ? -1.0 : 1.0) * std::pow(std::fabs(sn), e);
        const double z = s.halfWidth * (c < 0 ? -1.0 : 1.0) * std::pow(std::fabs(c), e);
        return glm::dvec3(s.x, y, z);
    };
    struct Band {
        double a, b;
        glm::vec3 col;
    };
    std::vector<Band> bands;
    const double pi = kPi;
    if (d.profileFuselage) {
        bands.push_back({-pi * 0.5, pi * 1.5, d.paint.primary});
    } else {
        bands = {{-pi * 0.5, -0.06, d.paint.primary},
                 {-0.06, 0.22, d.paint.trim},
                 {0.22, pi - 0.22, d.paint.primary},
                 {pi - 0.22, pi + 0.06, d.paint.trim},
                 {pi + 0.06, pi * 1.5, d.paint.primary}};
    }
    for (const Band& bd : bands) {
        const int segs = std::max(2, static_cast<int>(std::ceil((bd.b - bd.a) / (2.0 * pi) * 32.0)));
        mb.setColor(bd.col, kGlossPaint);
        uint32_t base = static_cast<uint32_t>(mb.verts.size());
        for (size_t k = 0; k < S.size(); ++k) {
            const auto& prev = S[k > 0 ? k - 1 : k];
            const auto& next = S[k + 1 < S.size() ? k + 1 : k];
            for (int i = 0; i <= segs; ++i) {
                const double th = bd.a + (bd.b - bd.a) * i / segs;
                const glm::dvec3 p = ring(S[k], th);
                glm::dvec3 dth = ring(S[k], th + 1e-3) - ring(S[k], th - 1e-3);
                glm::dvec3 dx = ring(prev, th) - ring(next, th);
                glm::dvec3 n = glm::cross(dth, dx);
                const glm::dvec3 out = p - glm::dvec3(S[k].x, S[k].yCenter, 0.0);
                if (glm::dot(n, out) < 0.0) n = -n;
                const double nl = glm::length(n);
                n = nl > 1e-12 ? n / nl : glm::normalize(out + glm::dvec3(1e-6, 0, 0));
                mb.vertex(V(p), V(n));
            }
        }
        for (size_t k = 0; k + 1 < S.size(); ++k)
            for (int i = 0; i < segs; ++i) {
                uint32_t a = base + static_cast<uint32_t>(k * (segs + 1) + i);
                uint32_t b = a + segs + 1;
                mb.quad(a, b, b + 1, a + 1);
            }
        // end caps
        auto capFan = [&](const FuselageSection& s, double tipDx) {
            const glm::vec3 tip(static_cast<float>(s.x + tipDx), static_cast<float>(s.yCenter), 0.0f);
            for (int i = 0; i < segs; ++i) {
                const double t0 = bd.a + (bd.b - bd.a) * i / segs, t1 = bd.a + (bd.b - bd.a) * (i + 1) / segs;
                mb.triFlat(tip, V(ring(s, t1)), V(ring(s, t0)));
            }
        };
        capFan(S.front(), 0.004);
        capFan(S.back(), -0.004);
    }
}

void buildBlade(MeshBuilder& mb, const PropDef& P, const glm::vec3& color) {
    const double R = 0.5 * P.diameter;
    const double r0 = 0.12 * P.diameter;
    const int n = 8;
    mb.setColor(color, 0.4f);
    std::vector<std::array<glm::vec3, 4>> sec;
    for (int i = 0; i <= n; ++i) {
        const double r = r0 + (R - r0) * i / n;
        const double f = r / R;
        const double chord = P.diameter * (0.085 + 0.05 * std::sin(kPi * std::min(1.0, f * 1.1)) - 0.06 * f * f);
        const double thick = 0.004 * (1.0 - 0.6 * f) + 0.0015;
        const double beta = std::atan(P.pitch / (kTwoPi * r));
        const glm::dvec3 cd(std::sin(beta), 0.0, std::cos(beta));    // leading edge direction
        const glm::dvec3 td(std::cos(beta), 0.0, -std::sin(beta));   // thickness direction
        const glm::dvec3 c(0.0, r, 0.0);
        const double le = 0.4 * chord, te = 0.6 * chord;
        sec.push_back({V(c + cd * le + td * thick * 0.5), V(c + cd * le - td * thick * 0.5),
                       V(c - cd * te - td * thick * 0.5), V(c - cd * te + td * thick * 0.5)});
    }
    for (size_t i = 0; i + 1 < sec.size(); ++i)
        for (int k = 0; k < 4; ++k) {
            int k1 = (k + 1) % 4;
            mb.quadFlat(sec[i][k], sec[i + 1][k], sec[i + 1][k1], sec[i][k1]);
        }
    const auto& t = sec.back();
    mb.quadFlat(t[0], t[1], t[2], t[3]);
}

void buildWheel(MeshBuilder& mb, const GearDef& g) {
    const float R = static_cast<float>(g.wheelRadius), w = static_cast<float>(g.wheelWidth);
    mb.setColor({0.07f, 0.07f, 0.07f}, 0.1f);
    std::vector<glm::vec2> prof = {{-0.5f * w, 0.55f * R}, {-0.5f * w, 0.82f * R}, {-0.42f * w, 0.95f * R},
                                   {-0.2f * w, 1.0f * R},  {0.2f * w, 1.0f * R},   {0.42f * w, 0.95f * R},
                                   {0.5f * w, 0.82f * R},  {0.5f * w, 0.55f * R}};
    mb.lathe(prof, glm::vec3(0.0f), glm::vec3(0, 0, 1), 20);
    mb.setColor({0.75f, 0.75f, 0.78f}, 0.6f);
    mb.cylinder(glm::vec3(0, 0, -0.5f * w), glm::vec3(0, 0, 0.5f * w), 0.56f * R, 0.56f * R, 14, true);
    mb.setColor({0.3f, 0.3f, 0.32f}, 0.6f);
    mb.cylinder(glm::vec3(0, 0, -0.62f * w), glm::vec3(0, 0, 0.62f * w), 0.14f * R, 0.14f * R, 8, true);
}

glm::mat4 segmentMatrix(const glm::vec3& a, const glm::vec3& b, float radius) {
    glm::vec3 d = b - a;
    float len = glm::length(d);
    if (len < 1e-6f) return glm::translate(glm::mat4(1.0f), a) * glm::scale(glm::mat4(1.0f), glm::vec3(0.0f));
    glm::vec3 y = d / len;
    glm::vec3 t = std::fabs(y.x) < 0.9f ? glm::vec3(1, 0, 0) : glm::vec3(0, 0, 1);
    glm::vec3 x = glm::normalize(glm::cross(y, t));
    glm::vec3 z = glm::cross(x, y);
    glm::mat4 m(1.0f);
    m[0] = glm::vec4(x * radius, 0.0f);
    m[1] = glm::vec4(y * len, 0.0f);
    m[2] = glm::vec4(z * radius, 0.0f);
    m[3] = glm::vec4(a, 1.0f);
    return m;
}

float maxRadius(const MeshBuilder& mb) {
    float r = 0.0f;
    for (const auto& v : mb.verts) r = std::max(r, glm::length(v.pos));
    return r;
}

}  // namespace

void AircraftModel::build(const AircraftDef& def) {
    def_ = def;
    controls_.clear();
    wheels_.clear();
    MeshBuilder body;
    float radius = 0.0f;

    // --- lifting surfaces ---
    for (size_t si = 0; si < def.surfaces.size(); ++si) {
        const SurfaceDef& s = def.surfaces[si];
        AirfoilShape af;
        af.t = s.airfoil.thickness;
        af.m = clampv(0.09 * s.airfoil.cl0, 0.0, 0.06);
        std::set<double> st = {0.0, 1.0};
        const bool hasCtrl = s.ctrlChordFrac > 0.0;
        if (hasCtrl) {
            st.insert(s.ctrlSpanStart);
            st.insert(s.ctrlSpanEnd);
        }
        const double tipBand = 0.86;
        if (s.isMainWing || s.inDownwash) st.insert(tipBand);
        std::vector<double> stations(st.begin(), st.end());
        const double hinge = 1.0 - s.ctrlChordFrac;
        for (int side = 0; side < (s.mirrored ? 2 : 1); ++side) {
            const bool left = side == 1;
            MeshBuilder ctrl;
            ctrl.setColor(def.paint.secondary, kGlossPaint);
            for (size_t k = 0; k + 1 < stations.size(); ++k) {
                const double e0 = stations[k], e1 = stations[k + 1];
                if (e1 - e0 < 1e-4) continue;
                const double em = 0.5 * (e0 + e1);
                const bool ctrlHere = hasCtrl && em > s.ctrlSpanStart && em < s.ctrlSpanEnd;
                const bool tip = (s.isMainWing || s.inDownwash) && e0 >= tipBand - 1e-6;
                body.setColor(tip ? def.paint.secondary : def.paint.primary, kGlossPaint);
                loftSurface(body, s, left, af, e0, e1, 0.0, ctrlHere ? hinge : 1.0, k == 0, k + 2 == stations.size());
                if (ctrlHere) loftSurface(ctrl, s, left, af, e0, e1, hinge + 0.006, 1.0, true, true);
            }
            if (hasCtrl) {
                ControlPart cp;
                cp.surface = static_cast<int>(si);
                cp.left = left;
                const double ea = s.ctrlSpanStart, eb = s.ctrlSpanEnd;
                const glm::dvec3 a = surfacePoint(s, left, ea, hinge, af.yc(hinge));
                const glm::dvec3 b = surfacePoint(s, left, eb, hinge, af.yc(hinge));
                glm::dvec3 axis = glm::normalize(b - a);
                const SurfaceFrame f = surfaceFrame(s, left, 0.5 * (ea + eb));
                if (glm::dot(axis, glm::cross(f.chord, f.normal)) < 0.0) axis = -axis;
                cp.hinge = V(a);
                cp.axis = V(axis);
                radius = std::max(radius, maxRadius(ctrl));
                cp.mesh.upload(ctrl);
                controls_.push_back(std::move(cp));
            }
        }
    }

    // --- fuselage and canopy ---
    buildFuselage(body, def);
    body.setColor(def.paint.canopy, 1.0f);
    body.ellipsoid(V(def.canopyCenter), V(def.canopyRadii), 24, 12);

    // --- gear legs that don't move: tailwheel bracket etc. are drawn per frame ---
    radius = std::max(radius, maxRadius(body));
    body_.upload(body);

    // --- spinner and prop ---
    {
        const PropDef& P = def.prop;
        const float rs = static_cast<float>(0.12 * P.diameter);
        const float ls = static_cast<float>(0.22 * P.diameter);
        MeshBuilder sp;
        sp.setColor(def.paint.secondary, 0.8f);
        std::vector<glm::vec2> prof = {{-0.01f, rs * 0.96f}, {0.0f, rs}, {0.3f * ls, 0.93f * rs},
                                       {0.6f * ls, 0.7f * rs}, {0.85f * ls, 0.4f * rs}, {ls, 0.0f}};
        sp.lathe(prof, glm::vec3(0.0f), glm::vec3(1, 0, 0), 20);
        sp.disc(glm::vec3(-0.01f, 0, 0), glm::vec3(-1, 0, 0), rs * 0.96f, 20);
        spinner_.upload(sp);
        MeshBuilder bl;
        buildBlade(bl, P, def.paint.prop);
        blade_.upload(bl);
        MeshBuilder dc;
        const glm::vec3 pc = def.paint.prop;
        dc.disc(glm::vec3(0.0f), glm::vec3(1, 0, 0), static_cast<float>(0.5 * P.diameter), 40, [pc](float f) {
            float a = f < 0.22f ? 0.0f : 0.10f + 0.10f * f;
            a += 0.22f * static_cast<float>(smoothstep(0.78, 0.95, f)) * static_cast<float>(1.0 - smoothstep(0.95, 1.0, f));
            return glm::vec4(pc, a);
        });
        disc_.upload(dc);
        radius = std::max(radius, static_cast<float>(glm::length(P.pos) + 0.5 * P.diameter));
    }

    // --- wheels, struts ---
    for (const auto& g : def.gear) {
        MeshBuilder w;
        if (!g.isSkid) buildWheel(w, g);
        Mesh m;
        m.upload(w);
        wheels_.push_back(std::move(m));
        radius = std::max(radius, static_cast<float>(glm::length(g.contact) + g.wheelRadius));
    }
    {
        MeshBuilder s;
        s.setColor({0.62f, 0.62f, 0.64f}, 0.7f);
        s.cylinder(glm::vec3(0.0f), glm::vec3(0, 1, 0), 1.0f, 1.0f, 8, false);
        strut_.upload(s);
        MeshBuilder k;
        k.setColor({0.15f, 0.15f, 0.15f}, 0.2f);
        k.box(glm::vec3(0.0f), glm::vec3(1.0f));
        skid_.upload(k);
    }
    radius_ = radius * 1.04f;
}

void AircraftModel::drawOpaque(const Aircraft& ac, const glm::mat4& M, const DrawFn& fn) const {
    fn(body_, M);
    for (const auto& c : controls_) {
        const float d = static_cast<float>(ac.surfaceDeflection(c.surface, c.left));
        glm::mat4 local = glm::translate(glm::mat4(1.0f), c.hinge) * glm::rotate(glm::mat4(1.0f), d, c.axis) *
                          glm::translate(glm::mat4(1.0f), -c.hinge);
        fn(c.mesh, M * local);
    }

    const PropDef& P = def_.prop;
    const glm::mat4 hub = M * glm::translate(glm::mat4(1.0f), V(P.pos)) *
                          glm::rotate(glm::mat4(1.0f), static_cast<float>(ac.propAngle()), glm::vec3(1, 0, 0));
    fn(spinner_, hub);
    const double rpm = ac.propRPM();
    if (ac.propFolded()) {
        const float r0 = static_cast<float>(0.12 * P.diameter);
        for (int k = 0; k < P.blades; ++k) {
            glm::mat4 fold = glm::translate(glm::mat4(1.0f), glm::vec3(0, r0, 0)) *
                             glm::rotate(glm::mat4(1.0f), glm::radians(82.0f), glm::vec3(0, 0, 1)) *
                             glm::translate(glm::mat4(1.0f), glm::vec3(0, -r0, 0));
            fn(blade_, hub * glm::rotate(glm::mat4(1.0f), static_cast<float>(kTwoPi * k / P.blades), glm::vec3(1, 0, 0)) * fold);
        }
    } else if (rpm < 2200.0) {
        for (int k = 0; k < P.blades; ++k)
            fn(blade_, hub * glm::rotate(glm::mat4(1.0f), static_cast<float>(kTwoPi * k / P.blades), glm::vec3(1, 0, 0)));
    }

    const float strutR = static_cast<float>(0.0022 + 0.0007 * def_.mass);
    for (size_t i = 0; i < def_.gear.size(); ++i) {
        const GearDef& g = def_.gear[i];
        const WheelRuntime& w = ac.wheels()[i];
        if (g.isSkid) {
            fn(skid_, M * glm::translate(glm::mat4(1.0f), V(g.contact) + glm::vec3(0, 0.004f, 0)) *
                          glm::scale(glm::mat4(1.0f), glm::vec3(0.03f, 0.005f, 0.004f)));
            fn(strut_, M * segmentMatrix(V(g.strutTop), V(g.contact) + glm::vec3(0, 0.006f, 0), strutR * 0.6f));
            continue;
        }
        const glm::vec3 axle = V(g.contact) + glm::vec3(0.0f, static_cast<float>(g.wheelRadius + w.compression), 0.0f);
        fn(wheels_[i], M * glm::translate(glm::mat4(1.0f), axle) *
                           glm::rotate(glm::mat4(1.0f), static_cast<float>(w.steer), glm::vec3(0, 1, 0)) *
                           glm::rotate(glm::mat4(1.0f), static_cast<float>(-w.angle), glm::vec3(0, 0, 1)));
        glm::vec3 end = axle;
        if (std::fabs(g.contact.z) > 0.02) end.z -= static_cast<float>((g.contact.z > 0 ? 1.0 : -1.0) * g.wheelWidth * 0.7);
        const float r = g.wheelRadius < 0.02 ? strutR * 0.6f : strutR;
        fn(strut_, M * segmentMatrix(V(g.strutTop), end, r));
    }
}

bool AircraftModel::propDisc(const Aircraft& ac, const glm::mat4& M, glm::mat4& model, float& opacity) const {
    const double rpm = ac.propRPM();
    if (ac.propFolded() || rpm < 900.0) return false;
    opacity = static_cast<float>(smoothstep(900.0, 2600.0, rpm));
    model = M * glm::translate(glm::mat4(1.0f), V(def_.prop.pos)) *
            glm::rotate(glm::mat4(1.0f), static_cast<float>(ac.propAngle()), glm::vec3(1, 0, 0));
    return true;
}

}  // namespace vrc
