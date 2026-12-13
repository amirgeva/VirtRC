#include "sim/Trim.h"

#include "sim/MathUtil.h"

#include <algorithm>
#include <cmath>

namespace vrc {

namespace {

void setState(Aircraft& ac, double V, double gamma, double pitch, const ServoState& s) {
    ac.position = glm::dvec3(0.0, 300.0, 0.0);
    ac.orientation = headingPitchRoll(0.0, pitch, 0.0);
    ac.velocity = glm::dvec3(0.0, std::sin(gamma), -std::cos(gamma)) * V;
    ac.omega = glm::dvec3(0.0);
    ac.setServos(s);
    ac.setPropRPM(s.throttle * ac.def().prop.maxRPM);
}

// Body-frame force and moment, gravity included.
void loads(Aircraft& ac, const Atmosphere& atmo, const Airfield& field, glm::dvec3& f, glm::dvec3& m) {
    for (int i = 0; i < 4; ++i) ac.evaluateFreeAir(atmo, field, f, m);  // converge the lagged downwash
    const glm::dmat3 Rt = glm::transpose(glm::mat3_cast(ac.orientation));
    f += Rt * glm::dvec3(0.0, -ac.def().mass * kGravity, 0.0);
}

// Longitudinal residual: body x and y force, pitch moment.
glm::dvec3 residual(Aircraft& ac, const Atmosphere& atmo, const Airfield& field, double V, double gamma,
                    double pitch, double elevator, double throttle, double flap) {
    ServoState s;
    s.elevator = elevator;
    s.throttle = throttle;
    s.flap = flap;
    setState(ac, V, gamma, pitch, s);
    glm::dvec3 f, m;
    loads(ac, atmo, field, f, m);
    return glm::dvec3(f.x, f.y, m.z);
}

}  // namespace

TrimResult solveTrim(Aircraft& ac, const Atmosphere& atmo, const Airfield& field, double V, double gamma,
                     bool fixThrottle, double throttle, double flap) {
    // Start at high throttle: below the windmill point thrust falls with throttle.
    glm::dvec3 x(deg2rad(3.0), 0.0, fixThrottle ? deg2rad(-4.0) : 0.9);  // pitch, elevator, throttle|gamma
    auto eval = [&](const glm::dvec3& v) {
        return fixThrottle ? residual(ac, atmo, field, V, v.z, v.x, v.y, throttle, flap)
                           : residual(ac, atmo, field, V, gamma, v.x, v.y, v.z, flap);
    };
    TrimResult t;
    t.speed = V;
    t.flap = flap;
    for (int it = 0; it < 60; ++it) {
        const glm::dvec3 r = eval(x);
        if (std::fabs(r.x) < 1e-4 && std::fabs(r.y) < 1e-4 && std::fabs(r.z) < 1e-5) {
            t.ok = true;
            break;
        }
        glm::dmat3 J;
        const double h = 1e-5;
        for (int k = 0; k < 3; ++k) {
            glm::dvec3 xp = x;
            xp[k] += h;
            J[k] = (eval(xp) - r) / h;
        }
        if (std::fabs(glm::determinant(J)) < 1e-14) break;
        glm::dvec3 dx = glm::inverse(J) * r;
        const double maxStep = 0.2;  // damp large steps
        const double ms = std::max({std::fabs(dx.x), std::fabs(dx.y), std::fabs(dx.z)});
        if (ms > maxStep) dx *= maxStep / ms;
        x -= dx;
    }
    t.pitch = x.x;
    t.elevator = x.y;
    t.throttle = fixThrottle ? throttle : x.z;
    t.gamma = fixThrottle ? x.z : gamma;
    return t;
}

TrimResult defaultTrim(const AircraftDef& def, const Airfield& field) {
    Atmosphere calm;
    WindSettings w;
    w.speed = 0.0;
    w.turbulence = 0.0;
    w.gusts = 0.0;
    w.thermals = false;
    calm.configure(w, &field);
    Aircraft ac(def);
    const double vs = ac.stallSpeed(calm.density());

    TrimResult t;
    if (def.prop.folding) {
        t = solveTrim(ac, calm, field, 1.4 * vs, 0.0, true, 0.0);
    } else {
        t = solveTrim(ac, calm, field, 1.6 * vs, 0.0, false, 0.0);
        if (!t.ok || t.throttle < 0.05 || t.throttle > 1.0) {
            const double thr = 0.5;
            t = solveTrim(ac, calm, field, 1.6 * vs, 0.0, true, thr);
        }
    }
    if (!t.ok) {
        TrimResult none;
        none.speed = 1.6 * vs;
        none.throttle = def.prop.folding ? 0.0 : 0.5;
        return none;
    }

    // Lateral trims: aileron and rudder that zero the roll and yaw moments at the trim point.
    auto lateral = [&](double ail, double rud) {
        ServoState s;
        s.elevator = t.elevator;
        s.throttle = t.throttle;
        s.aileron = ail;
        s.rudder = rud;
        setState(ac, t.speed, t.gamma, t.pitch, s);
        glm::dvec3 f, m;
        loads(ac, calm, field, f, m);
        return glm::dvec2(m.x, m.y);
    };
    const glm::dvec2 m0 = lateral(0.0, 0.0);
    const double h = 0.05;
    const glm::dvec2 da = (lateral(h, 0.0) - m0) / h;
    const glm::dvec2 dr = (lateral(0.0, h) - m0) / h;
    const glm::dmat2 J(da, dr);
    if (std::fabs(glm::determinant(J)) > 1e-12) {
        const glm::dvec2 x = -(glm::inverse(J) * m0);
        t.aileron = clampv(x.x, -0.3, 0.3);
        t.rudder = clampv(x.y, -0.3, 0.3);
    }
    t.elevator = clampv(t.elevator, -0.3, 0.3);
    return t;
}

}  // namespace vrc
