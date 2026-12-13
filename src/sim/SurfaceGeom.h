// Geometry helpers for lifting surfaces, shared by the flight model and the
// procedural 3D model so both use exactly the same shapes.
#pragma once

#include "sim/AircraftDef.h"

#include <cmath>

namespace vrc {

struct SurfaceFrame {
    glm::dvec3 spanOut;   // along the span, root -> tip
    glm::dvec3 chord;     // trailing edge -> leading edge (forward)
    glm::dvec3 normal;    // "up" side of the airfoil
};

inline glm::dvec3 mirrorZ(const glm::dvec3& v) { return glm::dvec3(v.x, v.y, -v.z); }

// Local frame at span fraction eta (incidence varies with twist).
inline SurfaceFrame surfaceFrame(const SurfaceDef& s, bool left, double eta = 0.0) {
    const double inc = s.incidence + s.twist * eta;
    const double cg = std::cos(s.dihedral), sg = std::sin(s.dihedral);
    const double ci = std::cos(inc), si = std::sin(inc);
    SurfaceFrame f;
    f.spanOut = glm::dvec3(0.0, sg, cg);
    const glm::dvec3 n0(0.0, cg, -sg);
    f.chord = ci * glm::dvec3(1, 0, 0) + si * n0;
    f.normal = -si * glm::dvec3(1, 0, 0) + ci * n0;
    if (left) {
        f.spanOut = mirrorZ(f.spanOut);
        f.chord = mirrorZ(f.chord);
        f.normal = mirrorZ(f.normal);
    }
    return f;
}

inline double surfaceChord(const SurfaceDef& s, double eta) {
    return s.rootChord + (s.tipChord - s.rootChord) * eta;
}

inline glm::dvec3 surfaceLE(const SurfaceDef& s, bool left, double eta) {
    const SurfaceFrame f = surfaceFrame(s, left);
    glm::dvec3 root = left ? mirrorZ(s.rootLE) : s.rootLE;
    return root + f.spanOut * (eta * s.span) - glm::dvec3(eta * s.span * std::tan(s.sweepLE), 0, 0);
}

// Point on the surface: eta = span fraction, xi = chord fraction from the
// leading edge, yn = offset along the normal as a fraction of the local chord.
inline glm::dvec3 surfacePoint(const SurfaceDef& s, bool left, double eta, double xi, double yn) {
    const SurfaceFrame f = surfaceFrame(s, left, eta);
    const double c = surfaceChord(s, eta);
    return surfaceLE(s, left, eta) - f.chord * (xi * c) + f.normal * (yn * c);
}

inline double surfaceAreaOneSide(const SurfaceDef& s) {
    return s.span * 0.5 * (s.rootChord + s.tipChord);
}

inline double surfaceAspectRatio(const SurfaceDef& s) {
    if (s.aspectRatio > 0.0) return s.aspectRatio;
    const double area = surfaceAreaOneSide(s);
    if (s.mirrored) return 2.0 * s.span * s.span / area;
    // A single fin mounted on a fuselage behaves like a higher aspect ratio surface.
    return 1.6 * s.span * s.span / area;
}

}  // namespace vrc
