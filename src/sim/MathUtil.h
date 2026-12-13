// Small math helpers shared by the simulation and the renderer.
#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <cmath>

namespace vrc {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kGravity = 9.80665;

inline constexpr double deg2rad(double d) { return d * kPi / 180.0; }
inline constexpr double rad2deg(double r) { return r * 180.0 / kPi; }

template <typename T>
inline T clampv(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }

inline double saturate(double v) { return clampv(v, 0.0, 1.0); }

inline double smoothstep01(double t) {
    t = saturate(t);
    return t * t * (3.0 - 2.0 * t);
}

inline double smoothstep(double e0, double e1, double x) {
    return smoothstep01((x - e0) / (e1 - e0));
}

inline double lerp(double a, double b, double t) { return a + (b - a) * t; }

// Wrap an angle to (-pi, pi].
inline double wrapPi(double a) {
    a = std::fmod(a + kPi, kTwoPi);
    if (a < 0) a += kTwoPi;
    return a - kPi;
}

// Move 'cur' towards 'target' by at most 'maxStep'.
inline double approach(double cur, double target, double maxStep) {
    if (cur < target) return std::min(cur + maxStep, target);
    return std::max(cur - maxStep, target);
}

// Body frame convention used throughout the simulator:
//   +X forward (nose), +Y up, +Z right wing.
// World frame (same as OpenGL): +X east, +Y up, +Z south (so -Z is north).
// Compass heading psi (0 = north, 90 = east) maps to a rotation about world Y
// of (90deg - psi).
inline glm::dquat headingPitchRoll(double headingRad, double pitchRad, double rollRad) {
    glm::dquat qh = glm::angleAxis(kPi * 0.5 - headingRad, glm::dvec3(0, 1, 0));
    glm::dquat qp = glm::angleAxis(pitchRad, glm::dvec3(0, 0, 1));
    glm::dquat qr = glm::angleAxis(rollRad, glm::dvec3(1, 0, 0));
    return qh * qp * qr;
}

// Direction a compass bearing points to, in the world frame (horizontal).
inline glm::dvec3 bearingVector(double bearingRad) {
    return glm::dvec3(std::sin(bearingRad), 0.0, -std::cos(bearingRad));
}

// Compass bearing (rad, 0..2pi) of a horizontal world vector.
inline double vectorBearing(const glm::dvec3& v) {
    double b = std::atan2(v.x, -v.z);
    if (b < 0) b += kTwoPi;
    return b;
}

}  // namespace vrc
