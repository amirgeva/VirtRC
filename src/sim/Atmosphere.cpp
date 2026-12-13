#include "sim/Atmosphere.h"

#include "sim/MathUtil.h"

#include <cmath>

namespace vrc {

Atmosphere::Atmosphere() : noise_(4242), rng_(20240611) {}

void Atmosphere::configure(const WindSettings& w, const Airfield* field) {
    settings_ = w;
    field_ = field;
    const double elev = field ? field->elevation() : 0.0;
    density_ = 1.225 * std::exp(-elev / 8500.0);
    dir_ = bearingVector(deg2rad(w.fromDeg + 180.0));
    gusts_.clear();
    nextGustTime_ = time_ + rng_.uniform(1.0, 4.0);
    thermals_.clear();
    if (w.thermals)
        for (int i = 0; i < 4; ++i) spawnThermal(true);
}

void Atmosphere::spawnThermal(bool initial) {
    Thermal t;
    // Thermals drift downwind, so spawn them mostly upwind of the field.
    const double a = rng_.uniform(0.0, kTwoPi);
    const double r = rng_.uniform(60.0, 380.0);
    glm::dvec3 c(std::cos(a) * r, 0.0, std::sin(a) * r);
    c -= dir_ * rng_.uniform(0.0, 150.0) * std::min(settings_.speed / 4.0, 1.5);
    t.center = c;
    t.radius = rng_.uniform(22.0, 45.0);
    t.strength = rng_.uniform(1.0, 2.6);
    t.life = rng_.uniform(120.0, 260.0);
    t.age = initial ? rng_.uniform(0.0, t.life * 0.7) : 0.0;
    thermals_.push_back(t);
}

void Atmosphere::update(double dt) {
    time_ += dt;
    // Discrete gusts: events in a window around now (gusts are advected, so
    // points upwind see them earlier).
    const double gustRate = settings_.gusts;
    if (gustRate > 0.01 && settings_.speed > 0.1) {
        while (nextGustTime_ < time_ + 90.0) {
            Gust g;
            g.start = nextGustTime_;
            g.duration = rng_.uniform(1.5, 5.0);
            g.amplitude = gustRate * rng_.uniform(0.25, 0.75);
            if (rng_.uniform() < 0.25) g.amplitude = -g.amplitude * 0.6;  // lulls
            g.angle = deg2rad(rng_.uniform(-25.0, 25.0)) * gustRate;
            gusts_.push_back(g);
            nextGustTime_ += rng_.uniform(2.0, 12.0) / (0.3 + gustRate);
        }
    }
    while (!gusts_.empty() && gusts_.front().start + gusts_.front().duration < time_ - 90.0)
        gusts_.pop_front();

    if (settings_.thermals) {
        const glm::dvec3 drift = dir_ * settings_.speed * 1.2;
        for (auto& t : thermals_) {
            t.age += dt;
            t.center += drift * dt;
        }
        for (size_t i = 0; i < thermals_.size();) {
            if (thermals_[i].age > thermals_[i].life) {
                thermals_.erase(thermals_.begin() + static_cast<long>(i));
                spawnThermal(false);
            } else {
                ++i;
            }
        }
    }
}

double Atmosphere::gustFactor(double tau, double* angle) const {
    double f = 0.0, a = 0.0;
    for (const auto& g : gusts_) {
        const double u = (tau - g.start) / g.duration;
        if (u <= 0.0 || u >= 1.0) continue;
        const double shape = 0.5 * (1.0 - std::cos(kTwoPi * u));
        f += g.amplitude * shape;
        a += g.angle * shape;
    }
    if (angle) *angle = a;
    return f;
}

glm::dvec3 Atmosphere::wind(const glm::dvec3& p, double agl) const {
    const double U = settings_.speed;
    const double h = std::max(agl, 0.15);
    // Power-law boundary layer profile: slower near the ground (wind gradient).
    const double profile = std::min(std::pow(h / 10.0, 0.14), 1.4);

    // Gusts travel with the mean wind.
    const double along = glm::dot(glm::dvec3(p.x, 0.0, p.z), dir_);
    const double tau = time_ - clampv(along / std::max(U, 2.0), -60.0, 60.0);
    double gustAngle = 0.0;
    const double gust = gustFactor(tau, &gustAngle);

    const double ca = std::cos(gustAngle), sa = std::sin(gustAngle);
    const glm::dvec3 d(dir_.x * ca - dir_.z * sa, 0.0, dir_.x * sa + dir_.z * ca);
    glm::dvec3 w = d * (U * profile * (1.0 + gust));

    // Frozen turbulence advected with the mean flow (Taylor's hypothesis),
    // with slow evolution so it never becomes static.
    const double turb = settings_.turbulence;
    if (turb > 0.001) {
        const glm::dvec3 adv = dir_ * (U * profile * time_);
        const glm::dvec3 q = p - adv;
        const double sigma = turb * (0.22 * U + 0.35);
        const double scales[3] = {38.0, 14.0, 5.5};
        const double amps[3] = {1.0, 0.55, 0.3};
        glm::dvec3 t(0.0);
        for (int i = 0; i < 3; ++i) {
            const double L = scales[i];
            const double ev = time_ * 0.25 / L;
            const double x = q.x / L, y = q.y / L, z = q.z / L;
            t.x += amps[i] * noise_.perlin(x, y + 11.3, z + ev);
            t.y += amps[i] * noise_.perlin(x + 31.7, y, z - ev);
            t.z += amps[i] * noise_.perlin(x - 17.1, y + 5.9, z + 2.0 * ev);
        }
        const double norm = 2.6 / std::sqrt(1.0 + 0.55 * 0.55 + 0.3 * 0.3);
        // Vertical gusts are damped close to the ground.
        const double vert = 0.7 * h / (h + 4.0);
        w += glm::dvec3(t.x * sigma * norm, t.y * sigma * norm * vert, t.z * sigma * norm);
    }
    return w;
}

double Atmosphere::verticalAir(const glm::dvec3& p, double agl) const {
    double w = 0.0;
    if (field_ && settings_.speed > 0.1) {
        // Ridge lift: the wind follows the terrain slope, fading with height.
        const double e = 8.0;
        const double hx = (field_->terrainHeight(p.x + e, p.z) - field_->terrainHeight(p.x - e, p.z)) / (2 * e);
        const double hz = (field_->terrainHeight(p.x, p.z + e) - field_->terrainHeight(p.x, p.z - e)) / (2 * e);
        const double U = settings_.speed * std::min(std::pow(std::max(agl, 0.5) / 10.0, 0.14), 1.4);
        // Upwind slope gradient seen from slightly upwind gives a more realistic lift band.
        w += U * (dir_.x * hx + dir_.z * hz) * std::exp(-std::max(agl, 0.0) / 55.0);
    }
    for (const auto& t : thermals_) {
        const double dx = p.x - t.center.x, dz = p.z - t.center.z;
        const double r = std::sqrt(dx * dx + dz * dz);
        if (r > t.radius * 3.5) continue;
        const double env = std::sin(kPi * clampv(t.age / t.life, 0.0, 1.0));
        const double core = std::exp(-(r * r) / (t.radius * t.radius));
        const double ring = std::exp(-std::pow((r - 1.8 * t.radius) / (0.6 * t.radius), 2.0));
        const double heightFactor = std::min(1.0, (agl + 8.0) / 45.0);
        w += t.strength * env * heightFactor * (core - 0.3 * ring);
    }
    return w;
}

}  // namespace vrc
