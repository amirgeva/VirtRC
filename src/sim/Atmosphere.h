// Atmosphere: air density, mean wind with a boundary-layer profile, frozen
// spatial turbulence advected by the wind (so the two wing tips feel different
// air), discrete gusts that travel downwind, thermals and ridge lift.
#pragma once

#include "sim/Airfield.h"
#include "sim/Noise.h"

#include <glm/glm.hpp>
#include <deque>
#include <vector>

namespace vrc {

struct Thermal {
    glm::dvec3 center;   // ground position (drifts downwind)
    double radius = 30.0;
    double strength = 1.5;  // core climb rate, m/s
    double age = 0.0;
    double life = 180.0;
};

class Atmosphere {
public:
    Atmosphere();

    void configure(const WindSettings& w, const Airfield* field);
    const WindSettings& settings() const { return settings_; }

    void update(double dt);
    double time() const { return time_; }

    double density() const { return density_; }

    // Air velocity (world frame, m/s) at a point, excluding terrain-induced flow.
    glm::dvec3 wind(const glm::dvec3& p, double heightAboveGround) const;

    // Vertical air motion caused by terrain (ridge lift) and thermals. Smooth
    // in space, so it is evaluated once per step near the aircraft.
    double verticalAir(const glm::dvec3& p, double heightAboveGround) const;

    // Direction the mean wind blows towards (unit, horizontal) and its speed at 10 m.
    glm::dvec3 meanDirection() const { return dir_; }
    double meanSpeed() const { return settings_.speed; }

    const std::vector<Thermal>& thermals() const { return thermals_; }

private:
    struct Gust {
        double start, duration, amplitude, angle;
    };
    double gustFactor(double tau, double* angle) const;
    void spawnThermal(bool initial);

    WindSettings settings_;
    const Airfield* field_ = nullptr;
    Noise noise_;
    Rng rng_;
    double time_ = 0.0;
    double density_ = 1.225;
    glm::dvec3 dir_{1, 0, 0};
    std::deque<Gust> gusts_;
    double nextGustTime_ = 0.0;
    std::vector<Thermal> thermals_;
};

}  // namespace vrc
