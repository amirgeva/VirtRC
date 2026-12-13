// Full-range (360 degree) aerodynamic coefficient model for a lifting strip.
//
// Attached flow uses finite-wing lift slope (Helmbold/Prandtl correction),
// plain trailing-edge flap theory for control surfaces (thin-airfoil flap
// effectiveness, flap pitching moment, flap drag), parabolic profile drag and
// induced drag. Beyond the stall the coefficients blend into a flat-plate
// model (normal-force formulation), which also covers flight backwards. The
// approach follows the structure of published real-time models for agile
// fixed-wing aircraft (e.g. Khan & Nahon, 2015).
#pragma once

#include "sim/AircraftDef.h"

namespace vrc {

struct AeroCoeffs {
    double cl = 0.0;
    double cd = 0.0;
    double cm = 0.0;     // about the quarter chord
    double stall = 0.0;  // 0 = attached, 1 = fully separated
};

struct AirfoilInput {
    double alpha = 0.0;        // angle of attack (rad), any value in (-pi, pi]
    double flapChord = 0.0;    // control surface chord fraction (0 = none)
    double deflection = 0.0;   // control surface deflection (rad), +ve = trailing edge down
    double aspectRatio = 6.0;
    double oswald = 0.85;
    double groundEffect = 1.0; // induced-drag factor (1 = free air, -> 0 near the ground)
    double slopeScale = 1.0;   // local lift slope factor (spanwise load distribution)
};

AeroCoeffs evaluateAirfoil(const AirfoilParams& af, const AirfoilInput& in);

// Ground-effect induced drag factor (McCormick): phi = (16h/b)^2 / (1 + (16h/b)^2)
double groundEffectFactor(double heightAboveGround, double span);

}  // namespace vrc
