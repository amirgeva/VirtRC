// Steady-flight trim solver. Used by the flight test tool and to give each
// model the trims a modeller would set on the field (hands-off level cruise,
// torque and slipstream cancelled).
#pragma once

#include "sim/Aircraft.h"
#include "sim/Airfield.h"
#include "sim/Atmosphere.h"

namespace vrc {

struct TrimResult {
    bool ok = false;
    double speed = 0.0;     // m/s true airspeed
    double pitch = 0.0;     // rad, body attitude (wings level)
    double gamma = 0.0;     // rad, flight path angle
    double elevator = 0.0;  // servo command, -1..1
    double throttle = 0.0;
    double flap = 0.0;
    double aileron = 0.0;   // lateral trims (only from defaultTrim)
    double rudder = 0.0;
};

// Straight, wings-level, steady flight heading north at airspeed V. Solves for
// (pitch, elevator, throttle) at fixed gamma, or for (pitch, elevator, gamma)
// at a fixed throttle when fixThrottle is set. Changes the aircraft's state.
TrimResult solveTrim(Aircraft& ac, const Atmosphere& atmo, const Airfield& field, double V, double gamma,
                     bool fixThrottle, double throttle, double flap = 0.0);

// The trims for hands-off flight: level cruise at about 1.6 Vs for powered
// models, a 1.4 Vs glide for gliders. Includes aileron and rudder trims that
// cancel the roll and yaw from prop torque and slipstream at that point.
// Uses calm air at the airfield's density.
TrimResult defaultTrim(const AircraftDef& def, const Airfield& field);

}  // namespace vrc
