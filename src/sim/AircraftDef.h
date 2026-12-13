// Data describing an aircraft: geometry, mass properties, aerodynamics,
// propulsion and landing gear. The same data drives both the flight model and
// the procedurally generated 3D model, so what you see is what is simulated.
//
// Body frame: origin at the centre of gravity, +X forward, +Y up, +Z right.
#pragma once

#include <glm/glm.hpp>
#include <string>
#include <vector>

namespace vrc {

struct AirfoilParams {
    double cl0 = 0.0;          // lift coefficient at zero angle of attack (camber)
    double liftSlope = 6.0;    // 2D lift curve slope, per radian
    double stallPos = 0.24;    // 2D positive stall angle (rad)
    double stallNeg = -0.24;   // 2D negative stall angle (rad)
    double cd0 = 0.012;        // minimum profile drag
    double kProfile = 0.008;   // profile drag growth with CL^2
    double cm0 = 0.0;          // pitching moment about the quarter chord
    double thickness = 0.12;   // thickness / chord (visual only)
};

struct ControlMix {
    // Deflection (rad) = maxDeflection * (aileron*ail + elevator*elev + rudder*rud)
    //                  + flapDeflection * flap * flap_input
    // Positive deflection moves the trailing edge towards -normal, i.e. it
    // increases lift along the surface normal.
    double aileron = 0.0;
    double elevator = 0.0;
    double rudder = 0.0;
    double flap = 0.0;
};

struct SurfaceDef {
    std::string name;
    glm::dvec3 rootLE{0.0};    // root leading edge point (body frame)
    double span = 1.0;         // length along the span direction (one side if mirrored)
    double rootChord = 0.25;
    double tipChord = 0.25;
    double sweepLE = 0.0;      // leading-edge sweep (rad), positive = tip further aft
    double dihedral = 0.0;     // rad; pi/2 makes a vertical fin pointing up
    double incidence = 0.0;    // rad, leading edge up (at the root)
    double twist = 0.0;        // rad, tip incidence relative to root (negative = washout)
    bool mirrored = true;      // also create the left-hand (−Z) copy
    int strips = 6;            // spanwise aerodynamic strips per side
    AirfoilParams airfoil;
    double oswald = 0.85;      // span efficiency
    double aspectRatio = 0.0;  // used for 3D corrections; 0 = compute from geometry

    // Control surface (hinged trailing-edge portion)
    double ctrlChordFrac = 0.0;   // 0 = no control surface
    double ctrlSpanStart = 0.0;   // fraction of span
    double ctrlSpanEnd = 1.0;
    double maxDeflection = 0.0;   // rad, at full stick
    double differential = 0.0;    // 0..1: reduces downward travel (aileron differential)
    ControlMix mix;               // for the right-hand / unmirrored side; left negates aileron

    bool isMainWing = false;      // sheds downwash onto the tail and sets ground effect span
    bool inDownwash = false;      // horizontal tail
};

struct GearDef {
    std::string name;
    glm::dvec3 contact{0.0};   // tyre bottom with the leg uncompressed (body frame)
    double wheelRadius = 0.035;
    double wheelWidth = 0.02;
    double stiffness = 600.0;  // N/m along the ground normal
    double damping = 10.0;     // N s/m
    double maxTravel = 0.035;  // m of compression before the leg bottoms out
    double breakSpeed = 3.2;   // vertical impact speed (m/s) that collapses the leg
    bool steerable = false;    // linked to the rudder
    double steerMax = 0.0;     // rad
    glm::dvec3 strutTop{0.0};  // where the leg attaches to the airframe (visual)
    bool isSkid = false;       // skid instead of wheel (higher friction, no rolling)
};

struct ContactPointDef {
    std::string name;
    glm::dvec3 pos{0.0};
    double friction = 0.45;
    double crashSpeed = 2.5;   // normal impact speed that counts as a crash
};

struct PropDef {
    glm::dvec3 pos{0.3, 0.0, 0.0};  // hub position
    double diameter = 0.28;         // m
    double pitch = 0.15;            // m (geometric pitch)
    double maxRPM = 9000.0;
    double staticThrust = 15.0;     // N at full throttle, standing still, sea level
    double spoolTime = 0.15;        // motor/prop time constant (s)
    double inertia = 3e-4;          // rotating inertia (kg m^2) for gyroscopic effects
    int blades = 2;
    double swirl = 0.18;            // tangential slipstream velocity / axial wash
    double torqueFactor = 0.07;     // reaction torque = factor * diameter * thrust
    bool folding = false;           // folding prop: blades fold back when the motor stops
    double rightThrust = 0.0;       // rad, thrust line angled to the right (counters swirl/P-factor)
    double downThrust = 0.0;        // rad, thrust line angled down
};

struct FuselageSection {
    double x;          // station along body X
    double yCenter;    // centre height
    double halfWidth;
    double halfHeight;
    double exponent;   // superellipse exponent (2 = ellipse, larger = boxier)
};

struct PaintScheme {
    glm::vec3 primary{0.9f, 0.9f, 0.9f};
    glm::vec3 secondary{0.8f, 0.1f, 0.1f};
    glm::vec3 trim{0.1f, 0.1f, 0.6f};
    glm::vec3 canopy{0.08f, 0.1f, 0.14f};
    glm::vec3 prop{0.1f, 0.1f, 0.1f};
};

struct AircraftDef {
    std::string name;
    std::string description;
    double mass = 2.0;                   // kg, all-up
    glm::dvec3 inertia{0.1, 0.2, 0.1};   // principal moments about body X (roll), Y (yaw), Z (pitch)
    std::vector<SurfaceDef> surfaces;
    std::vector<GearDef> gear;
    std::vector<ContactPointDef> contacts;
    PropDef prop;

    // Fuselage aerodynamics: drag areas (Cd * A, m^2) for flow along each body axis.
    glm::dvec3 fuselageCdA{0.006, 0.05, 0.04};
    double fuselageCpX = 0.05;           // cross-flow centre of pressure (body X)

    // Fuselage shape (visual + contact points)
    std::vector<FuselageSection> fuselage;
    glm::dvec3 canopyCenter{0.1, 0.08, 0.0};
    glm::dvec3 canopyRadii{0.12, 0.05, 0.045};
    glm::dvec3 fpvCamera{0.15, 0.1, 0.0};  // cockpit camera position

    double flapDeflection = 0.26;        // flaperon droop at full flap (rad)
    double flapElevatorMix = 0.0;        // elevator command added at full flap

    // Servo speeds: full travel (-1..1) in this many seconds
    double servoTime = 0.18;
    double flapServoTime = 1.2;

    PaintScheme paint;
    bool profileFuselage = false;        // flat "profile" style airframe (visual)

    // Derived / informational
    double wingSpan() const;
    double wingArea() const;
};

}  // namespace vrc
