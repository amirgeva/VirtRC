// Six-degree-of-freedom aircraft simulation.
//
// Aerodynamics use strip theory: every lifting surface is cut into spanwise
// strips, and each strip sees its own local airflow (aircraft velocity, body
// rotation, local wind/turbulence, propeller slipstream with swirl, wing
// downwash on the tail) and its own height above ground for ground effect.
// Roll/pitch/yaw damping, dihedral effect, adverse yaw, asymmetric (tip/root)
// stall, spins and slipstream effects all emerge from that.
//
// The landing gear is a set of spring/damper legs with tyre friction (rolling
// resistance and saturating side force depending on the surface), and the
// airframe has stiff contact points for wing tips, nose, tail, etc.
#pragma once

#include "sim/AircraftDef.h"
#include "sim/Airfield.h"
#include "sim/Atmosphere.h"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <string>
#include <vector>

namespace vrc {

struct ControlInputs {
    double aileron = 0.0;   // -1..1, +1 rolls right
    double elevator = 0.0;  // -1..1, +1 = up elevator (pull, nose up)
    double rudder = 0.0;    // -1..1, +1 yaws right
    double throttle = 0.0;  // 0..1
    double flap = 0.0;      // 0..1 (flaperon droop)
};

struct ServoState {
    double aileron = 0.0, elevator = 0.0, rudder = 0.0, throttle = 0.0, flap = 0.0;
};

struct WheelRuntime {
    double compression = 0.0;  // m
    double angle = 0.0;        // rolling angle (rad)
    double spin = 0.0;         // rad/s
    double steer = 0.0;        // rad
    bool contact = false;
};

struct Telemetry {
    double airspeed = 0.0;      // m/s, true airspeed
    double groundSpeed = 0.0;   // m/s horizontal
    double aoa = 0.0;           // rad
    double sideslip = 0.0;      // rad
    double altitudeAGL = 0.0;   // m, CG height above the surface
    double verticalSpeed = 0.0; // m/s
    double gLoad = 1.0;         // load factor along body up axis
    double heading = 0.0, pitch = 0.0, roll = 0.0;  // rad
    double thrust = 0.0;        // N
    double wingStall = 0.0;     // 0..1, worst main wing strip
    bool onGround = false;
    glm::dvec3 localWind{0.0};  // wind at the aircraft (world)
};

struct AircraftEvent {
    enum class Type { Touchdown, Bounce, Liftoff, Crash };
    Type type;
    double value = 0.0;  // sink rate for touchdowns
    std::string text;
};

class Aircraft {
public:
    explicit Aircraft(const AircraftDef& def);

    const AircraftDef& def() const { return def_; }

    // Place the aircraft at rest on the ground, wheels down, and let it settle.
    void resetOnGround(const Atmosphere& atmo, const Airfield& field, double x, double z,
                       double headingRad);
    // Place the aircraft in flight with the given velocity along its heading.
    void resetInAir(const glm::dvec3& pos, double headingRad, double speed, double pitchRad,
                    double throttle);

    void step(double dt, const ControlInputs& in, const Atmosphere& atmo, const Airfield& field);

    // Body-frame aerodynamic + propulsive force and moment at the current state
    // (no ground forces, no gravity, no state change). Used by trim tools.
    void evaluateFreeAir(const Atmosphere& atmo, const Airfield& field, glm::dvec3& forceBody,
                         glm::dvec3& momentBody);
    void setServos(const ServoState& s) { servo_ = s; }
    // Diagnostics from the last force evaluation (body frame, about the CG):
    // moment of each lifting surface, and of the propeller thrust.
    const std::vector<glm::dvec3>& surfaceMoments() const { return surfaceMoments_; }
    glm::dvec3 thrustMoment() const { return thrustMoment_; }
    void setPropRPM(double rpm) { propRPM_ = rpm; }

    // Current control surface deflection (rad) of surface i (left/right side).
    double surfaceDeflection(int surfaceIndex, bool left) const;

    // Estimated 1g stall speed (clean), m/s at the given air density.
    double stallSpeed(double rho) const;

    // --- state ---
    glm::dvec3 position{0.0};       // CG, world
    glm::dquat orientation{1, 0, 0, 0};  // body -> world
    glm::dvec3 velocity{0.0};       // world
    glm::dvec3 omega{0.0};          // body rates (rad/s)

    double propRPM() const { return propRPM_; }
    double propAngle() const { return propAngle_; }
    bool propFolded() const { return def_.prop.folding && propRPM_ < 1500.0; }
    const ServoState& servos() const { return servo_; }
    const std::vector<WheelRuntime>& wheels() const { return wheels_; }
    const Telemetry& telemetry() const { return tel_; }

    bool crashed() const { return crashed_; }
    const std::string& crashReason() const { return crashReason_; }

    std::vector<AircraftEvent> takeEvents();

private:
    struct Strip {
        int surface = 0;
        bool left = false;
        glm::dvec3 pos{0.0};      // quarter chord (body)
        glm::dvec3 chord{1, 0, 0}, normal{0, 1, 0}, span{0, 0, 1};
        double chordLen = 0.2, width = 0.1, area = 0.05;
        double ctrlCoverage = 0.0;  // fraction of strip span with a control surface
        double slopeScale = 1.0;    // spanwise lift distribution (tip loss)
        double aspect = 6.0;
        double geSpan = 1.0;
        // runtime
        double alpha = 0.0, cl = 0.0, stall = 0.0;
    };

    struct ForceAccum {
        glm::dvec3 forceBody{0.0};
        glm::dvec3 momentBody{0.0};
    };

    void buildStrips();
    void updateServos(double dt, const ControlInputs& in);
    void updateProp(double dt, double axialAirspeed);
    void computeThrust(double axialAirspeed, double rho);
    void resetCommon();
    void aeroForces(const Atmosphere& atmo, const Airfield& field, double dt, bool commit,
                    ForceAccum& acc);
    void groundForces(const Airfield& field, double dt, ForceAccum& acc);
    void checkObstacles(const Airfield& field);
    void crash(const std::string& reason);
    void updateTelemetry(const Atmosphere& atmo, const Airfield& field, const glm::dvec3& specificForceBody);
    double slipstreamCoverage(const Strip& s, double radius) const;
    double fuselageHalfWidthAt(double x) const;

    AircraftDef def_;
    std::vector<Strip> strips_;
    std::vector<glm::dvec3> surfaceMoments_;
    glm::dvec3 thrustMoment_{0.0};
    std::vector<WheelRuntime> wheels_;
    std::vector<bool> contactTouching_;
    std::vector<int> obstacleProbes_;
    glm::dvec3 inertiaInv_{1.0};
    double restHeight_ = 0.2;
    double wingSpan_ = 1.0, wingAR_ = 6.0, tailArm_ = 0.8, wingHeight_ = 0.0;

    ServoState servo_;
    double propRPM_ = 0.0, propAngle_ = 0.0;
    double thrust_ = 0.0, propTorque_ = 0.0, washDisk_ = 0.0, washAxial_ = 0.0;
    double downwash_ = 0.0;

    // ground contact bookkeeping
    double airborneTime_ = 10.0, groundTime_ = 0.0, sinceTouchdown_ = 100.0;
    bool bounceArmed_ = false, settling_ = false;

    bool crashed_ = false, stuck_ = false;
    std::string crashReason_;
    std::vector<AircraftEvent> events_;
    Telemetry tel_;
};

}  // namespace vrc
