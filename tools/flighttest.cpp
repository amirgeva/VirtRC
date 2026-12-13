// Headless flight test for the built-in aircraft. Checks control directions,
// trims each aircraft over its speed range, and runs short simulations
// (stability, roll rate, glide, takeoff, landings). Use it when editing
// aircraft definitions.
#include "sim/Aircraft.h"
#include "sim/AircraftLibrary.h"
#include "sim/Airfield.h"
#include "sim/Atmosphere.h"
#include "sim/MathUtil.h"
#include "sim/Trim.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

using namespace vrc;

namespace {

bool g_verbose = false;  // -v: print time traces

void controlSigns(Aircraft& ac, const Atmosphere& atmo, const Airfield& field) {
    ac.position = glm::dvec3(0.0, 300.0, 0.0);
    ac.orientation = headingPitchRoll(0.0, 0.0, 0.0);
    ac.velocity = glm::dvec3(0.0, 0.0, -15.0);
    ac.omega = glm::dvec3(0.0);
    ac.setPropRPM(0.0);
    auto moment = [&](ServoState s) {
        ac.setServos(s);
        glm::dvec3 f, m;
        ac.evaluateFreeAir(atmo, field, f, m);
        return std::make_pair(f, m);
    };
    auto base = moment(ServoState{});
    ServoState s;
    s.aileron = 1.0;
    auto ail = moment(s);
    s = ServoState{};
    s.elevator = 1.0;
    auto ele = moment(s);
    s = ServoState{};
    s.rudder = 1.0;
    auto rud = moment(s);
    s = ServoState{};
    s.flap = 1.0;
    auto flp = moment(s);
    const double dRoll = ail.second.x - base.second.x;
    const double dPitch = ele.second.z - base.second.z;
    const double dYaw = rud.second.y - base.second.y;
    const double adverse = ail.second.y - base.second.y;
    std::printf("  control check @15 m/s: aileron->roll %+.3f Nm %s | elevator->pitch %+.3f Nm %s | "
                "rudder->yaw %+.3f Nm %s\n",
                dRoll, dRoll > 0 ? "OK" : "WRONG", dPitch, dPitch > 0 ? "OK" : "WRONG", dYaw,
                dYaw < 0 ? "OK" : "WRONG");
    std::printf("  adverse yaw from right aileron: %+.3f Nm (%s) | full flap: lift %+.2f N, drag %+.2f N, pitch %+.3f Nm\n",
                adverse, adverse > 0 ? "yaws left = adverse" : "proverse", flp.first.y - base.first.y,
                -(flp.first.x - base.first.x), flp.second.z - base.second.z);
}

struct SimStats {
    double maxRollRate = 0, finalAlt = 0, finalSpeed = 0, maxBank = 0, minAlt = 1e9, maxAlt = -1e9;
};

SimStats simulate(Aircraft& ac, Atmosphere& atmo, const Airfield& field, double seconds,
                  const ControlInputs& base, double ailPulse = 0.0, double pulseDur = 0.0) {
    SimStats st;
    const double dt = 0.001;
    const int n = static_cast<int>(seconds / dt);
    for (int i = 0; i < n; ++i) {
        ControlInputs in = base;
        if (i * dt < pulseDur) in.aileron = ailPulse;
        atmo.update(dt);
        ac.step(dt, in, atmo, field);
        st.maxRollRate = std::max(st.maxRollRate, std::fabs(ac.omega.x));
        st.maxBank = std::max(st.maxBank, std::fabs(ac.telemetry().roll));
        st.minAlt = std::min(st.minAlt, ac.position.y);
        st.maxAlt = std::max(st.maxAlt, ac.position.y);
        if (ac.crashed()) break;
    }
    st.finalAlt = ac.position.y;
    st.finalSpeed = ac.telemetry().airspeed;
    return st;
}

void takeoffTest(const AircraftDef& def, const Airfield& field) {
    Aircraft ac(def);
    Atmosphere atmo;
    atmo.configure(WindSettings{0.0, 270.0, 0.0, 0.0, false}, &field);
    const double heading = deg2rad(270.0);  // west, along the runway
    ac.resetOnGround(atmo, field, 45.0, 0.0, heading);
    const double z0 = ac.position.z;
    double t = 0.0, liftoffX = 0.0, liftoffT = -1.0, airborne = 0.0, maxDev = 0.0;
    double vMaxGround = 0.0;
    const double dt = 0.001;
    while (t < 25.0) {
        const Telemetry& tm = ac.telemetry();
        ControlInputs in;
        in.throttle = std::min(1.0, t / 1.5);
        // simple pilot: rudder to hold heading, aileron to hold wings level,
        // elevator: tail up for taildraggers, rotate at 1.3 Vs.
        double hdgErr = wrapPi(heading - tm.heading);
        in.rudder = clampv(2.5 * hdgErr + 0.3 * ac.omega.y, -1.0, 1.0);
        in.aileron = clampv(-2.0 * tm.roll - 0.2 * ac.omega.x, -1.0, 1.0);
        const double vs = ac.stallSpeed(atmo.density());
        if (tm.airspeed > 1.25 * vs)
            in.elevator = clampv(0.4 * (deg2rad(10.0) - tm.pitch) / deg2rad(10.0), -1.0, 1.0);
        else
            in.elevator = 0.0;
        atmo.update(dt);
        ac.step(dt, in, atmo, field);
        t += dt;
        if (tm.onGround) vMaxGround = tm.groundSpeed;
        maxDev = std::max(maxDev, std::fabs(ac.position.z - z0));
        if (!tm.onGround && tm.altitudeAGL > 0.05) {
            airborne += dt;
            if (liftoffT < 0 && airborne > 0.3) {
                liftoffT = t - 0.3;
                liftoffX = 45.0 - ac.position.x;
            }
        } else {
            airborne = 0.0;
        }
        if (ac.crashed()) break;
        if (liftoffT > 0 && t > liftoffT + 4.0) break;
    }
    if (ac.crashed())
        std::printf("  takeoff: CRASH (%s) at t=%.1f s\n", ac.crashReason().c_str(), t);
    else if (liftoffT < 0)
        std::printf("  takeoff: no liftoff in 25 s (max ground speed %.1f m/s)\n", vMaxGround);
    else
        std::printf("  takeoff: liftoff after %.1f s, %.0f m roll at %.1f m/s; 4 s later alt %.1f m, "
                    "lateral drift %.1f m\n",
                    liftoffT, liftoffX, vMaxGround, ac.telemetry().altitudeAGL, maxDev);
}

// Pitch moment from opening the throttle from the trim setting to full, at the
// trim angle of attack and speedFactor x trim speed, expressed as the elevator
// that would cancel it. Positive: the model pitches up when power is added.
double powerPitchCoupling(const AircraftDef& def, const Airfield& field, double speedFactor) {
    Atmosphere calm;
    calm.configure(WindSettings{0.0, 270.0, 0.0, 0.0, false}, &field);
    const TrimResult d = defaultTrim(def, field);
    Aircraft ac(def);
    auto pitchMoment = [&](double throttle, double elevator) {
        ac.position = glm::dvec3(0.0, 300.0, 0.0);
        ac.orientation = headingPitchRoll(0.0, d.pitch - d.gamma, 0.0);
        ac.velocity = glm::dvec3(0.0, 0.0, -d.speed * speedFactor);
        ac.omega = glm::dvec3(0.0);
        ServoState s;
        s.elevator = elevator;
        s.throttle = throttle;
        ac.setServos(s);
        ac.setPropRPM(throttle * def.prop.maxRPM);
        glm::dvec3 f, m;
        for (int i = 0; i < 4; ++i) ac.evaluateFreeAir(calm, field, f, m);
        return m.z;
    };
    const double m0 = pitchMoment(d.throttle, d.elevator);
    const double dMde = (pitchMoment(d.throttle, d.elevator + 0.05) - m0) / 0.05;
    return (pitchMoment(1.0, d.elevator) - m0) / dMde;
}

// Which parts make the power->pitch coupling: the change in pitch moment (Nm)
// from trim->full throttle with all parts, and without each lifting surface.
void couplingBreakdown(const AircraftDef& def, const Airfield& field) {
    Atmosphere calm;
    calm.configure(WindSettings{0.0, 270.0, 0.0, 0.0, false}, &field);
    const TrimResult d = defaultTrim(def, field);
    Aircraft ac(def);
    struct Parts {
        double total, thrust;
        std::vector<double> surf;
    };
    auto pm = [&](double thr) {
        ac.position = glm::dvec3(0.0, 300.0, 0.0);
        ac.orientation = headingPitchRoll(0.0, d.pitch - d.gamma, 0.0);
        ac.velocity = glm::dvec3(0.0, 0.0, -d.speed * 0.7);
        ac.omega = glm::dvec3(0.0);
        ServoState s;
        s.elevator = d.elevator;
        s.throttle = thr;
        ac.setServos(s);
        ac.setPropRPM(thr * def.prop.maxRPM);
        glm::dvec3 f, m;
        for (int i = 0; i < 4; ++i) ac.evaluateFreeAir(calm, field, f, m);
        Parts p{m.z, ac.thrustMoment().z, {}};
        for (const auto& sm : ac.surfaceMoments()) p.surf.push_back(sm.z);
        return p;
    };
    const Parts lo = pm(d.throttle), hi = pm(1.0);
    std::printf("    pitch moment at 0.7x trim speed, trim throttle -> full (Nm):\n");
    std::printf("      %-10s %+.3f -> %+.3f\n", "total", lo.total, hi.total);
    std::printf("      %-10s %+.3f -> %+.3f\n", "thrust", lo.thrust, hi.thrust);
    double rest = hi.total - lo.total - (hi.thrust - lo.thrust);
    for (size_t i = 0; i < lo.surf.size(); ++i) {
        std::printf("      %-10s %+.3f -> %+.3f\n", def.surfaces[i].name.c_str(), lo.surf[i], hi.surf[i]);
        rest -= hi.surf[i] - lo.surf[i];
    }
    std::printf("      %-10s change %+.3f\n", "fuselage", rest);
}

// What a new pilot does: default trims, full throttle, hold the runway heading
// with rudder and wings level, but no elevator input at all. A well set up
// model should climb away at a moderate angle, not keep pitching up.
void powerTest(const AircraftDef& def, const Airfield& field, bool verbose) {
    Aircraft ac(def);
    Atmosphere atmo;
    atmo.configure(WindSettings{0.0, 270.0, 0.0, 0.0, false}, &field);
    const TrimResult trim = defaultTrim(def, field);
    const double heading = deg2rad(270.0);
    ac.resetOnGround(atmo, field, 45.0, 0.0, heading);
    double maxPitch = -10.0, minSpeedAir = 1e9, maxAlt = 0.0;
    bool airborne = false, looped = false;
    const double dt = 0.001;
    std::string trace;
    for (double t = 0.0; t < 14.0; t += dt) {
        const Telemetry& tm = ac.telemetry();
        ControlInputs in;
        in.throttle = std::min(1.0, t / 1.0);
        in.elevator = trim.elevator;
        in.aileron = clampv(trim.aileron - 2.0 * tm.roll - 0.2 * ac.omega.x, -1.0, 1.0);
        in.rudder = clampv(trim.rudder + 2.5 * wrapPi(heading - tm.heading) + 0.3 * ac.omega.y, -1.0, 1.0);
        atmo.update(dt);
        ac.step(dt, in, atmo, field);
        if (!tm.onGround && tm.altitudeAGL > 0.3) airborne = true;
        if (airborne) {
            maxPitch = std::max(maxPitch, tm.pitch);
            minSpeedAir = std::min(minSpeedAir, tm.airspeed);
            maxAlt = std::max(maxAlt, tm.altitudeAGL);
            if (std::fabs(tm.roll) > deg2rad(100.0)) looped = true;
        }
        const int ms = static_cast<int>(std::lround(t * 1000.0));
        if (verbose && ms % 500 == 0) {
            char buf[160];
            std::snprintf(buf, sizeof(buf), "    t %4.1f  pitch %+6.1f  speed %5.1f  alt %5.1f  vario %+5.1f%s\n", t,
                          rad2deg(tm.pitch), tm.airspeed, tm.altitudeAGL, tm.verticalSpeed, tm.onGround ? "  ground" : "");
            trace += buf;
        }
        if (ac.crashed()) break;
    }
    std::printf("  full power, elevator left at trim: %s, max pitch %.0f deg, min airspeed %.1f m/s, alt %.0f m%s%s\n",
                airborne ? "airborne" : "never left the ground", rad2deg(maxPitch), minSpeedAir, maxAlt,
                looped ? ", LOOPED/flipped" : "", ac.crashed() ? (" CRASH: " + ac.crashReason()).c_str() : "");
    if (verbose) std::printf("%s", trace.c_str());
}

void landingTest(const AircraftDef& def, const Airfield& field, double sink) {
    Aircraft ac(def);
    Atmosphere atmo;
    atmo.configure(WindSettings{0.0, 270.0, 0.0, 0.0, false}, &field);
    // Find the ground attitude by resetting on the ground first.
    ac.resetOnGround(atmo, field, 0.0, 0.0, deg2rad(270.0));
    const glm::dquat q = ac.orientation;
    const double restY = ac.position.y;
    const double vs = ac.stallSpeed(atmo.density());
    ac.resetInAir(glm::dvec3(30.0, restY + 0.02, 0.0), deg2rad(270.0), 1.15 * vs, 0.0, 0.0);
    ac.orientation = q;
    ac.velocity.y = -sink;
    std::string log;
    double bounceMax = 0.0;
    bool touched = false;
    const double dt = 0.001;
    for (double t = 0.0; t < 6.0; t += dt) {
        ControlInputs in;
        in.elevator = 0.15;
        atmo.update(dt);
        ac.step(dt, in, atmo, field);
        for (auto& e : ac.takeEvents()) {
            if (e.type == AircraftEvent::Type::Touchdown) touched = true;
            log += "[" + e.text + "] ";
        }
        if (touched) bounceMax = std::max(bounceMax, ac.position.y - restY);
        if (ac.crashed()) break;
    }
    std::printf("  landing sink %.1f m/s: max rebound %.3f m  %s%s\n", sink, bounceMax, log.c_str(),
                ac.crashed() ? "" : (ac.telemetry().groundSpeed < 0.5 ? "(stopped)" : ""));
}

void testAircraft(const AircraftEntry& entry) {
    const AircraftDef& def = entry.def;
    Airfield field(FieldKind::Meadow);
    Atmosphere atmo;
    atmo.configure(WindSettings{0.0, 270.0, 0.0, 0.0, false}, &field);
    Aircraft ac(def);
    const double rho = atmo.density();
    const double vs = ac.stallSpeed(rho);
    std::printf("\n=== %s ===\n", def.name.c_str());
    std::printf("  mass %.2f kg, span %.2f m, wing area %.3f m^2, loading %.1f g/dm^2, est. Vs %.1f m/s, T/W %.2f\n",
                def.mass, def.wingSpan(), def.wingArea(), def.mass * 1000.0 / (def.wingArea() * 100.0), vs,
                def.prop.staticThrust / (def.mass * kGravity));
    controlSigns(ac, atmo, field);

    std::printf("  level trim:   V(m/s)  pitch(deg)  elevator  throttle\n");
    TrimResult cruise;
    double cruiseV = 0;
    for (double f : {1.1, 1.25, 1.5, 1.8, 2.2, 2.7, 3.2}) {
        const double V = vs * f;
        TrimResult t = solveTrim(ac, atmo, field, V, 0.0, false, 0.0);
        std::printf("               %6.1f  %9.2f  %8.3f  %8.3f %s\n", V, rad2deg(t.pitch), t.elevator,
                    t.throttle,
                    !t.ok ? "(no solution)"
                          : (t.throttle > 1.0 ? "(beyond max throttle)"
                                              : (std::fabs(t.elevator) > 1.0 ? "(beyond elevator)" : "")));
        if (t.ok) {
            glm::dvec3 f2, m2;
            ac.evaluateFreeAir(atmo, field, f2, m2);
            std::printf("                       untrimmed roll %+.3f Nm, yaw %+.3f Nm\n", m2.x, m2.y);
        }
        if (t.ok && f <= 1.85 && t.throttle <= 1.0) {
            cruise = t;
            cruiseV = V;
        }
    }
    // Glide (power off) at 1.4 Vs
    {
        TrimResult g = solveTrim(ac, atmo, field, vs * 1.4, 0.0, true, 0.0);
        if (g.ok)
            std::printf("  power-off glide @ %.1f m/s: path %.1f deg -> L/D %.1f, sink %.2f m/s, elevator %.3f\n",
                        vs * 1.4, rad2deg(g.gamma), 1.0 / std::tan(-g.gamma), -vs * 1.4 * std::sin(g.gamma),
                        g.elevator);
        TrimResult gf = solveTrim(ac, atmo, field, vs * 1.15, 0.0, true, 0.0, 1.0);
        if (gf.ok)
            std::printf("  full-flap glide @ %.1f m/s: path %.1f deg, sink %.2f m/s, elevator %.3f\n", vs * 1.15,
                        rad2deg(gf.gamma), -vs * 1.15 * std::sin(gf.gamma), gf.elevator);
    }
    if (!cruise.ok) {
        std::printf("  no cruise trim found, skipping dynamic tests\n");
        return;
    }

    // Hands-off stability from trim
    {
        ac.resetInAir(glm::dvec3(0, 300, 0), 0.0, cruiseV, cruise.pitch, cruise.throttle);
        ControlInputs in;
        in.elevator = cruise.elevator;
        in.throttle = cruise.throttle;
        // set servos to trim to avoid a transient
        ServoState s;
        s.elevator = cruise.elevator;
        s.throttle = cruise.throttle;
        ac.setServos(s);
        SimStats st = simulate(ac, atmo, field, 20.0, in);
        std::printf("  hands-off 20 s from %.1f m/s trim: alt %+.1f m (range %.1f..%.1f), speed %.1f m/s, max bank %.1f deg, final bank %+.1f, heading %.0f%s\n",
                    cruiseV, st.finalAlt - 300.0, st.minAlt - 300.0, st.maxAlt - 300.0, st.finalSpeed,
                    rad2deg(st.maxBank), rad2deg(ac.telemetry().roll), rad2deg(ac.telemetry().heading), ac.crashed() ? " CRASH" : "");
    }
    // Default (field) trims, as the simulator sets them, flown hands-off.
    {
        const TrimResult d = defaultTrim(def, field);
        std::printf("  default trims %s: %.1f m/s, throttle %.2f, elevator %+.3f, aileron %+.3f, rudder %+.3f\n",
                    d.ok ? "" : "(not found)", d.speed, d.throttle, d.elevator, d.aileron, d.rudder);
        ac.resetInAir(glm::dvec3(0, 300, 0), 0.0, d.speed, d.pitch - d.gamma, d.throttle);
        ServoState s;
        s.elevator = d.elevator;
        s.aileron = d.aileron;
        s.rudder = d.rudder;
        s.throttle = d.throttle;
        ac.setServos(s);
        ControlInputs in;
        in.elevator = d.elevator;
        in.aileron = d.aileron;
        in.rudder = d.rudder;
        in.throttle = d.throttle;
        SimStats st = simulate(ac, atmo, field, 20.0, in);
        std::printf("  hands-off 20 s on default trims: alt %+.1f m, speed %.1f m/s, max bank %.1f deg, final bank %+.1f, heading %.0f%s\n",
                    st.finalAlt - 300.0, st.finalSpeed, rad2deg(st.maxBank), rad2deg(ac.telemetry().roll),
                    rad2deg(ac.telemetry().heading), ac.crashed() ? " CRASH" : "");
    }
    // Roll rate and spiral stability
    {
        ac.resetInAir(glm::dvec3(0, 300, 0), 0.0, cruiseV, cruise.pitch, cruise.throttle);
        ServoState s;
        s.elevator = cruise.elevator;
        s.throttle = cruise.throttle;
        ac.setServos(s);
        ControlInputs in;
        in.elevator = cruise.elevator;
        in.throttle = cruise.throttle;
        SimStats st = simulate(ac, atmo, field, 1.5, in, 1.0, 1.5);
        std::printf("  full aileron: peak roll rate %.0f deg/s\n", rad2deg(st.maxRollRate));
        ac.resetInAir(glm::dvec3(0, 300, 0), 0.0, cruiseV, cruise.pitch, cruise.throttle);
        ac.setServos(s);
        SimStats sp = simulate(ac, atmo, field, 10.0, in, 0.4, 0.5);
        std::printf("  after a short aileron pulse: bank after 10 s %.1f deg (max %.1f)\n",
                    rad2deg(ac.telemetry().roll), rad2deg(sp.maxBank));
    }
    // Stall behaviour: full up elevator, power off
    {
        ac.resetInAir(glm::dvec3(0, 300, 0), 0.0, cruiseV, cruise.pitch, 0.0);
        ServoState s;
        s.elevator = cruise.elevator;
        ac.setServos(s);
        ControlInputs in;
        in.elevator = 1.0;
        SimStats st = simulate(ac, atmo, field, 8.0, in);
        std::printf("  full-up stall, power off, 8 s: height lost %.1f m, max bank %.0f deg, min speed... final %.1f m/s\n",
                    300.0 - st.minAlt, rad2deg(st.maxBank), st.finalSpeed);
    }
    if (!def.prop.folding) {
        std::printf("  power->pitch: trim->full throttle needs elevator %+.3f at trim speed, %+.3f at 0.7x "
                    "(down thrust %.1f deg)\n",
                    -powerPitchCoupling(def, field, 1.0), -powerPitchCoupling(def, field, 0.7),
                    rad2deg(def.prop.downThrust));
        if (g_verbose) {
            couplingBreakdown(def, field);
            for (double dt = 0.0; dt <= 8.01; dt += 1.0) {
                AircraftDef d2 = def;
                d2.prop.downThrust = deg2rad(dt);
                std::printf("    down thrust %.0f deg: %+.3f at trim speed, %+.3f at 0.7x\n", dt,
                            -powerPitchCoupling(d2, field, 1.0), -powerPitchCoupling(d2, field, 0.7));
            }
        }
    }
    if (entry.preferredStart == StartMode::Runway) {
        takeoffTest(def, field);
        powerTest(def, field, g_verbose);
    }
    for (double sink : {0.4, 1.2, 2.5, 4.0}) landingTest(def, field, sink);
}

}  // namespace

int main(int argc, char** argv) {
    const auto& lib = aircraftLibrary();
    const char* filter = nullptr;
    for (int a = 1; a < argc; ++a) {
        if (std::strcmp(argv[a], "-v") == 0)
            g_verbose = true;
        else
            filter = argv[a];
    }
    for (size_t i = 0; i < lib.size(); ++i) {
        if (filter && std::strstr(lib[i].def.name.c_str(), filter) == nullptr) continue;
        testAircraft(lib[i]);
    }
    return 0;
}
