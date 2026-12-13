#include "sim/Aircraft.h"

#include "sim/Airfoil.h"
#include "sim/MathUtil.h"
#include "sim/SurfaceGeom.h"

#include <cmath>
#include <cstdio>

namespace vrc {

namespace {
const glm::dvec3 kX(1.0, 0.0, 0.0);
constexpr double kRho0 = 1.225;

std::string contactDescription(const std::string& name) {
    if (name.find("wing") != std::string::npos) return "Wing tip hit the ground";
    if (name.find("stab") != std::string::npos) return "Tailplane hit the ground";
    if (name.find("fin") != std::string::npos || name.find("ventral") != std::string::npos)
        return "Fin hit the ground";
    if (name == "nose") return "Nosed in";
    if (name == "top" || name == "canopy") return "Crashed inverted";
    if (name == "tail") return "Tail struck the ground";
    return "Belly impact";
}
}  // namespace

Aircraft::Aircraft(const AircraftDef& def) : def_(def) {
    inertiaInv_ = glm::dvec3(1.0) / def_.inertia;
    wheels_.resize(def_.gear.size());
    contactTouching_.assign(def_.contacts.size(), false);
    for (size_t i = 0; i < def_.contacts.size(); ++i) {
        const std::string& n = def_.contacts[i].name;
        if (n.find("tipLE") != std::string::npos || n == "nose" || n == "tail" || n == "canopy")
            obstacleProbes_.push_back(static_cast<int>(i));
    }
    for (const auto& s : def_.surfaces) {
        if (s.isMainWing) {
            wingSpan_ = def_.wingSpan();
            wingAR_ = surfaceAspectRatio(s);
            wingHeight_ = s.rootLE.y;
        }
    }
    double wingX = 0.0, stabX = -0.8;
    for (const auto& s : def_.surfaces) {
        if (s.isMainWing) wingX = s.rootLE.x - 0.25 * s.rootChord;
        if (s.inDownwash) stabX = s.rootLE.x - 0.25 * s.rootChord;
    }
    tailArm_ = std::max(0.2, wingX - stabX);
    double lowest = 0.0;
    for (const auto& g : def_.gear) lowest = std::min(lowest, g.contact.y);
    restHeight_ = -lowest;
    buildStrips();
}

void Aircraft::buildStrips() {
    strips_.clear();
    for (size_t si = 0; si < def_.surfaces.size(); ++si) {
        const SurfaceDef& s = def_.surfaces[si];
        const double ar = surfaceAspectRatio(s);
        const int sides = s.mirrored ? 2 : 1;
        for (int side = 0; side < sides; ++side) {
            const bool left = side == 1;
            for (int i = 0; i < s.strips; ++i) {
                const double e0 = static_cast<double>(i) / s.strips;
                const double e1 = static_cast<double>(i + 1) / s.strips;
                const double em = 0.5 * (e0 + e1);
                const SurfaceFrame f = surfaceFrame(s, left, em);
                Strip st;
                st.surface = static_cast<int>(si);
                st.left = left;
                st.chordLen = surfaceChord(s, em);
                st.width = s.span * (e1 - e0);
                st.area = st.chordLen * st.width;
                st.pos = surfaceLE(s, left, em) - f.chord * (0.25 * st.chordLen);
                st.chord = f.chord;
                st.normal = f.normal;
                st.span = glm::normalize(glm::cross(f.chord, f.normal));
                if (s.ctrlChordFrac > 0.0) {
                    const double ov = std::min(e1, s.ctrlSpanEnd) - std::max(e0, s.ctrlSpanStart);
                    st.ctrlCoverage = std::max(0.0, ov) / (e1 - e0);
                }
                // Partly elliptical spanwise loading: tips carry less lift.
                st.slopeScale = s.mirrored ? 0.5 + 0.5 * (4.0 / kPi) * std::sqrt(std::max(0.0, 1.0 - em * em)) : 1.0;
                st.aspect = ar;
                st.geSpan = s.isMainWing ? wingSpan_ : (s.mirrored ? 2.0 * s.span : 0.0);
                strips_.push_back(st);
            }
        }
    }
}

double Aircraft::surfaceDeflection(int surfaceIndex, bool left) const {
    const SurfaceDef& s = def_.surfaces[static_cast<size_t>(surfaceIndex)];
    double ail = s.mix.aileron * (left ? -1.0 : 1.0) * servo_.aileron;
    if (ail > 0.0) ail *= (1.0 - s.differential);
    return s.maxDeflection * (ail + s.mix.elevator * servo_.elevator + s.mix.rudder * servo_.rudder) +
           def_.flapDeflection * s.mix.flap * servo_.flap;
}

double Aircraft::stallSpeed(double rho) const {
    double clmax = 1.1;
    for (const auto& s : def_.surfaces)
        if (s.isMainWing) clmax = 0.85 * (s.airfoil.liftSlope * s.airfoil.stallPos + s.airfoil.cl0);
    return std::sqrt(2.0 * def_.mass * kGravity / (rho * def_.wingArea() * clmax));
}

std::vector<AircraftEvent> Aircraft::takeEvents() {
    std::vector<AircraftEvent> e;
    e.swap(events_);
    return e;
}

void Aircraft::crash(const std::string& reason) {
    if (crashed_ || settling_) return;
    crashed_ = true;
    crashReason_ = reason;
    events_.push_back({AircraftEvent::Type::Crash, 0.0, reason});
}

void Aircraft::updateServos(double dt, const ControlInputs& in) {
    const double rate = 2.0 * dt / std::max(def_.servoTime, 0.01);
    servo_.aileron = approach(servo_.aileron, clampv(in.aileron, -1.0, 1.0), rate);
    const double elev = clampv(in.elevator + in.flap * def_.flapElevatorMix, -1.0, 1.0);
    servo_.elevator = approach(servo_.elevator, elev, rate);
    servo_.rudder = approach(servo_.rudder, clampv(in.rudder, -1.0, 1.0), rate);
    servo_.flap = approach(servo_.flap, clampv(in.flap, 0.0, 1.0), dt / std::max(def_.flapServoTime, 0.01));
    servo_.throttle = clampv(in.throttle, 0.0, 1.0);
}

void Aircraft::updateProp(double dt, double axialAirspeed) {
    const PropDef& P = def_.prop;
    double target = crashed_ ? 0.0 : servo_.throttle * P.maxRPM;
    if (!P.folding && !crashed_) {
        // A free-wheeling prop windmills in the airflow.
        const double j0 = 1.08 * P.pitch / P.diameter;
        const double windmill = std::max(axialAirspeed, 0.0) / (1.15 * j0 * P.diameter) * 60.0;
        target = std::max(target, windmill);
    }
    const double tau = target > propRPM_ ? P.spoolTime : P.spoolTime * 1.6;
    propRPM_ += (target - propRPM_) * std::min(1.0, dt / tau);
    if (propRPM_ < 1.0 && target <= 0.0) propRPM_ = 0.0;
    propAngle_ = std::fmod(propAngle_ + propRPM_ / 60.0 * kTwoPi * dt, kTwoPi);
}

void Aircraft::computeThrust(double vax, double rho) {
    const PropDef& P = def_.prop;
    const double n = propRPM_ / 60.0;
    const double nMax = P.maxRPM / 60.0;
    const double D = P.diameter;
    const double D4 = D * D * D * D;
    thrust_ = propTorque_ = washDisk_ = 0.0;
    if (n < 0.5 || propFolded()) return;
    const double ct0 = P.staticThrust / (kRho0 * nMax * nMax * D4);
    const double j0 = 1.08 * P.pitch / D;
    const double J = std::max(vax, 0.0) / (n * D);
    const double ct = std::max(ct0 * (1.0 - J / j0), -0.35 * ct0);
    thrust_ = ct * rho * n * n * D4;
    // Absorbed torque, roughly constant with advance ratio for a given rpm.
    // A windmilling prop is driven by the air, so it gives no reaction torque.
    propTorque_ = thrust_ > 0.0 ? P.torqueFactor * D * ct0 * rho * n * n * D4 : 0.0;
    if (thrust_ > 0.0) {
        const double area = kPi * 0.25 * D * D;
        const double va = std::max(vax, 0.0);
        washDisk_ = 0.5 * (-va + std::sqrt(va * va + 2.0 * thrust_ / (rho * area)));
    }
}

double Aircraft::fuselageHalfWidthAt(double x) const {
    const auto& f = def_.fuselage;
    if (f.empty() || x > f.front().x || x < f.back().x) return 0.0;
    for (size_t i = 0; i + 1 < f.size(); ++i) {
        if (x <= f[i].x && x >= f[i + 1].x) {
            const double t = (f[i].x - x) / std::max(f[i].x - f[i + 1].x, 1e-6);
            return lerp(f[i].halfWidth, f[i + 1].halfWidth, t);
        }
    }
    return 0.0;
}

double Aircraft::slipstreamCoverage(const Strip& s, double radius) const {
    if (std::fabs(s.span.z) > 0.7) {
        // Horizontal surface: work in Z, and leave out the part hidden inside
        // the fuselage (it is not wing, so blowing it makes no wing lift).
        const double dy = s.pos.y - def_.prop.pos.y;
        if (std::fabs(dy) >= radius) return 0.0;
        const double hc = std::sqrt(radius * radius - dy * dy);
        const double hw = 0.5 * s.width * std::fabs(s.span.z);
        const double z0 = s.pos.z - hw, z1 = s.pos.z + hw;
        const double lo = std::max(z0, def_.prop.pos.z - hc), hi = std::min(z1, def_.prop.pos.z + hc);
        if (hi <= lo) return 0.0;
        double covered = hi - lo;
        const double fw = fuselageHalfWidthAt(s.pos.x);
        const double flo = std::max(lo, -fw), fhi = std::min(hi, fw);
        if (fhi > flo) covered -= fhi - flo;
        return std::max(0.0, covered) / (z1 - z0);
    }
    const glm::dvec2 c(def_.prop.pos.y, def_.prop.pos.z);
    const glm::dvec2 p(s.pos.y, s.pos.z);
    glm::dvec2 dir(s.span.y, s.span.z);
    const double dl = glm::length(dir);
    if (dl < 1e-6) return glm::length(p - c) < radius ? 1.0 : 0.0;
    dir /= dl;
    const double hw = 0.5 * s.width * dl;
    const glm::dvec2 rel = c - p;
    const double t0 = glm::dot(rel, dir);
    const double dperp2 = glm::dot(rel, rel) - t0 * t0;
    if (dperp2 >= radius * radius) return 0.0;
    const double hc = std::sqrt(radius * radius - dperp2);
    const double a = std::max(-hw, t0 - hc), b = std::min(hw, t0 + hc);
    return std::max(0.0, b - a) / (2.0 * hw);
}

void Aircraft::aeroForces(const Atmosphere& atmo, const Airfield& field, double dt, bool commit,
                          ForceAccum& acc) {
    const glm::dmat3 R = glm::mat3_cast(orientation);
    const glm::dmat3 Rt = glm::transpose(R);
    const double rho = atmo.density();
    const double groundCG = field.terrainHeight(position.x, position.z);
    const double aglCG = position.y - groundCG;
    const double vAirUp = atmo.verticalAir(position, aglCG);
    const glm::dvec3 vBody = Rt * velocity;
    const glm::dvec3 windCG = atmo.wind(position, std::max(aglCG, 0.0)) + glm::dvec3(0.0, vAirUp, 0.0);
    const glm::dvec3 relCG = vBody - Rt * windCG;

    if (commit) updateProp(dt, relCG.x);
    computeThrust(relCG.x, rho);

    // --- propeller: thrust, reaction torque ---
    const PropDef& P = def_.prop;
    const glm::dvec3 thrustDir = glm::normalize(glm::dvec3(1.0, -std::tan(P.downThrust), std::tan(P.rightThrust)));
    acc.forceBody += thrustDir * thrust_;
    thrustMoment_ = glm::cross(P.pos, thrustDir * thrust_);
    acc.momentBody += thrustMoment_;
    surfaceMoments_.assign(def_.surfaces.size(), glm::dvec3(0.0));
    acc.momentBody += thrustDir * (-propTorque_);  // prop turns clockwise seen from behind

    const double rp = 0.5 * P.diameter;
    const double va = std::max(relCG.x, 0.0);
    double wingClArea = 0.0, wingArea = 0.0, worstStall = 0.0;

    for (auto& st : strips_) {
        const SurfaceDef& sd = def_.surfaces[static_cast<size_t>(st.surface)];
        const glm::dvec3 rW = R * st.pos;
        const glm::dvec3 pW = position + rW;
        const double agl = aglCG + rW.y;
        glm::dvec3 air = Rt * (atmo.wind(pW, std::max(agl, 0.0)) + glm::dvec3(0.0, vAirUp, 0.0));

        // Propeller slipstream (actuator disc): accelerates and contracts
        // downstream, and swirls in the direction of prop rotation.
        double washAxial = 0.0;
        if (washDisk_ > 1e-3 && st.pos.x < P.pos.x + 0.02) {
            const double xb = std::max(P.pos.x - st.pos.x, 0.0);
            const double vx = washDisk_ * (1.0 + xb / std::sqrt(rp * rp + xb * xb));
            const double rs = rp * std::sqrt((va + washDisk_) / (va + vx));
            const double cov = slipstreamCoverage(st, rs);
            if (cov > 0.0) {
                washAxial = vx * cov;
                air.x -= washAxial;
                const glm::dvec3 radial(0.0, st.pos.y - P.pos.y, st.pos.z - P.pos.z);
                const double r = glm::length(radial);
                if (r > 1e-4) {
                    const glm::dvec3 t = glm::cross(kX, radial / r);
                    air += t * (P.swirl * vx * std::min(1.0, r / rs) * cov);
                }
            }
        }

        const glm::dvec3 vRel = vBody + glm::cross(omega, st.pos) - air;
        const glm::dvec3 v2 = vRel - st.span * glm::dot(vRel, st.span);
        const double V2 = glm::length(v2);
        if (V2 < 0.05) {
            if (commit) st.alpha = st.cl = st.stall = 0.0;
            continue;
        }
        const double vc = glm::dot(v2, st.chord);
        double alpha = std::atan2(-glm::dot(v2, st.normal), vc);
        if (sd.inDownwash && vc > 0.0) {
            // Downwash is a velocity induced by the wing's trailing vortices
            // (epsilon x free-stream speed). In the faster slipstream the same
            // velocity is a smaller angle.
            const double scale = washAxial > 0.0 ? clampv((vc - washAxial) / vc, 0.0, 1.0) : 1.0;
            alpha -= downwash_ * scale;
        }

        AirfoilInput ai;
        ai.alpha = wrapPi(alpha);
        ai.flapChord = st.ctrlCoverage > 0.0 ? sd.ctrlChordFrac : 0.0;
        ai.deflection = st.ctrlCoverage > 0.0 ? surfaceDeflection(st.surface, st.left) * st.ctrlCoverage : 0.0;
        ai.aspectRatio = st.aspect;
        ai.oswald = sd.oswald;
        ai.groundEffect = st.geSpan > 0.0 ? groundEffectFactor(agl, st.geSpan) : 1.0;
        ai.slopeScale = st.slopeScale;
        const AeroCoeffs c = evaluateAirfoil(sd.airfoil, ai);

        const double qa = 0.5 * rho * V2 * V2 * st.area;
        const glm::dvec3 dHat = -v2 / V2;
        const glm::dvec3 lHat = glm::cross(dHat, st.span);
        const glm::dvec3 F = qa * (c.cl * lHat + c.cd * dHat);
        acc.forceBody += F;
        const glm::dvec3 Ms = glm::cross(st.pos, F) + st.span * (qa * st.chordLen * c.cm);
        acc.momentBody += Ms;
        surfaceMoments_[static_cast<size_t>(st.surface)] += Ms;

        if (commit) {
            st.alpha = alpha;
            st.cl = c.cl;
            st.stall = c.stall;
        }
        if (sd.isMainWing) {
            wingClArea += c.cl * st.area;
            wingArea += st.area;
            worstStall = std::max(worstStall, c.stall);
        }
    }

    // Wing downwash at the tail, reduced in ground effect, with transport lag.
    if (wingArea > 0.0) {
        const double clw = wingClArea / wingArea;
        const double hWing = aglCG + (R * glm::dvec3(0.0, wingHeight_, 0.0)).y;
        const double phi = groundEffectFactor(hWing, wingSpan_);
        const double target = clampv(2.0 * clw / (kPi * wingAR_) * phi, -0.25, 0.25);
        if (commit) {
            const double tau = tailArm_ / std::max(glm::length(relCG), 3.0);
            downwash_ += (target - downwash_) * std::min(1.0, dt / tau);
        } else {
            downwash_ = target;
        }
    }
    if (commit) {
        tel_.wingStall = worstStall;
        tel_.localWind = windCG;
    }

    // --- fuselage: cross-flow drag, partly scrubbed by the slipstream ---
    {
        const glm::dvec3 cp(def_.fuselageCpX, 0.0, 0.0);
        glm::dvec3 v = relCG + glm::cross(omega, cp);
        v.x += 0.7 * washDisk_;
        const glm::dvec3& cda = def_.fuselageCdA;
        const glm::dvec3 F = -0.5 * rho *
                             glm::dvec3(cda.x * std::fabs(v.x) * v.x, cda.y * std::fabs(v.y) * v.y,
                                        cda.z * std::fabs(v.z) * v.z);
        acc.forceBody += F;
        acc.momentBody += glm::cross(cp, F);
    }
}

void Aircraft::groundForces(const Airfield& field, double dt, ForceAccum& acc) {
    const glm::dmat3 R = glm::mat3_cast(orientation);
    const glm::dmat3 Rt = glm::transpose(R);
    const double groundCG = field.terrainHeight(position.x, position.z);
    const double agl = position.y - groundCG;

    bool anyContact = false;
    double touchdownSink = 0.0;

    if (agl < wingSpan_ + 1.5) {
        const glm::dvec3 n = field.terrainNormal(position.x, position.z);
        glm::dvec3 fw(0.0), mb(0.0);

        // --- landing gear ---
        for (size_t i = 0; i < def_.gear.size(); ++i) {
            const GearDef& g = def_.gear[i];
            WheelRuntime& w = wheels_[i];
            w.steer = g.steerable ? (g.contact.x > 0.0 ? -1.0 : 1.0) * servo_.rudder * g.steerMax : 0.0;
            const glm::dvec3 r = R * g.contact;
            const glm::dvec3 p = position + r;
            const double gh = field.surfaceHeight(p.x, p.z);
            const double pen = (gh - p.y) * n.y;
            if (pen <= 0.0) {
                w.contact = false;
                w.compression = 0.0;
                w.spin *= std::exp(-dt * 0.6);
                w.angle += w.spin * dt;
                continue;
            }
            const GroundType gt = field.groundType(p.x, p.z);
            if (gt == GroundType::Water) crash("Splashed into the lake");
            const glm::dvec3 v = velocity + R * glm::cross(omega, g.contact);
            const double vn = glm::dot(v, n);
            if (!w.contact) {
                touchdownSink = std::max(touchdownSink, -vn);
                if (-vn > g.breakSpeed) crash("Landing gear collapsed - landed too hard");
            }
            double fn = g.stiffness * std::min(pen, g.maxTravel) - g.damping * vn;
            if (pen > g.maxTravel)  // bottoming out: much stiffer
                fn += 30.0 * g.stiffness * (pen - g.maxTravel) - 2.0 * g.damping * vn;
            fn = std::max(fn, 0.0);

            // Wheel heading, steered for nose/tail wheels.
            const glm::dvec3 fwdBody(std::cos(w.steer), 0.0, -std::sin(w.steer));
            glm::dvec3 fwd = R * fwdBody;
            fwd -= n * glm::dot(fwd, n);
            const double fl = glm::length(fwd);
            glm::dvec3 f = n * fn;
            double vf = 0.0;
            if (fl > 1e-3) {
                fwd /= fl;
                const glm::dvec3 side = glm::cross(n, fwd);
                vf = glm::dot(v, fwd);
                const double vs = glm::dot(v, side);
                const double muRoll = g.isSkid ? 0.35 : field.rollingResistance(gt);
                const double muSide = field.lateralFriction(gt);
                double ff = -muRoll * fn * std::tanh(vf / 0.08);
                double fs = -muSide * fn * std::tanh(vs / 0.12);
                // friction circle
                const double fmax = muSide * fn;
                const double ft = std::sqrt(ff * ff + fs * fs);
                if (ft > fmax && ft > 0.0) {
                    ff *= fmax / ft;
                    fs *= fmax / ft;
                }
                f += fwd * ff + side * fs;
            }
            fw += f;
            mb += glm::cross(g.contact, Rt * f);
            w.contact = true;
            w.compression = std::min(pen, g.maxTravel * 1.2);
            if (!g.isSkid) w.spin = vf / g.wheelRadius;
            w.angle += w.spin * dt;
            anyContact = true;
        }

        // --- airframe hard points (local plane approximation of the ground) ---
        const double kAir = def_.mass * kGravity / 0.004;
        const double cAir = 2.0 * 0.6 * std::sqrt(kAir * def_.mass * 0.25);
        const double groundSurf = field.surfaceHeight(position.x, position.z);
        for (size_t i = 0; i < def_.contacts.size(); ++i) {
            const ContactPointDef& c = def_.contacts[i];
            const glm::dvec3 r = R * c.pos;
            const glm::dvec3 p = position + r;
            const double gh = groundSurf - (n.x * r.x + n.z * r.z) / n.y;
            const double pen = (gh - p.y) * n.y;
            if (pen <= 0.0) {
                contactTouching_[i] = false;
                continue;
            }
            const glm::dvec3 v = velocity + R * glm::cross(omega, c.pos);
            const double vn = glm::dot(v, n);
            if (!contactTouching_[i]) {
                if (-vn > c.crashSpeed) crash(contactDescription(c.name));
                touchdownSink = std::max(touchdownSink, -vn);
                const GroundType gt = field.groundType(p.x, p.z);
                if (gt == GroundType::Water) crash("Splashed into the lake");
            }
            contactTouching_[i] = true;
            const double fn = std::max(kAir * pen - cAir * vn, 0.0);
            glm::dvec3 vt = v - n * vn;
            const double vtl = glm::length(vt);
            glm::dvec3 f = n * fn;
            if (vtl > 1e-6) f -= vt / vtl * (c.friction * fn * std::tanh(vtl / 0.1));
            fw += f;
            mb += glm::cross(c.pos, Rt * f);
            anyContact = true;
        }

        // --- prop strike ---
        if (!propFolded() && propRPM_ > 600.0) {
            const double rp = 0.5 * def_.prop.diameter;
            for (int k = 0; k < 8; ++k) {
                const double a = k * kTwoPi / 8.0;
                const glm::dvec3 pb = def_.prop.pos + glm::dvec3(0.0, std::cos(a), std::sin(a)) * rp;
                const glm::dvec3 r = R * pb;
                const double gh = groundSurf - (n.x * r.x + n.z * r.z) / n.y;
                if (position.y + r.y < gh) {
                    crash("Prop strike!");
                    propRPM_ = 0.0;
                    break;
                }
            }
        }

        acc.forceBody += Rt * fw;
        acc.momentBody += mb;
    } else {
        for (auto& w : wheels_) {
            w.contact = false;
            w.compression = 0.0;
            w.spin *= std::exp(-dt * 0.6);
            w.angle += w.spin * dt;
        }
        std::fill(contactTouching_.begin(), contactTouching_.end(), false);
    }

    // --- touchdown / bounce bookkeeping ---
    if (anyContact) {
        if (airborneTime_ > 0.5 && !settling_ && !crashed_) {
            const double sink = touchdownSink;
            const char* rating;
            if (sink < 0.35)
                rating = "Butter! Perfect landing";
            else if (sink < 0.8)
                rating = "Smooth landing";
            else if (sink < 1.4)
                rating = "Firm landing";
            else if (sink < 2.2)
                rating = "Hard landing";
            else
                rating = "Very hard landing";
            const glm::dvec3 vh(velocity.x, 0.0, velocity.z);
            const GroundType gt = field.groundType(position.x, position.z);
            const bool onRunway = std::fabs(position.x) <= field.runway().halfLength &&
                                  std::fabs(position.z) <= field.runway().halfWidth;
            char buf[160];
            std::snprintf(buf, sizeof(buf), "%s  (sink %.2f m/s, %.1f m/s%s)", rating, sink,
                          glm::length(vh), onRunway ? ", on the runway" : (gt == GroundType::Grass ? ", in the rough" : ""));
            events_.push_back({AircraftEvent::Type::Touchdown, sink, buf});
            sinceTouchdown_ = 0.0;
            bounceArmed_ = true;
        }
        airborneTime_ = 0.0;
        groundTime_ += dt;
    } else {
        airborneTime_ += dt;
        groundTime_ = 0.0;
        if (bounceArmed_ && airborneTime_ > 0.25 && sinceTouchdown_ < 1.5 && !crashed_) {
            events_.push_back({AircraftEvent::Type::Bounce, 0.0, "Bounced!"});
            bounceArmed_ = false;
        }
    }
    sinceTouchdown_ += dt;
    if (sinceTouchdown_ > 1.5) bounceArmed_ = false;
}

void Aircraft::checkObstacles(const Airfield& field) {
    if (stuck_) return;
    const double groundCG = field.terrainHeight(position.x, position.z);
    if (position.y - groundCG > 28.0) return;
    const glm::dmat3 R = glm::mat3_cast(orientation);
    std::string what;
    bool hit = field.collides(position, &what);
    for (size_t k = 0; !hit && k < obstacleProbes_.size(); ++k)
        hit = field.collides(position + R * def_.contacts[static_cast<size_t>(obstacleProbes_[k])].pos, &what);
    if (hit) {
        crash("Flew into " + what);
        stuck_ = true;
        velocity = glm::dvec3(0.0);
        omega = glm::dvec3(0.0);
        propRPM_ = 0.0;
    }
}

void Aircraft::updateTelemetry(const Atmosphere& atmo, const Airfield& field,
                               const glm::dvec3& specificForceBody) {
    const glm::dmat3 R = glm::mat3_cast(orientation);
    const glm::dmat3 Rt = glm::transpose(R);
    const glm::dvec3 rel = Rt * (velocity - tel_.localWind);
    const double v = glm::length(rel);
    tel_.airspeed = v;
    tel_.groundSpeed = glm::length(glm::dvec2(velocity.x, velocity.z));
    tel_.aoa = v > 0.5 ? std::atan2(-rel.y, rel.x) : 0.0;
    tel_.sideslip = v > 0.5 ? std::asin(clampv(rel.z / v, -1.0, 1.0)) : 0.0;
    tel_.altitudeAGL = position.y - field.surfaceHeight(position.x, position.z) - restHeight_;
    tel_.verticalSpeed = velocity.y;
    tel_.gLoad = specificForceBody.y / kGravity;
    const glm::dvec3 fwd = R * kX;
    const glm::dvec3 right = R * glm::dvec3(0, 0, 1);
    const glm::dvec3 up = R * glm::dvec3(0, 1, 0);
    tel_.heading = vectorBearing(fwd);
    tel_.pitch = std::asin(clampv(fwd.y, -1.0, 1.0));
    tel_.roll = std::atan2(-right.y, up.y);
    tel_.thrust = thrust_;
    bool ground = false;
    for (const auto& w : wheels_) ground = ground || w.contact;
    tel_.onGround = ground;
    (void)atmo;
}

void Aircraft::step(double dt, const ControlInputs& inRaw, const Atmosphere& atmo, const Airfield& field) {
    if (stuck_) return;
    ControlInputs in = inRaw;
    if (crashed_) in = ControlInputs{};
    updateServos(dt, in);

    ForceAccum acc;
    aeroForces(atmo, field, dt, true, acc);
    groundForces(field, dt, acc);

    // Integrate (semi-implicit Euler at a high rate).
    const glm::dmat3 R = glm::mat3_cast(orientation);
    const glm::dvec3 fw = R * acc.forceBody + glm::dvec3(0.0, -def_.mass * kGravity, 0.0);
    velocity += fw / def_.mass * dt;
    position += velocity * dt;

    const glm::dvec3 hProp(def_.prop.inertia * propRPM_ * kTwoPi / 60.0, 0.0, 0.0);
    const glm::dvec3 h = def_.inertia * omega + hProp;
    const glm::dvec3 wdot = (acc.momentBody - glm::cross(omega, h)) * inertiaInv_;
    omega += wdot * dt;
    const double wl = glm::length(omega);
    if (wl > 1e-12) orientation = glm::normalize(orientation * glm::angleAxis(wl * dt, omega / wl));

    checkObstacles(field);
    updateTelemetry(atmo, field, acc.forceBody / def_.mass);
}

void Aircraft::evaluateFreeAir(const Atmosphere& atmo, const Airfield& field, glm::dvec3& forceBody,
                               glm::dvec3& momentBody) {
    ForceAccum acc;
    aeroForces(atmo, field, 0.0, false, acc);
    forceBody = acc.forceBody;
    momentBody = acc.momentBody;
}

void Aircraft::resetCommon() {
    crashed_ = false;
    stuck_ = false;
    crashReason_.clear();
    events_.clear();
    servo_ = ServoState{};
    propRPM_ = 0.0;
    downwash_ = 0.0;
    omega = glm::dvec3(0.0);
    velocity = glm::dvec3(0.0);
    for (auto& w : wheels_) w = WheelRuntime{};
    std::fill(contactTouching_.begin(), contactTouching_.end(), false);
    sinceTouchdown_ = 100.0;
    bounceArmed_ = false;
}

void Aircraft::resetOnGround(const Atmosphere& atmo, const Airfield& field, double x, double z,
                             double headingRad) {
    (void)atmo;
    resetCommon();
    // Ground attitude: front-most and rear-most gear both touching.
    double pitch = 0.0;
    if (def_.gear.size() >= 2) {
        const GearDef* front = &def_.gear[0];
        const GearDef* rear = &def_.gear[0];
        for (const auto& g : def_.gear) {
            if (g.contact.x > front->contact.x) front = &g;
            if (g.contact.x < rear->contact.x) rear = &g;
        }
        if (front->contact.x - rear->contact.x > 0.05)
            pitch = std::atan2(rear->contact.y - front->contact.y, front->contact.x - rear->contact.x);
    }
    orientation = headingPitchRoll(headingRad, pitch, 0.0);
    const glm::dmat3 R = glm::mat3_cast(orientation);
    double lowest = 0.0;
    for (const auto& g : def_.gear) lowest = std::min(lowest, (R * g.contact).y);
    position = glm::dvec3(x, field.surfaceHeight(x, z) - lowest + 0.003, z);

    // Let the springs settle in still air.
    settling_ = true;
    Atmosphere calm;
    calm.configure(WindSettings{0.0, 0.0, 0.0, 0.0, false}, &field);
    for (int i = 0; i < 1500; ++i) step(0.001, ControlInputs{}, calm, field);
    settling_ = false;
    velocity = glm::dvec3(0.0);
    omega = glm::dvec3(0.0);
    airborneTime_ = 0.0;
    groundTime_ = 1.0;
    events_.clear();
    crashed_ = false;
    stuck_ = false;
}

void Aircraft::resetInAir(const glm::dvec3& pos, double headingRad, double speed, double pitchRad,
                          double throttle) {
    resetCommon();
    position = pos;
    orientation = headingPitchRoll(headingRad, pitchRad, 0.0);
    velocity = bearingVector(headingRad) * speed;
    servo_.throttle = throttle;
    propRPM_ = throttle * def_.prop.maxRPM;
    airborneTime_ = 10.0;
    groundTime_ = 0.0;
}

}  // namespace vrc
