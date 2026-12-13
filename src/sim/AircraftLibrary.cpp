#include "sim/AircraftLibrary.h"

#include "sim/MathUtil.h"
#include "sim/SurfaceGeom.h"

#include <cmath>

namespace vrc {

double AircraftDef::wingSpan() const {
    for (const auto& s : surfaces)
        if (s.isMainWing) {
            const SurfaceFrame f = surfaceFrame(s, false);
            return 2.0 * (s.rootLE.z + s.span * f.spanOut.z);
        }
    return 1.0;
}

double AircraftDef::wingArea() const {
    for (const auto& s : surfaces)
        if (s.isMainWing) return surfaceAreaOneSide(s) * (s.mirrored ? 2.0 : 1.0);
    return 0.3;
}

namespace {

// Gear leg whose spring compresses 'staticDeflection' under 'load' newtons,
// with the given damping ratio.
GearDef gearLeg(const std::string& name, glm::dvec3 contact, glm::dvec3 strutTop, double radius,
                double load, double staticDeflection, double zeta, double maxTravel) {
    GearDef g;
    g.name = name;
    g.contact = contact;
    g.strutTop = strutTop;
    g.wheelRadius = radius;
    g.wheelWidth = radius * 0.55;
    g.stiffness = load / staticDeflection;
    const double mShare = load / kGravity;
    g.damping = 2.0 * zeta * std::sqrt(g.stiffness * mShare);
    g.maxTravel = maxTravel;
    return g;
}

AirfoilParams airfoil(double cl0, double slope, double stallPosDeg, double stallNegDeg, double cd0,
                      double kp, double cm0, double thickness) {
    AirfoilParams a;
    a.cl0 = cl0;
    a.liftSlope = slope;
    a.stallPos = deg2rad(stallPosDeg);
    a.stallNeg = deg2rad(stallNegDeg);
    a.cd0 = cd0;
    a.kProfile = kp;
    a.cm0 = cm0;
    a.thickness = thickness;
    return a;
}

AirfoilParams tailAirfoil(double thickness = 0.08) {
    return airfoil(0.0, 5.6, 12.0, -12.0, 0.014, 0.012, 0.0, thickness);
}

// ---------------------------------------------------------------------------
// Skylark: high-wing tricycle trainer, 1.6 m span, docile and self-righting.
// ---------------------------------------------------------------------------
AircraftEntry makeTrainer() {
    AircraftDef d;
    d.name = "Skylark Trainer";
    d.description =
        "High-wing tricycle trainer. 1.60 m span, 2.0 kg, flat-bottom airfoil and "
        "generous dihedral make it stable and forgiving. Flaperons for slow landings.";
    d.mass = 2.0;
    d.inertia = {0.13, 0.22, 0.11};

    SurfaceDef wing;
    wing.name = "wing";
    wing.rootLE = {0.075, 0.092, 0.0};
    wing.span = 0.80;
    wing.rootChord = wing.tipChord = 0.27;
    wing.dihedral = deg2rad(4.0);
    wing.incidence = deg2rad(2.0);
    wing.twist = deg2rad(-2.0);
    wing.strips = 8;
    wing.airfoil = airfoil(0.35, 5.9, 13.0, -10.0, 0.013, 0.010, -0.075, 0.13);
    wing.ctrlChordFrac = 0.25;
    wing.ctrlSpanStart = 0.42;
    wing.ctrlSpanEnd = 0.95;
    wing.maxDeflection = deg2rad(16.0);
    wing.differential = 0.3;
    wing.mix.aileron = -1.0;
    wing.mix.flap = 1.0;
    wing.isMainWing = true;
    d.surfaces.push_back(wing);

    SurfaceDef stab;
    stab.name = "stab";
    stab.rootLE = {-0.78, 0.025, 0.0};
    stab.span = 0.29;
    stab.rootChord = 0.17;
    stab.tipChord = 0.14;
    stab.sweepLE = deg2rad(6.0);
    stab.strips = 4;
    stab.airfoil = tailAirfoil();
    stab.ctrlChordFrac = 0.40;
    stab.maxDeflection = deg2rad(18.0);
    stab.mix.elevator = -1.0;
    stab.inDownwash = true;
    d.surfaces.push_back(stab);

    SurfaceDef fin;
    fin.name = "fin";
    fin.rootLE = {-0.73, 0.045, 0.0};
    fin.span = 0.24;
    fin.rootChord = 0.22;
    fin.tipChord = 0.12;
    fin.sweepLE = deg2rad(32.0);
    fin.dihedral = deg2rad(90.0);
    fin.mirrored = false;
    fin.strips = 4;
    fin.airfoil = tailAirfoil();
    fin.ctrlChordFrac = 0.42;
    fin.maxDeflection = deg2rad(25.0);
    fin.mix.rudder = 1.0;
    d.surfaces.push_back(fin);

    const double w = d.mass * kGravity;
    auto nose = gearLeg("nose", {0.27, -0.20, 0.0}, {0.29, -0.03, 0.0}, 0.032, w * 0.18, 0.009, 0.35, 0.045);
    nose.steerable = true;
    nose.steerMax = deg2rad(20.0);
    d.gear.push_back(nose);
    d.gear.push_back(gearLeg("main_r", {-0.06, -0.20, 0.17}, {-0.01, -0.06, 0.035}, 0.040, w * 0.41, 0.009, 0.25, 0.05));
    d.gear.push_back(gearLeg("main_l", {-0.06, -0.20, -0.17}, {-0.01, -0.06, -0.035}, 0.040, w * 0.41, 0.009, 0.25, 0.05));

    d.prop.pos = {0.37, 0.0, 0.0};
    d.prop.diameter = 0.28;
    d.prop.pitch = 0.152;
    d.prop.maxRPM = 9500;
    d.prop.staticThrust = 16.0;
    d.prop.spoolTime = 0.18;
    d.prop.inertia = 3.2e-4;
    d.prop.rightThrust = deg2rad(2.5);
    d.prop.downThrust = deg2rad(1.5);

    d.fuselageCdA = {0.0085, 0.08, 0.09};
    d.fuselageCpX = 0.02;
    d.fuselage = {
        {0.355, 0.000, 0.030, 0.034, 2.2}, {0.33, 0.000, 0.052, 0.056, 2.6},
        {0.22, 0.005, 0.060, 0.075, 3.2},  {0.06, 0.012, 0.060, 0.080, 3.2},
        {-0.12, 0.012, 0.055, 0.080, 3.0}, {-0.30, 0.015, 0.042, 0.055, 2.6},
        {-0.55, 0.022, 0.028, 0.037, 2.4}, {-0.82, 0.032, 0.016, 0.020, 2.2},
        {-0.93, 0.036, 0.006, 0.009, 2.0},
    };
    d.canopyCenter = {0.12, 0.058, 0.0};
    d.canopyRadii = {0.13, 0.032, 0.0615};
    d.fpvCamera = {0.29, 0.10, 0.0};  // on the nose, ahead of the canopy
    d.flapDeflection = deg2rad(15.0);
    d.flapElevatorMix = -0.04;
    d.paint.primary = {0.92f, 0.92f, 0.90f};
    d.paint.secondary = {0.95f, 0.35f, 0.05f};
    d.paint.trim = {0.10f, 0.20f, 0.55f};
    d.paint.prop = {0.12f, 0.12f, 0.12f};
    addAutomaticContacts(d);
    return {d, StartMode::Runway};
}

// ---------------------------------------------------------------------------
// Falcon: low-wing sport/aerobatic taildragger, symmetrical airfoil.
// ---------------------------------------------------------------------------
AircraftEntry makeSport() {
    AircraftDef d;
    d.name = "Falcon Sport";
    d.description =
        "Low-wing aerobatic taildragger. 1.40 m span, 2.3 kg, symmetrical airfoil and "
        "big throws: rolls, loops and knife edge. Needs rudder on takeoff.";
    d.mass = 2.3;
    d.inertia = {0.11, 0.25, 0.15};

    SurfaceDef wing;
    wing.name = "wing";
    wing.rootLE = {0.09, -0.055, 0.0};
    wing.span = 0.70;
    wing.rootChord = 0.30;
    wing.tipChord = 0.20;
    wing.sweepLE = deg2rad(2.0);
    wing.dihedral = deg2rad(1.5);
    wing.incidence = deg2rad(0.5);
    wing.twist = deg2rad(-0.5);
    wing.strips = 8;
    wing.airfoil = airfoil(0.0, 6.1, 14.5, -14.5, 0.011, 0.008, 0.0, 0.14);
    wing.ctrlChordFrac = 0.24;
    wing.ctrlSpanStart = 0.12;
    wing.ctrlSpanEnd = 0.96;
    wing.maxDeflection = deg2rad(20.0);
    wing.differential = 0.15;
    wing.mix.aileron = -1.0;
    wing.mix.flap = 1.0;
    wing.isMainWing = true;
    d.surfaces.push_back(wing);

    SurfaceDef stab;
    stab.name = "stab";
    stab.rootLE = {-0.76, 0.0, 0.0};
    stab.span = 0.27;
    stab.rootChord = 0.19;
    stab.tipChord = 0.13;
    stab.sweepLE = deg2rad(10.0);
    stab.strips = 4;
    stab.airfoil = tailAirfoil();
    stab.ctrlChordFrac = 0.45;
    stab.maxDeflection = deg2rad(25.0);
    stab.mix.elevator = -1.0;
    stab.inDownwash = true;
    d.surfaces.push_back(stab);

    SurfaceDef fin;
    fin.name = "fin";
    fin.rootLE = {-0.71, 0.05, 0.0};
    fin.span = 0.23;
    fin.rootChord = 0.23;
    fin.tipChord = 0.12;
    fin.sweepLE = deg2rad(35.0);
    fin.dihedral = deg2rad(90.0);
    fin.mirrored = false;
    fin.strips = 4;
    fin.airfoil = tailAirfoil();
    fin.ctrlChordFrac = 0.50;
    fin.maxDeflection = deg2rad(30.0);
    fin.mix.rudder = 1.0;
    d.surfaces.push_back(fin);

    const double w = d.mass * kGravity;
    d.gear.push_back(gearLeg("main_r", {0.10, -0.24, 0.16}, {0.12, -0.07, 0.04}, 0.045, w * 0.45, 0.009, 0.3, 0.05));
    d.gear.push_back(gearLeg("main_l", {0.10, -0.24, -0.16}, {0.12, -0.07, -0.04}, 0.045, w * 0.45, 0.009, 0.3, 0.05));
    auto tail = gearLeg("tail", {-0.86, -0.036, 0.0}, {-0.84, 0.02, 0.0}, 0.017, w * 0.10, 0.008, 0.4, 0.02);
    tail.steerable = true;
    tail.steerMax = deg2rad(25.0);
    d.gear.push_back(tail);

    d.prop.pos = {0.43, 0.0, 0.0};
    d.prop.diameter = 0.305;
    d.prop.pitch = 0.165;
    d.prop.maxRPM = 10000;
    d.prop.staticThrust = 27.0;
    d.prop.spoolTime = 0.14;
    d.prop.inertia = 4.0e-4;
    d.prop.rightThrust = deg2rad(2.0);
    d.prop.downThrust = deg2rad(1.5);

    d.fuselageCdA = {0.0075, 0.08, 0.09};
    d.fuselageCpX = 0.03;
    d.fuselage = {
        {0.415, 0.000, 0.032, 0.035, 2.2}, {0.39, 0.000, 0.058, 0.062, 2.6},
        {0.22, 0.000, 0.064, 0.074, 2.9},  {0.00, 0.002, 0.062, 0.074, 2.9},
        {-0.28, 0.012, 0.046, 0.056, 2.6}, {-0.58, 0.030, 0.028, 0.036, 2.3},
        {-0.86, 0.040, 0.012, 0.018, 2.2}, {-0.93, 0.045, 0.005, 0.008, 2.0},
    };
    d.canopyCenter = {0.04, 0.072, 0.0};
    d.canopyRadii = {0.16, 0.055, 0.042};
    d.fpvCamera = {0.30, 0.10, 0.0};
    d.flapDeflection = deg2rad(14.0);
    d.flapElevatorMix = 0.0;
    d.servoTime = 0.14;
    d.paint.primary = {0.75f, 0.06f, 0.06f};
    d.paint.secondary = {0.95f, 0.95f, 0.95f};
    d.paint.trim = {0.05f, 0.05f, 0.05f};
    d.paint.prop = {0.05f, 0.05f, 0.05f};
    addAutomaticContacts(d);
    return {d, StartMode::Runway};
}

// ---------------------------------------------------------------------------
// Hornet: profile 3D foamie with huge surfaces and > 1.5:1 thrust to weight.
// ---------------------------------------------------------------------------
AircraftEntry makeFoamie() {
    AircraftDef d;
    d.name = "Hornet 3D";
    d.description =
        "Profile 3D foamie. 0.96 m span, 650 g, thrust/weight 1.8 and enormous control "
        "throws: hover, harrier and torque rolls. Very light, very twitchy.";
    d.mass = 0.65;
    d.inertia = {0.016, 0.035, 0.022};

    SurfaceDef wing;
    wing.name = "wing";
    wing.rootLE = {0.085, 0.0, 0.0};
    wing.span = 0.48;
    wing.rootChord = 0.33;
    wing.tipChord = 0.25;
    wing.strips = 7;
    wing.airfoil = airfoil(0.0, 5.6, 12.0, -12.0, 0.025, 0.02, 0.0, 0.02);
    wing.ctrlChordFrac = 0.35;
    wing.ctrlSpanStart = 0.06;
    wing.ctrlSpanEnd = 1.0;
    wing.maxDeflection = deg2rad(38.0);
    wing.mix.aileron = -1.0;
    wing.mix.flap = 1.0;
    wing.isMainWing = true;
    d.surfaces.push_back(wing);

    SurfaceDef stab;
    stab.name = "stab";
    stab.rootLE = {-0.50, 0.0, 0.0};
    stab.span = 0.24;
    stab.rootChord = 0.22;
    stab.tipChord = 0.17;
    stab.strips = 4;
    stab.airfoil = airfoil(0.0, 5.4, 12.0, -12.0, 0.025, 0.02, 0.0, 0.02);
    stab.ctrlChordFrac = 0.55;
    stab.maxDeflection = deg2rad(42.0);
    stab.mix.elevator = -1.0;
    stab.inDownwash = true;
    d.surfaces.push_back(stab);

    SurfaceDef fin;
    fin.name = "fin";
    fin.rootLE = {-0.47, 0.004, 0.0};
    fin.span = 0.20;
    fin.rootChord = 0.27;
    fin.tipChord = 0.17;
    fin.sweepLE = deg2rad(12.0);
    fin.dihedral = deg2rad(90.0);
    fin.mirrored = false;
    fin.strips = 4;
    fin.airfoil = stab.airfoil;
    fin.ctrlChordFrac = 0.6;
    fin.maxDeflection = deg2rad(45.0);
    fin.mix.rudder = 1.0;
    d.surfaces.push_back(fin);

    SurfaceDef ventral = fin;
    ventral.name = "ventral";
    ventral.rootLE = {-0.49, -0.004, 0.0};
    ventral.span = 0.07;
    ventral.rootChord = 0.25;
    ventral.tipChord = 0.20;
    ventral.sweepLE = deg2rad(10.0);
    ventral.dihedral = deg2rad(-90.0);
    ventral.strips = 2;
    ventral.ctrlChordFrac = 0.6;
    ventral.mix.rudder = -1.0;  // normal points the other way on a downward fin
    d.surfaces.push_back(ventral);

    const double w = d.mass * kGravity;
    d.gear.push_back(gearLeg("main_r", {0.12, -0.17, 0.13}, {0.12, -0.03, 0.006}, 0.040, w * 0.41, 0.010, 0.3, 0.045));
    d.gear.push_back(gearLeg("main_l", {0.12, -0.17, -0.13}, {0.12, -0.03, -0.006}, 0.040, w * 0.41, 0.010, 0.3, 0.045));
    auto tail = gearLeg("tail", {-0.55, -0.042, 0.0}, {-0.53, -0.015, 0.0}, 0.012, w * 0.18, 0.008, 0.4, 0.02);
    tail.steerable = true;
    tail.steerMax = deg2rad(30.0);
    d.gear.push_back(tail);

    d.prop.pos = {0.32, 0.0, 0.0};
    d.prop.diameter = 0.254;
    d.prop.pitch = 0.114;
    d.prop.maxRPM = 9500;
    d.prop.staticThrust = 11.5;
    d.prop.spoolTime = 0.10;
    d.prop.inertia = 1.2e-4;
    d.prop.swirl = 0.22;
    d.prop.rightThrust = deg2rad(1.5);

    d.fuselageCdA = {0.0035, 0.012, 0.08};
    d.fuselageCpX = 0.0;
    d.fuselage = {
        {0.305, 0.000, 0.016, 0.018, 2.2}, {0.29, 0.000, 0.018, 0.022, 2.4},
        {0.25, 0.000, 0.004, 0.050, 4.0},  {0.10, -0.005, 0.004, 0.060, 4.0},
        {-0.10, 0.000, 0.004, 0.040, 4.0}, {-0.40, 0.000, 0.004, 0.024, 4.0},
        {-0.585, 0.000, 0.004, 0.018, 4.0},
    };
    d.canopyCenter = {0.12, 0.045, 0.0};
    d.canopyRadii = {0.09, 0.022, 0.006};
    d.fpvCamera = {0.22, 0.07, 0.0};
    d.profileFuselage = true;
    d.flapDeflection = deg2rad(18.0);
    d.servoTime = 0.10;
    d.paint.primary = {1.0f, 0.82f, 0.05f};
    d.paint.secondary = {0.08f, 0.08f, 0.08f};
    d.paint.trim = {0.1f, 0.55f, 0.9f};
    d.paint.prop = {0.85f, 0.85f, 0.85f};
    addAutomaticContacts(d);
    return {d, StartMode::Runway};
}

// ---------------------------------------------------------------------------
// Albatross: 2 m electric motor glider with a folding prop, hand launched.
// ---------------------------------------------------------------------------
AircraftEntry makeGlider() {
    AircraftDef d;
    d.name = "Albatross Glider";
    d.description =
        "2.0 m electric motor glider with folding prop. 1.15 kg, high aspect ratio wing "
        "for thermal and slope soaring. Hand launched; lands on its belly wheel.";
    d.mass = 1.15;
    d.inertia = {0.20, 0.24, 0.06};

    SurfaceDef wing;
    wing.name = "wing";
    wing.rootLE = {0.055, 0.036, 0.0};
    wing.span = 1.00;
    wing.rootChord = 0.21;
    wing.tipChord = 0.13;
    wing.sweepLE = deg2rad(1.0);
    wing.dihedral = deg2rad(5.0);
    wing.incidence = deg2rad(2.0);
    wing.twist = deg2rad(-1.5);
    wing.strips = 10;
    wing.oswald = 0.9;
    wing.airfoil = airfoil(0.42, 6.2, 11.0, -7.0, 0.010, 0.006, -0.085, 0.09);
    wing.ctrlChordFrac = 0.22;
    wing.ctrlSpanStart = 0.50;
    wing.ctrlSpanEnd = 0.95;
    wing.maxDeflection = deg2rad(15.0);
    wing.differential = 0.4;
    wing.mix.aileron = -1.0;
    wing.mix.flap = 1.0;
    wing.isMainWing = true;
    d.surfaces.push_back(wing);

    SurfaceDef stab;
    stab.name = "stab";
    stab.rootLE = {-0.98, 0.04, 0.0};
    stab.span = 0.23;
    stab.rootChord = 0.12;
    stab.tipChord = 0.09;
    stab.sweepLE = deg2rad(8.0);
    stab.incidence = deg2rad(-0.5);
    stab.strips = 4;
    stab.airfoil = tailAirfoil(0.07);
    stab.ctrlChordFrac = 0.35;
    stab.maxDeflection = deg2rad(16.0);
    stab.mix.elevator = -1.0;
    stab.inDownwash = true;
    d.surfaces.push_back(stab);

    SurfaceDef fin;
    fin.name = "fin";
    fin.rootLE = {-0.94, 0.045, 0.0};
    fin.span = 0.19;
    fin.rootChord = 0.17;
    fin.tipChord = 0.09;
    fin.sweepLE = deg2rad(30.0);
    fin.dihedral = deg2rad(90.0);
    fin.mirrored = false;
    fin.strips = 4;
    fin.airfoil = tailAirfoil(0.07);
    fin.ctrlChordFrac = 0.40;
    fin.maxDeflection = deg2rad(25.0);
    fin.mix.rudder = 1.0;
    d.surfaces.push_back(fin);

    const double w = d.mass * kGravity;
    d.gear.push_back(gearLeg("wheel", {0.02, -0.075, 0.0}, {0.02, -0.04, 0.0}, 0.025, w * 0.9, 0.006, 0.45, 0.025));
    auto skid = gearLeg("tailskid", {-1.0, 0.016, 0.0}, {-1.0, 0.024, 0.0}, 0.008, w * 0.1, 0.006, 0.5, 0.01);
    skid.isSkid = true;
    d.gear.push_back(skid);

    d.prop.pos = {0.255, 0.0, 0.0};
    d.prop.diameter = 0.254;
    d.prop.pitch = 0.152;
    d.prop.maxRPM = 8000;
    d.prop.staticThrust = 10.0;
    d.prop.spoolTime = 0.15;
    d.prop.inertia = 1.5e-4;
    d.prop.folding = true;
    d.prop.rightThrust = deg2rad(1.5);
    d.prop.downThrust = deg2rad(2.0);

    d.fuselageCdA = {0.0032, 0.03, 0.035};
    d.fuselageCpX = 0.0;
    d.fuselage = {
        {0.245, 0.000, 0.022, 0.024, 2.0}, {0.22, 0.000, 0.032, 0.036, 2.1},
        {0.10, 0.000, 0.036, 0.044, 2.2},  {-0.05, 0.004, 0.032, 0.040, 2.2},
        {-0.16, 0.012, 0.020, 0.024, 2.1}, {-0.32, 0.020, 0.011, 0.013, 2.0},
        {-0.98, 0.030, 0.008, 0.009, 2.0}, {-1.04, 0.032, 0.004, 0.005, 2.0},
    };
    d.canopyCenter = {0.13, 0.03, 0.0};
    d.canopyRadii = {0.10, 0.022, 0.026};
    d.fpvCamera = {0.235, 0.055, 0.0};
    d.flapDeflection = deg2rad(16.0);
    d.flapElevatorMix = -0.06;
    d.paint.primary = {0.95f, 0.95f, 0.97f};
    d.paint.secondary = {0.05f, 0.45f, 0.85f};
    d.paint.trim = {0.95f, 0.15f, 0.25f};
    d.paint.prop = {0.1f, 0.1f, 0.1f};
    addAutomaticContacts(d);
    // Wing tips double as skids on a glider: they will touch on landing.
    for (auto& c : d.contacts)
        if (c.name.find("wing") != std::string::npos) {
            c.crashSpeed = 4.0;
            c.friction = 0.35;
        }
    return {d, StartMode::HandLaunch};
}

}  // namespace

void addAutomaticContacts(AircraftDef& def) {
    auto add = [&](const std::string& name, glm::dvec3 p, double crash, double mu = 0.45) {
        ContactPointDef c;
        c.name = name;
        c.pos = p;
        c.crashSpeed = crash;
        c.friction = mu;
        def.contacts.push_back(c);
    };
    for (const auto& s : def.surfaces) {
        for (int side = 0; side < (s.mirrored ? 2 : 1); ++side) {
            bool left = side == 1;
            std::string n = s.name + (left ? "_left" : (s.mirrored ? "_right" : ""));
            double crash = s.isMainWing ? 3.0 : 2.5;
            add(n + "_tipLE", surfacePoint(s, left, 1.0, 0.0, 0.0), crash);
            add(n + "_tipTE", surfacePoint(s, left, 1.0, 1.0, 0.0), crash);
            add(n + "_midLE", surfacePoint(s, left, 0.5, 0.05, 0.0), crash);
        }
    }
    if (!def.fuselage.empty()) {
        const auto& f0 = def.fuselage.front();
        add("nose", {f0.x, f0.yCenter, 0.0}, 2.0);
        for (const auto& sct : def.fuselage) {
            add("belly", {sct.x, sct.yCenter - sct.halfHeight, 0.0}, 2.5, 0.4);
            add("top", {sct.x, sct.yCenter + sct.halfHeight, 0.0}, 2.5, 0.4);
        }
        const auto& fl = def.fuselage.back();
        add("tail", {fl.x, fl.yCenter, 0.0}, 2.5);
    }
    add("canopy", def.canopyCenter + glm::dvec3(0, def.canopyRadii.y, 0), 2.5);
}

const std::vector<AircraftEntry>& aircraftLibrary() {
    static const std::vector<AircraftEntry> lib = {makeTrainer(), makeSport(), makeFoamie(),
                                                   makeGlider()};
    return lib;
}

}  // namespace vrc
