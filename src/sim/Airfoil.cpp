#include "sim/Airfoil.h"

#include "sim/MathUtil.h"

#include <cmath>

namespace vrc {

double groundEffectFactor(double h, double span) {
    if (h <= 0.0) return 0.05;
    double r = 16.0 * h / std::max(span, 0.1);
    double r2 = r * r;
    return std::max(0.05, r2 / (1.0 + r2));
}

AeroCoeffs evaluateAirfoil(const AirfoilParams& af, const AirfoilInput& in) {
    const double a0 = af.liftSlope;
    const double ge = clampv(in.groundEffect, 0.05, 1.0);

    // Finite wing lift slope; ground effect acts like a larger aspect ratio.
    const double arEff = in.aspectRatio / ge;
    const double a = in.slopeScale * a0 / (1.0 + a0 / (kPi * in.oswald * arEff));

    // Zero-lift angle from camber, shifted by the control surface.
    const double alpha0 = -af.cl0 / a0;
    double dAlpha0 = 0.0, dCm = 0.0, dCd = 0.0;
    if (in.flapChord > 0.0 && in.deflection != 0.0) {
        const double cf = clampv(in.flapChord, 0.02, 0.98);
        const double thetaF = std::acos(2.0 * cf - 1.0);
        const double tau = 1.0 - (thetaF - std::sin(thetaF)) / kPi;      // flap effectiveness
        const double absD = std::fabs(in.deflection);
        const double eta = std::max(0.4, 0.85 - 0.75 * std::max(0.0, absD - 0.15));  // viscous loss
        dAlpha0 = -tau * eta * in.deflection;
        dCm = -0.5 * std::sin(thetaF) * (1.0 - std::cos(thetaF)) * eta * in.deflection;
        const double s = std::sin(in.deflection);
        dCd = 0.9 * std::pow(cf, 1.38) * s * s;
    }
    const double alpha0e = alpha0 + dAlpha0;

    // Stall angles: CLmax scales with the 2D section, a deflected flap raises
    // CLmax by ~70 % of its lift increment (so the stall angle moves the other way).
    const double dCl0 = -a * dAlpha0;
    const double clMaxPos = 0.9 * a0 * (af.stallPos - alpha0) + 0.7 * dCl0;
    const double clMaxNeg = 0.9 * a0 * (af.stallNeg - alpha0) + 0.7 * dCl0;
    const double alphaStallPos = alpha0e + clMaxPos / a;
    const double alphaStallNeg = alpha0e + clMaxNeg / a;

    const double alpha = in.alpha;

    // --- attached flow ---
    const double clA = a * (alpha - alpha0e);
    const double cdi = clA * clA / (kPi * in.oswald * in.aspectRatio) * ge;
    const double cdA = af.cd0 + af.kProfile * clA * clA + cdi + dCd;
    const double cmA = af.cm0 + dCm;

    // --- separated flow: flat plate ---
    const double afp = wrapPi(alpha - alpha0e);
    const double s = std::sin(afp), c = std::cos(afp);
    const double cd90 = std::min(1.98, 1.17 + 0.02 * in.aspectRatio);
    const double cn = cd90 * s / (0.56 + 0.44 * std::fabs(s));
    const double ct = 0.5 * af.cd0 * c;
    const double clF = cn * c - ct * s;
    const double cdF = cn * s + ct * c + dCd * 0.5;
    const double aa = std::fabs(afp);
    // Centre of pressure moves from c/4 to mid chord at 90 deg, and to 3c/4
    // when the flow comes from the trailing edge.
    const double xcp = aa <= kPi * 0.5 ? 0.25 + 0.25 * (aa / (kPi * 0.5))
                                       : 0.75 - 0.25 * ((kPi - aa) / (kPi * 0.5));
    const double cmF = -cn * (xcp - 0.25);

    // --- blend ---
    const double blendWidth = deg2rad(3.5);
    double sigma = 0.0;
    if (alpha > alphaStallPos)
        sigma = smoothstep01((alpha - alphaStallPos) / blendWidth);
    else if (alpha < alphaStallNeg)
        sigma = smoothstep01((alphaStallNeg - alpha) / blendWidth);

    AeroCoeffs r;
    r.cl = lerp(clA, clF, sigma);
    r.cd = lerp(cdA, cdF, sigma);
    r.cm = lerp(cmA, cmF, sigma);
    r.stall = sigma;
    return r;
}

}  // namespace vrc
