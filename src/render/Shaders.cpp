// GLSL sources. Lighting is done in linear space with ACES tone mapping and a
// manual gamma curve. Shadows come from two depth maps: a static map of the
// airfield (trees, buildings, terrain) and a high resolution map that follows
// the aircraft. The aircraft map is filtered with PCSS: the penumbra width
// grows with the distance between the aircraft and the ground exactly as the
// sun's 0.53 degree disc dictates, so the shadow is crisp on the runway and
// soft and faint high up.
#include "render/Shaders.h"

namespace vrc::shaders {

const char* kFrame = R"GLSL(
layout(std140) uniform Frame {
    mat4 uViewProj;
    mat4 uWorldShadowMat;
    mat4 uPlaneShadowMat;
    vec4 uCamPos;          // xyz, w = time (s)
    vec4 uSunDir;          // xyz towards the sun
    vec4 uSunColor;        // rgb radiance
    vec4 uSkyZenith;       // rgb
    vec4 uSkyHorizon;      // rgb
    vec4 uGroundAmbient;   // rgb
    vec4 uFog;             // rgb, w = density (1/m)
    vec4 uShadowWorld;     // x texel (m), y depth range (m), z resolution, w enabled
    vec4 uShadowPlane;     // x texel (m), y depth range (m), z resolution, w half size (m) (0 = off)
    vec4 uMisc;            // x tan(sun angular radius), y exposure, z cloud cover, w wind phase
};
)GLSL";

const char* kCommon = R"GLSL(
uniform sampler2DShadow uWorldShadow;
uniform sampler2DShadow uPlaneShadow;
uniform sampler2D uPlaneDepth;

const vec2 POISSON16[16] = vec2[](
    vec2(-0.94201624, -0.39906216), vec2(0.94558609, -0.76890725),
    vec2(-0.09418410, -0.92938870), vec2(0.34495938, 0.29387760),
    vec2(-0.91588581, 0.45771432), vec2(-0.81544232, -0.87912464),
    vec2(-0.38277543, 0.27676845), vec2(0.97484398, 0.75648379),
    vec2(0.44323325, -0.97511554), vec2(0.53742981, -0.47373420),
    vec2(-0.26496911, -0.41893023), vec2(0.79197514, 0.19090188),
    vec2(-0.24188840, 0.99706507), vec2(-0.81409955, 0.91437590),
    vec2(0.19984126, 0.78641367), vec2(0.14383161, -0.14100790));

float ign(vec2 p) { return fract(52.9829189 * fract(dot(p, vec2(0.06711056, 0.00583715)))); }

mat2 randomRotation() {
    float a = ign(gl_FragCoord.xy) * 6.2831853;
    float c = cos(a), s = sin(a);
    return mat2(c, s, -s, c);
}

float worldShadow(vec3 wp, vec3 n) {
    if (uShadowWorld.w < 0.5) return 1.0;
    vec3 p = wp + n * uShadowWorld.x * 1.5;
    vec3 sc = (uWorldShadowMat * vec4(p, 1.0)).xyz;
    if (sc.x <= 0.0 || sc.x >= 1.0 || sc.y <= 0.0 || sc.y >= 1.0 || sc.z >= 1.0) return 1.0;
    mat2 R = randomRotation();
    float radius = 1.6 / uShadowWorld.z;
    float bias = 0.08 / uShadowWorld.y;
    float s = 0.0;
    for (int i = 0; i < 16; ++i)
        s += texture(uWorldShadow, vec3(sc.xy + R * POISSON16[i] * radius, sc.z - bias));
    return s / 16.0;
}

// Percentage-closer soft shadows for the aircraft (orthographic sun).
float planeShadow(vec3 wp, vec3 n) {
    if (uShadowPlane.w <= 0.0) return 1.0;
    // Slope-scaled normal offset and bias: curved surfaces lit at grazing angles
    // would otherwise shadow themselves (acne). Surfaces facing the sun, such as
    // the ground under the wheels, keep a small bias and crisp contact shadows.
    float ndl = clamp(dot(n, uSunDir.xyz), 0.0, 1.0);
    float slope = min(sqrt(1.0 - ndl * ndl) / max(ndl, 0.05), 8.0);
    vec3 p = wp + n * uShadowPlane.x * (1.5 + 2.5 * (1.0 - ndl));
    vec3 sc = (uPlaneShadowMat * vec4(p, 1.0)).xyz;
    if (sc.x <= 0.0 || sc.x >= 1.0 || sc.y <= 0.0 || sc.y >= 1.0) return 1.0;
    float zr = min(sc.z, 1.0);
    float range = uShadowPlane.y;
    float mapSize = 2.0 * uShadowPlane.w;
    float tanSun = uMisc.x;
    float bias = (0.0012 + 0.0008 * slope) / range;
    mat2 R = randomRotation();
    // Blocker search over the largest penumbra any blocker could cast here.
    float searchR = clamp(zr * range * tanSun / mapSize, 2.5 / uShadowPlane.z, 0.25);
    float sum = 0.0, cnt = 0.0;
    for (int i = 0; i < 16; ++i) {
        float d = texture(uPlaneDepth, sc.xy + R * POISSON16[i] * searchR).r;
        if (d < zr - bias) { sum += d; cnt += 1.0; }
    }
    if (cnt < 0.5) return 1.0;
    float dist = (zr - sum / cnt) * range;                      // blocker -> receiver (m)
    float radius = max(dist * tanSun / mapSize, 1.25 / uShadowPlane.z);
    float s = 0.0;
    for (int i = 0; i < 16; ++i) {
        vec2 o = R * POISSON16[i];
        s += texture(uPlaneShadow, vec3(sc.xy + o * radius, zr - bias));
        s += texture(uPlaneShadow, vec3(sc.xy + vec2(-o.y, o.x) * (radius * 0.55), zr - bias));
    }
    return s / 32.0;
}

vec3 toLinear(vec3 c) { return pow(max(c, vec3(0.0)), vec3(2.2)); }

vec3 ambientLight(vec3 n) {
    // Sky irradiance comes from the whole dome, so mix the bright horizon into the blue zenith.
    vec3 sky = mix(uSkyHorizon.rgb, uSkyZenith.rgb, 0.45) * 0.9;
    return mix(uGroundAmbient.rgb, sky, clamp(n.y * 0.5 + 0.5, 0.0, 1.0));
}

vec3 shade(vec3 albedo, vec3 n, vec3 wp, float specStrength, float shininess, float shadow) {
    vec3 L = uSunDir.xyz;
    float ndl = max(dot(n, L), 0.0);
    vec3 V = normalize(uCamPos.xyz - wp);
    vec3 H = normalize(L + V);
    float norm = (shininess + 8.0) / 25.13;
    float spec = pow(max(dot(n, H), 0.0), shininess) * specStrength * norm * ndl;
    float fres = pow(1.0 - max(dot(n, V), 0.0), 5.0);
    vec3 skyRefl = mix(uSkyHorizon.rgb, uSkyZenith.rgb, clamp(reflect(-V, n).y, 0.0, 1.0));
    vec3 c = albedo * (ambientLight(n) + uSunColor.rgb * ndl * shadow);
    c += uSunColor.rgb * spec * shadow;
    c += skyRefl * specStrength * (0.04 + 0.5 * fres) * 0.6;
    return c;
}

vec3 fogColor(vec3 viewDir) {
    float sunAmt = pow(max(dot(viewDir, uSunDir.xyz), 0.0), 6.0);
    return mix(uFog.rgb, uFog.rgb * 0.6 + uSunColor.rgb * 0.12, sunAmt * 0.6);
}

vec3 applyFog(vec3 c, vec3 wp) {
    vec3 d = wp - uCamPos.xyz;
    float dist = length(d);
    float f = 1.0 - exp(-dist * uFog.w);
    return mix(c, fogColor(d / max(dist, 1e-3)), f);
}

vec3 finalColor(vec3 c) {
    c *= uMisc.y;
    c = clamp((c * (2.51 * c + 0.03)) / (c * (2.43 * c + 0.59) + 0.14), 0.0, 1.0);
    return pow(c, vec3(1.0 / 2.2));
}
)GLSL";

const char* kObjectVS = R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec4 aColor;
uniform mat4 uModel;
uniform mat3 uNormalMat;
out vec3 vWorldPos;
out vec3 vNormal;
out vec4 vColor;
void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vNormal = uNormalMat * aNormal;
    vColor = aColor;
    gl_Position = uViewProj * wp;
}
)GLSL";

const char* kObjectFS = R"GLSL(
in vec3 vWorldPos;
in vec3 vNormal;
in vec4 vColor;
uniform vec4 uTint;          // rgb multiplier, a = opacity
uniform vec2 uMaterial;      // x = specular strength, y = shininess
uniform int uAlphaMode;      // 0: vertex alpha is gloss, 1: vertex alpha is opacity
uniform int uReceiveShadows;
uniform int uTwoSided;
out vec4 FragColor;
void main() {
    vec3 n = normalize(vNormal);
    if (uTwoSided != 0 && dot(n, uCamPos.xyz - vWorldPos) < 0.0) n = -n;
    vec3 albedo = toLinear(vColor.rgb * uTint.rgb);
    float gloss = uAlphaMode == 0 ? vColor.a : 1.0;
    float sh = 1.0;
    if (uReceiveShadows != 0) sh = worldShadow(vWorldPos, n) * planeShadow(vWorldPos, n);
    vec3 c = shade(albedo, n, vWorldPos, uMaterial.x * gloss, uMaterial.y, sh);
    c = applyFog(c, vWorldPos);
    float a = uTint.a * (uAlphaMode == 1 ? vColor.a : 1.0);
    FragColor = vec4(finalColor(c), a);
}
)GLSL";

const char* kTerrainFS = R"GLSL(
in vec3 vWorldPos;
in vec3 vNormal;
in vec4 vColor;
uniform sampler2D uNoise;
uniform vec4 uRunway;     // x half length, y half width, z paved
uniform vec4 uMown;       // x, y half extents
uniform vec4 uLake;       // xy centre, zw radii
uniform vec4 uLakeInfo;   // x water level, y present
out vec4 FragColor;

float aaStep(float edge, float x) {
    float w = max(fwidth(x), 1e-4) * 0.75;
    return smoothstep(edge - w, edge + w, x);
}
float band(float x, float lo, float hi) { return aaStep(lo, x) * (1.0 - aaStep(hi, x)); }

vec3 grass(vec2 p, float mown) {
    vec4 nA = texture(uNoise, p / 700.0);
    vec4 nB = texture(uNoise, p / 83.0);
    vec4 nC = texture(uNoise, p / 9.1);
    vec4 nD = texture(uNoise, p / 1.31);
    vec3 g1 = vec3(0.27, 0.40, 0.13);
    vec3 g2 = vec3(0.38, 0.50, 0.18);
    vec3 dry = vec3(0.47, 0.48, 0.26);
    vec3 c = mix(g1, g2, smoothstep(0.25, 0.75, nB.r));
    c = mix(c, dry, smoothstep(0.6, 0.9, nA.g) * (0.4 - 0.25 * mown));
    c = mix(c, vec3(0.22, 0.33, 0.11), smoothstep(0.6, 0.9, nC.r) * 0.4);
    c *= 0.86 + 0.22 * nC.b + 0.16 * (nD.a - 0.5);
    if (mown > 0.0) {
        float stripe = step(0.5, fract(p.y / 7.0));
        c = mix(c, c * (1.0 + 0.10 * (stripe * 2.0 - 1.0)) + vec3(0.02, 0.03, 0.0), mown);
    }
    return c;
}

void main() {
    vec3 n = normalize(vNormal);
    vec2 p = vWorldPos.xz;
    float mownMask = band(abs(p.x), -1.0, uMown.x) * band(abs(p.y), -1.0, uMown.y);
    vec3 albedo = grass(p, mownMask);
    float spec = 0.04;

    // Steep slopes: rock and earth
    float rock = smoothstep(0.82, 0.62, n.y);
    vec4 nr = texture(uNoise, p / 23.0);
    albedo = mix(albedo, mix(vec3(0.42, 0.38, 0.33), vec3(0.55, 0.52, 0.47), nr.g), rock);

    // Lake shore
    if (uLakeInfo.y > 0.5) {
        float shore = smoothstep(uLakeInfo.x + 0.7, uLakeInfo.x + 0.15, vWorldPos.y);
        vec3 sand = mix(vec3(0.62, 0.56, 0.42), vec3(0.45, 0.40, 0.30), smoothstep(uLakeInfo.x + 0.1, uLakeInfo.x - 0.6, vWorldPos.y));
        albedo = mix(albedo, sand * (0.9 + 0.2 * nr.b), shore);
    }

    // Runway
    float onRwy = band(abs(p.x), -1.0, uRunway.x) * band(abs(p.y), -1.0, uRunway.y);
    if (onRwy > 0.0) {
        vec3 r;
        if (uRunway.z > 0.5) {
            vec4 na = texture(uNoise, p / 3.7);
            vec4 nb = texture(uNoise, p / 31.0);
            r = vec3(0.36, 0.36, 0.37) * (0.88 + 0.2 * na.r) * (0.9 + 0.2 * nb.g);
            // tyre marks near the touchdown zones
            float tz = smoothstep(uRunway.x - 5.0, uRunway.x - 25.0, abs(p.x)) * smoothstep(uRunway.x - 45.0, uRunway.x - 30.0, abs(p.x));
            r *= 1.0 - 0.25 * tz * band(abs(p.y), 0.4, 2.2) * nb.b;
            float mark = 0.0;
            float hw = uRunway.y;
            mark = max(mark, band(abs(p.y), hw - 0.55, hw - 0.25));                         // edge lines
            float dash = band(fract((p.x + 1.5) / 9.0), 0.0, 0.55);
            mark = max(mark, band(abs(p.y), -1.0, 0.15) * dash * band(abs(p.x), -1.0, uRunway.x - 12.0));  // centreline
            float keys = band(abs(p.x), uRunway.x - 7.5, uRunway.x - 1.5) * band(fract(p.y / 1.1 + 0.25), 0.0, 0.5) * band(abs(p.y), -1.0, hw - 1.0);
            mark = max(mark, keys);                                                         // threshold
            float aim = band(abs(p.x), uRunway.x - 20.0, uRunway.x - 14.0) * band(abs(p.y), 0.9, 2.0);
            mark = max(mark, aim);                                                          // aiming point
            r = mix(r, vec3(0.80, 0.80, 0.78), mark * (0.85 + 0.15 * na.g));
            spec = 0.08;
        } else {
            // Short-cut grass strip: mown lengthwise (the stripes come from grass()), a little paler.
            r = grass(p, 1.0) * vec3(1.03, 1.05, 1.0) + vec3(0.02, 0.02, 0.0);
            // worn centre track
            float wear = (1.0 - smoothstep(0.5, 3.0, abs(p.y))) * smoothstep(uRunway.x, uRunway.x - 20.0, abs(p.x));
            r = mix(r, vec3(0.45, 0.43, 0.27), wear * 0.35 * texture(uNoise, p / 5.0).r);
            // corner markers
        }
        albedo = mix(albedo, r, onRwy);
    }

    albedo = toLinear(albedo);  // the colours above are picked in sRGB
    float sh = worldShadow(vWorldPos, n) * planeShadow(vWorldPos, n);
    vec3 c = shade(albedo, n, vWorldPos, spec, 12.0, sh);
    c = applyFog(c, vWorldPos);
    FragColor = vec4(finalColor(c), 1.0);
}
)GLSL";

const char* kWaterFS = R"GLSL(
in vec3 vWorldPos;
in vec3 vNormal;
in vec4 vColor;
uniform sampler2D uNoise;
out vec4 FragColor;
void main() {
    float t = uCamPos.w;
    vec2 p = vWorldPos.xz;
    vec4 a = texture(uNoise, p / 9.0 + vec2(t * 0.013, t * 0.007));
    vec4 b = texture(uNoise, p / 3.3 - vec2(t * 0.021, -t * 0.017));
    vec3 n = normalize(vec3((a.r - 0.5) * 0.25 + (b.g - 0.5) * 0.15, 1.0, (a.b - 0.5) * 0.25 + (b.a - 0.5) * 0.15));
    vec3 V = normalize(uCamPos.xyz - vWorldPos);
    vec3 R = reflect(-V, n);
    float fres = 0.02 + 0.98 * pow(1.0 - max(dot(n, V), 0.0), 5.0);
    vec3 sky = mix(uSkyHorizon.rgb, uSkyZenith.rgb, pow(clamp(R.y, 0.0, 1.0), 0.5));
    vec3 deep = toLinear(vec3(0.10, 0.20, 0.22));
    float sh = worldShadow(vWorldPos, vec3(0, 1, 0)) * planeShadow(vWorldPos, vec3(0, 1, 0));
    vec3 c = deep * (ambientLight(vec3(0, 1, 0)) * 0.8 + uSunColor.rgb * max(uSunDir.y, 0.0) * 0.3 * sh);
    c = mix(c, sky, fres);
    float glint = pow(max(dot(R, uSunDir.xyz), 0.0), 600.0) * 40.0;
    c += uSunColor.rgb * glint * sh;
    c = applyFog(c, vWorldPos);
    FragColor = vec4(finalColor(c), 1.0);
}
)GLSL";

const char* kSkyVS = R"GLSL(
out vec2 vNdc;
void main() {
    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2) * 2.0 - 1.0;
    vNdc = p;
    gl_Position = vec4(p, 0.9999, 1.0);
}
)GLSL";

const char* kSkyFS = R"GLSL(
in vec2 vNdc;
uniform mat4 uInvViewProj;
uniform sampler2D uNoise;
out vec4 FragColor;
void main() {
    vec4 w = uInvViewProj * vec4(vNdc, 1.0, 1.0);
    vec3 d = normalize(w.xyz / w.w - uCamPos.xyz);
    vec3 sun = uSunDir.xyz;
    float up = d.y;
    vec3 sky = mix(uSkyHorizon.rgb, uSkyZenith.rgb, pow(clamp(up, 0.0, 1.0), 0.45));
    // below the horizon fade into the haze colour
    sky = mix(sky, uFog.rgb * 0.9, smoothstep(0.0, -0.08, up));
    float cosA = dot(d, sun);
    // Mie halo and sun disc (0.53 deg)
    sky += uSunColor.rgb * (pow(max(cosA, 0.0), 900.0) * 1.5 + pow(max(cosA, 0.0), 10.0) * 0.06);
    float disc = smoothstep(cos(0.0050), cos(0.0043), cosA);
    sky = mix(sky, uSunColor.rgb * 12.0, disc);

    // Cumulus layer
    if (up > 0.01 && uMisc.z > 0.0) {
        float h = 1400.0 - uCamPos.y;
        float t = h / up;
        vec2 p = uCamPos.xz + d.xz * t + vec2(uMisc.w, uMisc.w * 0.3);
        float n1 = texture(uNoise, p / 9000.0).r;
        float n2 = texture(uNoise, p / 2300.0).g;
        float n3 = texture(uNoise, p / 600.0).b;
        float dens = n1 * 0.5 + n2 * 0.35 + n3 * 0.15;
        // The combined noise is roughly normal around 0.5 (sigma ~0.085): place the
        // threshold so that about uMisc.z of the sky is covered.
        float thr = 0.5 + 0.085 * (1.2 - 2.4 * uMisc.z);
        float cover = smoothstep(thr, thr + 0.06, dens);
        float fade = exp(-t / 22000.0);
        // Seen from below, thick parts of a cumulus are grey; thin edges glow in the sun.
        float thick = smoothstep(thr + 0.04, thr + 0.2, dens);
        float lit = mix(1.0, 0.55, thick) + 0.3 * pow(max(cosA, 0.0), 4.0) * (1.0 - thick);
        vec3 cloud = uSunColor.rgb * 0.30 * lit + mix(uSkyHorizon.rgb, uSkyZenith.rgb, 0.3) * 0.55;
        cloud = mix(cloud, uFog.rgb, 1.0 - fade);
        sky = mix(sky, cloud, cover * fade * 0.95);
    }
    FragColor = vec4(finalColor(sky), 1.0);
}
)GLSL";

const char* kDepthVS = R"GLSL(
layout(location = 0) in vec3 aPos;
uniform mat4 uLightVP;
uniform mat4 uModel;
void main() { gl_Position = uLightVP * uModel * vec4(aPos, 1.0); }
)GLSL";

const char* kDepthFS = R"GLSL(
uniform float uAlpha;
float hash12(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}
void main() {
    // Stochastic transparency: a spinning prop disc casts a faint shadow.
    if (uAlpha < 0.999 && hash12(gl_FragCoord.xy) > uAlpha) discard;
}
)GLSL";

}  // namespace vrc::shaders
