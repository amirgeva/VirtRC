#include "render/Renderer.h"

#include "render/Shaders.h"
#include "render/Textures.h"
#include "sim/MathUtil.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <cmath>
#include <cstdio>
#include <vector>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

namespace vrc {

namespace {

constexpr GLuint kFrameBinding = 0;
constexpr GLuint kUnitNoise = 0, kUnitWorldShadow = 1, kUnitPlaneShadow = 2, kUnitPlaneDepth = 3;
constexpr float kSunTanRadius = 0.004654f;  // tan(0.2666 deg): the sun's angular radius

struct FrameBlock {
    glm::mat4 viewProj;
    glm::mat4 worldShadow;
    glm::mat4 planeShadow;
    glm::vec4 camPos;
    glm::vec4 sunDir;
    glm::vec4 sunColor;
    glm::vec4 skyZenith;
    glm::vec4 skyHorizon;
    glm::vec4 groundAmbient;
    glm::vec4 fog;
    glm::vec4 shadowWorld;
    glm::vec4 shadowPlane;
    glm::vec4 misc;
};

glm::vec3 mix3(const glm::vec3& a, const glm::vec3& b, float t) { return a + (b - a) * t; }

}  // namespace

SunState sunForTime(double hours) {
    const double lat = deg2rad(46.0), decl = deg2rad(18.0);
    const double h = deg2rad((hours - 12.0) * 15.0);
    const double el = std::asin(std::sin(lat) * std::sin(decl) + std::cos(lat) * std::cos(decl) * std::cos(h));
    const double azS = std::atan2(std::sin(h), std::cos(h) * std::sin(lat) - std::tan(decl) * std::cos(lat));
    const double az = azS + kPi;  // from north, clockwise
    SunState s;
    s.elevation = static_cast<float>(el);
    s.dir = glm::normalize(glm::vec3(static_cast<float>(std::sin(az) * std::cos(el)), static_cast<float>(std::sin(el)),
                                     static_cast<float>(-std::cos(az) * std::cos(el))));
    return s;
}

bool Renderer::init(int planeShadowRes, int worldShadowRes) {
    using namespace shaders;
    bool ok = true;
    ok &= object_.build("object", {kFrame, kObjectVS}, {kFrame, kCommon, kObjectFS});
    ok &= terrain_.build("terrain", {kFrame, kObjectVS}, {kFrame, kCommon, kTerrainFS});
    ok &= water_.build("water", {kFrame, kObjectVS}, {kFrame, kCommon, kWaterFS});
    ok &= sky_.build("sky", {kFrame, kSkyVS}, {kFrame, kCommon, kSkyFS});
    ok &= depth_.build("depth", {kDepthVS}, {kDepthFS});
    if (!ok) return false;

    for (Shader* s : {&object_, &terrain_, &water_, &sky_}) {
        s->bindFrameBlock(kFrameBinding);
        s->use();
        s->set("uNoise", static_cast<int>(kUnitNoise));
        s->set("uWorldShadow", static_cast<int>(kUnitWorldShadow));
        s->set("uPlaneShadow", static_cast<int>(kUnitPlaneShadow));
        s->set("uPlaneDepth", static_cast<int>(kUnitPlaneDepth));
    }
    glGenBuffers(1, &frameUbo_);
    glBindBuffer(GL_UNIFORM_BUFFER, frameUbo_);
    glBufferData(GL_UNIFORM_BUFFER, sizeof(FrameBlock), nullptr, GL_DYNAMIC_DRAW);
    glBindBufferBase(GL_UNIFORM_BUFFER, kFrameBinding, frameUbo_);
    glGenVertexArrays(1, &emptyVao_);
    noiseTex_ = createNoiseTexture(512);
    ok &= worldShadow_.create(worldShadowRes);
    ok &= planeShadow_.create(planeShadowRes);
    return ok;
}

void Renderer::setAirfield(const Airfield& field) {
    field_ = &field;
    scenery_.build(field);
    worldShadowDirty_ = true;
}

void Renderer::setAircraft(const AircraftDef& def) { aircraftModel_.build(def); }

void Renderer::setObjectMaterial(Shader& s, float spec, float shininess, int alphaMode, bool twoSided, bool receive) {
    s.set("uMaterial", glm::vec2(spec, shininess));
    s.set("uAlphaMode", alphaMode);
    s.set("uTwoSided", twoSided ? 1 : 0);
    s.set("uReceiveShadows", receive ? 1 : 0);
    s.set("uTint", glm::vec4(1.0f));
}

void Renderer::renderWorldShadow(const SunState& sun) {
    worldShadow_.setup(glm::vec3(0.0f), sun.dir, 380.0f, 900.0f, 900.0f);
    worldShadow_.begin();
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.5f, 3.0f);
    depth_.use();
    depth_.set("uLightVP", worldShadow_.lightViewProj());
    depth_.set("uModel", glm::mat4(1.0f));
    depth_.set("uAlpha", 1.0f);
    scenery_.terrain.draw();
    scenery_.objects.draw();
    glDisable(GL_POLYGON_OFFSET_FILL);
}

void Renderer::renderPlaneShadow(const RenderParams& p, const SunState& sun, const glm::mat4& bodyToWorld) {
    const float r = aircraftModel_.boundingRadius();
    planeShadow_.setup(glm::vec3(p.aircraft->position), sun.dir, r, r + 2.0f, 800.0f);
    planeShadow_.begin();
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.2f, 2.0f);
    depth_.use();
    depth_.set("uLightVP", planeShadow_.lightViewProj());
    depth_.set("uAlpha", 1.0f);
    aircraftModel_.drawOpaque(*p.aircraft, bodyToWorld, [&](const Mesh& m, const glm::mat4& model) {
        depth_.set("uModel", model);
        m.draw();
    });
    glm::mat4 discModel;
    float opacity = 0.0f;
    if (aircraftModel_.propDisc(*p.aircraft, bodyToWorld, discModel, opacity)) {
        depth_.set("uModel", discModel);
        depth_.set("uAlpha", 0.3f * opacity);
        aircraftModel_.discMesh().draw();
    }
    glDisable(GL_POLYGON_OFFSET_FILL);
    planeShadowValid_ = true;
}

void Renderer::updateFrameBlock(const RenderParams& p, const SunState& sun) {
    FrameBlock fb{};
    fb.viewProj = p.proj * p.view;
    fb.worldShadow = worldShadow_.textureMatrix();
    fb.planeShadow = planeShadow_.textureMatrix();
    fb.camPos = glm::vec4(p.camPos, static_cast<float>(p.time));
    fb.sunDir = glm::vec4(sun.dir, 0.0f);

    const float e = sun.elevation;
    const float day = static_cast<float>(smoothstep(-0.05, 0.3, e));
    const float high = static_cast<float>(smoothstep(0.05, 0.6, e));
    const glm::vec3 sunCol = mix3(glm::vec3(1.0f, 0.52f, 0.28f), glm::vec3(1.0f, 0.96f, 0.9f), high) *
                             (3.1f * static_cast<float>(smoothstep(-0.03, 0.15, e)));
    const glm::vec3 zenith = mix3(glm::vec3(0.02f, 0.03f, 0.08f), glm::vec3(0.11f, 0.26f, 0.66f), day);
    const glm::vec3 horizon = mix3(glm::vec3(0.75f, 0.48f, 0.32f), glm::vec3(0.60f, 0.72f, 0.90f), high) * (0.15f + 0.85f * day);
    fb.sunColor = glm::vec4(sunCol, 0.0f);
    fb.skyZenith = glm::vec4(zenith, 0.0f);
    fb.skyHorizon = glm::vec4(horizon, 0.0f);
    fb.groundAmbient = glm::vec4(glm::vec3(0.30f, 0.29f, 0.22f) * (0.1f + 0.4f * day), 0.0f);
    fb.fog = glm::vec4(horizon * 0.92f, 0.00022f);
    fb.shadowWorld = glm::vec4(worldShadow_.texelSize(), worldShadow_.depthRange(),
                               static_cast<float>(worldShadow_.resolution()), p.shadows ? 1.0f : 0.0f);
    const bool planeSh = p.shadows && planeShadowValid_ && p.aircraft != nullptr;
    fb.shadowPlane = glm::vec4(planeShadow_.texelSize(), planeShadow_.depthRange(),
                               static_cast<float>(planeShadow_.resolution()), planeSh ? planeShadow_.halfSize() : 0.0f);
    float windPhase = 0.0f;
    if (p.atmosphere) {
        const glm::dvec3 d = p.atmosphere->meanDirection();
        windPhase = static_cast<float>(p.time * (2.0 + p.atmosphere->meanSpeed()) * (d.x + 0.2));
    }
    fb.misc = glm::vec4(kSunTanRadius, 1.0f, p.cloudCover, windPhase);
    glBindBuffer(GL_UNIFORM_BUFFER, frameUbo_);
    glBufferSubData(GL_UNIFORM_BUFFER, 0, sizeof(FrameBlock), &fb);
}

void Renderer::bindShadowTextures() {
    glActiveTexture(GL_TEXTURE0 + kUnitNoise);
    glBindTexture(GL_TEXTURE_2D, noiseTex_);
    glBindSampler(kUnitNoise, 0);
    worldShadow_.bindCompare(kUnitWorldShadow);
    planeShadow_.bindCompare(kUnitPlaneShadow);
    planeShadow_.bindRaw(kUnitPlaneDepth);
}

void Renderer::render(const RenderParams& p) {
    const SunState sun = sunForTime(p.timeOfDay);
    if (glm::length(sun.dir - lastSunDir_) > 1e-4f) {
        lastSunDir_ = sun.dir;
        worldShadowDirty_ = true;
    }
    // Unbind shadow textures before rendering into them.
    for (GLuint u : {kUnitWorldShadow, kUnitPlaneShadow, kUnitPlaneDepth}) {
        glActiveTexture(GL_TEXTURE0 + u);
        glBindTexture(GL_TEXTURE_2D, 0);
    }
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    if (worldShadowDirty_ && field_) {
        renderWorldShadow(sun);
        worldShadowDirty_ = false;
    }
    glm::mat4 bodyToWorld(1.0f);
    if (p.aircraft) {
        bodyToWorld = glm::translate(glm::mat4(1.0f), glm::vec3(p.aircraft->position)) *
                      glm::mat4_cast(glm::quat(p.aircraft->orientation));
        if (p.shadows) renderPlaneShadow(p, sun, bodyToWorld);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, p.width, p.height);

    updateFrameBlock(p, sun);
    bindShadowTextures();

    glClearColor(0.6f, 0.7f, 0.85f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // Sky
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    sky_.use();
    sky_.set("uInvViewProj", glm::inverse(p.proj * p.view));
    glBindVertexArray(emptyVao_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LEQUAL);

    if (field_) {
        terrain_.use();
        terrain_.set("uModel", glm::mat4(1.0f));
        terrain_.set("uNormalMat", glm::mat3(1.0f));
        const Runway& rw = field_->runway();
        terrain_.set("uRunway", glm::vec4(static_cast<float>(rw.halfLength), static_cast<float>(rw.halfWidth),
                                          rw.paved ? 1.0f : 0.0f, 0.0f));
        const glm::dvec2 mown = field_->mownHalfExtent();
        terrain_.set("uMown", glm::vec4(static_cast<float>(mown.x), static_cast<float>(mown.y), 0.0f, 0.0f));
        const Lake& lk = field_->lake();
        terrain_.set("uLake", glm::vec4(static_cast<float>(lk.center.x), static_cast<float>(lk.center.y),
                                        static_cast<float>(lk.radii.x), static_cast<float>(lk.radii.y)));
        terrain_.set("uLakeInfo", glm::vec4(static_cast<float>(lk.waterLevel), lk.present ? 1.0f : 0.0f, 0.0f, 0.0f));
        scenery_.terrain.draw();

        if (scenery_.hasWater()) {
            water_.use();
            water_.set("uModel", glm::mat4(1.0f));
            water_.set("uNormalMat", glm::mat3(1.0f));
            scenery_.water.draw();
        }

        object_.use();
        setObjectMaterial(object_, 0.12f, 18.0f, 0, false, true);
        object_.set("uModel", glm::mat4(1.0f));
        object_.set("uNormalMat", glm::mat3(1.0f));
        scenery_.objects.draw();

        if (p.atmosphere) {
            const glm::mat4 sm = scenery_.sockTransform(*p.atmosphere, p.time);
            object_.set("uModel", sm);
            object_.set("uNormalMat", glm::mat3(glm::transpose(glm::inverse(sm))));
            object_.set("uTwoSided", 1);
            scenery_.sock.draw();
            object_.set("uTwoSided", 0);
        }
    }

    if (p.aircraft && !p.hideAircraft) {
        object_.use();
        setObjectMaterial(object_, 0.9f, 70.0f, 0, false, true);
        aircraftModel_.drawOpaque(*p.aircraft, bodyToWorld, [&](const Mesh& m, const glm::mat4& model) {
            object_.set("uModel", model);
            object_.set("uNormalMat", glm::mat3(glm::transpose(glm::inverse(model))));
            m.draw();
        });
        glm::mat4 discModel;
        float opacity = 0.0f;
        if (aircraftModel_.propDisc(*p.aircraft, bodyToWorld, discModel, opacity)) {
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_FALSE);
            setObjectMaterial(object_, 0.3f, 20.0f, 1, true, true);
            object_.set("uTint", glm::vec4(1.0f, 1.0f, 1.0f, opacity * p.propDiscOpacity));
            object_.set("uModel", discModel);
            object_.set("uNormalMat", glm::mat3(glm::transpose(glm::inverse(discModel))));
            aircraftModel_.discMesh().draw();
            glDepthMask(GL_TRUE);
            glDisable(GL_BLEND);
        }
    }
    glBindVertexArray(0);
    glDepthFunc(GL_LESS);
}

bool Renderer::saveScreenshot(const std::string& path, int w, int h) {
    std::vector<unsigned char> px(static_cast<size_t>(w * h * 3));
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
    std::vector<unsigned char> flipped(px.size());
    for (int y = 0; y < h; ++y)
        std::copy(px.begin() + static_cast<long>(y) * w * 3, px.begin() + static_cast<long>(y + 1) * w * 3,
                  flipped.begin() + static_cast<long>(h - 1 - y) * w * 3);
    return stbi_write_png(path.c_str(), w, h, 3, flipped.data(), w * 3) != 0;
}

}  // namespace vrc
