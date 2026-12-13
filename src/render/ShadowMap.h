#pragma once

#include "render/GL.h"

#include <glm/glm.hpp>

namespace vrc {

// Depth-only render target for directional (sun) shadows. The depth texture
// is exposed through two sampler objects: one with hardware depth comparison
// (filtered PCF lookups) and one returning raw depth (PCSS blocker search).
class ShadowMap {
public:
    ShadowMap() = default;
    ~ShadowMap();
    ShadowMap(const ShadowMap&) = delete;
    ShadowMap& operator=(const ShadowMap&) = delete;

    bool create(int resolution);
    int resolution() const { return res_; }

    // Sets up an orthographic light camera looking along -sunDir, centred on
    // 'center', covering +-halfSize sideways and [-nearDist, farDist] along the light.
    void setup(const glm::vec3& center, const glm::vec3& sunDir, float halfSize, float nearDist, float farDist);
    const glm::mat4& lightViewProj() const { return viewProj_; }
    glm::mat4 textureMatrix() const;  // world -> [0,1]^3
    float halfSize() const { return halfSize_; }
    float depthRange() const { return depthRange_; }
    float texelSize() const { return 2.0f * halfSize_ / res_; }

    void begin();  // binds the FBO and viewport, clears depth
    void end(int screenW, int screenH);

    void bindCompare(GLuint unit) const;
    void bindRaw(GLuint unit) const;

private:
    GLuint fbo_ = 0, tex_ = 0, samplerCmp_ = 0, samplerRaw_ = 0;
    int res_ = 0;
    glm::mat4 viewProj_{1.0f};
    float halfSize_ = 1.0f, depthRange_ = 1.0f;
};

}  // namespace vrc
