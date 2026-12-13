#include "render/ShadowMap.h"

#include <glm/gtc/matrix_transform.hpp>
#include <cstdio>

namespace vrc {

ShadowMap::~ShadowMap() {
    if (samplerCmp_) glDeleteSamplers(1, &samplerCmp_);
    if (samplerRaw_) glDeleteSamplers(1, &samplerRaw_);
    if (tex_) glDeleteTextures(1, &tex_);
    if (fbo_) glDeleteFramebuffers(1, &fbo_);
}

bool ShadowMap::create(int resolution) {
    res_ = resolution;
    glGenTextures(1, &tex_);
    glBindTexture(GL_TEXTURE_2D, tex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, res_, res_, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    glGenFramebuffers(1, &fbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, tex_, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    const bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (!ok) {
        std::fprintf(stderr, "Shadow map framebuffer incomplete\n");
        return false;
    }

    glGenSamplers(1, &samplerCmp_);
    glSamplerParameteri(samplerCmp_, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glSamplerParameteri(samplerCmp_, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glSamplerParameteri(samplerCmp_, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glSamplerParameteri(samplerCmp_, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glSamplerParameteri(samplerCmp_, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glSamplerParameteri(samplerCmp_, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);

    glGenSamplers(1, &samplerRaw_);
    glSamplerParameteri(samplerRaw_, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glSamplerParameteri(samplerRaw_, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glSamplerParameteri(samplerRaw_, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glSamplerParameteri(samplerRaw_, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glSamplerParameteri(samplerRaw_, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    return true;
}

void ShadowMap::setup(const glm::vec3& center, const glm::vec3& sunDir, float halfSize, float nearDist,
                      float farDist) {
    halfSize_ = halfSize;
    depthRange_ = nearDist + farDist;
    const glm::vec3 eye = center + sunDir * nearDist;
    glm::vec3 up = std::fabs(sunDir.y) > 0.95f ? glm::vec3(0, 0, -1) : glm::vec3(0, 1, 0);
    glm::mat4 view = glm::lookAt(eye, center, up);
    glm::mat4 proj = glm::ortho(-halfSize, halfSize, -halfSize, halfSize, 0.0f, depthRange_);
    // Snap the light camera to whole texels so static shadows don't shimmer.
    glm::mat4 vp = proj * view;
    glm::vec4 origin = vp * glm::vec4(0, 0, 0, 1);
    float texelsPerUnit = res_ * 0.5f;
    glm::vec2 o(origin.x * texelsPerUnit, origin.y * texelsPerUnit);
    glm::vec2 rounded(std::round(o.x), std::round(o.y));
    glm::vec2 offset = (rounded - o) / texelsPerUnit;
    proj[3][0] += offset.x;
    proj[3][1] += offset.y;
    viewProj_ = proj * view;
}

glm::mat4 ShadowMap::textureMatrix() const {
    glm::mat4 bias(0.5f);
    bias[3] = glm::vec4(0.5f, 0.5f, 0.5f, 1.0f);
    return bias * viewProj_;
}

void ShadowMap::begin() {
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glViewport(0, 0, res_, res_);
    glClear(GL_DEPTH_BUFFER_BIT);
}

void ShadowMap::end(int screenW, int screenH) {
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, screenW, screenH);
}

void ShadowMap::bindCompare(GLuint unit) const {
    glActiveTexture(GL_TEXTURE0 + unit);
    glBindTexture(GL_TEXTURE_2D, tex_);
    glBindSampler(unit, samplerCmp_);
}

void ShadowMap::bindRaw(GLuint unit) const {
    glActiveTexture(GL_TEXTURE0 + unit);
    glBindTexture(GL_TEXTURE_2D, tex_);
    glBindSampler(unit, samplerRaw_);
}

}  // namespace vrc
