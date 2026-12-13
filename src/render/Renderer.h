#pragma once

#include "render/AircraftModel.h"
#include "render/Scenery.h"
#include "render/Shader.h"
#include "render/ShadowMap.h"
#include "sim/Aircraft.h"
#include "sim/Airfield.h"
#include "sim/Atmosphere.h"

#include <glm/glm.hpp>
#include <memory>
#include <string>

namespace vrc {

struct SunState {
    glm::vec3 dir{0.4f, 0.7f, 0.5f};  // towards the sun (unit)
    float elevation = 0.8f;           // rad
};

// Sun position for a local solar time (hours) at mid latitude in early summer.
SunState sunForTime(double hours);

struct RenderParams {
    glm::mat4 view{1.0f};
    glm::mat4 proj{1.0f};
    glm::vec3 camPos{0.0f};
    int width = 1280, height = 720;
    double time = 0.0;           // simulation time (s), animates water/clouds/windsock
    double timeOfDay = 14.5;     // hours
    float cloudCover = 0.35f;    // 0..1
    bool shadows = true;
    const Aircraft* aircraft = nullptr;
    const Atmosphere* atmosphere = nullptr;
    bool hideAircraft = false;   // e.g. cockpit view
    float propDiscOpacity = 1.0f;  // onboard cameras see the spinning prop only faintly
};

class Renderer {
public:
    bool init(int planeShadowRes = 2048, int worldShadowRes = 4096);
    void setAirfield(const Airfield& field);
    void setAircraft(const AircraftDef& def);
    void render(const RenderParams& p);
    bool saveScreenshot(const std::string& path, int w, int h);

private:
    void updateFrameBlock(const RenderParams& p, const SunState& sun);
    void renderWorldShadow(const SunState& sun);
    void renderPlaneShadow(const RenderParams& p, const SunState& sun, const glm::mat4& bodyToWorld);
    void bindShadowTextures();
    void setObjectMaterial(Shader& s, float spec, float shininess, int alphaMode, bool twoSided, bool receive);

    Shader object_, terrain_, water_, sky_, depth_;
    GLuint frameUbo_ = 0, emptyVao_ = 0, noiseTex_ = 0;
    ShadowMap worldShadow_, planeShadow_;
    Scenery scenery_;
    AircraftModel aircraftModel_;
    const Airfield* field_ = nullptr;
    bool worldShadowDirty_ = true;
    float lastSunElevation_ = -10.0f;
    glm::vec3 lastSunDir_{0.0f};
    bool planeShadowValid_ = false;
};

}  // namespace vrc
