#pragma once

#include "app/Settings.h"
#include "sim/Aircraft.h"
#include "sim/Airfield.h"

#include <glm/glm.hpp>

namespace vrc {

enum class CameraMode { Pilot = 0, Chase, Cockpit, Orbit, Count };

const char* cameraModeName(CameraMode m);

class CameraController {
public:
    void reset(const Aircraft& ac, const Airfield& field);
    void update(double dt, const Aircraft& ac, const Airfield& field, Settings& s, glm::vec2 mouseDrag, float wheel);

    CameraMode mode() const { return mode_; }
    void setMode(CameraMode m) { mode_ = m; }
    void cycle() { mode_ = static_cast<CameraMode>((static_cast<int>(mode_) + 1) % static_cast<int>(CameraMode::Count)); }

    glm::mat4 view() const { return view_; }
    glm::mat4 projection(float aspect) const;
    glm::vec3 eye() const { return glm::vec3(eye_); }
    float fovDegrees() const { return fov_; }

private:
    CameraMode mode_ = CameraMode::Pilot;
    glm::dvec3 eye_{0.0}, look_{0.0, 0.0, -1.0}, chaseVel_{0.0};
    glm::mat4 view_{1.0f};
    float fov_ = 50.0f, near_ = 0.3f;
    double orbitYaw_ = 0.6, orbitPitch_ = 0.25, orbitDist_ = 5.0;
};

}  // namespace vrc
