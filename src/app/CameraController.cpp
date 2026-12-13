#include "app/CameraController.h"

#include "sim/MathUtil.h"

#include <glm/gtc/matrix_transform.hpp>
#include <cmath>

namespace vrc {

const char* cameraModeName(CameraMode m) {
    switch (m) {
        case CameraMode::Pilot: return "Pilot view";
        case CameraMode::Chase: return "Chase view";
        case CameraMode::Cockpit: return "FPV (onboard)";
        case CameraMode::Orbit: return "Orbit";
        default: return "";
    }
}

void CameraController::reset(const Aircraft& ac, const Airfield& field) {
    eye_ = field.pilotEye();
    look_ = ac.position;
    chaseVel_ = glm::dvec3(0.0);
    const glm::dvec3 fwd = glm::mat3_cast(ac.orientation) * glm::dvec3(1, 0, 0);
    if (mode_ == CameraMode::Chase) eye_ = ac.position - glm::normalize(glm::dvec3(fwd.x, 0, fwd.z)) * 5.0 + glm::dvec3(0, 1.5, 0);
}

glm::mat4 CameraController::projection(float aspect) const {
    return glm::perspective(glm::radians(fov_), aspect, near_, 14000.0f);
}

void CameraController::update(double dt, const Aircraft& ac, const Airfield& field, Settings& s, glm::vec2 drag,
                              float wheel) {
    const glm::dmat3 R = glm::mat3_cast(ac.orientation);
    const double span = ac.def().wingSpan();
    const glm::dvec3 pos = ac.position;
    const double a = 1.0 - std::exp(-dt / 0.06);

    switch (mode_) {
        case CameraMode::Pilot: {
            eye_ = field.pilotEye();
            look_ += (pos - look_) * a;
            const double dist = std::max(glm::length(pos - eye_), 1.0);
            if (wheel != 0.0f) s.zoom = clampv(s.zoom * std::pow(1.15f, wheel), 0.4f, 4.0f);
            // Base view: the chosen field of view, narrowed or widened by the mouse wheel.
            const double base = clampv(static_cast<double>(s.fov) / s.zoom, 8.0, 110.0);
            double target = base;
            if (s.autoZoom) {
                // Zoom in as the model flies away. The full amount would keep it
                // about 1/7 of the screen tall; blend towards that geometrically.
                const double full = std::min(rad2deg(2.0 * std::atan(span * 7.0 / (2.0 * dist))), base);
                target = base * std::pow(full / base, clampv(static_cast<double>(s.autoZoomAmount), 0.0, 1.0));
            }
            fov_ += (static_cast<float>(target) - fov_) * static_cast<float>(1.0 - std::exp(-dt / 0.35));
            near_ = 0.3f;
            // Keep the horizon in view for a ground reference: aim between the
            // model and the horizon, so the model sits off-centre (up to about
            // half way to the frame edge) while the horizon stays on screen.
            const glm::dvec3 to = look_ - eye_;
            const double horiz = std::max(std::hypot(to.x, to.z), 1e-6);
            const double elev = std::atan2(to.y, horiz);
            const double halfFov = deg2rad(static_cast<double>(fov_)) * 0.5;
            const double pitch = clampv(elev - clampv(elev * 0.5, -0.55 * halfFov, 0.55 * halfFov), -1.5, 1.5);
            const glm::dvec3 fwd(std::cos(pitch) * to.x / horiz, std::sin(pitch), std::cos(pitch) * to.z / horiz);
            view_ = glm::lookAt(glm::vec3(eye_), glm::vec3(eye_ + fwd), glm::vec3(0, 1, 0));
            break;
        }
        case CameraMode::Chase: {
            glm::dvec3 dir(ac.velocity.x, 0.0, ac.velocity.z);
            if (glm::length(dir) < 3.0) {
                const glm::dvec3 f = R * glm::dvec3(1, 0, 0);
                dir = glm::dvec3(f.x, 0.0, f.z);
            }
            if (glm::length(dir) < 1e-6) dir = glm::dvec3(0, 0, -1);
            dir = glm::normalize(dir);
            if (wheel != 0.0f) s.zoom = clampv(s.zoom * std::pow(1.15f, wheel), 0.4f, 4.0f);
            const double back = (span * 2.2 + 1.5) / s.zoom;
            glm::dvec3 target = pos - dir * back + glm::dvec3(0.0, 0.35 * back, 0.0);
            const double groundY = field.terrainHeight(target.x, target.z) + 0.4;
            target.y = std::max(target.y, groundY);
            // critically damped spring
            const double w = 6.0;
            const glm::dvec3 acc = (target - eye_) * (w * w) - chaseVel_ * (2.0 * w);
            chaseVel_ += acc * dt;
            eye_ += chaseVel_ * dt;
            eye_.y = std::max(eye_.y, field.terrainHeight(eye_.x, eye_.z) + 0.3);
            look_ += (pos - look_) * (1.0 - std::exp(-dt / 0.03));
            fov_ = s.fov;
            near_ = 0.1f;
            view_ = glm::lookAt(glm::vec3(eye_), glm::vec3(look_), glm::vec3(0, 1, 0));
            break;
        }
        case CameraMode::Cockpit: {
            eye_ = pos + R * ac.def().fpvCamera;
            const glm::dvec3 f = R * glm::dvec3(1, 0, 0);
            const glm::dvec3 u = R * glm::dvec3(0, 1, 0);
            look_ = pos;
            fov_ = 95.0f;
            near_ = 0.03f;
            view_ = glm::lookAt(glm::vec3(eye_), glm::vec3(eye_ + f), glm::vec3(u));
            break;
        }
        case CameraMode::Orbit: {
            orbitYaw_ -= drag.x * 0.006;
            orbitPitch_ = clampv(orbitPitch_ + drag.y * 0.006, -1.4, 1.4);
            if (wheel != 0.0f) orbitDist_ = clampv(orbitDist_ * std::pow(0.88, static_cast<double>(wheel)), span * 0.8, 200.0);
            const glm::dvec3 off(std::cos(orbitPitch_) * std::cos(orbitYaw_), std::sin(orbitPitch_),
                                 std::cos(orbitPitch_) * std::sin(orbitYaw_));
            eye_ = pos + off * orbitDist_;
            eye_.y = std::max(eye_.y, field.terrainHeight(eye_.x, eye_.z) + 0.2);
            look_ = pos;
            fov_ = s.fov;
            near_ = 0.05f;
            view_ = glm::lookAt(glm::vec3(eye_), glm::vec3(pos), glm::vec3(0, 1, 0));
            break;
        }
        default: break;
    }
}

}  // namespace vrc
