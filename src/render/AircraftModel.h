// Procedural 3D model of an aircraft, generated from the same AircraftDef the
// flight model uses: airfoil-section wings and tail with separately hinged
// control surfaces, a lofted fuselage, canopy, spinner and prop, and wheels.
#pragma once

#include "render/Mesh.h"
#include "sim/Aircraft.h"

#include <functional>
#include <vector>

namespace vrc {

class AircraftModel {
public:
    using DrawFn = std::function<void(const Mesh&, const glm::mat4&)>;

    void build(const AircraftDef& def);

    // All opaque parts, posed for the aircraft's current state.
    void drawOpaque(const Aircraft& ac, const glm::mat4& bodyToWorld, const DrawFn& fn) const;
    // The blurred prop disc (transparent). Returns false if it should not be drawn.
    bool propDisc(const Aircraft& ac, const glm::mat4& bodyToWorld, glm::mat4& model, float& opacity) const;
    const Mesh& discMesh() const { return disc_; }

    float boundingRadius() const { return radius_; }

private:
    struct ControlPart {
        Mesh mesh;
        int surface = 0;
        bool left = false;
        glm::vec3 hinge{0.0f};
        glm::vec3 axis{0, 0, 1};
    };

    AircraftDef def_;
    Mesh body_, blade_, spinner_, disc_, strut_, skid_;
    std::vector<ControlPart> controls_;
    std::vector<Mesh> wheels_;
    float radius_ = 1.0f;
};

}  // namespace vrc
