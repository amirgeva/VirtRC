#pragma once

#include "render/Mesh.h"
#include "sim/Airfield.h"
#include "sim/Atmosphere.h"

namespace vrc {

// Static meshes for an airfield: terrain, water and all objects (trees,
// bushes, buildings, windsock pole, pilot), plus the animated windsock.
class Scenery {
public:
    void build(const Airfield& field);

    Mesh terrain;
    Mesh water;
    Mesh objects;
    Mesh sock;

    bool hasWater() const { return !water.empty(); }

    // Pose of the windsock (its mesh points along +X) from the local wind.
    glm::mat4 sockTransform(const Atmosphere& atmo, double time) const;

private:
    glm::vec3 sockPivot_{0.0f};
    double sockAgl_ = 5.0;
};

}  // namespace vrc
