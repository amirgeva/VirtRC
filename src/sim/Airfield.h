// Airfields: terrain height field, ground surface types, runway, trees, bushes
// and buildings, plus collision queries used by the flight model.
#pragma once

#include "sim/Noise.h"

#include <glm/glm.hpp>
#include <string>
#include <vector>

namespace vrc {

enum class GroundType { Grass, MownGrass, Asphalt, Water };

enum class TreeKind { Deciduous, Conifer, Poplar };

struct Tree {
    glm::dvec3 pos;          // base of the trunk
    TreeKind kind = TreeKind::Deciduous;
    double height = 10.0;
    double canopyRadius = 3.0;
    double canopyBase = 2.5; // height where the foliage starts
    double trunkRadius = 0.25;
    float colorVar = 0.0f;   // -1..1 tint variation
    float rotation = 0.0f;
};

struct Bush {
    glm::dvec3 pos;
    double radius = 1.0;
    double height = 1.2;
    float colorVar = 0.0f;
};

enum class HouseStyle { Gable, Barn, Shed };

struct House {
    glm::dvec3 pos;          // centre of the footprint, on the ground
    double yaw = 0.0;        // rad, rotation about world Y
    double width = 10.0;     // along local X (ridge direction)
    double depth = 8.0;      // along local Z
    double wallHeight = 5.0;
    double roofHeight = 3.0;
    glm::vec3 wallColor{0.9f, 0.88f, 0.82f};
    glm::vec3 roofColor{0.5f, 0.15f, 0.1f};
    HouseStyle style = HouseStyle::Gable;
};

struct Runway {
    // Centred on the world origin, running along world X (headings 090/270).
    double halfLength = 50.0;
    double halfWidth = 5.0;
    bool paved = true;
};

struct Lake {
    bool present = false;
    glm::dvec2 center{0.0};
    glm::dvec2 radii{1.0};
    double waterLevel = 0.0;
};

struct WindSettings {
    double speed = 3.0;        // m/s at 10 m above ground
    double fromDeg = 270.0;    // direction the wind blows FROM (compass)
    double turbulence = 0.3;   // 0..1
    double gusts = 0.3;        // 0..1
    bool thermals = false;
};

enum class FieldKind { Meadow, Ridge, Lakeside };

class Airfield {
public:
    explicit Airfield(FieldKind kind);

    FieldKind kind() const { return kind_; }
    const std::string& name() const { return name_; }
    const std::string& description() const { return description_; }

    // Smooth terrain height (rendering and physics share it).
    double terrainHeight(double x, double z) const;
    glm::dvec3 terrainNormal(double x, double z) const;

    // Height of the surface the aircraft touches: terrain, water surface, plus
    // small bumps on grass.
    double surfaceHeight(double x, double z) const;
    GroundType groundType(double x, double z) const;

    double rollingResistance(GroundType t) const;
    double lateralFriction(GroundType t) const;

    // True if the point is inside a tree, bush, building or the windsock pole.
    bool collides(const glm::dvec3& p, std::string* what) const;

    const std::vector<Tree>& trees() const { return trees_; }
    const std::vector<Bush>& bushes() const { return bushes_; }
    const std::vector<House>& houses() const { return houses_; }
    const Runway& runway() const { return runway_; }
    const Lake& lake() const { return lake_; }

    glm::dvec3 pilotEye() const { return pilotEye_; }
    glm::dvec3 windsockBase() const { return windsock_; }
    double windsockHeight() const { return 5.0; }
    double elevation() const { return elevation_; }
    const WindSettings& defaultWind() const { return defaultWind_; }

    // Mown area around the runway (half extents in X and Z), for rendering.
    glm::dvec2 mownHalfExtent() const { return mown_; }

    static std::vector<std::pair<FieldKind, std::string>> list();

private:
    double naturalHeight(double x, double z) const;
    double flatMask(double x, double z) const;
    bool inApproachCorridor(double x, double z, double margin) const;
    bool nearHouse(double x, double z, double margin) const;
    bool inLake(double x, double z, double margin) const;
    void placeScenery();
    void addTree(Rng& rng, glm::dvec2 p, TreeKind kind, double scale = 1.0);
    void addBush(Rng& rng, glm::dvec2 p, double scale = 1.0);

    FieldKind kind_;
    std::string name_, description_;
    Noise noise_;
    Runway runway_;
    Lake lake_;
    glm::dvec2 flatHalf_{110.0, 60.0};
    double flatBlend_ = 80.0;
    glm::dvec2 mown_{75.0, 32.0};
    glm::dvec3 pilotEye_{0.0, 1.7, 20.0};
    glm::dvec3 windsock_{-38.0, 0.0, 28.0};
    double elevation_ = 50.0;
    WindSettings defaultWind_;
    std::vector<Tree> trees_;
    std::vector<Bush> bushes_;
    std::vector<House> houses_;
};

}  // namespace vrc
