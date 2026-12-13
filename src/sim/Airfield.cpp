#include "sim/Airfield.h"

#include "sim/MathUtil.h"

#include <cmath>

namespace vrc {

std::vector<std::pair<FieldKind, std::string>> Airfield::list() {
    return {{FieldKind::Meadow, "Green Meadow"},
            {FieldKind::Ridge, "Ridge Top"},
            {FieldKind::Lakeside, "Lakeside"}};
}

Airfield::Airfield(FieldKind kind) : kind_(kind), noise_(static_cast<uint32_t>(kind) * 7919 + 17) {
    switch (kind) {
        case FieldKind::Meadow:
            name_ = "Green Meadow";
            description_ =
                "Flat farmland club field with a paved 100 m runway, a farmhouse, a barn and a "
                "row of poplars. Light westerly breeze.";
            runway_.paved = true;
            elevation_ = 60.0;
            defaultWind_ = {3.0, 255.0, 0.25, 0.2, false};
            flatHalf_ = {110.0, 60.0};
            flatBlend_ = 80.0;
            break;
        case FieldKind::Ridge:
            name_ = "Ridge Top";
            description_ =
                "Grass strip on a hilltop plateau, 600 m up. The ground falls away steeply to "
                "the north: with a northerly wind the slope gives ridge lift. Gusty, with "
                "thermals.";
            runway_.paved = false;
            runway_.halfWidth = 6.0;
            elevation_ = 600.0;
            defaultWind_ = {6.0, 350.0, 0.45, 0.4, true};
            flatHalf_ = {100.0, 36.0};
            flatBlend_ = 30.0;
            mown_ = {70.0, 28.0};
            break;
        case FieldKind::Lakeside:
            name_ = "Lakeside";
            description_ =
                "Mown grass runway beside a lake, with cottages and willows along the shore. "
                "A crosswind from the south-west makes landings interesting.";
            runway_.paved = false;
            runway_.halfWidth = 6.0;
            elevation_ = 120.0;
            defaultWind_ = {4.0, 210.0, 0.3, 0.3, false};
            lake_.present = true;
            lake_.center = {40.0, -100.0};
            lake_.radii = {125.0, 48.0};
            lake_.waterLevel = -0.6;
            flatHalf_ = {110.0, 45.0};
            flatBlend_ = 60.0;
            break;
    }
    placeScenery();
}

double Airfield::flatMask(double x, double z) const {
    const double dx = std::max(std::fabs(x) - flatHalf_.x, 0.0);
    const double dz = std::max(std::fabs(z) - flatHalf_.y, 0.0);
    const double d = std::sqrt(dx * dx + dz * dz);
    return 1.0 - smoothstep(0.0, flatBlend_, d);
}

double Airfield::naturalHeight(double x, double z) const {
    const double r = std::sqrt(x * x + z * z);
    const double farHills =
        smoothstep(450.0, 1600.0, r) * (35.0 + 55.0 * noise_.fbm(x / 900.0 + 3.1, z / 900.0, 4));
    switch (kind_) {
        case FieldKind::Meadow: {
            double h = 1.3 * noise_.fbm(x / 90.0, z / 90.0, 4) + 3.5 * noise_.fbm(x / 320.0 + 5.0, z / 320.0, 3);
            return h + farHills;
        }
        case FieldKind::Ridge: {
            const double edgeZ = -46.0 + 10.0 * std::sin(x / 70.0) + 5.0 * std::sin(x / 23.0 + 1.0);
            const double d = edgeZ - z;  // > 0 north of the edge
            double h = 0.8 * noise_.fbm(x / 60.0, z / 60.0, 3);
            if (d > 0.0) {
                h -= 85.0 * (1.0 - std::exp(-d / 55.0));
                h += 8.0 * noise_.fbm(x / 140.0, z / 140.0, 4) * smoothstep(0.0, 80.0, d);
            }
            // Gentle rise behind the pilots
            h += std::max(0.0, z - 70.0) * 0.06 + 4.0 * noise_.fbm(x / 200.0 + 9.0, z / 200.0, 3) * smoothstep(60.0, 200.0, z);
            const double mountains =
                smoothstep(700.0, 2000.0, r) * (90.0 + 140.0 * noise_.fbm(x / 1100.0, z / 1100.0 + 2.0, 5));
            return h + mountains;
        }
        case FieldKind::Lakeside: {
            double h = 1.6 * noise_.fbm(x / 110.0, z / 110.0, 4) + 3.0 * noise_.fbm(x / 400.0 + 1.7, z / 400.0, 3);
            return h + farHills;
        }
    }
    return 0.0;
}

double Airfield::terrainHeight(double x, double z) const {
    double h = naturalHeight(x, z) * (1.0 - flatMask(x, z));
    if (lake_.present) {
        const double ex = (x - lake_.center.x) / lake_.radii.x;
        const double ez = (z - lake_.center.y) / lake_.radii.y;
        const double e = std::sqrt(ex * ex + ez * ez);
        const double bowl = lake_.waterLevel - 2.6 + 3.2 * smoothstep(0.45, 1.12, e);
        h = lerp(bowl, h, smoothstep(1.08, 1.45, e));
    }
    return h;
}

glm::dvec3 Airfield::terrainNormal(double x, double z) const {
    const double e = 0.5;
    const double hx = terrainHeight(x + e, z) - terrainHeight(x - e, z);
    const double hz = terrainHeight(x, z + e) - terrainHeight(x, z - e);
    return glm::normalize(glm::dvec3(-hx, 2.0 * e, -hz));
}

bool Airfield::inLake(double x, double z, double margin) const {
    if (!lake_.present) return false;
    const double ex = (x - lake_.center.x) / (lake_.radii.x + margin);
    const double ez = (z - lake_.center.y) / (lake_.radii.y + margin);
    return ex * ex + ez * ez < 1.0;
}

GroundType Airfield::groundType(double x, double z) const {
    if (lake_.present && inLake(x, z, 20.0) && terrainHeight(x, z) < lake_.waterLevel)
        return GroundType::Water;
    if (std::fabs(x) <= runway_.halfLength && std::fabs(z) <= runway_.halfWidth)
        return runway_.paved ? GroundType::Asphalt : GroundType::MownGrass;
    if (std::fabs(x) <= mown_.x && std::fabs(z) <= mown_.y) return GroundType::MownGrass;
    return GroundType::Grass;
}

double Airfield::surfaceHeight(double x, double z) const {
    const double t = terrainHeight(x, z);
    const GroundType g = groundType(x, z);
    if (g == GroundType::Water) return lake_.waterLevel;
    if (g == GroundType::Asphalt) return t;
    const double amp = g == GroundType::MownGrass ? 0.5 : 1.0;
    // Small bumps that make taxiing on grass feel like grass.
    return t + amp * (0.010 * noise_.perlin(x * 1.7, z * 1.7, 4.2) + 0.005 * noise_.perlin(x * 5.3, z * 5.3, 1.3));
}

double Airfield::rollingResistance(GroundType t) const {
    switch (t) {
        case GroundType::Asphalt: return 0.025;
        case GroundType::MownGrass: return 0.055;
        case GroundType::Grass: return 0.10;
        case GroundType::Water: return 0.5;
    }
    return 0.05;
}

double Airfield::lateralFriction(GroundType t) const {
    switch (t) {
        case GroundType::Asphalt: return 0.85;
        case GroundType::MownGrass: return 0.65;
        case GroundType::Grass: return 0.6;
        case GroundType::Water: return 0.2;
    }
    return 0.6;
}

bool Airfield::collides(const glm::dvec3& p, std::string* what) const {
    // Windsock pole
    {
        const double dx = p.x - windsock_.x, dz = p.z - windsock_.z;
        if (dx * dx + dz * dz < 0.06 * 0.06 && p.y < windsock_.y + windsockHeight()) {
            if (what) *what = "the windsock pole";
            return true;
        }
    }
    for (const auto& t : trees_) {
        const double dx = p.x - t.pos.x, dz = p.z - t.pos.z;
        const double r2 = dx * dx + dz * dz;
        if (r2 > t.canopyRadius * t.canopyRadius * 1.2) continue;
        const double y = p.y - t.pos.y;
        if (y < 0.0 || y > t.height) continue;
        if (y < t.canopyBase && r2 < t.trunkRadius * t.trunkRadius) {
            if (what) *what = "a tree trunk";
            return true;
        }
        const double ch = t.height - t.canopyBase;
        if (t.kind == TreeKind::Conifer) {
            if (y >= t.canopyBase) {
                const double rr = t.canopyRadius * (1.0 - (y - t.canopyBase) / ch);
                if (r2 < rr * rr) {
                    if (what) *what = "a pine tree";
                    return true;
                }
            }
        } else {
            const double cy = t.canopyBase + ch * 0.5;
            const double ry = ch * 0.5;
            const double v = r2 / (t.canopyRadius * t.canopyRadius) + (y - cy) * (y - cy) / (ry * ry);
            if (v < 0.85) {  // foliage is a little porous at the edges
                if (what) *what = "a tree";
                return true;
            }
        }
    }
    for (const auto& b : bushes_) {
        const double dx = p.x - b.pos.x, dz = p.z - b.pos.z, dy = p.y - b.pos.y;
        if (dy < 0.0) continue;
        const double v = (dx * dx + dz * dz) / (b.radius * b.radius) + dy * dy / (b.height * b.height);
        if (v < 0.8) {
            if (what) *what = "a bush";
            return true;
        }
    }
    for (const auto& h : houses_) {
        const double c = std::cos(h.yaw), s = std::sin(h.yaw);
        const double dx = p.x - h.pos.x, dz = p.z - h.pos.z;
        // world -> local: rotate by -yaw about Y
        const double lx = c * dx - s * dz;
        const double lz = s * dx + c * dz;
        const double y = p.y - h.pos.y;
        if (std::fabs(lx) > h.width * 0.5 + 0.3 || std::fabs(lz) > h.depth * 0.5 + 0.3 || y < 0.0) continue;
        double top = h.wallHeight;
        if (h.style != HouseStyle::Shed)
            top += h.roofHeight * (1.0 - std::fabs(lz) / (h.depth * 0.5 + 0.3));
        else
            top += h.roofHeight * (0.5 - lz / (h.depth + 0.6));
        if (y < top) {
            if (what) *what = h.style == HouseStyle::Barn ? "the barn" : "a building";
            return true;
        }
    }
    return false;
}

bool Airfield::inApproachCorridor(double x, double z, double margin) const {
    // Keep the runway and its approach/climb-out paths clear of obstacles.
    const double ax = std::max(0.0, std::fabs(x) - runway_.halfLength);
    return std::fabs(z) < 22.0 + margin + 0.12 * ax && std::fabs(x) < 500.0;
}

bool Airfield::nearHouse(double x, double z, double margin) const {
    for (const auto& h : houses_) {
        const double r = 0.5 * std::sqrt(h.width * h.width + h.depth * h.depth) + margin;
        if ((x - h.pos.x) * (x - h.pos.x) + (z - h.pos.z) * (z - h.pos.z) < r * r) return true;
    }
    return false;
}

void Airfield::addTree(Rng& rng, glm::dvec2 p, TreeKind kind, double scale) {
    Tree t;
    t.pos = {p.x, terrainHeight(p.x, p.y) - 0.1, p.y};
    t.kind = kind;
    switch (kind) {
        case TreeKind::Deciduous:
            t.height = rng.uniform(8.0, 15.0) * scale;
            t.canopyRadius = t.height * rng.uniform(0.28, 0.4);
            t.canopyBase = t.height * rng.uniform(0.22, 0.32);
            t.trunkRadius = 0.12 + t.height * 0.018;
            break;
        case TreeKind::Conifer:
            t.height = rng.uniform(10.0, 20.0) * scale;
            t.canopyRadius = t.height * rng.uniform(0.18, 0.25);
            t.canopyBase = t.height * rng.uniform(0.08, 0.16);
            t.trunkRadius = 0.1 + t.height * 0.012;
            break;
        case TreeKind::Poplar:
            t.height = rng.uniform(14.0, 19.0) * scale;
            t.canopyRadius = t.height * rng.uniform(0.11, 0.14);
            t.canopyBase = t.height * 0.12;
            t.trunkRadius = 0.15 + t.height * 0.01;
            break;
    }
    t.colorVar = static_cast<float>(rng.uniform(-1.0, 1.0));
    t.rotation = static_cast<float>(rng.uniform(0.0, kTwoPi));
    trees_.push_back(t);
}

void Airfield::addBush(Rng& rng, glm::dvec2 p, double scale) {
    Bush b;
    b.pos = {p.x, terrainHeight(p.x, p.y) - 0.05, p.y};
    b.radius = rng.uniform(0.7, 1.6) * scale;
    b.height = b.radius * rng.uniform(0.8, 1.3);
    b.colorVar = static_cast<float>(rng.uniform(-1.0, 1.0));
    bushes_.push_back(b);
}

void Airfield::placeScenery() {
    Rng rng(static_cast<uint64_t>(kind_) * 1000003ull + 99);
    auto ground = [&](double x, double z) { return glm::dvec3(x, terrainHeight(x, z), z); };
    auto okForTree = [&](double x, double z) {
        if (inApproachCorridor(x, z, 8.0)) return false;
        if (nearHouse(x, z, 6.0)) return false;
        if (inLake(x, z, 8.0)) return false;
        // pilot area and windsock
        if (std::fabs(x) < 40.0 && z > 0.0 && z < 50.0) return false;
        if (glm::length(glm::dvec2(x - windsock_.x, z - windsock_.z)) < 8.0) return false;
        return true;
    };

    if (kind_ == FieldKind::Meadow) {
        House farm;
        farm.pos = ground(-78.0, 64.0);
        farm.yaw = deg2rad(12.0);
        farm.width = 11.0;
        farm.depth = 8.0;
        farm.wallHeight = 5.6;
        farm.roofHeight = 3.6;
        farm.wallColor = {0.92f, 0.9f, 0.84f};
        farm.roofColor = {0.55f, 0.18f, 0.10f};
        houses_.push_back(farm);
        House barn;
        barn.pos = ground(-108.0, 44.0);
        barn.yaw = deg2rad(-8.0);
        barn.width = 15.0;
        barn.depth = 9.5;
        barn.wallHeight = 6.0;
        barn.roofHeight = 4.2;
        barn.wallColor = {0.55f, 0.12f, 0.08f};
        barn.roofColor = {0.25f, 0.25f, 0.27f};
        barn.style = HouseStyle::Barn;
        houses_.push_back(barn);
        House club;
        club.pos = ground(28.0, 36.0);
        club.yaw = 0.0;
        club.width = 7.0;
        club.depth = 4.5;
        club.wallHeight = 2.8;
        club.roofHeight = 0.6;
        club.wallColor = {0.55f, 0.40f, 0.25f};
        club.roofColor = {0.2f, 0.22f, 0.2f};
        club.style = HouseStyle::Shed;
        houses_.push_back(club);

        for (double x = -170.0; x <= 170.0; x += 9.0) {
            if (rng.uniform() < 0.12) continue;
            addTree(rng, {x + rng.uniform(-1.5, 1.5), -78.0 + rng.uniform(-1.5, 1.5)}, TreeKind::Poplar);
        }
        for (int i = 0; i < 70; ++i) {
            double a = rng.uniform(0.0, kTwoPi), r = rng.uniform(90.0, 420.0);
            double x = std::cos(a) * r, z = std::sin(a) * r;
            if (std::fabs(z + 78.0) < 10.0) continue;
            if (okForTree(x, z)) addTree(rng, {x, z}, rng.uniform() < 0.85 ? TreeKind::Deciduous : TreeKind::Conifer);
        }
        // Orchard by the farmhouse
        for (int i = 0; i < 9; ++i) {
            double x = -60.0 + (i % 3) * 7.0 + rng.uniform(-1, 1), z = 78.0 + (i / 3) * 7.0 + rng.uniform(-1, 1);
            if (okForTree(x, z)) addTree(rng, {x, z}, TreeKind::Deciduous, 0.55);
        }
        // Hedge behind the flight line
        for (double x = -70.0; x <= 70.0; x += 2.6)
            if (std::fabs(x - 28.0) > 6.0) addBush(rng, {x, 52.0 + rng.uniform(-0.6, 0.6)}, 0.9);
        for (int i = 0; i < 30; ++i) {
            double x = rng.uniform(-250, 250), z = rng.uniform(-250, 250);
            if (okForTree(x, z)) addBush(rng, {x, z});
        }
    } else if (kind_ == FieldKind::Ridge) {
        House hut;
        hut.pos = ground(62.0, 46.0);
        hut.yaw = deg2rad(-20.0);
        hut.width = 9.0;
        hut.depth = 7.0;
        hut.wallHeight = 3.6;
        hut.roofHeight = 3.0;
        hut.wallColor = {0.62f, 0.6f, 0.56f};
        hut.roofColor = {0.22f, 0.2f, 0.2f};
        houses_.push_back(hut);
        House shed;
        shed.pos = ground(-30.0, 40.0);
        shed.width = 5.0;
        shed.depth = 3.5;
        shed.wallHeight = 2.5;
        shed.roofHeight = 0.5;
        shed.wallColor = {0.45f, 0.32f, 0.2f};
        shed.roofColor = {0.3f, 0.3f, 0.3f};
        shed.style = HouseStyle::Shed;
        houses_.push_back(shed);
        windsock_ = {-45.0, 0.0, 24.0};

        for (int i = 0; i < 160; ++i) {
            double x = rng.uniform(-450, 450), z = rng.uniform(-420, 300);
            if (z > -75.0 && z < 60.0 && std::fabs(x) < 140.0) continue;  // keep the plateau open
            if (!okForTree(x, z)) continue;
            addTree(rng, {x, z}, rng.uniform() < 0.75 ? TreeKind::Conifer : TreeKind::Deciduous);
        }
        for (int i = 0; i < 40; ++i) {
            double x = rng.uniform(-160, 160), z = rng.uniform(-60, 80);
            if (okForTree(x, z)) addBush(rng, {x, z}, 0.8);
        }
    } else {  // Lakeside
        House cottage;
        cottage.pos = ground(-62.0, 58.0);
        cottage.yaw = deg2rad(-6.0);
        cottage.width = 9.0;
        cottage.depth = 7.0;
        cottage.wallHeight = 4.2;
        cottage.roofHeight = 3.4;
        cottage.wallColor = {0.93f, 0.82f, 0.55f};
        cottage.roofColor = {0.3f, 0.3f, 0.33f};
        houses_.push_back(cottage);
        House house2;
        house2.pos = ground(-112.0, 72.0);
        house2.yaw = deg2rad(25.0);
        house2.width = 12.0;
        house2.depth = 8.0;
        house2.wallHeight = 5.5;
        house2.roofHeight = 3.0;
        house2.wallColor = {0.85f, 0.87f, 0.9f};
        house2.roofColor = {0.45f, 0.14f, 0.1f};
        houses_.push_back(house2);
        House boathouse;
        boathouse.pos = ground(150.0, -60.0);
        boathouse.yaw = deg2rad(-30.0);
        boathouse.width = 8.0;
        boathouse.depth = 6.0;
        boathouse.wallHeight = 3.2;
        boathouse.roofHeight = 2.2;
        boathouse.wallColor = {0.45f, 0.3f, 0.2f};
        boathouse.roofColor = {0.25f, 0.18f, 0.12f};
        houses_.push_back(boathouse);

        // Willows and shrubs ringing the lake
        for (int i = 0; i < 48; ++i) {
            double a = rng.uniform(0.0, kTwoPi), e = rng.uniform(1.18, 1.55);
            double x = lake_.center.x + std::cos(a) * lake_.radii.x * e;
            double z = lake_.center.y + std::sin(a) * lake_.radii.y * e;
            if (!okForTree(x, z)) continue;
            if (rng.uniform() < 0.6)
                addTree(rng, {x, z}, TreeKind::Deciduous, 0.85);
            else
                addBush(rng, {x, z}, 1.2);
        }
        for (int i = 0; i < 60; ++i) {
            double a = rng.uniform(0.0, kTwoPi), r = rng.uniform(90.0, 420.0);
            double x = std::cos(a) * r, z = std::sin(a) * r;
            if (okForTree(x, z)) addTree(rng, {x, z}, rng.uniform() < 0.8 ? TreeKind::Deciduous : TreeKind::Poplar);
        }
        for (int i = 0; i < 30; ++i) {
            double x = rng.uniform(-200, 200), z = rng.uniform(-60, 200);
            if (okForTree(x, z)) addBush(rng, {x, z});
        }
    }
    windsock_.y = terrainHeight(windsock_.x, windsock_.z);
    pilotEye_.y = terrainHeight(pilotEye_.x, pilotEye_.z) + 1.7;
}

}  // namespace vrc
