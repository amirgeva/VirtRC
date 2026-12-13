#pragma once

#include "sim/AircraftDef.h"

#include <vector>

namespace vrc {

enum class StartMode { Runway, HandLaunch, InAir };

struct AircraftEntry {
    AircraftDef def;
    StartMode preferredStart = StartMode::Runway;
};

// The built-in aircraft. Definitions are created once and cached.
const std::vector<AircraftEntry>& aircraftLibrary();

// Adds airframe contact points (wing tips, nose, tail, fin, prop disc...) derived
// from the geometry. Called for every library aircraft.
void addAutomaticContacts(AircraftDef& def);

}  // namespace vrc
