#pragma once

#include "app/CameraController.h"
#include "app/Hud.h"
#include "app/Input.h"
#include "app/Settings.h"
#include "render/Renderer.h"
#include "sim/Aircraft.h"
#include "sim/AircraftLibrary.h"
#include "sim/Airfield.h"
#include "sim/Atmosphere.h"
#include "sim/Trim.h"

#include <memory>
#include <string>

struct GLFWwindow;

namespace vrc {

struct AppOptions {
    int width = 1600, height = 900;
    bool fullscreen = false;
    // Automation (used for screenshots / smoke tests)
    std::string screenshot;   // save a PNG and exit
    int frames = 3;           // frames to render before the screenshot
    double simSeconds = 0.0;  // simulate this long (hands off) before the screenshot
    int aircraft = -1, airfield = -1, start = -1, camera = -1;
    double timeOfDay = -1.0;
    double throttle = -1.0;
    bool hidden = false;
    bool menu = true;
    bool showMenuInShot = false;
    std::string settingsPath = "virtrc.ini";
};

class App {
public:
    bool init(const AppOptions& opt);
    int run();
    ~App();

    void onKey(int key, int scancode, int action, int mods);
    void onScroll(double dy) { wheel_ += static_cast<float>(dy); }

private:
    void applySelection();
    void applyWeather();
    void resetAircraft();
    void instantTrim();
    void stepSimulation(double frameDt);
    void handleEvents();
    void renderFrame(double dt);
    StartMode startMode() const;

    AppOptions opt_;
    GLFWwindow* window_ = nullptr;
    Settings settings_;
    std::unique_ptr<Airfield> field_;
    std::unique_ptr<Aircraft> aircraft_;
    Atmosphere atmo_;
    Renderer renderer_;
    Input input_;
    CameraController camera_;
    Hud hud_;
    TrimResult trim_;  // the model's default (field) trims
    int loadedAircraft_ = -1, loadedField_ = -1;
    bool inFlight_ = false, paused_ = false;
    double accumulator_ = 0.0, simTime_ = 0.0;
    double fps_ = 60.0;
    float wheel_ = 0.0f;
    double lastMouseX_ = 0.0, lastMouseY_ = 0.0;
    bool quit_ = false;
    bool hintShown_ = false;
};

}  // namespace vrc
