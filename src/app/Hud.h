#pragma once

#include "app/CameraController.h"
#include "app/Input.h"
#include "app/Settings.h"
#include "sim/Aircraft.h"
#include "sim/Airfield.h"
#include "sim/Atmosphere.h"

#include <glm/glm.hpp>
#include <string>
#include <vector>

struct ImFont;

namespace vrc {

struct HudContext {
    Settings* settings = nullptr;
    const Aircraft* aircraft = nullptr;
    const Atmosphere* atmosphere = nullptr;
    const Airfield* field = nullptr;
    Input* input = nullptr;
    CameraMode camera = CameraMode::Pilot;
    glm::vec3 cameraForward{0, 0, -1};
    bool paused = false;
    bool inFlight = false;  // a flight session exists (menu can resume)
    double fps = 0.0;
    int width = 1280, height = 720;
};

struct HudActions {
    bool fly = false;            // apply selection and start
    bool resume = false;
    bool reset = false;
    bool quit = false;
    bool weatherChanged = false;
    bool cameraChanged = false;
    bool vsyncChanged = false;
};

enum class MessageKind { Info, Good, Warning, Bad };

class Hud {
public:
    void init();  // after the ImGui context exists
    void message(const std::string& text, MessageKind kind, double seconds = 4.0);
    void clearMessages() { messages_.clear(); }
    HudActions draw(const HudContext& ctx, double dt);

    bool menuOpen = true;
    bool showHelp = false;

private:
    void drawMenu(const HudContext& ctx, HudActions& act);
    void drawTelemetry(const HudContext& ctx);
    void drawSticks(const HudContext& ctx);
    void drawWind(const HudContext& ctx);
    void drawMessages(const HudContext& ctx);
    void drawHelpOverlay(const HudContext& ctx);
    void controlsTab(const HudContext& ctx);
    void joystickBindings(Settings& s, const Input& in);

    struct Msg {
        std::string text;
        MessageKind kind;
        double remaining, total;
    };
    std::vector<Msg> messages_;
    ImFont* big_ = nullptr;
    static constexpr int kAxisBindings = 6;  // aileron, elevator, throttle, rudder, flaps, elevator trim
    bool calibrating_ = false;
    float calMin_[kAxisBindings] = {}, calMax_[kAxisBindings] = {};
    int assignAxis_ = -1;  // binding waiting for a control to be moved
    std::vector<std::vector<float>> assignStart_, assignLast_;  // axis values per joystick
    int learnButton_ = 0;  // 1 = flap, 2 = reset, 3 = instant trim
};

}  // namespace vrc
