#include "app/Settings.h"

#include <fstream>
#include <functional>
#include <map>
#include <sstream>

namespace vrc {

namespace {

// Visits every persisted field with a name, so load and save stay in sync.
template <typename S, typename F>
void visit(S& s, F&& f) {
    f("settings_version", s.version);
    f("aircraft", s.aircraft);
    f("airfield", s.airfield);
    f("start_mode", s.startMode);
    f("field_weather", s.fieldWeather);
    f("wind_speed", s.windSpeed);
    f("wind_from", s.windFrom);
    f("turbulence", s.turbulence);
    f("gusts", s.gusts);
    f("thermals", s.thermals);
    f("time_of_day", s.timeOfDay);
    f("clouds", s.clouds);
    f("aileron_rate", s.aileron.rate);
    f("aileron_expo", s.aileron.expo);
    f("elevator_rate", s.elevator.rate);
    f("elevator_expo", s.elevator.expo);
    f("rudder_rate", s.rudder.rate);
    f("rudder_expo", s.rudder.expo);
    f("low_rate", s.lowRate);
    f("low_rates", s.lowRates);
    f("flap_half", s.flapHalf);
    f("use_joystick", s.useJoystick);
    f("joystick", s.joystick);
    auto axis = [&](const char* n, auto& a) {
        std::string b(n);
        f((b + "_axis").c_str(), a.axis);
        f((b + "_invert").c_str(), a.invert);
        f((b + "_min").c_str(), a.min);
        f((b + "_center").c_str(), a.center);
        f((b + "_max").c_str(), a.max);
        f((b + "_device").c_str(), a.device);
    };
    auto button = [&](const char* n, auto& b) {
        f(n, b.button);
        f((std::string(n) + "_device").c_str(), b.device);
    };
    axis("aileron", s.axisAileron);
    axis("elevator", s.axisElevator);
    axis("throttle", s.axisThrottle);
    axis("rudder", s.axisRudder);
    axis("flap", s.axisFlap);
    axis("elevator_trim", s.axisElevatorTrim);
    button("button_flap", s.buttonFlap);
    button("button_reset", s.buttonReset);
    button("button_trim", s.buttonTrim);
    f("camera_mode", s.cameraMode);
    f("auto_zoom", s.autoZoom);
    f("auto_zoom_amount", s.autoZoomAmount);
    f("zoom", s.zoom);
    f("fov", s.fov);
    f("shadows", s.shadows);
    f("vsync", s.vsync);
    f("show_hud", s.showHud);
    f("show_sticks", s.showSticks);
    f("show_telemetry", s.showTelemetry);
}

void parse(const std::string& v, int& out) { out = std::stoi(v); }
void parse(const std::string& v, float& out) { out = std::stof(v); }
void parse(const std::string& v, bool& out) { out = v == "1" || v == "true"; }
void parse(const std::string& v, std::string& out) { out = v; }

std::string format(int v) { return std::to_string(v); }
std::string format(float v) {
    std::ostringstream o;
    o << v;
    return o.str();
}
std::string format(bool v) { return v ? "1" : "0"; }
std::string format(const std::string& v) { return v; }

}  // namespace

void Settings::load(const std::string& path) {
    std::ifstream in(path);
    if (!in) return;
    version = 0;  // files from before versioning have no version key
    std::map<std::string, std::string> kv;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#' || line[0] == ';') continue;
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        auto trim = [](std::string s) {
            while (!s.empty() && (s.back() == ' ' || s.back() == '\r' || s.back() == '\t')) s.pop_back();
            size_t i = 0;
            while (i < s.size() && (s[i] == ' ' || s[i] == '\t')) ++i;
            return s.substr(i);
        };
        kv[trim(line.substr(0, eq))] = trim(line.substr(eq + 1));
    }
    visit(*this, [&](const char* name, auto& field) {
        auto it = kv.find(name);
        if (it == kv.end()) return;
        try {
            parse(it->second, field);
        } catch (...) {
        }
    });
    if (version < 2) {
        // Version 2: wider default view and gentler auto zoom.
        fov = 60.0f;
        zoom = 1.0f;
        autoZoomAmount = 0.3f;
    }
    version = kVersion;
}

void Settings::save(const std::string& path) const {
    std::ofstream out(path);
    if (!out) return;
    out << "# VirtRC settings\n";
    visit(*this, [&](const char* name, const auto& field) { out << name << " = " << format(field) << "\n"; });
}

}  // namespace vrc
