#pragma once

#include <string>

namespace vrc {

struct ChannelRate {
    float rate = 1.0f;   // fraction of full servo throw at full stick
    float expo = 0.3f;   // 0 = linear, 1 = fully cubic around centre
};

struct AxisBinding {
    int axis = -1;        // joystick axis index, -1 = unbound
    bool invert = false;
    float min = -1.0f, center = 0.0f, max = 1.0f;  // calibration
    std::string device;   // GUID of the joystick, empty = the default device
};

struct ButtonBinding {
    int button = -1;      // joystick button index, -1 = unbound
    std::string device;   // as in AxisBinding
};

struct Settings {
    static constexpr int kVersion = 2;  // bump to migrate old files
    int version = kVersion;

    // Selection
    int aircraft = 0;
    int airfield = 0;
    int startMode = -1;           // -1 = aircraft's preferred, 0 runway, 1 hand launch, 2 in the air

    // Environment
    bool fieldWeather = true;     // use the airfield's typical weather
    float windSpeed = 3.0f;       // m/s at 10 m
    float windFrom = 270.0f;      // degrees
    float turbulence = 0.3f;
    float gusts = 0.3f;
    bool thermals = false;
    float timeOfDay = 14.5f;      // hours
    float clouds = 0.35f;

    // Controls
    ChannelRate aileron{1.0f, 0.30f};
    ChannelRate elevator{1.0f, 0.30f};
    ChannelRate rudder{1.0f, 0.20f};
    float lowRate = 0.6f;         // multiplier when low rates are selected
    bool lowRates = false;
    float flapHalf = 0.5f;        // flap switch middle position (fraction of full droop)
    bool useJoystick = true;
    int joystick = -1;            // default device, -1 = first connected
    AxisBinding axisAileron{0, false};
    AxisBinding axisElevator{1, true};
    AxisBinding axisThrottle{2, false};
    AxisBinding axisRudder{3, false};
    AxisBinding axisFlap{-1, false};
    AxisBinding axisElevatorTrim{-1, false};
    ButtonBinding buttonFlap;
    ButtonBinding buttonReset;
    ButtonBinding buttonTrim;     // instant trim

    // Camera
    int cameraMode = 0;
    bool autoZoom = true;
    float autoZoomAmount = 0.3f;  // 0 = fixed field of view, 1 = keep the model a constant size
    float zoom = 1.0f;
    float fov = 60.0f;            // vertical, degrees

    // Graphics / HUD
    bool shadows = true;
    bool vsync = true;
    bool showHud = true;
    bool showSticks = true;
    bool showTelemetry = true;

    void load(const std::string& path);
    void save(const std::string& path) const;
};

}  // namespace vrc
