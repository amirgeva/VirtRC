// Pilot input: keyboard (with spring-centred virtual sticks), gamepads and
// USB RC transmitters / joysticks (configurable axis mapping and calibration).
// Applies rates, expo and trims, and produces the servo commands.
#pragma once

#include "app/Settings.h"
#include "sim/Aircraft.h"
#include "sim/MathUtil.h"

#include <string>
#include <vector>

struct GLFWwindow;

namespace vrc {

struct TrimChange {
    double aileron = 0.0, elevator = 0.0, rudder = 0.0;
};

// One connected joystick, gamepad or transmitter, as read this frame.
struct JoystickState {
    int id = -1;
    std::string guid, name;
    bool gamepad = false;
    std::vector<float> axes;
    std::vector<unsigned char> buttons, prevButtons;

    bool buttonPressed(int b) const {  // went down this frame
        const size_t i = static_cast<size_t>(b);
        return b >= 0 && i < buttons.size() && buttons[i] != 0 && !(i < prevButtons.size() && prevButtons[i] != 0);
    }
};

class Input {
public:
    void update(GLFWwindow* window, double dt, const Settings& s, bool keyboardCaptured);

    // Commands to the aircraft (after rates, expo and trim).
    ControlInputs controls(const Settings& s) const;

    // Raw stick positions (-1..1, throttle 0..1) for display.
    double stickAileron() const { return ail_; }
    double stickElevator() const { return ele_; }
    double stickRudder() const { return rud_; }
    double throttle() const { return thr_; }
    double flap() const { return flap_; }
    int flapSwitch() const { return flapPos_; }

    static constexpr double kTrimRange = 0.3;  // of full stick, each way
    double trimAileron = 0.0, trimElevator = 0.0, trimRudder = 0.0;
    // The elevator trim in use: trimElevator plus the trim lever, if one is assigned.
    double elevatorTrim() const { return clampv(trimElevator + leverTrim_, -kTrimRange, kTrimRange); }
    // Default trims come from the trim solver for the selected aircraft.
    void setDefaultTrims(double ail, double ele, double rud) {
        defAil_ = ail;
        defEle_ = ele;
        defRud_ = rud;
        resetTrims();
    }
    void resetTrims() {
        trimAileron = defAil_;
        trimElevator = defEle_;
        trimRudder = defRud_;
    }
    void setThrottle(double t) { thr_ = t; }
    void reset() {
        ail_ = ele_ = rud_ = 0.0;
        keyAil_ = keyEle_ = keyRud_ = 0.0;
        avgAil_ = avgEle_ = avgRud_ = 0.0;
        thr_ = 0.0;
        flapPos_ = 0;
    }

    // Discrete actions from key presses.
    void cycleFlap() { flapPos_ = (flapPos_ + 1) % 3; }
    void trimStep(int channel, int dir);  // channel 0 ail, 1 ele, 2 rud
    // Instant trim, as on a transmitter: the stick input held over the last
    // second or two moves into the trims, so the model flies on hands off.
    TrimChange instantTrim();
    bool instantTrimRequested();  // gamepad / joystick trim button pressed

    // Joystick state for the settings UI. Every control can be on a different device.
    const std::vector<JoystickState>& joysticks() const { return joysticks_; }
    // The device with this GUID, or the default device if it is empty. Null if not connected.
    const JoystickState* device(const std::string& guid) const;
    // Raw value of a bound axis. False if it is unbound or its device is not connected.
    bool axisValue(const AxisBinding& b, float& v) const;
    bool resetRequested();  // reset button pressed on the joystick

private:
    void readJoysticks(const Settings& s);

    double ail_ = 0.0, ele_ = 0.0, rud_ = 0.0, thr_ = 0.0, flap_ = 0.0;
    double defAil_ = 0.0, defEle_ = 0.0, defRud_ = 0.0;
    int flapPos_ = 0;
    double keyAil_ = 0.0, keyEle_ = 0.0, keyRud_ = 0.0;  // keyboard sticks
    bool keyThrottle_ = false;                           // the keyboard set the throttle last...
    float keyThrottleAxis_ = 0.0f;                       // ...with the throttle axis here
    std::vector<JoystickState> joysticks_;
    int defaultJoystick_ = -1;                           // index into joysticks_
    bool resetPressed_ = false;
    bool instantTrimPressed_ = false;
    double avgAil_ = 0.0, avgEle_ = 0.0, avgRud_ = 0.0;  // smoothed stick commands
    unsigned char prevPad_[15] = {};                     // gamepad buttons last frame
    bool flapAxisBound_ = false;
    double flapAxis_ = 0.0;
    double leverTrim_ = 0.0;  // elevator trim from its axis
};

double applyExpo(double x, const ChannelRate& r, double rateScale);

// Raw axis value to stick position, with calibration and inversion.
double mapCentered(float v, const AxisBinding& b);  // -1..1
double mapThrottle(float v, const AxisBinding& b);  // 0..1

}  // namespace vrc
