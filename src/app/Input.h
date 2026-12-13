// Pilot input: keyboard (with spring-centred virtual sticks), gamepads and
// USB RC transmitters / joysticks (configurable axis mapping and calibration).
// Applies rates, expo and trims, and produces the servo commands.
#pragma once

#include "app/Settings.h"
#include "sim/Aircraft.h"

#include <string>
#include <vector>

struct GLFWwindow;

namespace vrc {

struct TrimChange {
    double aileron = 0.0, elevator = 0.0, rudder = 0.0;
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

    double trimAileron = 0.0, trimElevator = 0.0, trimRudder = 0.0;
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

    // Joystick state for the settings UI.
    int activeJoystick() const { return joy_; }
    bool joystickIsGamepad() const { return gamepad_; }
    std::string joystickName() const { return joyName_; }
    const std::vector<float>& rawAxes() const { return axes_; }
    const std::vector<unsigned char>& rawButtons() const { return buttons_; }
    bool resetRequested();  // reset button pressed on the joystick

private:
    double ail_ = 0.0, ele_ = 0.0, rud_ = 0.0, thr_ = 0.0, flap_ = 0.0;
    double defAil_ = 0.0, defEle_ = 0.0, defRud_ = 0.0;
    int flapPos_ = 0;
    int joy_ = -1;
    bool gamepad_ = false;
    std::string joyName_;
    std::vector<float> axes_;
    std::vector<unsigned char> buttons_, prevButtons_;
    bool resetPressed_ = false;
    bool instantTrimPressed_ = false;
    double avgAil_ = 0.0, avgEle_ = 0.0, avgRud_ = 0.0;  // smoothed stick commands
    unsigned char prevPad_[15] = {};                     // gamepad buttons last frame
    bool flapAxisBound_ = false;
    double flapAxis_ = 0.0;
};

double applyExpo(double x, const ChannelRate& r, double rateScale);

}  // namespace vrc
