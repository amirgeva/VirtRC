#include "app/Input.h"

#include "sim/MathUtil.h"

#include <GLFW/glfw3.h>
#include <cmath>

namespace vrc {

double applyExpo(double x, const ChannelRate& r, double rateScale) {
    const double e = clampv(static_cast<double>(r.expo), 0.0, 1.0);
    return r.rate * rateScale * ((1.0 - e) * x + e * x * x * x);
}

void Input::trimStep(int channel, int dir) {
    const double step = 0.01;
    double* t = channel == 0 ? &trimAileron : channel == 1 ? &trimElevator : &trimRudder;
    *t = clampv(*t + dir * step, -0.3, 0.3);
}

bool Input::resetRequested() {
    bool r = resetPressed_;
    resetPressed_ = false;
    return r;
}

static double mapCentered(float v, const AxisBinding& b) {
    double x = v;
    if (x >= b.center)
        x = (x - b.center) / std::max(1e-3f, b.max - b.center);
    else
        x = (x - b.center) / std::max(1e-3f, b.center - b.min);
    x = clampv(x, -1.0, 1.0);
    if (std::fabs(x) < 0.02) x = 0.0;  // small dead band
    return b.invert ? -x : x;
}

static double mapThrottle(float v, const AxisBinding& b) {
    double x = (v - b.min) / std::max(1e-3f, b.max - b.min);
    x = clampv(x, 0.0, 1.0);
    return b.invert ? 1.0 - x : x;
}

void Input::update(GLFWwindow* w, double dt, const Settings& s, bool keyboardCaptured) {
    // --- keyboard: virtual sticks that spring back to centre ---
    auto key = [&](int k) { return !keyboardCaptured && glfwGetKey(w, k) == GLFW_PRESS; };
    const bool shift = key(GLFW_KEY_LEFT_SHIFT) || key(GLFW_KEY_RIGHT_SHIFT);
    auto drive = [&](double& v, bool neg, bool pos) {
        const double target = (pos ? 1.0 : 0.0) - (neg ? 1.0 : 0.0);
        const double rate = target == 0.0 ? 6.0 : (target * v < 0.0 ? 9.0 : 3.5);
        v = approach(v, target, rate * dt);
    };
    double kAil = ail_, kEle = ele_, kRud = rud_;
    drive(kAil, !shift && key(GLFW_KEY_LEFT), !shift && key(GLFW_KEY_RIGHT));
    drive(kEle, !shift && key(GLFW_KEY_UP), !shift && key(GLFW_KEY_DOWN));
    drive(kRud, !shift && key(GLFW_KEY_A), !shift && key(GLFW_KEY_D));
    if (key(GLFW_KEY_W)) thr_ = std::min(1.0, thr_ + 0.6 * dt);
    if (key(GLFW_KEY_S)) thr_ = std::max(0.0, thr_ - 0.6 * dt);
    for (int k = 0; k <= 9; ++k)
        if (!shift && key(GLFW_KEY_0 + k)) thr_ = k == 0 ? 0.0 : (k == 9 ? 1.0 : k / 9.0);
    ail_ = kAil;
    ele_ = kEle;
    rud_ = kRud;

    // --- joystick / transmitter ---
    joy_ = -1;
    gamepad_ = false;
    axes_.clear();
    buttons_.clear();
    if (s.useJoystick) {
        for (int j = GLFW_JOYSTICK_1; j <= GLFW_JOYSTICK_LAST; ++j) {
            if (!glfwJoystickPresent(j)) continue;
            if (s.joystick >= 0 && j != s.joystick) continue;
            joy_ = j;
            break;
        }
    }
    if (joy_ >= 0) {
        const char* name = glfwGetJoystickName(joy_);
        joyName_ = name ? name : "Joystick";
        int na = 0, nb = 0;
        const float* a = glfwGetJoystickAxes(joy_, &na);
        const unsigned char* b = glfwGetJoystickButtons(joy_, &nb);
        if (a) axes_.assign(a, a + na);
        if (b) buttons_.assign(b, b + nb);
        gamepad_ = glfwJoystickIsGamepad(joy_) == GLFW_TRUE;
        GLFWgamepadstate gp;
        if (gamepad_ && glfwGetGamepadState(joy_, &gp)) {
            // Mode 2 on a gamepad: left stick throttle (rate) and rudder, right stick ailerons/elevator.
            auto dz = [](float v) { return std::fabs(v) < 0.08f ? 0.0 : static_cast<double>(v); };
            const double lx = dz(gp.axes[GLFW_GAMEPAD_AXIS_LEFT_X]);
            const double ly = dz(gp.axes[GLFW_GAMEPAD_AXIS_LEFT_Y]);
            const double rx = dz(gp.axes[GLFW_GAMEPAD_AXIS_RIGHT_X]);
            const double ry = dz(gp.axes[GLFW_GAMEPAD_AXIS_RIGHT_Y]);
            if (std::fabs(rx) > 0.0) ail_ = rx;
            if (std::fabs(ry) > 0.0) ele_ = ry;  // stick back (down) = up elevator
            if (std::fabs(lx) > 0.0) rud_ = lx;
            thr_ = clampv(thr_ - ly * 0.7 * dt, 0.0, 1.0);
            auto pressed = [&](int btn) { return gp.buttons[btn] != 0 && prevPad_[btn] == 0; };
            if (pressed(GLFW_GAMEPAD_BUTTON_RIGHT_BUMPER)) flapPos_ = std::min(2, flapPos_ + 1);
            if (pressed(GLFW_GAMEPAD_BUTTON_LEFT_BUMPER)) flapPos_ = std::max(0, flapPos_ - 1);
            if (pressed(GLFW_GAMEPAD_BUTTON_START)) resetPressed_ = true;
            // D-pad trims (up = nose down, as on the stick), Y = instant trim.
            if (pressed(GLFW_GAMEPAD_BUTTON_DPAD_UP)) trimStep(1, -1);
            if (pressed(GLFW_GAMEPAD_BUTTON_DPAD_DOWN)) trimStep(1, +1);
            if (pressed(GLFW_GAMEPAD_BUTTON_DPAD_LEFT)) trimStep(0, -1);
            if (pressed(GLFW_GAMEPAD_BUTTON_DPAD_RIGHT)) trimStep(0, +1);
            if (pressed(GLFW_GAMEPAD_BUTTON_Y)) instantTrimPressed_ = true;
            for (int i = 0; i <= GLFW_GAMEPAD_BUTTON_LAST; ++i) prevPad_[i] = gp.buttons[i];
        } else {
            auto axisVal = [&](const AxisBinding& bnd, bool& ok) {
                ok = bnd.axis >= 0 && bnd.axis < static_cast<int>(axes_.size());
                return ok ? axes_[static_cast<size_t>(bnd.axis)] : 0.0f;
            };
            bool ok = false;
            float v = axisVal(s.axisAileron, ok);
            if (ok) ail_ = mapCentered(v, s.axisAileron);
            v = axisVal(s.axisElevator, ok);
            if (ok) ele_ = mapCentered(v, s.axisElevator);
            v = axisVal(s.axisRudder, ok);
            if (ok) rud_ = mapCentered(v, s.axisRudder);
            v = axisVal(s.axisThrottle, ok);
            if (ok) thr_ = mapThrottle(v, s.axisThrottle);
            v = axisVal(s.axisFlap, ok);
            flapAxisBound_ = ok;
            if (ok) flapAxis_ = mapThrottle(v, s.axisFlap);
            auto pressed = [&](int btn) {
                if (btn < 0 || btn >= static_cast<int>(buttons_.size())) return false;
                const bool now = buttons_[static_cast<size_t>(btn)] != 0;
                const bool before = btn < static_cast<int>(prevButtons_.size()) && prevButtons_[static_cast<size_t>(btn)] != 0;
                return now && !before;
            };
            if (pressed(s.buttonFlap)) cycleFlap();
            if (pressed(s.buttonReset)) resetPressed_ = true;
            if (pressed(s.buttonTrim)) instantTrimPressed_ = true;
        }
        prevButtons_ = buttons_;
    } else {
        flapAxisBound_ = false;
    }

    const double flapTarget = flapAxisBound_ ? flapAxis_ : (flapPos_ == 0 ? 0.0 : flapPos_ == 1 ? s.flapHalf : 1.0);
    flap_ = flapTarget;

    // Running average of what the sticks add on top of the trims, for instant trim.
    const double rs = s.lowRates ? s.lowRate : 1.0;
    const double k = 1.0 - std::exp(-dt / 1.5);
    avgAil_ += (applyExpo(ail_, s.aileron, rs) - avgAil_) * k;
    avgEle_ += (applyExpo(ele_, s.elevator, rs) - avgEle_) * k;
    avgRud_ += (applyExpo(rud_, s.rudder, rs) - avgRud_) * k;
}

TrimChange Input::instantTrim() {
    TrimChange c;
    auto apply = [](double& trim, double& avg, double& delta) {
        const double before = trim;
        if (std::fabs(avg) > 0.004) trim = clampv(trim + avg, -0.3, 0.3);
        delta = trim - before;
        avg = 0.0;
    };
    apply(trimAileron, avgAil_, c.aileron);
    apply(trimElevator, avgEle_, c.elevator);
    apply(trimRudder, avgRud_, c.rudder);
    return c;
}

bool Input::instantTrimRequested() {
    const bool r = instantTrimPressed_;
    instantTrimPressed_ = false;
    return r;
}

ControlInputs Input::controls(const Settings& s) const {
    const double rs = s.lowRates ? s.lowRate : 1.0;
    ControlInputs c;
    c.aileron = clampv(applyExpo(ail_, s.aileron, rs) + trimAileron, -1.0, 1.0);
    c.elevator = clampv(applyExpo(ele_, s.elevator, rs) + trimElevator, -1.0, 1.0);
    c.rudder = clampv(applyExpo(rud_, s.rudder, rs) + trimRudder, -1.0, 1.0);
    c.throttle = clampv(thr_, 0.0, 1.0);
    c.flap = clampv(flap_, 0.0, 1.0);
    return c;
}

}  // namespace vrc
