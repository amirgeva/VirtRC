#include "app/Hud.h"

#include "sim/AircraftLibrary.h"
#include "sim/MathUtil.h"

#include <imgui.h>
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace vrc {

namespace {

ImU32 kindColor(MessageKind k, float alpha) {
    switch (k) {
        case MessageKind::Good: return ImGui::GetColorU32(ImVec4(0.45f, 1.0f, 0.45f, alpha));
        case MessageKind::Warning: return ImGui::GetColorU32(ImVec4(1.0f, 0.82f, 0.25f, alpha));
        case MessageKind::Bad: return ImGui::GetColorU32(ImVec4(1.0f, 0.35f, 0.3f, alpha));
        default: return ImGui::GetColorU32(ImVec4(1.0f, 1.0f, 1.0f, alpha));
    }
}

const ImGuiWindowFlags kOverlay = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
                                  ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing |
                                  ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoInputs;

double estimatedStall(const AircraftDef& d) {
    double clmax = 1.1;
    for (const auto& s : d.surfaces)
        if (s.isMainWing) clmax = 0.85 * (s.airfoil.liftSlope * s.airfoil.stallPos + s.airfoil.cl0);
    return std::sqrt(2.0 * d.mass * kGravity / (1.2 * d.wingArea() * clmax));
}

void helpText() {
    ImGui::TextUnformatted("Keyboard (mode 2 style)");
    ImGui::Separator();
    if (ImGui::BeginTable("keys", 2, ImGuiTableFlags_SizingStretchProp)) {
        auto row = [](const char* k, const char* v) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.4f, 1.0f), "%s", k);
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(v);
        };
        row("Up / Down arrows", "Elevator (Down = pull = nose up)");
        row("Left / Right arrows", "Ailerons");
        row("A / D", "Rudder (and nose/tail wheel steering)");
        row("W / S", "Throttle up / down (1..9, 0 = presets)");
        row("F", "Flaperons: up / half / full");
        row("Shift + arrows", "Elevator and aileron trim (Shift + Up = nose down)");
        row("Shift + A / D", "Rudder trim");
        row("T", "Instant trim: hold it level with the sticks, press T");
        row("X", "Toggle low / high rates");
        row("R", "Reset the aircraft");
        row("C", "Cycle camera (pilot, chase, FPV, orbit)");
        row("Mouse wheel", "Zoom (orbit: distance). Right-drag: orbit");
        row("- / =", "Narrower / wider field of view");
        row("Z", "Toggle auto zoom in pilot view");
        row("P / Pause", "Pause");
        row("H", "Hide / show the HUD");
        row("F1", "This help");
        row("Esc", "Menu");
        ImGui::EndTable();
    }
    ImGui::Spacing();
    ImGui::TextWrapped(
        "Gamepads: right stick = ailerons/elevator, left stick = rudder and throttle up/down, bumpers = "
        "flaps, D-pad = trims, Y = instant trim, Start = reset. USB RC transmitters show up as joysticks: "
        "map their axes on the Controls page.");
    ImGui::Spacing();
    ImGui::TextWrapped(
        "Tips: take off and land into the wind (watch the windsock). Fly a pattern parallel to the runway, "
        "cut the throttle on final, lower flaps for a slower approach, and flare just above the ground for a "
        "soft touchdown. Expect torque and slipstream to pull the nose left at full power.");
}

}  // namespace

void Hud::init() {
    ImGuiStyle& st = ImGui::GetStyle();
    ImGui::StyleColorsDark();
    st.WindowRounding = 6.0f;
    st.FrameRounding = 4.0f;
    st.GrabRounding = 4.0f;
    st.FontSizeBase = 16.0f;
    st.Colors[ImGuiCol_WindowBg].w = 0.92f;
}

void Hud::message(const std::string& text, MessageKind kind, double seconds) {
    messages_.push_back({text, kind, seconds, seconds});
    if (messages_.size() > 4) messages_.erase(messages_.begin());
}

HudActions Hud::draw(const HudContext& ctx, double dt) {
    HudActions act;
    for (auto& m : messages_) m.remaining -= dt;
    messages_.erase(std::remove_if(messages_.begin(), messages_.end(), [](const Msg& m) { return m.remaining <= 0.0; }),
                    messages_.end());
    const Settings& s = *ctx.settings;
    if (ctx.aircraft && s.showHud) {
        if (s.showTelemetry) drawTelemetry(ctx);
        if (s.showSticks) drawSticks(ctx);
        drawWind(ctx);
    }
    drawMessages(ctx);
    if (ctx.paused && !menuOpen) {
        ImGui::SetNextWindowPos(ImVec2(ctx.width * 0.5f, ctx.height * 0.42f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
        ImGui::SetNextWindowBgAlpha(0.5f);
        ImGui::Begin("##paused", nullptr, kOverlay);
        ImGui::PushFont(nullptr, 30.0f);
        ImGui::TextUnformatted("PAUSED");
        ImGui::PopFont();
        ImGui::End();
    }
    if (showHelp && !menuOpen) drawHelpOverlay(ctx);
    if (menuOpen) drawMenu(ctx, act);
    return act;
}

void Hud::drawTelemetry(const HudContext& ctx) {
    const Aircraft& ac = *ctx.aircraft;
    const Telemetry& t = ac.telemetry();
    const Input& in = *ctx.input;
    ImGui::SetNextWindowPos(ImVec2(12, 12), ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(0.35f);
    ImGui::Begin("##telemetry", nullptr, kOverlay);
    ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.4f, 1.0f), "%s", ac.def().name.c_str());
    ImGui::Separator();
    ImGui::Text("Airspeed  %5.1f m/s  (%3.0f km/h)", t.airspeed, t.airspeed * 3.6);
    ImGui::Text("Ground    %5.1f m/s", t.groundSpeed);
    ImGui::Text("Altitude  %5.1f m", std::max(0.0, t.altitudeAGL));
    ImGui::Text("Vario     %+5.1f m/s", t.verticalSpeed);
    ImGui::Text("Throttle  %5.0f %%   %5.0f rpm", in.throttle() * 100.0, ac.propRPM());
    const char* flapNames[] = {"UP", "HALF", "FULL"};
    ImGui::Text("Flaps     %s", in.flapSwitch() >= 0 && in.flapSwitch() < 3 ? flapNames[in.flapSwitch()] : "-");
    ImGui::Text("AoA %+5.1f deg   G %4.1f", rad2deg(t.aoa), t.gLoad);
    ImGui::Text("Rates     %s", ctx.settings->lowRates ? "LOW" : "HIGH");
    ImGui::TextColored(ImVec4(0.78f, 0.82f, 0.88f, 1.0f), "%s  |  %.0f fps", cameraModeName(ctx.camera), ctx.fps);
    if (t.wingStall > 0.5 && !t.onGround && !ac.crashed()) {
        ImGui::PushFont(nullptr, 26.0f);
        ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.2f, 1.0f), "STALL");
        ImGui::PopFont();
    }
    if (ac.crashed()) ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.3f, 1.0f), "CRASHED - press R to reset");
    ImGui::End();
}

void Hud::drawSticks(const HudContext& ctx) {
    const Input& in = *ctx.input;
    const float box = 92.0f, pad = 14.0f;
    ImGui::SetNextWindowPos(ImVec2(ctx.width - 2 * box - 3 * pad - 16, ctx.height - box - 2 * pad - 36), ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(0.3f);
    ImGui::Begin("##sticks", nullptr, kOverlay);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 o = ImGui::GetCursorScreenPos();
    const ImU32 frame = IM_COL32(255, 255, 255, 120), dot = IM_COL32(255, 210, 80, 255), trimCol = IM_COL32(120, 220, 255, 255);
    auto gimbal = [&](ImVec2 p, double x, double y, double trimX, double trimY, const char* label) {
        dl->AddRect(p, ImVec2(p.x + box, p.y + box), frame, 6.0f);
        dl->AddLine(ImVec2(p.x + box * 0.5f, p.y), ImVec2(p.x + box * 0.5f, p.y + box), IM_COL32(255, 255, 255, 40));
        dl->AddLine(ImVec2(p.x, p.y + box * 0.5f), ImVec2(p.x + box, p.y + box * 0.5f), IM_COL32(255, 255, 255, 40));
        const ImVec2 c(p.x + box * 0.5f * (1.0f + static_cast<float>(x)), p.y + box * 0.5f * (1.0f + static_cast<float>(y)));
        dl->AddLine(ImVec2(p.x + box * 0.5f, p.y + box * 0.5f), c, IM_COL32(255, 210, 80, 140), 2.0f);
        dl->AddCircleFilled(c, 6.0f, dot);
        if (trimX != 0.0) {
            const float tx = p.x + box * 0.5f * (1.0f + static_cast<float>(trimX) * 3.0f);
            dl->AddTriangleFilled(ImVec2(tx, p.y + box + 1), ImVec2(tx - 4, p.y + box + 7), ImVec2(tx + 4, p.y + box + 7), trimCol);
        }
        if (trimY != 0.0) {
            const float ty = p.y + box * 0.5f * (1.0f + static_cast<float>(trimY) * 3.0f);
            dl->AddTriangleFilled(ImVec2(p.x + box + 1, ty), ImVec2(p.x + box + 7, ty - 4), ImVec2(p.x + box + 7, ty + 4), trimCol);
        }
        dl->AddText(ImVec2(p.x + 2, p.y + box + 8), IM_COL32(255, 255, 255, 170), label);
    };
    // Mode 2: left = throttle / rudder, right = elevator / aileron.
    gimbal(o, in.stickRudder(), 1.0 - 2.0 * in.throttle(), in.trimRudder, 0.0, "THR / RUD");
    gimbal(ImVec2(o.x + box + pad, o.y), in.stickAileron(), in.stickElevator(), in.trimAileron, in.elevatorTrim(), "ELE / AIL");
    ImGui::Dummy(ImVec2(2 * box + pad + 8, box + 26));
    ImGui::End();
}

void Hud::drawWind(const HudContext& ctx) {
    const Telemetry& t = ctx.aircraft->telemetry();
    const glm::dvec3 w = ctx.atmosphere->wind(ctx.field->windsockBase() + glm::dvec3(0, 5, 0), 5.0);
    const double speed = glm::length(glm::dvec2(w.x, w.z));
    ImGui::SetNextWindowPos(ImVec2(ctx.width - 12.0f, 12.0f), ImGuiCond_Always, ImVec2(1.0f, 0.0f));
    ImGui::SetNextWindowBgAlpha(0.35f);
    ImGui::Begin("##wind", nullptr, kOverlay);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float r = 34.0f;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const ImVec2 c(p.x + r + 4, p.y + r + 4);
    dl->AddCircle(c, r, IM_COL32(255, 255, 255, 110), 32, 1.5f);
    // Arrow shows where the wind blows to, relative to the camera's view direction.
    const double camYaw = std::atan2(ctx.cameraForward.x, -ctx.cameraForward.z);
    const double windYaw = std::atan2(w.x, -w.z);
    const double a = windYaw - camYaw;
    const ImVec2 dir(static_cast<float>(std::sin(a)), static_cast<float>(-std::cos(a)));
    const float len = speed > 0.2 ? r * 0.85f : 0.0f;
    const ImVec2 tip(c.x + dir.x * len, c.y + dir.y * len), tail(c.x - dir.x * len, c.y - dir.y * len);
    if (len > 0) {
        dl->AddLine(tail, tip, IM_COL32(120, 220, 255, 255), 3.0f);
        const ImVec2 n(-dir.y, dir.x);
        dl->AddTriangleFilled(tip, ImVec2(tip.x - dir.x * 12 + n.x * 7, tip.y - dir.y * 12 + n.y * 7),
                              ImVec2(tip.x - dir.x * 12 - n.x * 7, tip.y - dir.y * 12 - n.y * 7), IM_COL32(120, 220, 255, 255));
    }
    ImGui::Dummy(ImVec2(2 * r + 8, 2 * r + 8));
    ImGui::SameLine();
    ImGui::BeginGroup();
    ImGui::Text("Wind %.1f m/s", speed);
    double from = std::fmod(rad2deg(vectorBearing(-w)) + 360.0, 360.0);
    ImGui::Text("from %03.0f deg", from);
    ImGui::TextColored(ImVec4(0.78f, 0.82f, 0.88f, 1.0f), "at the model %.1f m/s", glm::length(t.localWind));
    ImGui::Text("Trim A%+.0f E%+.0f R%+.0f", ctx.input->trimAileron * 100.0, ctx.input->elevatorTrim() * 100.0,
                ctx.input->trimRudder * 100.0);
    ImGui::EndGroup();
    ImGui::End();
}

void Hud::drawMessages(const HudContext& ctx) {
    if (messages_.empty()) return;
    ImGui::SetNextWindowPos(ImVec2(ctx.width * 0.5f, ctx.height * 0.16f), ImGuiCond_Always, ImVec2(0.5f, 0.0f));
    ImGui::SetNextWindowBgAlpha(0.0f);
    ImGui::Begin("##messages", nullptr, kOverlay | ImGuiWindowFlags_NoBackground);
    ImGui::PushFont(nullptr, 26.0f);
    for (const auto& m : messages_) {
        const float alpha = static_cast<float>(std::min(1.0, m.remaining / 0.6) * std::min(1.0, (m.total - m.remaining) / 0.15 + 0.2));
        const float w = ImGui::CalcTextSize(m.text.c_str()).x;
        const float avail = 900.0f;
        ImGui::SetCursorPosX(std::max(0.0f, (avail - w) * 0.5f));
        // shadowed text for readability over the sky
        const ImVec2 p = ImGui::GetCursorScreenPos();
        ImGui::GetWindowDrawList()->AddText(ImVec2(p.x + 2, p.y + 2), IM_COL32(0, 0, 0, static_cast<int>(160 * alpha)), m.text.c_str());
        ImGui::PushStyleColor(ImGuiCol_Text, kindColor(m.kind, alpha));
        ImGui::TextUnformatted(m.text.c_str());
        ImGui::PopStyleColor();
    }
    ImGui::Dummy(ImVec2(900.0f, 1.0f));
    ImGui::PopFont();
    ImGui::End();
}

void Hud::drawHelpOverlay(const HudContext& ctx) {
    ImGui::SetNextWindowPos(ImVec2(ctx.width * 0.5f, ctx.height * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowBgAlpha(0.85f);
    ImGui::Begin("Help (F1 to close)", &showHelp, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings);
    helpText();
    ImGui::End();
}

void Hud::controlsTab(const HudContext& ctx) {
    Settings& s = *ctx.settings;
    Input& in = *ctx.input;
    ImGui::SeparatorText("Rates and expo");
    auto channel = [&](const char* name, ChannelRate& r) {
        ImGui::PushID(name);
        ImGui::AlignTextToFramePadding();
        ImGui::Text("%-9s", name);
        ImGui::SameLine(110);
        ImGui::SetNextItemWidth(170);
        ImGui::SliderFloat("rate", &r.rate, 0.2f, 1.0f, "%.2f");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(170);
        ImGui::SliderFloat("expo", &r.expo, 0.0f, 0.9f, "%.2f");
        ImGui::SameLine();
        float curve[33];
        for (int i = 0; i < 33; ++i) curve[i] = static_cast<float>(applyExpo(-1.0 + 2.0 * i / 32.0, r, 1.0));
        ImGui::PlotLines("##curve", curve, 33, 0, nullptr, -1.0f, 1.0f, ImVec2(70, 34));
        ImGui::PopID();
    };
    channel("Aileron", s.aileron);
    channel("Elevator", s.elevator);
    channel("Rudder", s.rudder);
    ImGui::SetNextItemWidth(170);
    ImGui::SliderFloat("Low rate multiplier", &s.lowRate, 0.3f, 1.0f, "%.2f");
    ImGui::SameLine();
    ImGui::Checkbox("Low rates active (X)", &s.lowRates);
    ImGui::SetNextItemWidth(170);
    ImGui::SliderFloat("Flap switch middle position", &s.flapHalf, 0.2f, 0.8f, "%.2f");

    ImGui::SeparatorText("Trims");
    ImGui::TextWrapped("In flight: Shift + arrows and Shift + A / D step the trims. Or hold the model straight and "
                       "level with the sticks for a second or two and press T: what you were holding moves into the "
                       "trims (instant trim).");
    auto trimSlider = [](const char* label, double& v) {
        float f = static_cast<float>(v * 100.0);
        ImGui::SetNextItemWidth(220);
        if (ImGui::SliderFloat(label, &f, -30.0f, 30.0f, "%+.0f %%")) v = f / 100.0;
    };
    trimSlider("Elevator trim (+ = nose up)", in.trimElevator);
    trimSlider("Aileron trim (+ = right)", in.trimAileron);
    trimSlider("Rudder trim (+ = right)", in.trimRudder);
    if (ImGui::Button("Reset trims to the model's defaults")) in.resetTrims();

    ImGui::SeparatorText("Joystick / RC transmitter");
    ImGui::Checkbox("Use joystick", &s.useJoystick);
    ImGui::SameLine();
    // device list
    std::vector<int> ids;
    std::vector<std::string> names;
    ids.push_back(-1);
    names.push_back("First connected");
    for (int j = GLFW_JOYSTICK_1; j <= GLFW_JOYSTICK_LAST; ++j)
        if (glfwJoystickPresent(j)) {
            ids.push_back(j);
            const char* n = glfwGetJoystickName(j);
            names.push_back(std::to_string(j) + ": " + (n ? n : "?"));
        }
    int cur = 0;
    for (size_t i = 0; i < ids.size(); ++i)
        if (ids[i] == s.joystick) cur = static_cast<int>(i);
    ImGui::SetNextItemWidth(300);
    if (ImGui::BeginCombo("Default device", names[static_cast<size_t>(cur)].c_str())) {
        for (size_t i = 0; i < ids.size(); ++i)
            if (ImGui::Selectable(names[i].c_str(), static_cast<int>(i) == cur)) s.joystick = ids[i];
        ImGui::EndCombo();
    }
    if (in.joysticks().empty()) {
        ImGui::TextDisabled(s.useJoystick ? "No joystick connected - using the keyboard." : "Using the keyboard.");
        return;
    }
    const JoystickState* joy = in.device("");
    if (joy && joy->gamepad) {
        ImGui::Text("Active: %s  (gamepad layout)", joy->name.c_str());
        ImGui::TextWrapped("Recognised as a gamepad: right stick = ailerons/elevator, left stick = rudder and throttle, "
                           "bumpers = flaps, D-pad = trims, Y = instant trim, Start = reset.");
        return;
    }
    joystickBindings(s, in);
}

void Hud::joystickBindings(Settings& s, const Input& in) {
    const auto& joys = in.joysticks();
    struct Row {
        const char* name;
        AxisBinding* b;
        bool centred;
        bool springs;        // returns to centre when released
        float scale = 1.0f;  // of the value shown
    };
    const Row rows[kAxisBindings] = {{"Aileron", &s.axisAileron, true, true},
                                     {"Elevator", &s.axisElevator, true, true},
                                     {"Throttle", &s.axisThrottle, false, false},
                                     {"Rudder", &s.axisRudder, true, true},
                                     {"Flaps", &s.axisFlap, false, false},
                                     {"Elev trim", &s.axisElevatorTrim, true, false, static_cast<float>(Input::kTrimRange)}};
    auto bind = [&](int row, const JoystickState& j, int axis) {
        AxisBinding& b = *rows[row].b;
        const JoystickState* old = in.device(b.device);
        if (b.axis != axis || !old || old->guid != j.guid) {  // the old calibration was for another axis
            b.min = -1.0f;
            b.center = 0.0f;
            b.max = 1.0f;
            calMin_[row] = 1.0f;
            calMax_[row] = -1.0f;
        }
        b.axis = axis;
        b.device = j.guid;
    };

    if (assignAxis_ >= 0) {
        // Bind the axis that has moved furthest since Assign was pressed.
        bool same = assignStart_.size() == joys.size();
        for (size_t d = 0; same && d < joys.size(); ++d) same = assignStart_[d].size() == joys[d].axes.size();
        if (!same) {
            assignStart_.clear();
            for (const auto& j : joys) assignStart_.push_back(j.axes);
            assignLast_ = assignStart_;
        }
        float best = 0.5f;
        size_t bestJoy = 0;
        int bestAxis = -1;
        for (size_t d = 0; d < joys.size(); ++d)
            for (size_t i = 0; i < joys[d].axes.size(); ++i) {
                const float v = joys[d].axes[i];
                // Some devices read 0 until first touched. That jump is not a movement.
                if (std::fabs(v - assignLast_[d][i]) > 0.5f) assignStart_[d][i] = v;
                assignLast_[d][i] = v;
                if (std::fabs(v - assignStart_[d][i]) > best) {
                    best = std::fabs(v - assignStart_[d][i]);
                    bestJoy = d;
                    bestAxis = static_cast<int>(i);
                }
            }
        if (bestAxis >= 0) {
            bind(assignAxis_, joys[bestJoy], bestAxis);
            assignAxis_ = -1;
        }
    }

    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    ImGui::TextWrapped("Press Assign, then move that control. Controls can be on different devices. Bars show the "
                       "result after calibration and invert: + is right or nose up, 100%% is full throttle or flaps. "
                       "Elev trim is best on a lever that stays put. It adds to the elevator trim above.");
    ImGui::PopStyleColor();
    for (int r = 0; r < kAxisBindings; ++r) {
        AxisBinding& b = *rows[r].b;
        ImGui::PushID(rows[r].name);
        ImGui::AlignTextToFramePadding();
        ImGui::Text("%-9s", rows[r].name);
        ImGui::SameLine(110);
        if (ImGui::Button(assignAxis_ == r ? "move it..." : "Assign", ImVec2(90, 0))) {
            assignAxis_ = assignAxis_ == r ? -1 : r;
            assignStart_.clear();
        }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(300);
        const JoystickState* dev = in.device(b.device);
        const std::string label =
            b.axis < 0 ? "none" : "axis " + std::to_string(b.axis) + ", " + (dev ? dev->name : std::string("not connected"));
        if (ImGui::BeginCombo("##axis", label.c_str())) {
            if (ImGui::Selectable("none", b.axis < 0)) b.axis = -1;
            for (const auto& j : joys) {
                ImGui::PushID(j.id);
                for (int i = 0; i < static_cast<int>(j.axes.size()); ++i)
                    if (ImGui::Selectable(("axis " + std::to_string(i) + ", " + j.name).c_str(), dev == &j && b.axis == i)) bind(r, j, i);
                ImGui::PopID();
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        ImGui::Checkbox("invert", &b.invert);
        ImGui::SameLine();
        float raw = 0.0f;
        if (in.axisValue(b, raw)) {
            if (calibrating_) {
                calMin_[r] = std::min(calMin_[r], raw);
                calMax_[r] = std::max(calMax_[r], raw);
            }
            const float v = static_cast<float>(rows[r].centred ? mapCentered(raw, b) : mapThrottle(raw, b));
            char buf[32];
            std::snprintf(buf, sizeof(buf), rows[r].centred ? "%+.0f%%" : "%.0f%%", v * rows[r].scale * 100.0f + 0.0f);  // + 0: no "-0%"
            ImGui::ProgressBar(rows[r].centred ? 0.5f + 0.5f * v : v, ImVec2(160, 0), buf);
        } else {
            ImGui::TextDisabled(&b == &s.axisElevatorTrim ? "Shift + Up / Down" : "keyboard");
        }
        ImGui::PopID();
    }

    if (!calibrating_) {
        if (ImGui::Button("Calibrate...")) {
            calibrating_ = true;
            std::fill(std::begin(calMin_), std::end(calMin_), 1.0f);
            std::fill(std::begin(calMax_), std::end(calMax_), -1.0f);
        }
        ImGui::SameLine();
        ImGui::TextDisabled("Move every stick to its limits, centre them, then press Done.");
    } else {
        ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f), "Calibrating: move all sticks and switches to their limits...");
        if (ImGui::Button("Done (sticks centred)")) {
            for (int r = 0; r < kAxisBindings; ++r) {
                AxisBinding& b = *rows[r].b;
                float raw = 0.0f;
                if (!in.axisValue(b, raw)) continue;
                if (calMax_[r] - calMin_[r] > 0.2f) {
                    b.min = calMin_[r];
                    b.max = calMax_[r];
                }
                // A trim lever stays where it is put, so its neutral is the middle of its travel.
                b.center = rows[r].springs ? raw : 0.5f * (b.min + b.max);
            }
            calibrating_ = false;
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) calibrating_ = false;
    }

    // Buttons
    if (learnButton_ != 0) {
        for (const auto& j : joys)
            for (int i = 0; i < static_cast<int>(j.buttons.size()) && learnButton_ != 0; ++i)
                if (j.buttonPressed(i)) {  // not one that was already down, such as a toggle switch
                    (learnButton_ == 1 ? s.buttonFlap : learnButton_ == 2 ? s.buttonReset : s.buttonTrim) = {i, j.guid};
                    learnButton_ = 0;
                }
    }
    auto button = [&](const char* name, const ButtonBinding& b, int id) {
        ImGui::PushID(name);
        ImGui::Text("%s: %s", name, b.button < 0 ? "none" : ("button " + std::to_string(b.button)).c_str());
        ImGui::SameLine();
        if (ImGui::SmallButton(learnButton_ == id ? "press a button..." : "learn")) learnButton_ = learnButton_ == id ? 0 : id;
        ImGui::PopID();
    };
    button("Flap switch", s.buttonFlap, 1);
    ImGui::SameLine(320);
    button("Reset", s.buttonReset, 2);
    button("Instant trim", s.buttonTrim, 3);
}

void Hud::drawMenu(const HudContext& ctx, HudActions& act) {
    Settings& s = *ctx.settings;
    const auto& lib = aircraftLibrary();
    const auto fields = Airfield::list();
    ImGui::SetNextWindowPos(ImVec2(ctx.width * 0.5f, ctx.height * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    const float menuW = std::min(860.0f, ctx.width - 40.0f);
    ImGui::SetNextWindowSizeConstraints(ImVec2(menuW, 0.0f), ImVec2(menuW, ctx.height - 40.0f));
    ImGui::Begin("VirtRC  -  RC flight simulator", nullptr,
                 ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_AlwaysAutoResize |
                     ImGuiWindowFlags_NoMove);
    if (ImGui::BeginTabBar("tabs")) {
        if (ImGui::BeginTabItem("Fly")) {
            ImGui::Columns(2, "sel", false);
            ImGui::SeparatorText("Aircraft");
            for (size_t i = 0; i < lib.size(); ++i)
                if (ImGui::Selectable(lib[i].def.name.c_str(), s.aircraft == static_cast<int>(i))) s.aircraft = static_cast<int>(i);
            s.aircraft = clampv(s.aircraft, 0, static_cast<int>(lib.size()) - 1);
            const AircraftDef& d = lib[static_cast<size_t>(s.aircraft)].def;
            ImGui::Spacing();
            ImGui::TextWrapped("%s", d.description.c_str());
            ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
            ImGui::TextWrapped("Span %.2f m  |  %.2f kg  |  wing loading %.0f g/dm2  |  thrust/weight %.2f  |  "
                               "stall ~%.1f m/s",
                               d.wingSpan(), d.mass, d.mass * 1000.0 / (d.wingArea() * 100.0),
                               d.prop.staticThrust / (d.mass * kGravity), estimatedStall(d));
            ImGui::PopStyleColor();
            ImGui::NextColumn();
            ImGui::SeparatorText("Airfield");
            for (size_t i = 0; i < fields.size(); ++i)
                if (ImGui::Selectable(fields[i].second.c_str(), s.airfield == static_cast<int>(i))) s.airfield = static_cast<int>(i);
            s.airfield = clampv(s.airfield, 0, static_cast<int>(fields.size()) - 1);
            if (ctx.field && static_cast<int>(ctx.field->kind()) == s.airfield) {
                ImGui::Spacing();
                ImGui::TextWrapped("%s", ctx.field->description().c_str());
            } else {
                Airfield preview(fields[static_cast<size_t>(s.airfield)].first);
                ImGui::Spacing();
                ImGui::TextWrapped("%s", preview.description().c_str());
            }
            ImGui::Spacing();
            ImGui::SeparatorText("Start");
            const char* starts[] = {"Aircraft default", "On the runway", "Hand launch", "In the air"};
            int st = s.startMode + 1;
            ImGui::SetNextItemWidth(220);
            if (ImGui::Combo("##start", &st, starts, 4)) s.startMode = st - 1;
            ImGui::Columns(1);
            ImGui::Spacing();
            ImGui::Separator();
            ImGui::PushFont(nullptr, 22.0f);
            if (ImGui::Button("  Fly!  ")) act.fly = true;
            ImGui::PopFont();
            if (ctx.inFlight) {
                ImGui::SameLine();
                ImGui::PushFont(nullptr, 22.0f);
                if (ImGui::Button("  Resume  ")) act.resume = true;
                ImGui::PopFont();
            }
            ImGui::SameLine(0, 30);
            if (ImGui::Button("Quit")) act.quit = true;
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Weather")) {
            bool changed = false;
            changed |= ImGui::Checkbox("Use this airfield's typical weather", &s.fieldWeather);
            if (s.fieldWeather) ImGui::BeginDisabled();
            ImGui::SetNextItemWidth(300);
            changed |= ImGui::SliderFloat("Wind speed (m/s at 10 m)", &s.windSpeed, 0.0f, 14.0f, "%.1f");
            ImGui::SetNextItemWidth(300);
            changed |= ImGui::SliderFloat("Wind from (deg)", &s.windFrom, 0.0f, 360.0f, "%.0f");
            ImGui::TextDisabled("    The runway runs 090 / 270. 270 = straight down the runway from the west.");
            ImGui::SetNextItemWidth(300);
            changed |= ImGui::SliderFloat("Turbulence", &s.turbulence, 0.0f, 1.0f, "%.2f");
            ImGui::SetNextItemWidth(300);
            changed |= ImGui::SliderFloat("Gusts", &s.gusts, 0.0f, 1.0f, "%.2f");
            changed |= ImGui::Checkbox("Thermals", &s.thermals);
            if (s.fieldWeather) ImGui::EndDisabled();
            ImGui::Spacing();
            ImGui::SeparatorText("Sky");
            ImGui::SetNextItemWidth(300);
            ImGui::SliderFloat("Time of day (h)", &s.timeOfDay, 5.5f, 20.5f, "%.1f");
            ImGui::SetNextItemWidth(300);
            ImGui::SliderFloat("Clouds", &s.clouds, 0.0f, 1.0f, "%.2f");
            if (changed) act.weatherChanged = true;
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Controls")) {
            controlsTab(ctx);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("View")) {
            int cam = s.cameraMode;
            const char* cams[] = {"Pilot view (on the flight line)", "Chase", "FPV (onboard)", "Orbit"};
            ImGui::SetNextItemWidth(300);
            if (ImGui::Combo("Camera", &cam, cams, 4)) {
                s.cameraMode = cam;
                act.cameraChanged = true;
            }
            ImGui::SetNextItemWidth(300);
            ImGui::SliderFloat("Field of view (- / = in flight)", &s.fov, 30.0f, 100.0f, "%.0f deg");
            ImGui::Checkbox("Auto zoom in pilot view (Z)", &s.autoZoom);
            if (!s.autoZoom) ImGui::BeginDisabled();
            ImGui::SetNextItemWidth(300);
            ImGui::SliderFloat("Auto zoom amount", &s.autoZoomAmount, 0.0f, 1.0f, "%.2f");
            if (!s.autoZoom) ImGui::EndDisabled();
            ImGui::TextDisabled("    0 = keep the field of view, 1 = keep the model the same size on screen");
            ImGui::SetNextItemWidth(300);
            ImGui::SliderFloat("Zoom (mouse wheel)", &s.zoom, 0.4f, 4.0f, "%.2f");
            ImGui::SeparatorText("Display");
            ImGui::Checkbox("Shadows", &s.shadows);
            if (ImGui::Checkbox("V-sync", &s.vsync)) act.vsyncChanged = true;
            ImGui::Checkbox("HUD", &s.showHud);
            ImGui::SameLine();
            ImGui::Checkbox("Telemetry", &s.showTelemetry);
            ImGui::SameLine();
            ImGui::Checkbox("Stick display", &s.showSticks);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Help")) {
            helpText();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::End();
}

}  // namespace vrc
