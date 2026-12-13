#include "app/App.h"

#include "render/GL.h"
#include "sim/MathUtil.h"

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <cmath>
#include <cstdio>

namespace vrc {

namespace {
void glfwError(int code, const char* msg) { std::fprintf(stderr, "GLFW error %d: %s\n", code, msg); }
constexpr double kPhysicsStep = 0.001;  // 1 kHz: stiff gear springs and tyre friction need it
}  // namespace

App::~App() {
    if (window_) {
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        aircraft_.reset();
        glfwDestroyWindow(window_);
    }
    glfwTerminate();
}

bool App::init(const AppOptions& opt) {
    opt_ = opt;
    settings_.load(opt.settingsPath);
    if (opt.aircraft >= 0) settings_.aircraft = opt.aircraft;
    if (opt.airfield >= 0) settings_.airfield = opt.airfield;
    if (opt.start >= 0) settings_.startMode = opt.start;
    if (opt.camera >= 0) settings_.cameraMode = opt.camera;
    if (opt.timeOfDay >= 0.0) settings_.timeOfDay = static_cast<float>(opt.timeOfDay);
    settings_.aircraft = clampv(settings_.aircraft, 0, static_cast<int>(aircraftLibrary().size()) - 1);
    settings_.airfield = clampv(settings_.airfield, 0, static_cast<int>(Airfield::list().size()) - 1);

    glfwSetErrorCallback(glfwError);
    if (!glfwInit()) return false;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    if (opt.hidden) glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    GLFWmonitor* mon = opt.fullscreen ? glfwGetPrimaryMonitor() : nullptr;
    int w = opt.width, h = opt.height;
    if (mon) {
        const GLFWvidmode* vm = glfwGetVideoMode(mon);
        w = vm->width;
        h = vm->height;
    }
    window_ = glfwCreateWindow(w, h, "VirtRC - RC Flight Simulator", mon, nullptr);
    if (!window_) return false;
    glfwMakeContextCurrent(window_);
    if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress))) {
        std::fprintf(stderr, "Failed to load OpenGL\n");
        return false;
    }
    glfwSwapInterval(settings_.vsync && opt.screenshot.empty() ? 1 : 0);
    glfwSetWindowUserPointer(window_, this);
    glfwSetKeyCallback(window_, [](GLFWwindow* win, int k, int sc, int a, int m) {
        static_cast<App*>(glfwGetWindowUserPointer(win))->onKey(k, sc, a, m);
    });
    glfwSetScrollCallback(window_, [](GLFWwindow* win, double, double dy) {
        static_cast<App*>(glfwGetWindowUserPointer(win))->onScroll(dy);
    });

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr;
    hud_.init();
    ImGui_ImplGlfw_InitForOpenGL(window_, true);  // chains the callbacks installed above
    ImGui_ImplOpenGL3_Init("#version 330");

    glEnable(GL_MULTISAMPLE);
    if (!renderer_.init()) {
        std::fprintf(stderr, "Renderer initialisation failed\n");
        return false;
    }
    camera_.setMode(static_cast<CameraMode>(clampv(settings_.cameraMode, 0, static_cast<int>(CameraMode::Count) - 1)));
    applySelection();
    hud_.menuOpen = opt.menu && (opt.screenshot.empty() || opt.showMenuInShot);
    inFlight_ = !hud_.menuOpen;  // nothing to resume until the first flight
    return true;
}

StartMode App::startMode() const {
    if (settings_.startMode < 0) return aircraftLibrary()[static_cast<size_t>(settings_.aircraft)].preferredStart;
    return static_cast<StartMode>(clampv(settings_.startMode, 0, 2));
}

void App::applySelection() {
    const auto& lib = aircraftLibrary();
    bool changed = false;
    if (!field_ || settings_.airfield != loadedField_) {
        field_ = std::make_unique<Airfield>(Airfield::list()[static_cast<size_t>(settings_.airfield)].first);
        renderer_.setAirfield(*field_);
        loadedField_ = settings_.airfield;
        changed = true;
    }
    if (!aircraft_ || settings_.aircraft != loadedAircraft_) {
        const AircraftDef& def = lib[static_cast<size_t>(settings_.aircraft)].def;
        aircraft_ = std::make_unique<Aircraft>(def);
        renderer_.setAircraft(def);
        loadedAircraft_ = settings_.aircraft;
        changed = true;
    }
    if (changed) {
        // Fly the model as a modeller would have trimmed it (air density depends on the field).
        trim_ = defaultTrim(aircraft_->def(), *field_);
        input_.setDefaultTrims(trim_.aileron, trim_.elevator, trim_.rudder);
    }
    applyWeather();
    resetAircraft();
    inFlight_ = true;
}

void App::applyWeather() {
    WindSettings w = field_->defaultWind();
    if (!settings_.fieldWeather) {
        w.speed = settings_.windSpeed;
        w.fromDeg = settings_.windFrom;
        w.turbulence = settings_.turbulence;
        w.gusts = settings_.gusts;
        w.thermals = settings_.thermals;
    } else {
        settings_.windSpeed = static_cast<float>(w.speed);
        settings_.windFrom = static_cast<float>(w.fromDeg);
        settings_.turbulence = static_cast<float>(w.turbulence);
        settings_.gusts = static_cast<float>(w.gusts);
        settings_.thermals = w.thermals;
    }
    atmo_.configure(w, field_.get());
}

void App::resetAircraft() {
    const Runway& rw = field_->runway();
    const WindSettings& w = atmo_.settings();
    // Take off into the wind: the runway runs east-west along world X.
    const glm::dvec3 toward = atmo_.meanDirection();
    const bool west = toward.x >= 0.0 || w.speed < 0.3;
    const double heading = deg2rad(west ? 270.0 : 90.0);
    const double sx = west ? 1.0 : -1.0;
    const double vs = aircraft_->stallSpeed(atmo_.density());
    input_.reset();
    switch (startMode()) {
        case StartMode::Runway:
            aircraft_->resetOnGround(atmo_, *field_, sx * (rw.halfLength - 6.0), 0.0, heading);
            break;
        case StartMode::HandLaunch: {
            const glm::dvec3 eye = field_->pilotEye();
            const glm::dvec3 pos(eye.x, eye.y + 0.1, eye.z - 1.5);
            const double hdg = w.speed > 1.0 ? deg2rad(w.fromDeg) : heading;
            const double thr = aircraft_->def().prop.folding ? 1.0 : 0.75;
            aircraft_->resetInAir(pos, hdg, 1.5 * vs, deg2rad(6.0), thr);
            aircraft_->velocity += atmo_.wind(pos, 1.8);
            input_.setThrottle(thr);
            break;
        }
        case StartMode::InAir: {
            // Start in trimmed level flight (same angle of attack as the trim point).
            const double x = sx * 110.0;
            const glm::dvec3 pos(x, field_->terrainHeight(x, 0.0) + 40.0, 0.0);
            const double V = trim_.ok ? trim_.speed : 1.8 * vs;
            const double pitch = trim_.ok ? trim_.pitch - trim_.gamma : deg2rad(2.0);
            const double thr = trim_.ok ? trim_.throttle : 0.55;
            aircraft_->resetInAir(pos, heading, V, pitch, thr);
            aircraft_->velocity += atmo_.wind(pos, 40.0);
            input_.setThrottle(thr);
            break;
        }
    }
    {
        // Servos start at the trimmed positions, not centred.
        ServoState sv;
        const ControlInputs c = input_.controls(settings_);
        sv.aileron = c.aileron;
        sv.elevator = c.elevator;
        sv.rudder = c.rudder;
        sv.throttle = c.throttle;
        sv.flap = c.flap;
        aircraft_->setServos(sv);
    }
    camera_.reset(*aircraft_, *field_);
    accumulator_ = 0.0;
    paused_ = false;
    hud_.clearMessages();
}

void App::onKey(int key, int, int action, int mods) {
    if (action != GLFW_PRESS && action != GLFW_REPEAT) return;
    ImGuiIO& io = ImGui::GetIO();
    if (key == GLFW_KEY_ESCAPE && action == GLFW_PRESS) {
        if (hud_.showHelp) {
            hud_.showHelp = false;
            return;
        }
        if (inFlight_) hud_.menuOpen = !hud_.menuOpen;
        return;
    }
    if (hud_.menuOpen || io.WantCaptureKeyboard) return;
    const bool shift = (mods & GLFW_MOD_SHIFT) != 0;
    if (shift) {
        switch (key) {
            case GLFW_KEY_UP: input_.trimStep(1, -1); return;
            case GLFW_KEY_DOWN: input_.trimStep(1, +1); return;
            case GLFW_KEY_LEFT: input_.trimStep(0, -1); return;
            case GLFW_KEY_RIGHT: input_.trimStep(0, +1); return;
            case GLFW_KEY_A: input_.trimStep(2, -1); return;
            case GLFW_KEY_D: input_.trimStep(2, +1); return;
            default: break;
        }
    }
    if (action != GLFW_PRESS) return;
    switch (key) {
        case GLFW_KEY_R: resetAircraft(); break;
        case GLFW_KEY_C:
            camera_.cycle();
            settings_.cameraMode = static_cast<int>(camera_.mode());
            camera_.reset(*aircraft_, *field_);
            hud_.message(cameraModeName(camera_.mode()), MessageKind::Info, 1.5);
            break;
        case GLFW_KEY_P:
        case GLFW_KEY_PAUSE: paused_ = !paused_; break;
        case GLFW_KEY_H: settings_.showHud = !settings_.showHud; break;
        case GLFW_KEY_F: {
            input_.cycleFlap();
            const char* n[] = {"Flaps up", "Flaps half", "Flaps full"};
            hud_.message(n[input_.flapSwitch()], MessageKind::Info, 1.5);
            break;
        }
        case GLFW_KEY_X:
            settings_.lowRates = !settings_.lowRates;
            hud_.message(settings_.lowRates ? "Low rates" : "High rates", MessageKind::Info, 1.5);
            break;
        case GLFW_KEY_Z:
            settings_.autoZoom = !settings_.autoZoom;
            hud_.message(settings_.autoZoom ? "Auto zoom on" : "Auto zoom off", MessageKind::Info, 1.5);
            break;
        case GLFW_KEY_F1: hud_.showHelp = !hud_.showHelp; break;
        case GLFW_KEY_T: instantTrim(); break;
        case GLFW_KEY_MINUS:
        case GLFW_KEY_KP_SUBTRACT:
        case GLFW_KEY_EQUAL:
        case GLFW_KEY_KP_ADD: {
            const bool wider = key == GLFW_KEY_EQUAL || key == GLFW_KEY_KP_ADD;
            settings_.fov = clampv(settings_.fov + (wider ? 5.0f : -5.0f), 30.0f, 100.0f);
            char buf[48];
            std::snprintf(buf, sizeof(buf), "Field of view %.0f deg", settings_.fov);
            hud_.message(buf, MessageKind::Info, 1.5);
            break;
        }
        default: break;
    }
}

void App::instantTrim() {
    const TrimChange c = input_.instantTrim();
    std::string text;
    auto add = [&](const char* name, double d) {
        if (std::fabs(d) < 0.005) return;
        char buf[40];
        std::snprintf(buf, sizeof(buf), "%s%s %+.0f", text.empty() ? "" : ",  ", name, d * 100.0);
        text += buf;
    };
    add("elevator", c.elevator);
    add("aileron", c.aileron);
    add("rudder", c.rudder);
    if (text.empty())
        hud_.message("Instant trim: hold the model straight and level with the sticks, then press T", MessageKind::Info, 4.0);
    else
        hud_.message("Trimmed: " + text, MessageKind::Good, 2.5);
}

void App::handleEvents() {
    for (const auto& e : aircraft_->takeEvents()) {
        switch (e.type) {
            case AircraftEvent::Type::Touchdown: {
                MessageKind k = e.value < 0.8 ? MessageKind::Good : (e.value < 1.4 ? MessageKind::Info : MessageKind::Warning);
                hud_.message(e.text, k, 5.0);
                break;
            }
            case AircraftEvent::Type::Bounce: hud_.message(e.text, MessageKind::Warning, 3.0); break;
            case AircraftEvent::Type::Crash: hud_.message("CRASH: " + e.text + "   (R to reset)", MessageKind::Bad, 8.0); break;
            default: break;
        }
    }
}

void App::stepSimulation(double frameDt) {
    if (paused_ || hud_.menuOpen) return;
    accumulator_ += std::min(frameDt, 0.1);
    const ControlInputs c = input_.controls(settings_);
    while (accumulator_ >= kPhysicsStep) {
        atmo_.update(kPhysicsStep);
        aircraft_->step(kPhysicsStep, c, atmo_, *field_);
        accumulator_ -= kPhysicsStep;
        simTime_ += kPhysicsStep;
    }
    handleEvents();
}

void App::renderFrame(double dt) {
    int w = 0, h = 0;
    glfwGetFramebufferSize(window_, &w, &h);
    if (w <= 0 || h <= 0) return;
    RenderParams p;
    p.view = camera_.view();
    p.proj = camera_.projection(static_cast<float>(w) / static_cast<float>(h));
    p.camPos = camera_.eye();
    p.width = w;
    p.height = h;
    p.time = simTime_;
    p.timeOfDay = settings_.timeOfDay;
    p.cloudCover = settings_.clouds;
    p.shadows = settings_.shadows;
    p.aircraft = aircraft_.get();
    p.atmosphere = &atmo_;
    if (camera_.mode() == CameraMode::Cockpit) p.propDiscOpacity = 0.3f;
    renderer_.render(p);

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
    HudContext ctx;
    ctx.settings = &settings_;
    ctx.aircraft = aircraft_.get();
    ctx.atmosphere = &atmo_;
    ctx.field = field_.get();
    ctx.input = &input_;
    ctx.camera = camera_.mode();
    const glm::mat4 v = camera_.view();
    ctx.cameraForward = -glm::vec3(v[0][2], v[1][2], v[2][2]);
    ctx.paused = paused_;
    ctx.inFlight = inFlight_;
    ctx.fps = fps_;
    ctx.width = w;
    ctx.height = h;
    const bool menuWasOpen = hud_.menuOpen;
    HudActions a = hud_.draw(ctx, dt);
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

    if (a.fly) {
        applySelection();
        hud_.menuOpen = false;
        settings_.save(opt_.settingsPath);
        if (!hintShown_) {
            hud_.message("Trim: Shift + arrows, or hold it level and press T.   Field of view: - / =.   F1: help",
                         MessageKind::Info, 9.0);
            hintShown_ = true;
        }
    }
    if (a.resume) hud_.menuOpen = false;
    if (a.quit) quit_ = true;
    if (a.weatherChanged) applyWeather();
    if (a.cameraChanged) {
        camera_.setMode(static_cast<CameraMode>(settings_.cameraMode));
        camera_.reset(*aircraft_, *field_);
    }
    if (a.vsyncChanged) glfwSwapInterval(settings_.vsync ? 1 : 0);
    if (menuWasOpen && !hud_.menuOpen) accumulator_ = 0.0;
}

int App::run() {
    if (!opt_.screenshot.empty()) {
        // Automation: simulate hands-off, render a few frames and save a PNG.
        if (opt_.throttle >= 0.0) input_.setThrottle(opt_.throttle);
        const double frame = 1.0 / 60.0;
        for (double t = 0.0; t < opt_.simSeconds; t += frame) {
            const ControlInputs c = input_.controls(settings_);
            for (int i = 0; i < static_cast<int>(frame / kPhysicsStep + 0.5); ++i) {
                atmo_.update(kPhysicsStep);
                aircraft_->step(kPhysicsStep, c, atmo_, *field_);
                simTime_ += kPhysicsStep;
            }
            handleEvents();
            camera_.update(frame, *aircraft_, *field_, settings_, glm::vec2(0.0f), 0.0f);
        }
        int w = 0, h = 0;
        for (int i = 0; i < std::max(1, opt_.frames); ++i) {
            glfwPollEvents();
            camera_.update(frame, *aircraft_, *field_, settings_, glm::vec2(0.0f), 0.0f);
            renderFrame(frame);
            glfwGetFramebufferSize(window_, &w, &h);
            if (i + 1 < opt_.frames) glfwSwapBuffers(window_);
        }
        const bool ok = renderer_.saveScreenshot(opt_.screenshot, w, h);
        std::printf("%s %s (%dx%d)\n", ok ? "Saved" : "Failed to save", opt_.screenshot.c_str(), w, h);
        const Telemetry& t = aircraft_->telemetry();
        std::printf("aircraft: pos (%.1f, %.1f, %.1f) airspeed %.1f m/s alt %.1f m%s%s\n", aircraft_->position.x,
                    aircraft_->position.y, aircraft_->position.z, t.airspeed, t.altitudeAGL,
                    aircraft_->crashed() ? " CRASHED: " : "", aircraft_->crashReason().c_str());
        return ok ? 0 : 1;
    }

    double last = glfwGetTime();
    while (!glfwWindowShouldClose(window_) && !quit_) {
        glfwPollEvents();
        const double now = glfwGetTime();
        const double dt = std::min(now - last, 0.25);
        last = now;
        if (dt > 0.0) fps_ += (1.0 / dt - fps_) * 0.05;
        ImGuiIO& io = ImGui::GetIO();
        input_.update(window_, dt, settings_, io.WantCaptureKeyboard || hud_.menuOpen);
        if (input_.resetRequested()) resetAircraft();
        if (input_.instantTrimRequested()) instantTrim();
        stepSimulation(dt);

        double mx = 0, my = 0;
        glfwGetCursorPos(window_, &mx, &my);
        glm::vec2 drag(0.0f);
        if (!io.WantCaptureMouse && glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS)
            drag = glm::vec2(static_cast<float>(mx - lastMouseX_), static_cast<float>(my - lastMouseY_));
        lastMouseX_ = mx;
        lastMouseY_ = my;
        const float wheel = io.WantCaptureMouse ? 0.0f : wheel_;
        wheel_ = 0.0f;
        camera_.update(dt, *aircraft_, *field_, settings_, drag, wheel);

        renderFrame(dt);
        glfwSwapBuffers(window_);
    }
    settings_.save(opt_.settingsPath);
    return 0;
}

}  // namespace vrc
