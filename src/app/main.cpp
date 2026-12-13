// VirtRC - an RC airplane flight simulator.
#include "app/App.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace {

void usage() {
    std::printf(
        "VirtRC - RC flight simulator\n"
        "  --fullscreen            run fullscreen\n"
        "  --size W H              window size\n"
        "  --aircraft N            0 trainer, 1 sport, 2 3D foamie, 3 glider\n"
        "  --field N               0 Green Meadow, 1 Ridge Top, 2 Lakeside\n"
        "  --start runway|hand|air start position\n"
        "  --camera N              0 pilot, 1 chase, 2 FPV, 3 orbit\n"
        "  --time H                time of day (hours)\n"
        "  --settings FILE         settings file (default virtrc.ini)\n"
        "Automation:\n"
        "  --shot FILE.png         render and save a screenshot, then exit\n"
        "  --sim SECONDS           simulate hands-off before the screenshot\n"
        "  --throttle T            throttle (0..1) for --sim\n"
        "  --frames N              frames to render before saving (default 3)\n"
        "  --show-menu             include the menu in the screenshot\n"
        "  --hidden                don't show the window\n");
}

}  // namespace

int main(int argc, char** argv) {
    vrc::AppOptions opt;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--help" || a == "-h") {
            usage();
            return 0;
        } else if (a == "--fullscreen") {
            opt.fullscreen = true;
        } else if (a == "--size") {
            opt.width = std::atoi(next());
            opt.height = std::atoi(next());
        } else if (a == "--aircraft") {
            opt.aircraft = std::atoi(next());
        } else if (a == "--field") {
            opt.airfield = std::atoi(next());
        } else if (a == "--start") {
            std::string s = next();
            opt.start = s == "runway" ? 0 : s == "hand" ? 1 : s == "air" ? 2 : -1;
        } else if (a == "--camera") {
            opt.camera = std::atoi(next());
        } else if (a == "--time") {
            opt.timeOfDay = std::atof(next());
        } else if (a == "--settings") {
            opt.settingsPath = next();
        } else if (a == "--shot") {
            opt.screenshot = next();
        } else if (a == "--sim") {
            opt.simSeconds = std::atof(next());
        } else if (a == "--throttle") {
            opt.throttle = std::atof(next());
        } else if (a == "--frames") {
            opt.frames = std::atoi(next());
        } else if (a == "--show-menu") {
            opt.showMenuInShot = true;
        } else if (a == "--hidden") {
            opt.hidden = true;
        } else {
            std::fprintf(stderr, "Unknown option %s\n", a.c_str());
            usage();
            return 1;
        }
    }
    vrc::App app;
    if (!app.init(opt)) {
        std::fprintf(stderr, "Failed to initialise\n");
        return 1;
    }
    return app.run();
}
