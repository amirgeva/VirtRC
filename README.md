# VirtRC
RC Plane Simulator

A 3D radio-control model aircraft simulator written in C++17 with OpenGL 3.3.
It has a strip-theory flight model, wind with gusts and turbulence, ground effect,
sprung landing gear with tyre friction, and soft sun shadows of the model on the ground.

![Skylark Trainer on the paved runway at Green Meadow](docs/screenshots/runway.png)

| | |
|---|---|
| ![Trainer over the lake in the evening](docs/screenshots/lakeside-evening.png) Evening at Lakeside | ![Glider climbing after a hand launch](docs/screenshots/ridge-glider.png) Hand-launched glider at Ridge Top |
| ![Onboard view from the Falcon Sport](docs/screenshots/fpv.png) Onboard (FPV) view | ![Aircraft and airfield selection](docs/screenshots/menu.png) Aircraft and airfield menu |

## Features

**Aircraft**

| Model | Type | Notes |
|---|---|---|
| Skylark Trainer | 1.6 m high-wing tricycle | Flat-bottom airfoil, dihedral and washout make it stable. Flaperons for slow landings. |
| Falcon Sport | 1.4 m low-wing taildragger | Symmetric airfoil, fast, rolls about 320°/s. |
| Hornet 3D | 0.96 m profile foamie | Huge control throws and high thrust-to-weight, for hovering and harriers. |
| Albatross Glider | 2 m electric glider | Folding prop and a monowheel. Hand launch it and soar the ridge or thermals. |

**Airfields:** each has a 100 m runway, trees, bushes, houses and a windsock.

| Field | Runway | Surroundings | Typical weather |
|---|---|---|---|
| Green Meadow | Paved | Farmhouse, barn and a row of poplars | Light breeze |
| Ridge Top | Grass | Strip on a ridge with a slope to the north | Wind blows up the slope (slope lift), thermals |
| Lakeside | Grass | A lake, cottages and willows | Water landings are not recommended |

**Flight model**

* **Aerodynamics.** Every lifting surface is split into spanwise strips. Each strip sees its own local airflow:
  * the aircraft's motion and rotation
  * wind and turbulence at that point
  * the propeller slipstream, with swirl
  * wing downwash on the tail, with a lag
  * ground effect
* **Airfoils.** Coefficients cover the full ±180° range, from attached flow through stall to flat-plate flow.
  * Control surfaces use thin-airfoil flap theory: lift change, pitching moment and drag.
* **Flaperons.** The flap switch droops both ailerons together. Aileron commands are still mixed on top.
* **Propeller.** Thrust falls with advance ratio, and a stopped prop windmills.
  * Spool-up has a time constant.
  * The model feels torque reaction, gyroscopic moments and slipstream swirl.
  * Each model has its own built-in right thrust and down thrust.
* **Atmosphere.**
  * Wind follows a boundary-layer profile: weaker near the ground.
  * Turbulence is frozen and carried along with the wind.
  * Discrete gusts travel downwind.
  * Ridge lift and thermals.
  * Air density depends on field elevation.
* **Landing gear.** Each leg is a spring and damper, and bottoms out hard.
  * Tyres have rolling resistance and side grip, limited by a friction circle.
  * The nose or tail wheel steers.
  * The surface matters: asphalt, mown grass or rough grass.
* **Landings and crashes.**
  * Touchdowns are rated from butter to very hard, and bounces are detected.
  * Landing too hard collapses the gear.
  * The prop can strike the ground.
  * Wingtips, nose and tail have contact points.
  * The model can hit trees, houses and the windsock.
* **Default trims.** Each model starts with the trims a modeller would set:
  * level hands-off cruise for powered models, a glide for the glider
  * aileron and rudder trim that cancel torque at that speed

**Rendering**

* Two shadow maps:
  * a static, high-resolution map for the scenery
  * a second map that follows the model, so its shadow stays sharp at any distance
* The model's shadow uses percentage-closer soft shadows (PCSS) with the sun's real angular size:
  * sharp where the wheels touch the ground
  * softer as the model climbs away
* The spinning propeller disc casts a faint shadow.
* Time of day moves the sun. There is a cumulus layer, haze and a tone-mapped linear lighting pipeline.
* The terrain is procedural: mown stripes, runway markings, a lake shore and rock on the slopes.
* All aircraft geometry is built from the same definitions the physics uses.
  * The control surfaces, propeller, wheels and steering move with the simulation.

## Building

Requirements:
* CMake 3.21 or newer
* a C++17 compiler (Visual Studio 2022 on Windows; GCC or Clang with Ninja on Linux)
* [vcpkg](https://github.com/microsoft/vcpkg), with `VCPKG_ROOT` set

The project uses vcpkg manifest mode, so the dependencies (GLFW, glad, GLM, stb, Dear ImGui) are installed automatically during configure.

```sh
# Windows
cmake --preset windows
cmake --build build/windows --config Release
build/windows/Release/VirtRC.exe

# Linux
cmake --preset linux
cmake --build build/linux
build/linux/VirtRC
```

Configure with `-DVIRTRC_BUILD_APP=OFF` to build only the simulation library and the headless `flighttest` tool.

## Flying

Pick an aircraft, an airfield and a start (runway, hand launch or in the air) in the menu, then press **Fly!**.
You stand on the flight line, as at a real field. Take off and land into the wind; the windsock and the wind arrow show its direction.

| Key | Action |
|---|---|
| Up / Down | Elevator (Down = pull = nose up) |
| Left / Right | Ailerons |
| A / D | Rudder and ground steering |
| W / S, 1-9, 0 | Throttle up / down, presets, idle |
| F | Flaperons: up / half / full |
| Shift + arrows, Shift + A / D | Trims (Shift + Up = nose down) |
| T | Instant trim: hold the model level with the sticks for a moment, then press T |
| - / = | Narrower / wider field of view |
| X | Low / high rates |
| C | Camera: pilot view, chase, FPV, orbit |
| Mouse wheel, right-drag | Zoom, orbit |
| Z | Auto zoom in pilot view |
| R | Reset |
| P | Pause |
| H | Hide the HUD |
| F1 | Help |
| Esc | Menu |

The keyboard sticks spring back to centre. For proper flying, use a USB RC transmitter or a gamepad:

* **Transmitter or joystick.** On the **Controls** page, press **Assign** next to a control and move it, then invert and calibrate the axes. Controls can be on different devices, such as a separate stick and throttle. You can also bind a flap switch and a reset button there. **Elev trim** puts the elevator trim on a lever: its middle position is the model's own trim, and it adds to the trim keys. The keyboard still works: a held key overrides its axis, and the throttle keys hold until you move the throttle.
* **Gamepad.** Gamepads are recognised automatically:
  * right stick: ailerons and elevator
  * left stick: rudder, and throttle up or down
  * bumpers: flaps
  * D-pad: trims
  * Y: instant trim
  * Start: reset

Rates and expo are set per channel. Each model starts with trims for hands-off level flight at about two-thirds throttle. It climbs when you add power and descends when you reduce it, as a real model does. Adjust the trims in flight, or set them on the Controls page.

The field of view and the amount of auto zoom in the pilot view are on the **View** page. Settings are saved to `virtrc.ini` in the working directory.

### Command line

```
VirtRC [--aircraft N] [--field N] [--start runway|hand|air] [--camera N] [--time H]
       [--size W H] [--fullscreen] [--settings FILE]
       [--shot FILE.png [--sim SECONDS] [--throttle T] [--frames N] [--show-menu] [--hidden]]
```

`--shot` renders a screenshot and exits. `--sim` first flies hands-off for that many seconds. Together they are useful for automated checks.

## Flight test tool

`flighttest` runs headless checks on every aircraft:
* control directions
* trim speeds and throttle across the speed range
* glide ratio
* hands-off stability, with and without the default trims
* roll rate and stall behaviour
* takeoff run
* how strongly adding power pitches the nose up, and a full-power climb with the elevator left at its trim
* landings at different sink rates

Run it after changing an aircraft definition:

```sh
build/windows/Release/flighttest.exe            # all aircraft
build/windows/Release/flighttest.exe Glider     # aircraft whose name contains "Glider"
build/windows/Release/flighttest.exe -v         # also print time traces and moment breakdowns
```

## Source layout

| Path | Contents |
|---|---|
| `src/sim/` | Flight dynamics, airfoils, atmosphere, airfields, aircraft definitions and the trim solver. No graphics code. |
| `src/render/` | OpenGL renderer: shaders, shadow maps, procedural aircraft and scenery meshes. |
| `src/app/` | Window, main loop (physics at a fixed 1 kHz), input, cameras, HUD and menus (Dear ImGui), settings. |
| `tools/flighttest.cpp` | The headless flight test tool. |

Coordinates:
* World: +X east, +Y up, +Z south (OpenGL convention). The runway runs east-west along X.
* Aircraft body: +X forward, +Y up, +Z right, with the origin at the centre of gravity.
