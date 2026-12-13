cmake_minimum_required(VERSION 3.21)

# Use the vcpkg toolchain even when configuring without a preset. It must be set
# before project(). FindStb.cmake, among others, is only found through it.
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE AND DEFINED ENV{VCPKG_ROOT})
  file(TO_CMAKE_PATH "$ENV{VCPKG_ROOT}/scripts/buildsystems/vcpkg.cmake" _vcpkg_toolchain)
  if(EXISTS "${_vcpkg_toolchain}")
    set(CMAKE_TOOLCHAIN_FILE "${_vcpkg_toolchain}" CACHE FILEPATH "vcpkg toolchain file")
  endif()
endif()

project(VirtRC VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(VIRTRC_BUILD_APP "Build the OpenGL simulator (otherwise only the simulation core and tools)" ON)

find_package(glm CONFIG REQUIRED)
if(VIRTRC_BUILD_APP)
  find_package(glfw3 CONFIG REQUIRED)
  find_package(glad CONFIG REQUIRED)
  find_package(imgui CONFIG REQUIRED)
  find_package(Stb REQUIRED)
endif()

if(MSVC)
  add_compile_options(/W3 /permissive- /MP /utf-8)
  add_compile_definitions(_USE_MATH_DEFINES NOMINMAX _CRT_SECURE_NO_WARNINGS)
else()
  add_compile_options(-Wall -Wextra -Wno-unused-parameter)
endif()

# ---------------------------------------------------------------------------
# Simulation core: flight dynamics, atmosphere, airfields. No rendering code,
# so it can be used by headless tools.
# ---------------------------------------------------------------------------
add_library(virtrc_sim STATIC
  src/sim/Noise.cpp
  src/sim/Airfoil.cpp
  src/sim/AircraftLibrary.cpp
  src/sim/Atmosphere.cpp
  src/sim/Airfield.cpp
  src/sim/Aircraft.cpp
  src/sim/Trim.cpp
)
target_include_directories(virtrc_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(virtrc_sim PUBLIC glm::glm)
target_compile_definitions(virtrc_sim PUBLIC GLM_FORCE_SILENT_WARNINGS)

# ---------------------------------------------------------------------------
# The simulator application
# ---------------------------------------------------------------------------
if(VIRTRC_BUILD_APP)
add_executable(VirtRC
  src/app/main.cpp
  src/app/App.cpp
  src/app/Input.cpp
  src/app/Settings.cpp
  src/app/CameraController.cpp
  src/app/Hud.cpp
  src/render/Shader.cpp
  src/render/Mesh.cpp
  src/render/MeshBuilder.cpp
  src/render/AircraftModel.cpp
  src/render/Scenery.cpp
  src/render/ShadowMap.cpp
  src/render/Renderer.cpp
  src/render/Shaders.cpp
  src/render/Textures.cpp
)
target_include_directories(VirtRC PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src ${Stb_INCLUDE_DIR})
target_link_libraries(VirtRC PRIVATE virtrc_sim glfw glad::glad imgui::imgui)
if(WIN32)
  set_target_properties(VirtRC PROPERTIES VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:VirtRC>")
endif()
endif()

# ---------------------------------------------------------------------------
# Headless flight test: trims every aircraft, checks stability, takeoff and
# landing behaviour. Useful when tuning aircraft definitions.
# ---------------------------------------------------------------------------
add_executable(flighttest tools/flighttest.cpp)
target_link_libraries(flighttest PRIVATE virtrc_sim)
