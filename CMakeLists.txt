cmake_minimum_required(VERSION 3.24)
project(HardDeck VERSION 0.1.0 LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(HARDDECK_NATIVE "Tune for the build machine's CPU (-march=native). Non-portable binary." OFF)
option(HARDDECK_BUILD_LAUNCHER "Build the Qt6 launcher" ON)
option(HARDDECK_BUILD_TESTS "Build unit and validation tests" ON)
option(HARDDECK_SANITIZE "Build with AddressSanitizer + UBSan" OFF)

# ---------------------------------------------------------------------------
# Shared compile settings
#   * No -ffast-math: the simulation must be deterministic and NaNs must surface.
#   * -ffp-contract=off: no silent FMA fusion, so results match across CPUs/compilers.
# ---------------------------------------------------------------------------
add_library(harddeck_options INTERFACE)
target_compile_options(harddeck_options INTERFACE
    -Wall -Wextra -Wpedantic -Werror=return-type
    -ffp-contract=off
)
if(HARDDECK_NATIVE)
    target_compile_options(harddeck_options INTERFACE -march=native)
endif()
if(HARDDECK_SANITIZE)
    target_compile_options(harddeck_options INTERFACE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(harddeck_options INTERFACE -fsanitize=address,undefined)
endif()

find_package(Threads REQUIRED)
find_package(OpenGL REQUIRED)
find_package(SDL3 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(EPOXY REQUIRED IMPORTED_TARGET epoxy)

# ---------------------------------------------------------------------------
# harddeck_sim: everything that runs without a window (physics, systems, weapons).
# Linked by the game, the headless runner and the tests.
# ---------------------------------------------------------------------------
add_library(harddeck_sim STATIC
    src/core/Atmosphere.cpp
    src/core/RigidBody6DOF.cpp
    src/systems/PhysicalInstruments.cpp
    src/systems/EngineThermodynamics.cpp
    src/systems/ElectricalHydraulicNetwork.cpp
    src/weapons/GunBallistics.cpp
    src/weapons/WeaponsSystem.cpp
    src/sim/Aircraft.cpp
    src/sim/SimWorld.cpp
    src/sim/SimThread.cpp
    src/sim/InputRecording.cpp
    src/sim/InputScript.cpp
    src/fdm/AeroData.cpp
    src/fdm/AeroModel.cpp
    src/fdm/Trim.cpp
    src/fdm/F100Engine.cpp
    src/fdm/MassModel.cpp
    src/avionics/HudSymbology.cpp
    src/avionics/CautionPanel.cpp
)
target_include_directories(harddeck_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(harddeck_sim PUBLIC harddeck_options Threads::Threads)

# nlohmann_json: aero/aircraft data loading (M2a). System package first, else fetch.
include(FetchContent)
FetchContent_Declare(nlohmann_json
    URL https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz
    FIND_PACKAGE_ARGS 3.11
)
FetchContent_MakeAvailable(nlohmann_json)
target_link_libraries(harddeck_sim PRIVATE nlohmann_json::nlohmann_json)
target_compile_definitions(harddeck_sim PUBLIC HARDDECK_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")

add_executable(harddeck_trim tools/trim/main.cpp)
target_link_libraries(harddeck_trim PRIVATE harddeck_sim)

# ---------------------------------------------------------------------------
# Shaders: data/shaders/* are embedded into a generated translation unit.
# ---------------------------------------------------------------------------
set(SHADER_DIR ${CMAKE_CURRENT_SOURCE_DIR}/data/shaders)
file(GLOB SHADER_SOURCES CONFIGURE_DEPENDS
    ${SHADER_DIR}/*.vert ${SHADER_DIR}/*.frag ${SHADER_DIR}/*.comp ${SHADER_DIR}/*.glsl)
set(EMBEDDED_SHADERS_CPP ${CMAKE_CURRENT_BINARY_DIR}/generated/EmbeddedShaders.cpp)
add_custom_command(
    OUTPUT ${EMBEDDED_SHADERS_CPP}
    COMMAND ${CMAKE_COMMAND} -DSHADER_DIR=${SHADER_DIR} -DOUTPUT=${EMBEDDED_SHADERS_CPP}
            -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/EmbedShaders.cmake
    DEPENDS ${SHADER_SOURCES} ${CMAKE_CURRENT_SOURCE_DIR}/cmake/EmbedShaders.cmake
    COMMENT "Embedding GLSL shaders"
    VERBATIM
)

# ---------------------------------------------------------------------------
# Game executable
# ---------------------------------------------------------------------------
add_executable(harddeck
    src/main.cpp
    src/render/GLContext.cpp
    src/render/GpuTimer.cpp
    src/render/CockpitMeshRenderer.cpp
    src/render/HudRenderer.cpp
    src/render/ShaderLibrary.cpp
    src/audio/SimAudio.cpp
    ${EMBEDDED_SHADERS_CPP}
)
target_link_libraries(harddeck PRIVATE
    harddeck_sim
    OpenGL::GL
    SDL3::SDL3
    PkgConfig::EPOXY
)

# M1b input layer (src/input): harddeck_input + harddeck_input_sdl
add_subdirectory(src/input)

# ---------------------------------------------------------------------------
# Install: bin/harddeck, bin/harddeck_launcher, share/harddeck/data, desktop entry, icon
# ---------------------------------------------------------------------------
include(GNUInstallDirs)
install(TARGETS harddeck RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY data/ DESTINATION ${CMAKE_INSTALL_DATADIR}/harddeck/data)
install(FILES packaging/harddeck.desktop DESTINATION ${CMAKE_INSTALL_DATADIR}/applications)
install(FILES packaging/harddeck.svg
        DESTINATION ${CMAKE_INSTALL_DATADIR}/icons/hicolor/scalable/apps)
install(FILES packaging/harddeck.metainfo.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/metainfo)

if(HARDDECK_BUILD_LAUNCHER)
    add_subdirectory(launcher)
endif()

if(HARDDECK_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
target_link_libraries(harddeck PRIVATE harddeck_input_sdl)
