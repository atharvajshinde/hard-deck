# M1b input layer.
#   harddeck_input      pure, deterministic mapping logic (no SDL): curves, bindings JSON, virtual stick, mapper
#   harddeck_input_sdl  SDL3 device layer on top (game executable only)
include(FetchContent)
FetchContent_Declare(nlohmann_json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG v3.11.3
    GIT_SHALLOW TRUE
    FIND_PACKAGE_ARGS 3.11   # prefer a system nlohmann_json
)
FetchContent_MakeAvailable(nlohmann_json)

add_library(harddeck_input STATIC
    AxisCurve.cpp
    InputBindings.cpp
    InputMapper.cpp
    SimFrameAdapter.cpp
    VirtualStick.cpp
)
target_include_directories(harddeck_input PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(harddeck_input PUBLIC harddeck_options PRIVATE nlohmann_json::nlohmann_json)

add_library(harddeck_input_sdl STATIC SdlInputDevices.cpp)
target_link_libraries(harddeck_input_sdl PUBLIC harddeck_input SDL3::SDL3)
