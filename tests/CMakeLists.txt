include(FetchContent)
FetchContent_Declare(Catch2
    GIT_REPOSITORY https://github.com/catchorg/Catch2.git
    GIT_TAG v3.8.1
    GIT_SHALLOW TRUE
    FIND_PACKAGE_ARGS 3   # use a system Catch2 v3 if one is installed
)
FetchContent_MakeAvailable(Catch2)

add_executable(harddeck_tests
    test_atmosphere.cpp
    test_airdata.cpp
    test_math.cpp
    test_concurrency.cpp
    test_instruments.cpp
    test_sim_replay.cpp
    test_aircraft.cpp
    test_input_curve.cpp
    test_input_bindings.cpp
    test_input_mapper.cpp
    test_input_sim_adapter.cpp
    test_table.cpp
    test_aero_model.cpp
    test_trim.cpp
    test_engine.cpp
    test_mass.cpp
    test_flcs.cpp
    test_hud_symbology.cpp
    test_caution_panel.cpp
    test_head_look.cpp
    test_gun_ballistics.cpp
)
target_link_libraries(harddeck_tests PRIVATE harddeck_sim harddeck_input Catch2::Catch2WithMain)

# SDL device layer smoke test: separate exe so harddeck_tests stays SDL-free.
add_executable(harddeck_input_sdl_tests test_input_sdl.cpp)
target_link_libraries(harddeck_input_sdl_tests PRIVATE harddeck_input_sdl Catch2::Catch2WithMain)

include(Catch)
catch_discover_tests(harddeck_tests)
catch_discover_tests(harddeck_input_sdl_tests PROPERTIES ENVIRONMENT "SDL_VIDEO_DRIVER=dummy")

# --- Headless end-to-end checks on the real game binary -------------------------------
add_test(NAME headless_smoke
    COMMAND harddeck --headless --duration=120 --log=${CMAKE_CURRENT_BINARY_DIR}/smoke.csv)

add_test(NAME headless_determinism
    COMMAND ${CMAKE_COMMAND}
        -DEXE=$<TARGET_FILE:harddeck>
        -DOUT_DIR=${CMAKE_CURRENT_BINARY_DIR}
        -P ${CMAKE_CURRENT_SOURCE_DIR}/determinism.cmake)

add_test(NAME replay_determinism
    COMMAND ${CMAKE_COMMAND}
        -DEXE=$<TARGET_FILE:harddeck>
        -DOUT_DIR=${CMAKE_CURRENT_BINARY_DIR}
        -P ${CMAKE_CURRENT_SOURCE_DIR}/replay.cmake)
