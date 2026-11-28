cmake_minimum_required(VERSION 3.24)
project(HardDeckLauncher LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(Qt6 COMPONENTS Widgets Core Gui REQUIRED)

add_executable(harddeck_launcher
    main_launcher.cpp
    LauncherWindow.hpp
    LauncherWindow.cpp
    MissionBrowser.hpp
    MissionBrowser.cpp
    ResultsPage.hpp
    ResultsPage.cpp
    Settings.hpp
    Settings.cpp
    Paths.hpp
    Paths.cpp
)

target_link_libraries(harddeck_launcher PRIVATE
    Qt6::Widgets
    Qt6::Core
    Qt6::Gui
)


install(TARGETS harddeck_launcher RUNTIME DESTINATION bin)
