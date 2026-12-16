cmake_minimum_required(VERSION 3.20)
project(DroneRadar VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Qt6 COMPONENTS Core Gui Widgets Bluetooth Network QUIET)

add_library(drone_core
    src/core/RemoteId.cpp
    src/core/RfProcessor.cpp
    src/core/State.cpp
)
target_include_directories(drone_core PUBLIC src)

enable_testing()
add_executable(drone_core_tests
    tests/RemoteIdTests.cpp
)
target_link_libraries(drone_core_tests PRIVATE drone_core)
add_test(NAME drone_core_tests COMMAND drone_core_tests)

if(Qt6_FOUND)
    set(CMAKE_AUTOMOC ON)
    set(CMAKE_AUTORCC ON)
    set(CMAKE_AUTOUIC ON)

    add_executable(DroneRadar
        src/app/main.cpp
        src/app/MainWindow.cpp
        src/app/SensorAdapters.cpp
    )
    target_include_directories(DroneRadar PRIVATE src)
    target_link_libraries(DroneRadar PRIVATE
        drone_core
        Qt6::Core
        Qt6::Gui
        Qt6::Widgets
        Qt6::Bluetooth
        Qt6::Network
    )
    if(WIN32)
        target_compile_definitions(DroneRadar PRIVATE DRONE_WINDOWS)
    endif()
else()
    message(STATUS "Qt 6 not found; building portable core and tests only")
endif()
