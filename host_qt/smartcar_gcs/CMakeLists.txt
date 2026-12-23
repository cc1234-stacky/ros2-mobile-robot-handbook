cmake_minimum_required(VERSION 3.16)
project(smartcar_gcs VERSION 0.1.0 LANGUAGES CXX)

# Standalone Qt 6 ground-station host for the SmartCar. Deliberately NOT
# part of the ROS 2 colcon package: it talks to the MCU directly over the
# same $SENS/$VEL UART protocol (see src/protocol.h).

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets SerialPort Test)

add_library(gcs_protocol STATIC src/protocol.cpp)
target_include_directories(gcs_protocol PUBLIC src)
target_link_libraries(gcs_protocol PUBLIC Qt6::Core)

add_executable(smartcar_gcs
    src/main.cpp
    src/mainwindow.cpp
    src/serialworker.cpp
    src/telemetryplot.cpp
    src/scenemapview.cpp
    src/csvrecorder.cpp
)
target_link_libraries(smartcar_gcs PRIVATE gcs_protocol Qt6::Widgets Qt6::SerialPort)

enable_testing()
add_executable(tst_protocol tests/tst_protocol.cpp)
target_link_libraries(tst_protocol PRIVATE gcs_protocol Qt6::Test)
add_test(NAME tst_protocol COMMAND tst_protocol)

add_executable(tst_host
    tests/tst_host.cpp
    src/mainwindow.cpp
    src/serialworker.cpp
    src/telemetryplot.cpp
    src/scenemapview.cpp
    src/csvrecorder.cpp
)
target_link_libraries(tst_host PRIVATE gcs_protocol Qt6::Widgets Qt6::SerialPort Qt6::Test)
add_test(NAME tst_host COMMAND tst_host)
