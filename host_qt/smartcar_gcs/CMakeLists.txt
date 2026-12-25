cmake_minimum_required(VERSION 3.16)
project(smartcar_gcs VERSION 0.2.0 LANGUAGES CXX)

# Standalone Qt 6 ground-station host for the SmartCar. Deliberately NOT
# part of the ROS 2 colcon package: it talks to the MCU directly over the
# same $SENS/$VEL UART protocol (see src/protocol.h).

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

option(SMARTCAR_REQUIRE_OPENCV "Fail configure if OpenCV is missing" OFF)

find_package(Qt6 REQUIRED COMPONENTS Widgets SerialPort OpenGLWidgets Test)
if(SMARTCAR_REQUIRE_OPENCV)
    find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
else()
    find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs)
endif()

add_library(gcs_protocol STATIC src/protocol.cpp)
target_include_directories(gcs_protocol PUBLIC src)
target_link_libraries(gcs_protocol PUBLIC Qt6::Core)

set(HOST_SOURCES
    src/mainwindow.cpp
    src/serialworker.cpp
    src/telemetryplot.cpp
    src/scenemapview.cpp
    src/glviewport.cpp
    src/csvrecorder.cpp
)

set(HOST_LIBS gcs_protocol Qt6::Widgets Qt6::SerialPort Qt6::OpenGLWidgets)
set(HOST_DEFS "")
set(HOST_INCS "")

if(OpenCV_FOUND)
    message(STATUS "SmartCar GCS: OpenCV ${OpenCV_VERSION} found — enabling Vision Lab & tst_vision")
    list(APPEND HOST_SOURCES src/visionprocessor.cpp src/visionpanel.cpp)
    list(APPEND HOST_LIBS ${OpenCV_LIBS})
    list(APPEND HOST_DEFS SMARTCAR_HAS_OPENCV=1)
    list(APPEND HOST_INCS ${OpenCV_INCLUDE_DIRS})
else()
    message(STATUS "SmartCar GCS: OpenCV not found — Vision Lab disabled")
endif()

add_executable(smartcar_gcs src/main.cpp ${HOST_SOURCES})
target_include_directories(smartcar_gcs PRIVATE ${HOST_INCS})
target_compile_definitions(smartcar_gcs PRIVATE ${HOST_DEFS})
target_link_libraries(smartcar_gcs PRIVATE ${HOST_LIBS})

enable_testing()
add_executable(tst_protocol tests/tst_protocol.cpp)
target_link_libraries(tst_protocol PRIVATE gcs_protocol Qt6::Test)
add_test(NAME tst_protocol COMMAND tst_protocol)

add_executable(tst_host tests/tst_host.cpp ${HOST_SOURCES})
target_include_directories(tst_host PRIVATE ${HOST_INCS})
target_compile_definitions(tst_host PRIVATE ${HOST_DEFS})
target_link_libraries(tst_host PRIVATE ${HOST_LIBS} Qt6::Test)
add_test(NAME tst_host COMMAND tst_host)

if(OpenCV_FOUND)
    add_executable(tst_vision tests/tst_vision.cpp src/visionprocessor.cpp)
    target_include_directories(tst_vision PRIVATE src ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(tst_vision PRIVATE Qt6::Test ${OpenCV_LIBS})
    add_test(NAME tst_vision COMMAND tst_vision)
endif()
