cmake_minimum_required(VERSION 3.16)
project(car_base LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(WITH_PIGPIO "Link/load libpigpio.so on Raspberry Pi Linux" OFF)

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)
find_package(Threads REQUIRED)

set(RACE_GIT_REV "open-source")
set(RACE_GIT_TAG "v1.0")
set(RACE_CONFIG_DEFAULTS_SHA "base")
set(RACE_LANE_DEFAULTS_SHA "none")
configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/src/common/build_version.hpp.in
    ${CMAKE_CURRENT_BINARY_DIR}/generated/common/build_version.hpp
    @ONLY
)

add_library(car_base STATIC
    src/common/build_info.cpp
    src/common/config.cpp
    src/common/frame_writer.cpp
    src/common/log.cpp
    src/hal/actuator.cpp
    src/hal/audio.cpp
    src/hal/camera.cpp
    src/hal/exposure.cpp
    src/hal/gimbal.cpp
    src/hal/gimbal_streamer.cpp
    src/hal/wit_imu.cpp
    src/plugin/runtime_engine.cpp
)

target_include_directories(car_base PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_BINARY_DIR}/generated
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(car_base PUBLIC
    ${OpenCV_LIBS}
    Threads::Threads
)

if(UNIX AND NOT APPLE)
    target_link_libraries(car_base PUBLIC dl)
endif()

if(WITH_PIGPIO)
    target_compile_definitions(car_base PUBLIC RACE_WITH_PIGPIO=1)
endif()

if(MSVC)
    target_compile_options(car_base PRIVATE /W4)
else()
    target_compile_options(car_base PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(car_runner src/main_runner.cpp)
target_link_libraries(car_runner PRIVATE car_base)

add_executable(pwm_probe tools/pwm_probe.cpp)
target_link_libraries(pwm_probe PRIVATE car_base)

include(CTest)
if(BUILD_TESTING)
    add_executable(test_foundation tests/test_foundation.cpp)
    target_link_libraries(test_foundation PRIVATE car_base)
    if(NOT MSVC)
        target_compile_options(test_foundation PRIVATE -UNDEBUG)
    endif()
    add_test(NAME test_foundation COMMAND test_foundation)
endif()
