cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico2)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(soccer_rover_final C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

file(GLOB VL53L3CX_SOURCES
    third_party/vl53l3cx/core/src/*.c
    third_party/vl53l3cx/platform/src/*.c
)

add_executable(soccer_rover_final
    src/main.cpp
    src/sensors/tca9548a.cpp
    src/sensors/vl53l3cx.cpp
    src/sensors/tcrt5000.cpp
    src/sensors/tcs34725.cpp
    src/sensors/ina219.cpp
    src/sensors/encoder.cpp
    src/imu/bno055.cpp
    src/control/drive.cpp
    src/control/pid.cpp
    src/control/servo.cpp
    src/control/positioning.cpp
    src/shared_state.cpp
    ${VL53L3CX_SOURCES}
)

target_include_directories(soccer_rover_final PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/config
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src/sensors
    ${CMAKE_CURRENT_SOURCE_DIR}/src/imu
    ${CMAKE_CURRENT_SOURCE_DIR}/src/control
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/vl53l3cx/core/inc
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/vl53l3cx/platform/inc
)

target_link_libraries(soccer_rover_final
    pico_stdlib
    hardware_i2c
    hardware_pwm
    hardware_gpio
    hardware_flash
    hardware_sync
    hardware_adc
)

pico_add_extra_outputs(soccer_rover_final)
