cmake_minimum_required(VERSION 3.13)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(pico_seeder C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(pico_seeder
    src/main.c
    src/config/config.c
    src/gps/nmea_parser.c
    src/motor/stepper.c
    src/motor/encoder.c
    src/motor/ground_wheel.c
    src/seeder/seeder_logic.c
    src/sensor/infrared.c
    src/storage/sd_card.c
    src/control/pid_controller.c
    src/control/steering_actuator.c
    src/vision/ov7670.c
    src/vision/line_detection.c
)

target_include_directories(pico_seeder PRIVATE
    src
    src/config
    src/gps
    src/motor
    src/seeder
    src/sensor
    src/storage
    src/control
    src/vision
)

target_link_libraries(pico_seeder
    pico_stdlib
    hardware_uart
    hardware_pwm
    hardware_gpio
    hardware_spi
    hardware_timer
    hardware_irq
    hardware_i2c
    pico_multicore
)

pico_add_extra_outputs(pico_seeder)

pico_enable_stdio_usb(pico_seeder 1)
pico_enable_stdio_uart(pico_seeder 0)
