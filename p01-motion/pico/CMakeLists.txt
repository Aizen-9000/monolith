cmake_minimum_required(VERSION 3.13)

if (NOT DEFINED PICO_SDK_PATH)
    set(PICO_SDK_PATH $ENV{PICO_SDK_PATH})
endif()

include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(p01_motion C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(PICO_BOARD pico CACHE STRING "Pico board")
option(P01_MOTION_WATCHDOG "Enable the RP2040 hardware watchdog" ON)

pico_sdk_init()

add_executable(p01_motion
    main.c
    hal_rp2040.c
    profile.c
    ../src/stepper_core.c
)

pico_set_float_implementation(p01_motion none)
pico_set_double_implementation(p01_motion none)

target_include_directories(p01_motion PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../include
)

pico_add_linker_script_override_path(p01_motion ${CMAKE_CURRENT_LIST_DIR}/linker FILES default_text_excludes.incl)

target_compile_options(p01_motion PRIVATE -Wall -Wextra)

if (P01_MOTION_WATCHDOG)
    target_compile_definitions(p01_motion PRIVATE P01_MOTION_WATCHDOG=1)
else()
    target_compile_definitions(p01_motion PRIVATE P01_MOTION_WATCHDOG=0)
endif()

target_link_libraries(p01_motion PRIVATE
    pico_stdlib
    pico_stdio_usb
    hardware_watchdog
)

pico_enable_stdio_usb(p01_motion 1)
pico_enable_stdio_uart(p01_motion 0)
pico_add_extra_outputs(p01_motion)
