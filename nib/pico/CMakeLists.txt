# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
# The NIB bench firmware (nib_main.c: the board library nib_core.c on the Pico SDK), for one board at a time.
#
#   cmake -S nib/pico -B build-nib -DNIB_BOARD=yd_rp2040 -DPICO_SDK_PATH=/path/to/pico-sdk
#   cmake --build build-nib          ->  build-nib/nib_bench.uf2
#
# NIB_BOARD: feather_rp2350 (the default), yd_rp2040, pico (an RP2040 Pico), pico2 (an RP2350 Pico 2).
# The Feather's also builds with the tile's firmware (firmware/CMakeLists.txt, picospinn_nib).
cmake_minimum_required(VERSION 3.13)

set(NIB_BOARD feather_rp2350 CACHE STRING "feather_rp2350, yd_rp2040, pico or pico2")
if(NIB_BOARD STREQUAL "feather_rp2350")
    set(PICO_BOARD adafruit_feather_rp2350 CACHE STRING "" FORCE)
    set(PICO_PLATFORM rp2350-arm-s CACHE STRING "" FORCE)
    set(NIB_BOARD_DEFINE NIB_BOARD_FEATHER_RP2350=1)
elseif(NIB_BOARD STREQUAL "yd_rp2040")
    # (the SDK has no board file for the YD-RP2040: it is a Pico to the SDK, with more flash than the SDK then uses)
    set(PICO_BOARD pico CACHE STRING "" FORCE)
    set(PICO_PLATFORM rp2040 CACHE STRING "" FORCE)
    set(NIB_BOARD_DEFINE NIB_BOARD_YD_RP2040=1)
elseif(NIB_BOARD STREQUAL "pico")
    set(PICO_BOARD pico CACHE STRING "" FORCE)
    set(PICO_PLATFORM rp2040 CACHE STRING "" FORCE)
    set(NIB_BOARD_DEFINE NIB_BOARD_PICO=1)
elseif(NIB_BOARD STREQUAL "pico2")
    set(PICO_BOARD pico2 CACHE STRING "" FORCE)
    set(PICO_PLATFORM rp2350-arm-s CACHE STRING "" FORCE)
    set(NIB_BOARD_DEFINE NIB_BOARD_PICO=1)
else()
    message(FATAL_ERROR "NIB_BOARD: feather_rp2350, yd_rp2040, pico or pico2 (not ${NIB_BOARD})")
endif()

include(pico_sdk_import.cmake)
project(nib_bench C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

add_executable(nib_bench nib_main.c ${CMAKE_CURRENT_LIST_DIR}/../nib_core.c)
target_include_directories(nib_bench PRIVATE ${CMAKE_CURRENT_LIST_DIR}/..)
target_compile_definitions(nib_bench PRIVATE ${NIB_BOARD_DEFINE})
pico_generate_pio_header(nib_bench ${CMAKE_CURRENT_LIST_DIR}/ws2812.pio)
target_compile_options(nib_bench PRIVATE -Wall -Wextra)
target_link_libraries(nib_bench pico_stdlib hardware_uart hardware_pio)
pico_enable_stdio_usb(nib_bench 1)
pico_enable_stdio_uart(nib_bench 0)
pico_add_extra_outputs(nib_bench)
