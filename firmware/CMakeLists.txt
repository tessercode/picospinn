# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
# PicoSpinn firmware.
#
#   cmake -S firmware -B build -DPICO_SDK_PATH=/path/to/pico-sdk
#   cmake --build build          ->  build/picospinn_bringup.uf2
#
# Host unit tests (no SDK, no hardware) live in tests/:
#   cmake -S firmware/tests -B build-tests && cmake --build build-tests && ctest --test-dir build-tests
cmake_minimum_required(VERSION 3.13)

set(PICOSPINN_BOARD feather_tile CACHE STRING "Board profile in firmware/boards/")
if(PICOSPINN_BOARD STREQUAL "feather_tile")
    set(PICO_BOARD adafruit_feather_rp2350 CACHE STRING "" FORCE)
endif()
set(PICO_PLATFORM rp2350-arm-s CACHE STRING "rp2350-arm-s or rp2350-riscv")
# Nodes with 8 MB PSRAM (Feather #6130, or the PSRAM fitted to a #6000): GPIO 8 is the PSRAM
# chip-select, so the firmware never touches it and takes y from boards/inventory.h instead of
# the SY strap. Leave the carrier's SY strap resistors off for these nodes (docs/11).
option(PICOSPINN_PSRAM "Nodes have PSRAM on GPIO 8: do not read the SY slot strap" OFF)
if(PICOSPINN_PSRAM)
    add_compile_definitions(PICOSPINN_PSRAM=1)
endif()

include(pico_sdk_import.cmake)
project(picospinn C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

# The version the nodes report ("!info" on a node, "!ctrl" on the tile controller, as "fw <version>"):
# the commit the firmware was built from, with "+" if firmware/ had changes not yet committed.
# It is worked out when cmake configures, so configure again after a commit (cmake -S firmware -B build).
set(PICOSPINN_VERSION "unknown")
find_package(Git QUIET)
if(GIT_FOUND)
    execute_process(COMMAND ${GIT_EXECUTABLE} -C ${CMAKE_CURRENT_LIST_DIR} rev-parse --short=7 HEAD
                    OUTPUT_VARIABLE PICOSPINN_COMMIT OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET RESULT_VARIABLE PICOSPINN_GIT_FAILED)
    if(NOT PICOSPINN_GIT_FAILED)
        execute_process(COMMAND ${GIT_EXECUTABLE} -C ${CMAKE_CURRENT_LIST_DIR} status --porcelain -- .
                        OUTPUT_VARIABLE PICOSPINN_CHANGES OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
        set(PICOSPINN_VERSION "${PICOSPINN_COMMIT}")
        if(PICOSPINN_CHANGES)
            set(PICOSPINN_VERSION "${PICOSPINN_COMMIT}+")
        endif()
    endif()
endif()
message(STATUS "PicoSpinn firmware version: ${PICOSPINN_VERSION}")
add_compile_definitions(PICOSPINN_VERSION="${PICOSPINN_VERSION}")

add_library(picospinn_core STATIC
    src/core/packet.c
    src/core/coords.c
    src/core/router.c
    src/core/linkproto.c
    src/core/disc.c
    src/core/traffic.c
    src/core/mcast.c
    src/core/switch.c
    src/core/spiketest.c
    src/core/lif.c
    src/core/net.c
    src/core/plast.c
    src/core/synfire.c
    src/core/experiment.c
    src/core/state.c
    src/core/cartpole.c
    src/core/trials.c
    src/core/world.c
    src/core/worlds.c
    src/core/wscript.c
    src/core/wsrun.c
    src/core/frame.c
    src/core/fill.c
    src/core/recfmt.c
    src/core/nodestats.c)
target_include_directories(picospinn_core PUBLIC include)
target_compile_options(picospinn_core PRIVATE -Wall -Wextra)
# set-up code stays in flash; the nodes' RAM is for what a step runs (include/picospinn/cold.h)
target_compile_definitions(picospinn_core PRIVATE PS_COLD_IN_FLASH=1)
# a node's routing table: 512 entries, not the simulator's 1024 (include/picospinn/router.h). PUBLIC: the table is
# a field of the firmware's own structures too.
target_compile_definitions(picospinn_core PUBLIC PS_RT_MAX_ENTRIES=512u)

add_executable(picospinn_bringup src/target/main.c)
pico_generate_pio_header(picospinn_bringup ${CMAKE_CURRENT_LIST_DIR}/src/target/ws2812.pio)
target_compile_definitions(picospinn_bringup PRIVATE
    PICOSPINN_BOARD_HEADER="${CMAKE_CURRENT_LIST_DIR}/boards/${PICOSPINN_BOARD}.h")
target_link_libraries(picospinn_bringup
    picospinn_core pico_stdlib pico_multicore pico_unique_id hardware_pio)
pico_enable_stdio_usb(picospinn_bringup 1)
pico_enable_stdio_uart(picospinn_bringup 1)
# Run entirely from SRAM so XIP-cache traffic (flash, later PSRAM) cannot
# stall the router core (docs/02 §6.2).
pico_set_binary_type(picospinn_bringup copy_to_ram)
pico_add_extra_outputs(picospinn_bringup)

# Test of the 8 MB PSRAM on a Feather (chip-select on GPIO 8): the whole chip written and read back,
# and is it fast enough to hold the synapses that learn? Results on the USB console and, in a
# carrier tile, over the side channel too: `pspinn flash` it to the nodes and read /dev/ttyACM1-4.
add_executable(picospinn_psram_test src/target/psram_test.c src/target/psram.c src/target/side_uart.c)
target_compile_definitions(picospinn_psram_test PRIVATE
    PICOSPINN_BOARD_HEADER="${CMAKE_CURRENT_LIST_DIR}/boards/${PICOSPINN_BOARD}.h")
target_link_libraries(picospinn_psram_test picospinn_core pico_stdlib hardware_clocks hardware_gpio hardware_sync)
pico_enable_stdio_usb(picospinn_psram_test 1)
pico_enable_stdio_uart(picospinn_psram_test 0)
pico_set_binary_type(picospinn_psram_test copy_to_ram)
pico_add_extra_outputs(picospinn_psram_test)

# Measurements P4 and P6 of docs/17: DMA to and from the PSRAM (its bandwidth, its cost to a core,
# and the cache around it), and a spike's cost hashing every target against a compiled row in SRAM
# or PSRAM. Read like picospinn_psram_test's.
add_executable(picospinn_psram_bench src/target/psram_bench.c src/target/psram.c src/target/side_uart.c)
target_compile_definitions(picospinn_psram_bench PRIVATE
    PICOSPINN_BOARD_HEADER="${CMAKE_CURRENT_LIST_DIR}/boards/${PICOSPINN_BOARD}.h")
target_link_libraries(picospinn_psram_bench picospinn_core pico_stdlib hardware_clocks hardware_dma hardware_sync hardware_xip_cache)
pico_enable_stdio_usb(picospinn_psram_bench 1)
pico_enable_stdio_uart(picospinn_psram_bench 0)
pico_set_binary_type(picospinn_psram_bench copy_to_ram)
pico_add_extra_outputs(picospinn_psram_bench)

# The learning engine itself with its weights in PSRAM, on the same bench Feather: the node's own
# plast.c and lif.c, built with room for more synapses than a node allows today.
add_executable(picospinn_psram_plast src/target/psram_plast.c src/target/psram.c src/core/plast.c src/core/lif.c)
target_include_directories(picospinn_psram_plast PRIVATE include)
target_compile_definitions(picospinn_psram_plast PRIVATE PS_PLAST_MAX_SYN=262144u)
target_link_libraries(picospinn_psram_plast pico_stdlib hardware_clocks hardware_gpio hardware_sync)
pico_enable_stdio_usb(picospinn_psram_plast 1)
pico_enable_stdio_uart(picospinn_psram_plast 0)
pico_set_binary_type(picospinn_psram_plast copy_to_ram)
pico_add_extra_outputs(picospinn_psram_plast)

# Milestone M2: single-node link loopback (N port wired to S port).
add_executable(picospinn_loopback src/target/loopback.c src/target/link.c)
pico_generate_pio_header(picospinn_loopback ${CMAKE_CURRENT_LIST_DIR}/src/target/ws2812.pio)
pico_generate_pio_header(picospinn_loopback ${CMAKE_CURRENT_LIST_DIR}/src/target/link_tx.pio)
pico_generate_pio_header(picospinn_loopback ${CMAKE_CURRENT_LIST_DIR}/src/target/link_rx.pio)
target_compile_definitions(picospinn_loopback PRIVATE
    PS_RT_NO_STATS
    PICOSPINN_BOARD_HEADER="${CMAKE_CURRENT_LIST_DIR}/boards/${PICOSPINN_BOARD}.h")
target_link_libraries(picospinn_loopback
    picospinn_core pico_stdlib pico_unique_id hardware_pio hardware_dma)
pico_enable_stdio_usb(picospinn_loopback 1)
pico_enable_stdio_uart(picospinn_loopback 1)
pico_set_binary_type(picospinn_loopback copy_to_ram)
pico_add_extra_outputs(picospinn_loopback)

# Milestones M3/M4: node firmware (link protocol, discovery, test traffic on all ports).
add_executable(picospinn_node src/target/node.c src/target/link.c src/target/slot.c)
pico_generate_pio_header(picospinn_node ${CMAKE_CURRENT_LIST_DIR}/src/target/ws2812.pio)
pico_generate_pio_header(picospinn_node ${CMAKE_CURRENT_LIST_DIR}/src/target/link_tx.pio)
pico_generate_pio_header(picospinn_node ${CMAKE_CURRENT_LIST_DIR}/src/target/link_rx.pio)
target_compile_definitions(picospinn_node PRIVATE
    PICOSPINN_BOARD_HEADER="${CMAKE_CURRENT_LIST_DIR}/boards/${PICOSPINN_BOARD}.h")
target_link_libraries(picospinn_node
    picospinn_core pico_stdlib pico_unique_id hardware_pio hardware_dma)
pico_enable_stdio_usb(picospinn_node 1)
pico_enable_stdio_uart(picospinn_node 0)    # USB only: a floating UART RX must not inject commands
pico_set_binary_type(picospinn_node copy_to_ram)
pico_add_extra_outputs(picospinn_node)

# Milestone M5: router firmware (switch, locally built multicast tables, routed test traffic).
add_executable(picospinn_router src/target/router_main.c src/target/link.c src/target/slot.c)
pico_generate_pio_header(picospinn_router ${CMAKE_CURRENT_LIST_DIR}/src/target/ws2812.pio)
pico_generate_pio_header(picospinn_router ${CMAKE_CURRENT_LIST_DIR}/src/target/link_tx.pio)
pico_generate_pio_header(picospinn_router ${CMAKE_CURRENT_LIST_DIR}/src/target/link_rx.pio)
target_compile_definitions(picospinn_router PRIVATE
    PICOSPINN_BOARD_HEADER="${CMAKE_CURRENT_LIST_DIR}/boards/${PICOSPINN_BOARD}.h")
target_link_libraries(picospinn_router
    picospinn_core pico_stdlib pico_unique_id hardware_pio hardware_dma)
pico_enable_stdio_usb(picospinn_router 1)
pico_enable_stdio_uart(picospinn_router 0)
pico_set_binary_type(picospinn_router copy_to_ram)
pico_add_extra_outputs(picospinn_router)

# Milestone M6: SYNC timestep + LIF neurons on core 0, router on core 1; synfire ring.
add_executable(picospinn_neuro src/target/neuro_main.c src/target/link.c src/target/slot.c)
pico_generate_pio_header(picospinn_neuro ${CMAKE_CURRENT_LIST_DIR}/src/target/ws2812.pio)
pico_generate_pio_header(picospinn_neuro ${CMAKE_CURRENT_LIST_DIR}/src/target/link_tx.pio)
pico_generate_pio_header(picospinn_neuro ${CMAKE_CURRENT_LIST_DIR}/src/target/link_rx.pio)
target_compile_definitions(picospinn_neuro PRIVATE
    PICOSPINN_BOARD_HEADER="${CMAKE_CURRENT_LIST_DIR}/boards/${PICOSPINN_BOARD}.h")
target_link_libraries(picospinn_neuro
    picospinn_core pico_stdlib pico_multicore pico_unique_id hardware_pio hardware_dma hardware_pwm hardware_xip_cache)
pico_enable_stdio_usb(picospinn_neuro 1)
pico_enable_stdio_uart(picospinn_neuro 0)
pico_set_binary_type(picospinn_neuro copy_to_ram)
pico_add_extra_outputs(picospinn_neuro)

# Milestone M7: experiments as data. The M6 split, plus the loader: the host sends an
# experiment blob to the root, which floods it to every node (tools/loader/psload.py).
add_executable(picospinn_exp src/target/exp_main.c src/target/link.c src/target/slot.c src/target/side_uart.c src/target/side_test.c src/target/psram.c)
pico_generate_pio_header(picospinn_exp ${CMAKE_CURRENT_LIST_DIR}/src/target/ws2812.pio)
pico_generate_pio_header(picospinn_exp ${CMAKE_CURRENT_LIST_DIR}/src/target/link_tx.pio)
pico_generate_pio_header(picospinn_exp ${CMAKE_CURRENT_LIST_DIR}/src/target/link_rx.pio)
# RAM: no node output prints a float, and nothing allocates (docs/06-test-log.md)
target_compile_definitions(picospinn_exp PRIVATE
    PICO_PRINTF_SUPPORT_FLOAT=0 PICO_PRINTF_SUPPORT_EXPONENTIAL=0 PICO_HEAP_SIZE=0x100
    PICOSPINN_BOARD_HEADER="${CMAKE_CURRENT_LIST_DIR}/boards/${PICOSPINN_BOARD}.h")
target_link_libraries(picospinn_exp
    picospinn_core pico_stdlib pico_multicore pico_unique_id hardware_pio hardware_dma hardware_pwm hardware_xip_cache)
pico_enable_stdio_usb(picospinn_exp 1)
pico_enable_stdio_uart(picospinn_exp 0)
pico_set_binary_type(picospinn_exp copy_to_ram)
# the link rings go first in RAM, so their alignment (to a ring's size) never costs padding
# (ld warns that RAM is used before the SDK's memory map declares it; the layout is right:
#  .link_rings at 0x20000000, then the vector table, code and data)
target_link_options(picospinn_exp PRIVATE "-Wl,-T,${CMAKE_CURRENT_LIST_DIR}/boards/rings_first.ld")
target_link_options(picospinn_exp PRIVATE "-Wl,-T,${CMAKE_CURRENT_LIST_DIR}/boards/cold_strings.ld")
add_custom_command(TARGET picospinn_exp POST_BUILD VERBATIM
    COMMAND python3 ${CMAKE_CURRENT_LIST_DIR}/boards/check_cold_strings.py ${CMAKE_OBJDUMP} $<TARGET_FILE:picospinn_exp>)
pico_add_extra_outputs(picospinn_exp)

# A tile of one: the same node firmware for a single Feather on USB, with no neighbours and no
# controller (docs/14-one-node.md). It is node (0,0) of a 1 x 1 torus whatever its serial number.
add_executable(picospinn_exp_solo src/target/exp_main.c src/target/link.c src/target/slot.c src/target/side_uart.c src/target/side_test.c src/target/psram.c)
pico_generate_pio_header(picospinn_exp_solo ${CMAKE_CURRENT_LIST_DIR}/src/target/ws2812.pio)
pico_generate_pio_header(picospinn_exp_solo ${CMAKE_CURRENT_LIST_DIR}/src/target/link_tx.pio)
pico_generate_pio_header(picospinn_exp_solo ${CMAKE_CURRENT_LIST_DIR}/src/target/link_rx.pio)
target_compile_definitions(picospinn_exp_solo PRIVATE
    PICO_PRINTF_SUPPORT_FLOAT=0 PICO_PRINTF_SUPPORT_EXPONENTIAL=0 PICO_HEAP_SIZE=0x100 PICOSPINN_SOLO=1
    PICOSPINN_BOARD_HEADER="${CMAKE_CURRENT_LIST_DIR}/boards/${PICOSPINN_BOARD}.h")
target_link_libraries(picospinn_exp_solo
    picospinn_core pico_stdlib pico_multicore pico_unique_id hardware_pio hardware_dma hardware_pwm hardware_xip_cache)
pico_enable_stdio_usb(picospinn_exp_solo 1)
pico_enable_stdio_uart(picospinn_exp_solo 0)
pico_set_binary_type(picospinn_exp_solo copy_to_ram)
target_link_options(picospinn_exp_solo PRIVATE "-Wl,-T,${CMAKE_CURRENT_LIST_DIR}/boards/rings_first.ld")
target_link_options(picospinn_exp_solo PRIVATE "-Wl,-T,${CMAKE_CURRENT_LIST_DIR}/boards/cold_strings.ld")
add_custom_command(TARGET picospinn_exp_solo POST_BUILD VERBATIM
    COMMAND python3 ${CMAKE_CURRENT_LIST_DIR}/boards/check_cold_strings.py ${CMAKE_OBJDUMP} $<TARGET_FILE:picospinn_exp_solo>)
pico_add_extra_outputs(picospinn_exp_solo)

# A NIB on a Feather RP2350 (docs/25, step P3): the portable board library (../nib/nib_core.c) on the Pico SDK, and a
# bench program round it. TX GPIO0 to the controller's A0, RX GPIO1 to its A1, GND to GND. (The same program for other
# boards, an RP2040 among them, builds by itself: ../nib/pico/CMakeLists.txt.)
add_executable(picospinn_nib ${CMAKE_CURRENT_LIST_DIR}/../nib/pico/nib_main.c ${CMAKE_CURRENT_LIST_DIR}/../nib/nib_core.c)
target_compile_definitions(picospinn_nib PRIVATE NIB_BOARD_FEATHER_RP2350=1)
target_include_directories(picospinn_nib PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../nib)
pico_generate_pio_header(picospinn_nib ${CMAKE_CURRENT_LIST_DIR}/src/target/ws2812.pio)
target_compile_options(picospinn_nib PRIVATE -Wall -Wextra)
target_link_libraries(picospinn_nib pico_stdlib hardware_uart hardware_pio)
pico_enable_stdio_usb(picospinn_nib 1)
pico_enable_stdio_uart(picospinn_nib 0)
pico_add_extra_outputs(picospinn_nib)

# Phase 1.5 tile controller (docs/08-tile-controller.md): SYNC + five USB CDC ports
# (its console and the four nodes' side channels). Runs on the spare Feather RP2350.
# The flash helper that runs on a node during SWD programming: built freestanding for 0x20000000,
# embedded in the controller as a word array (flash_stub.h).
set(STUB_DIR ${CMAKE_CURRENT_LIST_DIR}/src/controller/stub)
add_custom_command(
    OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/flash_stub.h
    COMMAND ${CMAKE_C_COMPILER} -Os -mcpu=cortex-m33 -mthumb -ffreestanding -nostdlib -fno-pic
            -fno-delete-null-pointer-checks -Wall -Wextra -Werror -T ${STUB_DIR}/flash_stub.ld
            -Wl,--no-warn-rwx-segments -o ${CMAKE_CURRENT_BINARY_DIR}/flash_stub.elf ${STUB_DIR}/flash_stub.c
    COMMAND ${CMAKE_OBJCOPY} -O binary ${CMAKE_CURRENT_BINARY_DIR}/flash_stub.elf ${CMAKE_CURRENT_BINARY_DIR}/flash_stub.bin
    COMMAND python3 ${STUB_DIR}/bin2h.py ${CMAKE_CURRENT_BINARY_DIR}/flash_stub.bin ${CMAKE_CURRENT_BINARY_DIR}/flash_stub.h
    DEPENDS ${STUB_DIR}/flash_stub.c ${STUB_DIR}/flash_stub.ld ${STUB_DIR}/bin2h.py
    VERBATIM)
# The chat (CDC 5, plain words) and its language model can be left out to recover their memory; see the
# build options in README.md. Without the chat, CDC 5 stays (so the other ports and CMSIS-DAP keep
# their numbers) and only says the firmware was built without it.
option(PICOSPINN_CHAT "controller: the chat port's plain-words interface" ON)
option(PICOSPINN_CHAT_MODEL "controller: the chat's language model on core 1 (needs PICOSPINN_CHAT)" ON)
if(PICOSPINN_CHAT_MODEL AND NOT PICOSPINN_CHAT)
    message(STATUS "PICOSPINN_CHAT is OFF, so the chat's model is left out too")
    set(PICOSPINN_CHAT_MODEL OFF)
endif()
set(CTRL_CHAT_SOURCES)
if(PICOSPINN_CHAT)
    list(APPEND CTRL_CHAT_SOURCES src/controller/chat.c src/controller/chat_answer.c)
endif()
if(PICOSPINN_CHAT_MODEL)
    list(APPEND CTRL_CHAT_SOURCES src/controller/chat_model.c)
endif()
add_executable(picospinn_ctrl src/controller/ctrl_main.c src/controller/usb_descriptors.c src/controller/swd.c
    src/controller/swd_flash.c src/controller/dap.c src/controller/env.c src/controller/standalone.c src/controller/oled.c ${CTRL_CHAT_SOURCES}
    ${CMAKE_CURRENT_BINARY_DIR}/flash_stub.h)
# The Phase 2 carrier switches the nodes' 5 V on GPIO8 (!power off/cycle). The breadboard tile has no switch, and
# the pin cannot tell the two apart (RP2350 erratum E9), so it is a build choice: ON (the default) for the carrier,
# OFF for the breadboard tile.
option(PICOSPINN_NODE_POWER_SWITCH "controller: the board has the carrier's node power switch on GPIO8" ON)
target_compile_definitions(picospinn_ctrl PRIVATE PICOSPINN_NODE_POWER_SWITCH=$<BOOL:${PICOSPINN_NODE_POWER_SWITCH}>)
target_compile_definitions(picospinn_ctrl PRIVATE PICOSPINN_CHAT=$<BOOL:${PICOSPINN_CHAT}>
    PICOSPINN_CHAT_MODEL=$<BOOL:${PICOSPINN_CHAT_MODEL}>)
# the chat's model reads at most 16 words a request: its workspace is then 42 KB (chat_model.h)
target_compile_definitions(picospinn_ctrl PRIVATE CM_MAXT=16)
# an experiment's world reads its blob from the SWD image buffer, so a blob for a tile with PSRAM fits
# (env.c, docs/17 step 3a)
target_compile_definitions(picospinn_ctrl PRIVATE PS_ENV_BLOB_IN_IMG=1)
message(STATUS "controller: chat ${PICOSPINN_CHAT}, chat model ${PICOSPINN_CHAT_MODEL}")
# With a model file at hand, the build also writes picospinn_ctrl+model.uf2: the firmware and the model in one
# copy (tools/flash/uf2.py). The model is not in git; tools/chat/model/export.py writes it.
set(PICOSPINN_CHAT_MODEL_FILE "${CMAKE_CURRENT_LIST_DIR}/../tools/chat/model/model/chat_model.bin" CACHE FILEPATH
    "the chat's model, added to picospinn_ctrl+model.uf2 when it exists")
target_include_directories(picospinn_ctrl PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
target_include_directories(picospinn_ctrl PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
pico_generate_pio_header(picospinn_ctrl ${CMAKE_CURRENT_LIST_DIR}/src/controller/uart_pio.pio)
pico_generate_pio_header(picospinn_ctrl ${CMAKE_CURRENT_LIST_DIR}/src/target/ws2812.pio)
target_include_directories(picospinn_ctrl PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src/controller)
target_link_libraries(picospinn_ctrl
    picospinn_core pico_stdlib pico_unique_id hardware_pio hardware_dma hardware_pwm hardware_uart hardware_flash hardware_sync
    hardware_i2c pico_multicore pico_flash tinyusb_device tinyusb_board)
pico_enable_stdio_usb(picospinn_ctrl 0)
pico_enable_stdio_uart(picospinn_ctrl 0)
pico_add_extra_outputs(picospinn_ctrl)
if(PICOSPINN_CHAT_MODEL AND EXISTS "${PICOSPINN_CHAT_MODEL_FILE}")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/picospinn_ctrl+model.uf2
        COMMAND python3 ${CMAKE_CURRENT_LIST_DIR}/../tools/flash/uf2.py ${PICOSPINN_CHAT_MODEL_FILE}
                --into ${CMAKE_CURRENT_BINARY_DIR}/picospinn_ctrl.uf2 -o ${CMAKE_CURRENT_BINARY_DIR}/picospinn_ctrl+model.uf2
        DEPENDS picospinn_ctrl ${PICOSPINN_CHAT_MODEL_FILE} ${CMAKE_CURRENT_LIST_DIR}/../tools/flash/uf2.py
        VERBATIM)
    add_custom_target(picospinn_ctrl_model_uf2 ALL DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/picospinn_ctrl+model.uf2)
endif()
