# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
# Host unit tests for the portable core. No pico-sdk, no hardware.
#   cmake -S firmware/tests -B build-tests && cmake --build build-tests && ctest --test-dir build-tests
cmake_minimum_required(VERSION 3.13)
project(picospinn_tests C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
enable_testing()
find_package(Threads REQUIRED)

set(CORE ${CMAKE_CURRENT_LIST_DIR}/..)
add_library(picospinn_core STATIC
    ${CORE}/src/core/packet.c
    ${CORE}/src/core/coords.c
    ${CORE}/src/core/router.c
    ${CORE}/src/core/linkproto.c
    ${CORE}/src/core/disc.c
    ${CORE}/src/core/traffic.c
    ${CORE}/src/core/mcast.c
    ${CORE}/src/core/switch.c
    ${CORE}/src/core/spiketest.c
    ${CORE}/src/core/lif.c
    ${CORE}/src/core/net.c
    ${CORE}/src/core/plast.c
    ${CORE}/src/core/synfire.c
    ${CORE}/src/core/experiment.c
    ${CORE}/src/core/state.c
    ${CORE}/src/core/cartpole.c
    ${CORE}/src/core/trials.c
    ${CORE}/src/core/world.c
    ${CORE}/src/core/worlds.c ${CORE}/src/core/wscript.c ${CORE}/src/core/wsrun.c
    ${CORE}/src/core/frame.c
    ${CORE}/src/core/fill.c
    ${CORE}/src/core/recfmt.c
    ${CORE}/src/core/nodestats.c)
target_include_directories(picospinn_core PUBLIC ${CORE}/include)
target_compile_options(picospinn_core PRIVATE -Wall -Wextra -Wconversion -Werror)

foreach(t packet keys coords router multicast_sim board traffic netsim mcast fabric lif neuro experiment fill cartpole frame recfmt plast wscript)
    add_executable(test_${t} test_${t}.c)
    target_link_libraries(test_${t} picospinn_core Threads::Threads m)
    target_compile_options(test_${t} PRIVATE -Wall -Wextra -fsanitize=address,undefined)
    target_link_options(test_${t} PRIVATE -fsanitize=address,undefined)
    add_test(NAME ${t} COMMAND test_${t})
endforeach()

# The large build profile (picospinn/profile.h): the same core with larger limits, and the tests
# that need it (tori of more than 64 nodes).
add_library(picospinn_core_large STATIC
    ${CORE}/src/core/coords.c ${CORE}/src/core/router.c ${CORE}/src/core/mcast.c ${CORE}/src/core/lif.c
    ${CORE}/src/core/net.c ${CORE}/src/core/plast.c ${CORE}/src/core/synfire.c ${CORE}/src/core/experiment.c
    ${CORE}/src/core/state.c ${CORE}/src/core/wscript.c)
target_include_directories(picospinn_core_large PUBLIC ${CORE}/include)
target_compile_definitions(picospinn_core_large PUBLIC PS_PROFILE_LARGE=1)
target_compile_options(picospinn_core_large PRIVATE -Wall -Wextra -Wconversion -Werror)
add_executable(test_mcast_large test_mcast_large.c)
target_link_libraries(test_mcast_large picospinn_core_large m)
target_compile_options(test_mcast_large PRIVATE -Wall -Wextra -fsanitize=address,undefined)
target_link_options(test_mcast_large PRIVATE -fsanitize=address,undefined)
add_test(NAME mcast_large COMMAND test_mcast_large)
# the large profile's projections that learn past the tile's size: eligibilities forgotten in time
add_executable(test_plast_large test_plast_large.c)
target_link_libraries(test_plast_large picospinn_core_large m)
target_compile_options(test_plast_large PRIVATE -Wall -Wextra -fsanitize=address,undefined)
target_link_options(test_plast_large PRIVATE -fsanitize=address,undefined)
add_test(NAME plast_large COMMAND test_plast_large)
# the large profile's batched spike take-in (ps_net_on_spikes) against the spike-by-spike one
add_executable(test_net_batch test_net_batch.c ${CORE}/src/core/net.c ${CORE}/src/core/lif.c ${CORE}/src/core/plast.c)
target_include_directories(test_net_batch PRIVATE ${CORE}/include)
target_compile_definitions(test_net_batch PRIVATE PS_PROFILE_LARGE=1)
target_compile_options(test_net_batch PRIVATE -O1 -Wall -Wextra -fsanitize=address,undefined)
target_link_options(test_net_batch PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_net_batch m)
add_test(NAME net_batch COMMAND test_net_batch)

# 64 projections into one node (PS_NET_MAX_PROJ 64: the candidate mask's upper half): every projection
# delivers exactly its spikes, compiled or not, one by one or in batches, in any order; and in psim, loaded,
# grown and shrunk (the core compiled in, for the sanitizers)
add_executable(test_net_proj64 test_net_proj64.c ${CORE}/src/sim/psim_lib.c ${CORE}/src/controller/env.c
    ${CORE}/src/core/coords.c ${CORE}/src/core/router.c ${CORE}/src/core/mcast.c ${CORE}/src/core/lif.c
    ${CORE}/src/core/net.c ${CORE}/src/core/plast.c ${CORE}/src/core/synfire.c ${CORE}/src/core/experiment.c
    ${CORE}/src/core/state.c ${CORE}/src/core/cartpole.c ${CORE}/src/core/trials.c ${CORE}/src/core/world.c ${CORE}/src/core/worlds.c ${CORE}/src/core/wscript.c ${CORE}/src/core/wsrun.c)
target_include_directories(test_net_proj64 PRIVATE ${CORE}/include ${CORE}/src/controller)
# (a small pool and neuron memory: its networks are tiny, and 72 large-profile nodes would take ~1.3 GB under ASan;
# the pool stays above 65,535 entries, so the large profile's 32-bit index is what is tested)
target_compile_definitions(test_net_proj64 PRIVATE PS_PROFILE_LARGE=1 PS_NET_MAX_PROJ=64u PS_NET_MAX_SYN=131072u
    PS_EXP_NEURON_BYTES=1048576u)
target_compile_options(test_net_proj64 PRIVATE -O1 -Wall -Wextra -ffp-contract=off -fsanitize=address,undefined)
target_link_options(test_net_proj64 PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_net_proj64 m)
add_test(NAME net_proj64 COMMAND test_net_proj64)
# the LIF step four neurons at a time (SSE4.1, as the large host builds it) against the plain loop
add_executable(test_lif_simd test_lif_simd.c ${CORE}/src/core/lif.c)
target_include_directories(test_lif_simd PRIVATE ${CORE}/include)
target_compile_options(test_lif_simd PRIVATE -O2 -fwrapv -Wall -Wextra)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
    target_compile_options(test_lif_simd PRIVATE -msse4.1)
endif()
add_test(NAME lif_simd COMMAND test_lif_simd)

# The host loader (tools/loader/psload.py) must encode exactly what the firmware's writer does.
find_program(PYTHON3 python3)
if(PYTHON3)
    add_test(NAME psload COMMAND ${PYTHON3} ${CMAKE_CURRENT_LIST_DIR}/../../tools/loader/test_psload.py
             --c-dump $<TARGET_FILE:test_experiment> --psim $<TARGET_FILE:psim>)
    # psretime.py: an experiment moved to another step (dt_ms), checked by psload
    add_test(NAME psretime COMMAND ${PYTHON3} ${CMAKE_CURRENT_LIST_DIR}/../../tools/loader/test_psretime.py)
endif()

# psim: run an experiment blob on the host exactly as the nodes do (tools/loader/psload.py sim).
# The simulation is a library (picospinn/psim.h), which PicoSpinn Studio builds too; psim.c is its
# command line. No fused multiply-add, so its statistics are the same on every machine.
add_library(psim_lib STATIC ${CORE}/src/sim/psim_lib.c ${CORE}/src/controller/env.c)
target_include_directories(psim_lib PRIVATE ${CORE}/src/controller)
target_link_libraries(psim_lib PUBLIC picospinn_core m)
target_compile_options(psim_lib PRIVATE -O2 -Wall -Wextra -ffp-contract=off)
add_executable(psim psim.c)
target_link_libraries(psim psim_lib)
target_compile_options(psim PRIVATE -O2 -Wall -Wextra -ffp-contract=off)

# the library itself: stepping in pieces, two simulations at once, errors (with sanitizers)
add_executable(test_psim_lib test_psim_lib.c ${CORE}/src/sim/psim_lib.c ${CORE}/src/controller/env.c)
target_include_directories(test_psim_lib PRIVATE ${CORE}/src/controller)
target_link_libraries(test_psim_lib picospinn_core m)
target_compile_options(test_psim_lib PRIVATE -O1 -Wall -Wextra -ffp-contract=off -fsanitize=address,undefined)
target_link_options(test_psim_lib PRIVATE -fsanitize=address,undefined)
add_test(NAME psim_lib COMMAND test_psim_lib ${CMAKE_CURRENT_LIST_DIR}/../../studio/testdata/golden/blobs)

# growing a running simulation (psim_extend): a network loaded on the way, and what must be refused.
# The core is compiled in, so that the sanitizers see its reads too (a world reads the blob as it goes).
add_executable(test_psim_grow test_psim_grow.c ${CORE}/src/sim/psim_lib.c ${CORE}/src/controller/env.c
    ${CORE}/src/core/coords.c ${CORE}/src/core/router.c ${CORE}/src/core/mcast.c ${CORE}/src/core/lif.c
    ${CORE}/src/core/net.c ${CORE}/src/core/plast.c ${CORE}/src/core/synfire.c ${CORE}/src/core/experiment.c
    ${CORE}/src/core/state.c ${CORE}/src/core/cartpole.c ${CORE}/src/core/trials.c ${CORE}/src/core/world.c ${CORE}/src/core/worlds.c ${CORE}/src/core/wscript.c ${CORE}/src/core/wsrun.c)
target_include_directories(test_psim_grow PRIVATE ${CORE}/include ${CORE}/src/controller)
target_link_libraries(test_psim_grow m)
target_compile_options(test_psim_grow PRIVATE -O1 -Wall -Wextra -ffp-contract=off -fsanitize=address,undefined)
target_link_options(test_psim_grow PRIVATE -fsanitize=address,undefined)
add_test(NAME psim_grow COMMAND test_psim_grow ${CMAKE_CURRENT_LIST_DIR}/../../studio/testdata/golden/blobs)

# rewiring (PS_PLAST_REWIRE): at most per_target a target, only the column the rule comes to changes, the
# same however the steps are cut (the core compiled in, for the sanitizers)
add_executable(test_psim_rewire test_psim_rewire.c ${CORE}/src/sim/psim_lib.c ${CORE}/src/controller/env.c
    ${CORE}/src/core/coords.c ${CORE}/src/core/router.c ${CORE}/src/core/mcast.c ${CORE}/src/core/lif.c
    ${CORE}/src/core/net.c ${CORE}/src/core/plast.c ${CORE}/src/core/synfire.c ${CORE}/src/core/experiment.c
    ${CORE}/src/core/state.c ${CORE}/src/core/cartpole.c ${CORE}/src/core/trials.c ${CORE}/src/core/world.c ${CORE}/src/core/worlds.c ${CORE}/src/core/wscript.c ${CORE}/src/core/wsrun.c)
target_include_directories(test_psim_rewire PRIVATE ${CORE}/include ${CORE}/src/controller)
target_link_libraries(test_psim_rewire m)
target_compile_options(test_psim_rewire PRIVATE -O1 -Wall -Wextra -ffp-contract=off -fsanitize=address,undefined)
target_link_options(test_psim_rewire PRIVATE -fsanitize=address,undefined)
add_test(NAME psim_rewire COMMAND test_psim_rewire ${CMAKE_CURRENT_LIST_DIR}/../../studio/testdata/golden/blobs)

# The both-layouts test for rewiring (docs/20): the same program with rewiring's store and with the dense store
# (PS_PLAST_REWIRE_DENSE=1, its caps raised to run what the store can), compared byte for byte on random
# rewiring experiments and the examples (rewire_layouts.py).
set(RW_SOURCES rewire_layouts.c ${CORE}/src/sim/psim_lib.c ${CORE}/src/controller/env.c
    ${CORE}/src/core/coords.c ${CORE}/src/core/router.c ${CORE}/src/core/mcast.c ${CORE}/src/core/lif.c
    ${CORE}/src/core/net.c ${CORE}/src/core/plast.c ${CORE}/src/core/synfire.c ${CORE}/src/core/experiment.c
    ${CORE}/src/core/state.c ${CORE}/src/core/cartpole.c ${CORE}/src/core/trials.c ${CORE}/src/core/world.c ${CORE}/src/core/worlds.c ${CORE}/src/core/wscript.c ${CORE}/src/core/wsrun.c)
add_executable(rewire_layouts_store ${RW_SOURCES})
add_executable(rewire_layouts_dense ${RW_SOURCES})
target_compile_definitions(rewire_layouts_dense PRIVATE PS_PLAST_REWIRE_DENSE=1 PS_PLAST_EAGER_MAX_SYN=262144u
                           PS_PLAST_MAX_SYN=262144u PS_EXP_MAX_PLAST_SYN=1048576u "PS_EXP_NEURON_BYTES=(32u<<20)")
# ... and in the large profile: starting weights given in full for 1,024 x 256, past 65536
add_executable(rewire_layouts_store_large ${RW_SOURCES})
add_executable(rewire_layouts_dense_large ${RW_SOURCES})
target_compile_definitions(rewire_layouts_store_large PRIVATE PS_PROFILE_LARGE=1)
target_compile_definitions(rewire_layouts_dense_large PRIVATE PS_PROFILE_LARGE=1 PS_PLAST_REWIRE_DENSE=1 PS_PLAST_EAGER_MAX_SYN=262144u
                           PS_PLAST_MAX_SYN=262144u PS_EXP_MAX_PLAST_SYN=1048576u)
foreach(v store dense store_large dense_large)
    target_include_directories(rewire_layouts_${v} PRIVATE ${CORE}/include ${CORE}/src/controller)
    target_link_libraries(rewire_layouts_${v} m)
    target_compile_options(rewire_layouts_${v} PRIVATE -O2 -Wall -Wextra -ffp-contract=off)
endforeach()
if(PYTHON3)
    add_test(NAME rewire_layouts COMMAND ${PYTHON3} ${CMAKE_CURRENT_LIST_DIR}/rewire_layouts.py
             $<TARGET_FILE:rewire_layouts_store> $<TARGET_FILE:rewire_layouts_dense>
             --large $<TARGET_FILE:rewire_layouts_store_large> $<TARGET_FILE:rewire_layouts_dense_large>)
endif()

# standalone runs: the controller's code against a flash, a root and four nodes made for the test
add_executable(test_standalone test_standalone.c ${CORE}/src/controller/standalone.c ${CORE}/src/controller/env.c)
target_include_directories(test_standalone PRIVATE ${CORE}/src/controller)
target_link_libraries(test_standalone picospinn_core m)
target_compile_options(test_standalone PRIVATE -O1 -Wall -Wextra -fsanitize=address,undefined)
target_link_options(test_standalone PRIVATE -fsanitize=address,undefined)
add_test(NAME standalone COMMAND test_standalone ${CMAKE_CURRENT_LIST_DIR}/../../studio/testdata/golden/blobs)

# a standalone cart-pole run, with the simulator as the nodes, against the simulator by itself
add_executable(test_standalone_cartpole test_standalone_cartpole.c ${CORE}/src/controller/standalone.c ${CORE}/src/sim/psim_lib.c ${CORE}/src/controller/env.c)
target_include_directories(test_standalone_cartpole PRIVATE ${CORE}/src/controller)
target_link_libraries(test_standalone_cartpole picospinn_core m)
target_compile_options(test_standalone_cartpole PRIVATE -O1 -Wall -Wextra -ffp-contract=off -fsanitize=address,undefined)
target_link_options(test_standalone_cartpole PRIVATE -fsanitize=address,undefined)
add_test(NAME standalone_cartpole COMMAND test_standalone_cartpole ${CMAKE_CURRENT_LIST_DIR}/../../studio/testdata/golden/blobs)

# every example experiment: psload's blob and psim's output, byte for byte (studio/testdata/golden)
if(PYTHON3)
    add_test(NAME psim_golden COMMAND ${PYTHON3} ${CMAKE_CURRENT_LIST_DIR}/psim_golden.py $<TARGET_FILE:psim>)
    # scripted worlds (level 7): the compiler, psload's checks, the firmware's, and a scripted paddle that is the paddle
    add_test(NAME psworld COMMAND ${PYTHON3} ${CMAKE_CURRENT_LIST_DIR}/../../tools/loader/test_psworld.py $<TARGET_FILE:psim>)
    # Jingle Bells all the way: 8 rounds taught, then the tune played alone (the golden run is only its start)
    add_test(NAME jingle_bells COMMAND ${PYTHON3} -B ${CMAKE_CURRENT_LIST_DIR}/../../tools/loader/examples/make_jingle.py test $<TARGET_FILE:psim>)
endif()

# the tile controller's environment code (src/controller/env.c) against psim's own loop
# Book 2: every topic's experiment still shows what its page says, and facts.json is current
# every book's page 44: Book 1's from nbbib.py (Books 2 and 3 get theirs through book2_pages, book3_pages)
# (where the notebooks' scripts are, notebook/tools: a copy of the source without that directory has the books as
# their PDFs only, and these five tests are left out, which the configure step says)
if(IS_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/../../notebook/tools)
    add_test(NAME book1_bib COMMAND python3 ${CMAKE_CURRENT_LIST_DIR}/../../notebook/tools/nbbib.py --check)
    add_test(NAME book2_facts COMMAND python3 ${CMAKE_CURRENT_LIST_DIR}/../../notebook/tools/nbfacts2.py $<TARGET_FILE:psim> --check)
    add_test(NAME book2_pages COMMAND python3 ${CMAKE_CURRENT_LIST_DIR}/../../notebook/tools/nbpages2.py --check)
    add_test(NAME book3_facts COMMAND python3 ${CMAKE_CURRENT_LIST_DIR}/../../notebook/tools/nbfacts3.py $<TARGET_FILE:psim> --check)
    add_test(NAME book3_pages COMMAND python3 ${CMAKE_CURRENT_LIST_DIR}/../../notebook/tools/nbpages3.py --check)
else()
    message(STATUS "notebook/tools is not here: the tests of the books' own scripts (book1_bib, book2_*, book3_facts, book3_pages) are left out")
endif()
add_test(NAME book3_files COMMAND python3 ${CMAKE_CURRENT_LIST_DIR}/../../tools/worlds/make.py --check)
add_test(NAME ctrl_env COMMAND python3 ${CMAKE_CURRENT_LIST_DIR}/test_ctrl_env.py $<TARGET_FILE:psim>)
add_test(NAME ctrl_live COMMAND python3 ${CMAKE_CURRENT_LIST_DIR}/test_ctrl_live.py $<TARGET_FILE:psim>)
# the NIB board library (nib/nib_core.c) on one end of a link, the controller's code in psim on the other (docs/25, P2)
add_executable(nib_sim nib_sim.c ${CMAKE_CURRENT_LIST_DIR}/../../nib/nib_core.c)
target_include_directories(nib_sim PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../../nib)
target_link_libraries(nib_sim psim_lib)
target_compile_options(nib_sim PRIVATE -O1 -Wall -Wextra -Wconversion -fsanitize=address,undefined)
target_link_options(nib_sim PRIVATE -fsanitize=address,undefined)
add_test(NAME nib_core COMMAND python3 ${CMAKE_CURRENT_LIST_DIR}/test_nib_core.py $<TARGET_FILE:nib_sim>)

# one port for the whole tile: how the controller marks the nodes' lines
# the chat port: plain words to tool calls, confirmations, node answers (src/controller/chat.c)
add_executable(test_chat test_chat.c ${CORE}/src/controller/chat.c ${CORE}/src/controller/chat_answer.c)
target_include_directories(test_chat PRIVATE ${CORE}/src/controller)
target_compile_options(test_chat PRIVATE -Wall -Wextra -Wconversion -Werror -fsanitize=address,undefined)
target_link_options(test_chat PRIVATE -fsanitize=address,undefined)
add_test(NAME chat COMMAND test_chat)

# the chat's registry and phrase matcher as a command line, for the model's data (tools/chat/model)
add_executable(chat_eval chat_eval.c ${CORE}/src/controller/chat.c ${CORE}/src/controller/chat_answer.c ${CORE}/src/controller/chat_model.c)
target_link_libraries(chat_eval m)
target_include_directories(chat_eval PRIVATE ${CORE}/src/controller)
target_compile_options(chat_eval PRIVATE -Wall -Wextra -Wconversion -Werror)
# every phrasing of the model's data still fits the registry (a tool added, or its arguments changed); where
# the model's own tools are (tools/chat: a copy of the source may be without them, which the configure step says)
if(PYTHON3 AND NOT IS_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/../../tools/chat/model)
    message(STATUS "tools/chat/model is not here: the test of the chat model's data (chat_data) is left out")
elseif(PYTHON3)
    add_test(NAME chat_data COMMAND ${PYTHON3} ${CMAKE_CURRENT_LIST_DIR}/../../tools/chat/model/gen_data.py
             --chat-eval $<TARGET_FILE:chat_eval> --check)
endif()

add_executable(test_mux test_mux.c)
target_include_directories(test_mux PRIVATE ${CORE}/src/controller)
target_compile_options(test_mux PRIVATE -Wall -Wextra)
add_test(NAME mux COMMAND test_mux)

# a run saved and restored (psim_save, psim_restore; picospinn/state.h): every golden blob, saved at a few steps
# and restored into a new simulation and into one stepped elsewhere, goes on as the run that never stopped
add_executable(test_psim_save test_psim_save.c ${CORE}/src/sim/psim_lib.c ${CORE}/src/controller/env.c
    ${CORE}/src/core/coords.c ${CORE}/src/core/router.c ${CORE}/src/core/mcast.c ${CORE}/src/core/lif.c
    ${CORE}/src/core/net.c ${CORE}/src/core/plast.c ${CORE}/src/core/synfire.c ${CORE}/src/core/experiment.c
    ${CORE}/src/core/state.c ${CORE}/src/core/cartpole.c ${CORE}/src/core/trials.c ${CORE}/src/core/world.c
    ${CORE}/src/core/worlds.c ${CORE}/src/core/wscript.c ${CORE}/src/core/wsrun.c)
target_include_directories(test_psim_save PRIVATE ${CORE}/include ${CORE}/src/controller)
target_compile_options(test_psim_save PRIVATE -O1 -Wall -Wextra -ffp-contract=off -fsanitize=address,undefined)
target_link_options(test_psim_save PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_psim_save m)
add_test(NAME psim_save COMMAND test_psim_save ${CMAKE_CURRENT_LIST_DIR}/../../studio/testdata/golden/blobs)
# a held net (ps_net_hold, the large profile as the large host runs it) saved while synapses wait and restored into a
# fresh one that holds again: the same voltages, spikes and counters as the net that never stopped
add_executable(test_state_held test_state_held.c ${CORE}/src/core/net.c ${CORE}/src/core/lif.c ${CORE}/src/core/plast.c
    ${CORE}/src/core/state.c)
target_include_directories(test_state_held PRIVATE ${CORE}/include)
target_compile_definitions(test_state_held PRIVATE PS_PROFILE_LARGE=1)
target_compile_options(test_state_held PRIVATE -O1 -fwrapv -Wall -Wextra -fsanitize=address,undefined)   # (-fwrapv: as the large host builds it)
target_link_options(test_state_held PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_state_held m)
add_test(NAME state_held COMMAND test_state_held)
