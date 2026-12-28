/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * PS_COLD marks a function that runs only between runs (checking and building an experiment,
 * setting a projection up). On the tile the node firmware lives in RAM, which is nearly full; a
 * cold function stays in flash and is read from there when it is called, which costs a little
 * time where time does not matter. (".flashdata" is what the Pico SDK's linker scripts keep in
 * flash, in a build that runs from RAM and in one that does not.) On a computer it means nothing.
 * Never mark anything a step calls, nor anything that must run while flash is being written.
 */
#ifndef PICOSPINN_COLD_H
#define PICOSPINN_COLD_H
#ifdef PS_COLD_IN_FLASH                 /* the firmware's build sets it (firmware/CMakeLists.txt) */
#define PS_COLD __attribute__((noinline, section(".flashdata.ps_cold")))
#else
#define PS_COLD
#endif
#endif
