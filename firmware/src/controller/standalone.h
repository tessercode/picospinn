/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Standalone runs (docs/12-standalone.md): the tile controller keeps an experiment in its own
 * flash and, at power-up with no computer, loads it on the nodes through the root's console,
 * starts it, watches over it, and keeps a short summary of each run to be read later.
 *
 * This file and standalone.c are portable: the controller's main loop supplies the few things
 * that touch hardware (below), and the host tests supply their own (tests/test_standalone.c).
 */
#ifndef PICOSPINN_CTRL_STANDALONE_H
#define PICOSPINN_CTRL_STANDALONE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "swd_flash.h"          /* say_t */
#include "picospinn/experiment.h"     /* PS_EXP_SRAM_WORDS */

/* ---- where it is kept: a region of the controller's flash, by offsets from the region's start ---- */
#define SA_SECTOR      4096u
#define SA_PAGE        256u
#define SA_SLOT_BYTES  (64u * 1024u)             /* each of two copies of the deployment: A at 0, B after it */
/* the largest experiment a deployment holds: as a node without PSRAM takes, whatever the slots could
 * fit (a larger one would move the slots, and lose what is deployed today) */
#define SA_MAX_WORDS   PS_EXP_SRAM_WORDS
#define SA_LOG_OFF     (2u * SA_SLOT_BYTES)      /* then the summaries: a ring of 256-byte records */
#define SA_LOG_SECTORS 64u
#define SA_REGION_BYTES (SA_LOG_OFF + SA_LOG_SECTORS * SA_SECTOR)

#define SA_FLAG_AUTO 1u         /* start it at every power-up */
#define SA_FLAG_ENV  2u         /* the controller runs the experiment's environment (cart-pole) */

/* ---- called by the controller's main loop ---- */
void sa_init(uint32_t now_ms);                          /* once: find the deployment and the end of the log */
void sa_task(uint32_t now_ms, say_t say);               /* often */
void sa_command(char *args, say_t say);                 /* "!sa ..." on the console: args is what follows "!sa" */
void sa_on_root_text(const uint8_t *p, size_t n);       /* console text from the root node */
void sa_on_stats(unsigned node, const uint8_t *p, size_t n);   /* a PS_FR_STATS frame from a node */
void sa_host_took_over(void);                           /* a host has begun loading or starting something itself */
bool sa_world_held(void);                               /* a deployment's world is loaded and about to start: its blob is in use */
uint32_t sa_light(uint32_t now_ms);                     /* the colour for the controller's status light now, 0xRRGGBB (see below) */
/* For the display: the deployment's name ("" if none), whether it starts at power-up, and its state in a word. */
void sa_view(const char **name, bool *autorun, const char **state);

/* The status light: with no computer attached it is the only thing that says what the controller is doing. */
#define SA_LIGHT_OFF     0x000000u      /* nothing deployed, or deployed and waiting to be asked */
#define SA_LIGHT_HELD    0x100A00u      /* amber: held by the jumper, or stood aside for a computer */
#define SA_LIGHT_LOADING 0x000014u      /* blue: loading and starting; shown for at least SA_LIGHT_LOAD_MS, into the run if need be */
#define SA_LIGHT_LOAD_MS 800u
#define SA_LIGHT_RUNNING 0x000800u      /* dim green: running */
#define SA_LIGHT_DONE    0x001400u      /* green, one second on and one off: the run ended as it was meant to */
#define SA_LIGHT_FELL    0x0C0014u      /* violet, blinking the same way: the cart-pole's pole fell */
#define SA_LIGHT_FAILED  0x180000u      /* red: it could not be loaded or kept running */
                                        /* waiting for the nodes: white, rising and falling over two seconds */

/* ---- supplied by the controller's main loop (or a test) ---- */
bool sa_send_root(const char *line);                    /* a line for the root's console; false if there is no room yet */
void sa_flash_read(uint32_t off, void *buf, uint32_t n);
void sa_flash_erase(uint32_t off, uint32_t n);          /* whole sectors */
void sa_flash_program(uint32_t off, const void *p, uint32_t n);   /* whole pages, on erased flash */
bool sa_hold_jumper(void);                              /* fitted at power-up: do not start by ourselves */
/* at least SA_SLOT_BYTES to work in (not kept between calls); 0 while an experiment's world is
 * running or starting, whose blob the same memory holds (docs/17, step 3a) */
uint8_t *sa_scratch(uint32_t *cap);
/* the controller took the scratch back for something else: a deployment being sent is abandoned */
void sa_scratch_lost(void);
uint32_t sa_crc32(const uint8_t *p, uint32_t n);        /* as zlib */
#endif
