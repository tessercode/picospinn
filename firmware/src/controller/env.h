/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Closed-loop environments on the tile controller (env.c). */
#ifndef PICOSPINN_CTRL_ENV_H
#define PICOSPINN_CTRL_ENV_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "swd_flash.h"          /* say_t */

void env_exp_command(char *args, say_t say);          /* !exp begin|d|end: the experiment blob */
void env_start_command(char *args, say_t say);        /* !env start S [STEPS] */
void env_stop(say_t say);
void env_inj_command(char *args, say_t say);          /* !inj: a spike list to replay into external populations (C5) */
void env_status(say_t say);
void env_nib_command(char *args, say_t say);           /* !nib ev C N ...: events as the NIB would send them (docs/24) */
void env_nib_event(uint8_t channel, uint16_t neuron);   /* one NIB event, as it arrives: it goes in the next frames out */
/* One message from the NIB (docs/25 §4: its type and payload, whatever carried it): HELLO is answered with WELCOME,
 * EV's events go in, FAULT and STATE go to the log. The other half is env_send_nib. */
void env_nib_message(uint8_t type, const uint8_t *p, size_t n, say_t say);
void env_nib_forget(void);                              /* no NIB is known (a host build starting afresh) */
/* What the endpoint tells a NIB in WELCOME (docs/25 §4.2). */
#define ENV_NIB_VERSION 1u
#define ENV_NIB_KIND_TILE 1u
#define ENV_NIB_WATCHDOG_MS 20u
/* What a step may send a NIB: the tile's link carries 100 bytes in a step (1,000,000 baud, a step of 1 ms), and a
 * step's OUT, with its COUNTS if it has one, must have left before the next step's is ready (docs/25 §5: output does
 * not wait). So a step's messages are ENV_NIB_STEP_BYTES at most on the wire, which leaves the link a little slack.
 * An OUT of k spikes is 11 + 3 k bytes there and a COUNTS of c channels 10 + 3 c (payload, type, CRC, the COBS
 * byte and the two zeros). */
#define ENV_NIB_LINK_BYTES 100u
#define ENV_NIB_STEP_BYTES 96u
#define ENV_NIB_OUT_BYTES(k) (11u + 3u * (k))
#define ENV_NIB_COUNTS_BYTES(c) (10u + 3u * (c))
#define ENV_NIB_OUT_MAX ((ENV_NIB_STEP_BYTES - ENV_NIB_OUT_BYTES(0)) / 3u)     /* 28: a step's spikes in an OUT by itself */
void env_step(uint32_t ctrl_step, say_t say);         /* call once per SYNC step */
void env_on_tick(unsigned node, const uint8_t *p, size_t n, uint32_t ctrl_step, uint32_t us_since_wrap);
void env_on_spk_out(unsigned node, const uint8_t *p, size_t n);
uint32_t env_crc32(const uint8_t *p, uint32_t n);
bool env_load_blob(const uint32_t *w, uint32_t n);   /* for host builds (psim --ctrl-env), and a standalone run */
/* For a standalone run (standalone.c): start the loaded cart-pole at global step S for N steps
 * (false if no cart-pole is loaded or the global step is not known yet); whether it is armed or
 * running; and what it came to. */
bool env_start(uint32_t S, uint32_t N);
bool env_active(void);
/* The tile controller took back the memory the blob was in (a node image to flash, a deployment
 * being written): the blob is gone until the next !exp. Never while env_active(). */
void env_blob_lost(void);
uint32_t env_world_id(void);                         /* the loaded experiment's id if it has a world (cart-pole), else 0 */
void env_result(uint32_t *steps, bool *failed, int32_t *x, int32_t *theta);
/* For the display (oled.c): the world as it is now (read live, between steps, not a copy). type 0 until an
 * experiment with a world has been loaded since start-up. */
typedef struct {
    bool active;                                     /* running or armed (env_active) */
    uint8_t type;                                    /* PS_WORLD_* */
    uint32_t steps;                                  /* steps of the world done */
    uint32_t failed_at;                              /* the step it ended at by itself (the pole fell), or 0 */
    int32_t st[8];                                   /* its state (picospinn/world.h, worlds.c) */
    uint32_t p[8];                                   /* the kind's own numbers */
    bool episodes; uint32_t episode, ep_start, n_good, n_bad;
} env_view_t;
void env_view(env_view_t *v);

/* provided by ctrl_main.c */
bool env_send_frame(unsigned node, uint8_t type, const uint8_t *p, size_t n);
bool env_send_nib(uint8_t type, const uint8_t *p, size_t n);    /* a message to the NIB (docs/25 §4); false: it did not go */
/* Start on its way every frame env_send_frame has taken, if it is not already: a step's inputs must be with their
 * nodes before the step begins, which a log line built in between (or anything else the main loop does) must not
 * delay. It returns at once and nothing else happens in it (no frame is taken in, no command runs). On the
 * controller a frame is started as it is queued and leaves by DMA at the wire's own speed, one after another, so
 * there is nothing left for this to do; an env_send_frame that only queues needs it. A host build needs none. */
void env_flush(void);
uint32_t env_controller_step(void);
/* A microsecond clock, to time the world's work each step (ctrl_main.c: the RP2350's timer). Builds without one
 * (psim, the tests) get env.c's, which says 0: no timing is reported then. */
uint32_t env_now_us(void);
bool env_has_clock(void);

/* What the world's work has cost the controller in this run, each step, in us: its step (the world's own program,
 * its rows' printing apart), the inputs it sends (every input neuron's rate, and a replay's spikes), and the printing
 * (a row, a @wt line: it waits when the host reads slowly); the mean and the worst of the whole. And whether it kept
 * up, by the step clock: `over`, steps whose work alone took longer than a step (ENV_STEP_US); `late`, steps it
 * finished after the next step had begun (its inputs were late, whatever made it so); `skipped`, steps it never did
 * (the controller fell so far behind that it gave them up). Reported just before the world's end line (`@cp time ...`,
 * `@tr`, `@wd`: a line of its own) and in !env (`@env time ...`), and every ENV_TIME_EVERY steps as `@wt STEP mean M max X over O late L skipped K` (that
 * window's). */
#define ENV_STEP_US     1000u
#define ENV_TIME_EVERY  1000u
#endif
