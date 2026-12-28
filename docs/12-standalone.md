<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# Standalone runs: an experiment that starts when the tile is powered

The tile controller can keep one experiment in its own flash and run it with no computer
attached. At power-up it loads the experiment on the four nodes, starts it, watches over it, and
writes a short summary of the run, which a computer can read later.

Deploy and read it with PicoSpinn Studio (**Run by itself…**) or `pspinn deploy` and
`pspinn standalone` (`studio/README.md`). This page says what the firmware does.

Firmware: `firmware/src/controller/standalone.c` (portable; tested on a host by
`firmware/tests/test_standalone.c`, and by `test_standalone_cartpole.c`, where a standalone
cart-pole run with the simulator as its nodes must give the trajectory, the end and the spike
counts of `psim --ctrl-env`), the hooks at the end of `ctrl_main.c`, and
`firmware/include/picospinn/nodestats.h` for what the nodes report.

## What is kept

A **deployment** is:

- the experiment blob (what `psload encode` writes);
- how to run it: start at power-up or only when asked; a last step, or run until stopped;
  whether the controller runs the experiment's environment (cart-pole);
- a name, the time it was deployed, and **the JSON file it was made from**, so that any computer
  can show what is on the tile.

It lives in the last 512 KiB of the controller's 8 MB flash, far above the firmware. Giving the
controller new firmware does not touch it.

| Offset in the region | Size | What |
|---|---|---|
| 0 | 64 KiB | Deployment, copy A |
| 64 KiB | 64 KiB | Deployment, copy B |
| 128 KiB | 256 KiB | Summaries: a ring of 1,024 records of 256 bytes |

- **A deployment holds an experiment of up to 4,096 words** (`SA_MAX_WORDS`), what a node without
  PSRAM takes, with its source in the same 64 KiB. A larger one, for a tile with PSRAM
  (`docs/17`), is refused in words. It can still run from a computer.
- **A power cut during a deployment leaves the old one.** A new deployment goes to the copy that
  does not hold the current one, with a higher sequence number, body first and header last. At
  power-up the sound copy with the higher number is used. The host test cuts the power at every
  flash operation of a deployment and checks this.
- **Wear.** A summary is one flash page; a sector is erased once per sixteen summaries. With a
  note every minute while a run is in progress, that is 195 years to the flash's 100,000 cycles.

## A run

1. **Wait for the nodes.** All four must have reported (below) that they have found each other
   and hold an experiment, which after power-up is the built-in ring. After 30 s without all
   four: failed.
2. **Load, at once.** The controller sends the blob to the root's console as a host would: `!load`,
   `!w` eight words at a time waiting for each `@ack`, `!commit`. This replaces the built-in ring.
   The root would start that ring by itself about three seconds after the nodes find each
   other; the load takes well under a second, so the ring does not run first.
3. **Wait until every node reports the experiment loaded** (10 s, then the load is tried again,
   three times in all).
4. **Start.** `!start`, and for an experiment with an environment, the controller's own
   cart-pole from the same step.
5. **Watch.** If a node restarts, reports another session, or says nothing for 4 s, everything is
   stopped and loaded afresh: a node that restarted has lost the experiment, and only a fresh
   start keeps all four on the same step. Five such restarts in a row, with less than a minute
   of good running between them: failed. Restarts further apart are counted in the summary and
   do not end the run.
6. **End.** At the last step (if one was given), when the environment ends (the pole fell, or its
   steps are done), or when told to stop. The controller sends `!stop`, waits up to 1.5 s for each
   node's last figures, and writes the summary.

The run stops a few steps after its last step, not exactly on it: the stop travels from the
controller to the root and from the root to the other nodes. A 5,000-step cart-pole run was
summed up at 5,001 steps.

## What the nodes report

Each node sends a `PS_FR_STATS` frame on its side channel about once a second, at once when its
state changes, and once more with what a run came to when the run ends: state, session, steps
run, steps begun late, the longest step, spikes that arrived late, and for each of its first three
populations its spike count. A node may hold up to nine (experiment level 8). The rest are left out of the
frame, so the summary and the display's spikes a second count only those three.

A summary is made from these, so it holds **counts, not spike times**: per population the number
of spikes; per node the late steps and the longest step; how the run ended and after how many
steps; for cart-pole the last position and angle.

While a run without an environment is in progress, a note of where it has got to is written once
a minute, so a power cut loses a minute at most. (Flash is not written while an environment runs:
an erase holds interrupts off for about 45 ms, and the controller would lose count of the steps.)

## Holding it, and not fighting a computer

- **A jumper from the controller's A0 pin to GND at power-up** holds the deployment: nothing is
  started. It is read once, at power-up.
- **A computer that loads or starts something itself is not fought.** If `!load`, `!commit`,
  `!start` or `!stop` is typed to the root through the controller, or `!exp`, `!env start`,
  `!inj` or `!swd flash` to the controller, the standalone run stands aside until the next
  power-up or `!sa run`. Asking what the nodes are (`!info`) does not disturb it, so a computer
  can be plugged in to watch.

## The controller's light

With no computer attached, the controller's own NeoPixel says what it is doing. (The four nodes'
lights go on showing the run itself: each flashes in its own colour when one of its neurons spikes.)

| Light | Meaning |
|---|---|
| off | nothing is deployed, or it is deployed and waiting for `!sa run` |
| white, slowly rising and falling | waiting for the four nodes |
| blue | loading the experiment and starting it (shown for most of a second, because loading itself takes less) |
| dim green | running |
| green, a second on and a second off | the run ended at its last step, or was stopped |
| violet, a second on and a second off | the cart-pole's pole fell |
| red | it could not be loaded or kept running (`!sa` says why) |
| amber | held by the jumper, or stood aside for a computer |

## Console commands

On the controller's own port:

| Command | |
|---|---|
| `!sa` | What is deployed and what it is doing: `@sa state … auto … held … cfg … name … stop … run … steps …` |
| `!sa begin FLAGS DELAY STOP WORDS SRCBYTES TIME NAME` | Begin a deployment. `FLAGS`: 1 start at power-up, 2 with the environment. `STOP`: last step, or 0. Then `!sa d OFFSET HEX` (the blob's bytes, then the file's), and `!sa end CRC32` |
| `!sa` after a failure | adds `@sa failed REASON`; with `nodes-missing`, the nodes not heard from follow as `x,y` (`@sa failed nodes-missing 0,1`) |
| `!sa nodes` | What each node tells the controller over its own wire: `@sa node X Y idle\|loaded\|armed\|running\|silent session S age MS` for each, then `@sa nodes end`. This does not depend on the links between the nodes. The root's `!status` does: a node whose reports must pass through a dead neighbour is "none" there and still alive here. |
| `!sa auto 0\|1` | Start at power-up, or not |
| `!sa run`, `!sa stop` | Start it now; stop it and write its summary |
| `!sa log [N]` | The newest N summaries: `@sa rec …`, then `@sa node …` and `@sa pop …` lines for each, then `@sa log end` |
| `!sa src` | The JSON file that was deployed, as hex |
| `!sa clear`, `!sa clear log` | Remove the deployment; forget the summaries |

## On the breadboard tile, 2026-11-19

Firmware `5d147fe` on the nodes and the controller.

- Winner-take-all deployed and started by hand: stopped after 5,000 steps with 22, 12 and 11
  spikes, the simulator's counts.
- The same with start at power-up, 3,000 steps, and the controller restarted with nothing talking
  to it: it loaded, ran and stopped by itself, with the simulator's counts.
- Cart-pole (gauss), 5,000 steps: ended after 5,001 steps with the pole at 0.64°; 7,366 and 7,358
  spikes against the simulator's 7,365 and 7,356 for exactly 5,000.
- The deployed file read back identical. A `pspinn run` during a standalone run was identical to
  the simulator, and the standalone run stood aside.

Tried by hand on 2026-11-19, controller `bdfb6c7`, with the cart-pole deployed to start at power-up:

- Power off and on, twice: the cart-pole started by itself, with no built-in ring first. (With
  the earlier controller firmware the ring ran for a moment before it.)
- The light was seen white and pulsing, blue, dim green, and green blinking.
- With the jumper from A0 to GND at power-up the light was amber, the deployment did not start,
  and the nodes ran their built-in ring.

- With node (0,1) unpowered, the light pulsed white for 30 s after power-up and then went red.

- With a cart-pole whose weights were turned round so that the pole falls, the light blinked violet.

## Not built

- Summaries hold counts only. Recording spikes to flash is not planned.
