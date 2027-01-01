<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# PicoSpinn firmware

The firmware of a PicoSpinn tile: the image the four nodes run, the image the tile controller runs,
and psim, the simulator, which is the nodes' own code built for a computer. Everything that decides
what a network does (packets, routing, neurons, learning, the experiment format) is portable C in
`src/core/` with tests that run on a computer, so a run on the tile and the same run in psim give
the same spikes.

```
firmware/
  CMakeLists.txt        the build for the boards (pico-sdk)
  include/picospinn/    the core's headers: packets, keys, routing, neurons, learning, experiments
  src/core/             the portable core: no SDK, integers only where a result depends on it
  src/sim/              psim as a library (PicoSpinn Studio builds the same file for the browser)
  src/target/           the nodes: links (PIO), the two cores' loops, PSRAM, the side channel
  src/controller/       the tile controller: USB, SYNC, programming the nodes, worlds, standalone runs
  boards/               the Feather tile's pin map, and the linker scripts
  tests/                the tests and psim's command line (plain CMake and ctest)
```

## Tests and the simulator, on a computer

They need CMake, a C compiler and Python 3; no SDK and no hardware.

```sh
cmake -S firmware/tests -B build-tests
cmake --build build-tests
ctest --test-dir build-tests --output-on-failure
```

The core is built with `-Wall -Wextra -Wconversion -Werror`, and the tests run under
AddressSanitizer and UBSan. They cover, among the rest:

| Tests | What they check |
|---|---|
| `packet`, `keys`, `frame`, `recfmt` | The formats on the wires: parity catches every single-bit flip, every field round-trips, a damaged packet or frame is never delivered |
| `coords`, `router`, `mcast` | Routing on tori from 1 × 1 to 16 × 16: every destination reached exactly once over a shortest path; the fast lookups equal a plain first-match search |
| `netsim`, `fabric`, `fill` | Whole simulated nodes over lossy links: training, flow control, coordinate discovery, loading an experiment with 40 % of the words lost, overload and recovery without deadlock |
| `lif`, `plast`, `neuro`, `experiment` | Neurons against analytic results, learning, a network through real routing tables with nodes stepping in any order, the experiment format |
| `psload`, `psim_golden`, `book3_files` | The loader writes exactly the blob the firmware reads; every notebook experiment in psim gives its recorded result |
| `standalone`, `ctrl_env`, `ctrl_live`, `nib_core` | The controller's own code on the host: runs without a computer, worlds, a board of sensors and actuators |

The build makes `build-tests/psim`, which runs an experiment as the tile does:

```sh
python3 tools/loader/psload.py sim tools/loader/examples/ei_balanced.json --steps 20000 -o sim.csv
```

`tests/psim.c` begins with its options. `docs/measurements.md` has what was compared between the
tile and psim.

## Building for the boards

This needs pico-sdk 2.0 or later with the Arm toolchain (the Raspberry Pi Pico extension for VS
Code installs both, with picotool).

```sh
cmake -S firmware -B build -DPICO_SDK_PATH=/path/to/pico-sdk
cmake --build build
```

| Image | For |
|---|---|
| `picospinn_exp.uf2` | **The four nodes** |
| `picospinn_ctrl.uf2` | **The tile controller** |
| `picospinn_exp_solo.uf2` | One Feather by itself on USB, as a tile of one node (`docs/14-one-node.md`) |
| `picospinn_bringup`, `_loopback`, `_node`, `_router`, `_neuro`, `_psram_test`, `_psram_bench`, `_psram_plast` | Test images from bringing the hardware up: one board alone, one link, the links without neurons, the PSRAM. A working tile needs none of them |

`tools/flash/flash_all.py` puts the images on the boards: the nodes over the controller, or every
board over its own USB port (`tools/flash/README.md`). `docs/11-carrier-assembly.md` has the order
for a new tile.

The boards say what they were built from: `fw <commit>` and `exp <level>` at the end of a node's
answer to `!info` and of the controller's to `!ctrl`. The commit is worked out when cmake
configures, so configure again after a commit; built outside a git checkout it is `unknown`. The
level is the form of the experiment file the firmware reads (`PS_EXP_LEVEL` in
`include/picospinn/experiment.h`, which lists what each level added). The nodes and the controller
read the same file, so update them together.

Build options:

| Option | Default | What it does |
|---|---|---|
| `PICO_PLATFORM` | `rp2350-arm-s` | `rp2350-riscv` builds for the Hazard3 cores |
| `PICOSPINN_PSRAM` | `OFF` | For the test images only, on nodes with PSRAM: never read the SY strap, whose pin is the PSRAM's chip-select. `picospinn_exp` finds the chip by itself |
| `PICOSPINN_NODE_POWER_SWITCH` | `ON` | The controller switches the nodes' power, as on the carrier. `OFF` for a tile wired without the switch |
| `PICOSPINN_CHAT` | `ON` | The controller's sixth USB port takes requests in plain words ("are the links up?"). `OFF` leaves the port in place, saying only that the chat was left out, and frees 59 KB of the controller's RAM (the model goes with it) |
| `PICOSPINN_CHAT_MODEL` | `ON` | The chat reads requests with a small language model on the controller's second core. The model's file is not published: without it the chat matches phrases. `OFF` frees 52 KB of RAM |

## How a node works

A node is one RP2350 with a port to each of its four neighbours. Its image runs from RAM
(`copy_to_ram`), so no step waits on the flash; set-up code marked `PS_COLD` stays in flash.

| Core | Runs |
|---|---|
| 1 | The links, coordinate discovery, the routing table and the switch, loading an experiment |
| 0 | The step: neurons, learning, stimuli; the console and the recording |

**Links** (`src/target/link_tx.pio`, `link_rx.pio`, `include/picospinn/linkproto.h`). Each
direction of a port is a clock and a data wire, at 5 Mbit/s. The clock idles low and toggles only
while a packet is sent; bits go least significant first and are sampled on the rising edge. The
sender leaves the clock low for about five bit times after a packet; a receiver takes three bit
times without an edge as the packet's end, which also puts it back in step after an error. A
packet is 40 bits, or 72 with a payload, with a parity bit. Received words go by DMA into a ring,
so a receiver never stalls. A link trains with HELLO messages, which also name the sender's port (the
console shows a port wired to the wrong neighbour), and data flows against credits: a receiver
that is full holds its sender back, hop by hop to the source, and a lost credit message heals at
the next.

**Where a node is.** On the carrier a node reads its slot from two strap pins, or is told it by the
controller, so any Feather works in any socket. The root, (0,0), floods its coordinate and every
node works out its own.

**Routing** (`router.h`, `mcast.h`, `switch.h`). Multicast as on SpiNNaker: a spike is a packet
whose key names its node, population and neuron, and each node holds a table of key and mask
entries that says which ports it leaves by. No tables are loaded: each node derives its own entries
from the experiment. The paths from a source population to the nodes that hold its targets form a
tree along shortest paths, X first, then Y, so each of them gets every spike exactly once. Where
two paths are equally short (always, on a 2 × 2) even and odd neurons take opposite ways, and both
links carry half. A packet blocked for 2 ms is dropped and counted.

**The step.** The tile controller drives SYNC, a 1 kHz pulse on a wire to every node, and each node
steps on its edge. Neurons are in fixed point (Q16.16), so the tile, psim and Studio's simulator in
the browser agree bit for bit. A spike sent in step t is taken in at step t + 1 + its delay,
whenever it arrived: every packet carries its send step modulo 4, and the receiver schedules the
spike from that. Timing therefore does not depend on how busy a link is or on the order in which
the nodes get to their step.

**Experiments** (`experiment.h`, `fill.h`). A network is data: a blob that lists populations,
projections, stimuli, what learns and what is recorded, written from JSON by
`tools/loader/psload.py` or by Studio. The root takes it from the host and floods it over the
links; every node gets the same blob, builds only its own populations and routes, and all start on
the same SYNC edge. Random connections and Poisson input are decided by hashes of the
projection's seed, the synapse and the step, so every node, and psim, draws the same without
storing anything.

**Recording.** A node sends its spikes, probed voltages and weights to the host as text lines as
they happen, or, with PSRAM, keeps them in a log that is read out after the run.

## What a node holds, and how fast

- Up to 9 populations of up to 4,096 neurons each; up to 32 projections onto a node, 8 of them
  learning; 8 stimuli. An experiment's blob is up to 4,096 words, 65,536 with PSRAM.
- 172 KiB for neurons, 220 KiB on a node with PSRAM. A neuron takes 9 bytes and 4 more for each
  slot of its population's delay ring, which is sized for the longest delay into it: 25 bytes with
  no delay, 41 for delays of 1 to 4 steps, 1,033 for 125 to 255. `psload.py check` shows each
  node's use, and an experiment that does not fit is refused.
- A node with PSRAM keeps its learning weights in 32 KiB of SRAM set aside for them (room for 16,384
  plain synapses; one that waits for a reward takes three times as much, and a projection that rewires
  twice), and in the PSRAM only the projections that do not fit there: the PSRAM is read through a 16 KB cache,
  and weights that outgrow it cost more to deliver (0.17 to 0.20 µs a synapse against 0.133). The
  results are the same wherever they are.
- **Time binds before memory does.** A step takes about 178 ns for each LIF neuron or 736 ns for
  each Izhikevich neuron, and about 130 ns more for a Poisson input. A node falls behind as soon
  as its longest step passes 1 ms, which is at **about 2,300 LIF or 900 Izhikevich neurons a
  node** (`docs/measurements.md`). A spike taken in costs about 1 µs (an older measurement, on
  an earlier build of the tile).

**A node that falls behind.** The tile does not slow down for it. Spikes within the node stay
exact, however far behind it is. Spikes between nodes do not: the send step they carry spans four
steps and is read against real time, so once a sender or a receiver is a few steps behind, they
land on the wrong step and the run no longer matches psim. The node counts its overruns and such
spikes, and `psload.py run` warns. For exact results keep every node's longest step (`busy_max`)
under 1,000 µs.

## The tile controller

`picospinn_ctrl` runs on a fifth Feather and is the tile's one USB connection
(`src/controller/`).

- **USB.** Six serial ports: its own console, a console for each node, and the chat port. Each
  node's console travels over a 3 Mbaud UART in frames with a CRC (`include/picospinn/frame.h`).
- **SYNC**, the 1 ms step, for all four nodes.
- **Power and programming.** It switches the nodes' power, and programs their flash over SWD, all
  four at once (`swd.c`, `swd_flash.c`): the nodes need no USB cable of their own. It is also a
  CMSIS-DAP probe for a debugger.
- **Spikes in and out, on the step** (`env.c`). It replays a list of spikes into a run, lets the
  host add spikes as a run goes, and runs an experiment's world (`docs/15-worlds.md`): the
  cart-pole and the other worlds of Notebook 3, or a board of sensors and actuators
  (`docs/25-nib-protocol.md`). psim runs the same file, so a run with a world is exact too.
- **Standalone runs** (`standalone.c`, `docs/12-standalone.md`): an experiment kept in the
  controller's flash and started at power-up, with no computer.
- **A small display** (`oled.c`), if one is fitted, shows what the tile is doing.

## The consoles

Every board takes commands as lines that begin with `!` and answers with lines that begin with
`@`; anything else it prints is for a person to read. `psload.py` and Studio speak this, and a
serial terminal works as well. The comments at the top of `src/target/exp_main.c` (a node) and
of `src/controller/ctrl_main.c` (the controller) list them. The ones most used by hand:

| Command | On | Answer |
|---|---|---|
| `!info` | a node | its slot, whether it is the root, its serial number, firmware and experiment level |
| `!links` | a node | the link rate, and each port up or down |
| `!mem` | a node | how full its receive rings, routing table and stacks have been, and its free RAM |
| `!psram` | a node | the PSRAM's size and use; 0 without the chip |
| `!status` | the root | the experiment loaded, and whether it runs |
| `!ctrl` | the controller | SYNC, node power, firmware and experiment level |
| `!power off`, `on`, `cycle` | the controller | switches the nodes |
| `!swd scan` | the controller | finds the four nodes over SWD |
