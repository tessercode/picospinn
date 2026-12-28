<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# A tile of one node

One Feather RP2350 on a USB cable, with no neighbours and no tile controller, can run the node
firmware as the whole of a 1 x 1 tile. It is useful for a first look at PicoSpinn with a single
board, and for trying a board (one with PSRAM, say) before it goes into a tile. PicoSpinn Studio, `pspinn` and
`psload.py` all use it.

## Firmware

`picospinn_exp_solo` is `picospinn_exp` built with `PICOSPINN_SOLO`: the board is node (0,0) of a
1 x 1 torus whatever its serial number, it is the root, and it makes its own 1 ms step. Its four
links are left unconnected. Put `picospinn_exp_solo.uf2` on the board the usual way (hold BOOTSEL,
copy the file to the `RP2350` drive). There is no tile controller to program it from Studio.

Asked what it is (`!info`), it says `solo` where a tile's node says `straps` or `inventory`:
`@info 0 0 root <serial> solo fw <version>`. That is how a program knows the tile is 1 x 1.
(Firmware from before `9eae90c` says `inventory`; then the node itself refuses a file that is
not for it, after it has been sent.)

At power-up it runs the built-in synfire experiment, looping onto itself, as a tile does.

## Experiments

An experiment for it says `"dims": [1, 1]` and puts every population on node (0,0), numbered
1, 2, 3 in the file's order. In Studio's page, **Fit it to one node** does that to the file in
the editor (see below). `psload.py solo` does the same to a file on disk:

```
python3 tools/loader/psload.py solo notebook/book2/01-synapse/pair.json -o pair1.json
python3 tools/loader/psload.py --port /dev/cu.usbmodemNNNN run pair1.json --seconds 3.5 \
        -o hw.csv --vcsv hw_v.csv --wcsv hw_w.csv --weights hw_f.csv
python3 tools/loader/psload.py sim pair1.json --steps 4000 -o sim.csv --vcsv sim_v.csv --wcsv sim_w.csv
python3 tools/loader/psload.py compare hw.csv sim.csv
```

`--port` names the board; it is needed when a tile is attached to the same computer (give the
port that is not one of the controller's). `--seconds` includes the second before the run
starts, so 3.5 records about 2,500 steps.

What fits is what one node holds: 9 populations, 32 projections in, 8 stimuli, 172 KiB of neuron
memory. `psload.py solo` refuses the rest, and anything that needs the tile controller: an
environment (cart-pole, trials) or external populations (spikes from a file). Random connections
(`fixed_prob`) are drawn again, because the draw depends on which node the target is on.

Of the notebooks' experiments that leaves Book 1's single-node circuits and Book 2's topics 1 to
6 and 9.

## Studio

Plug the node in and press **Connect**, as for a tile. The top of the page then says
"Tile of one node".

| | How it finds the node |
|---|---|
| Desktop application | By itself, if no tile controller is plugged in. With a tile plugged in too it connects to the tile, and **Use the single node** changes over (**Use the whole tile** changes back) |
| `pspinn bridge --solo` | The node on a USB cable of its own; without `--solo`, a tile controller that is plugged in wins |
| Chrome or Edge (Web Serial) | Choose the node's port in the browser's list. If the page was allowed a tile controller's port before, it uses that one for as long as the controller is plugged in |

An experiment laid out for four nodes cannot be run as it is: **Run on tile** is off, and a
line above the results says so with a button, **Fit it to one node**. The button changes
`"dims"` to `[1, 1]` and moves every population to node (0,0); for one of the built-in
experiments, **Reset** brings the four-node layout back. Where the experiment cannot fit, the
line says why and there is no button: it needs the tile controller (an environment, spikes from
a file), or it holds more than one node does. After fitting, a run and its comparison with the
simulator are as on a tile.

Random connections (`fixed_prob`) are drawn again when a file is fitted, so such an experiment's
spikes are not the ones its four-node layout gives. The simulator in the page is given the same
fitted file, so the comparison with it still holds.

What is not there for one node: **Run by itself…** (the controller's work), the link test, and
new firmware from the page. The **Tile…** panel shows the node, what it is doing and its
firmware, and says how to give it new firmware.

A tile of four nodes refuses, in the same place, a file that says `"dims": [1, 1]`.

`pspinn` takes `--solo` with `ports`, `status`, `run`, `stop` and `bridge`:

```
cargo run -p ps-cli -- ports --solo
cargo run -p ps-cli -- run pair1.json --steps 2500 --solo
cargo run -p ps-cli -- run pair1.json --steps 2500 --solo --fake     # a simulated node, no hardware
```

With no tile controller plugged in, `--solo` is not needed.

## Tested

2026-11-20, a Feather with 8 MB PSRAM, firmware `525b40f`: identical to the simulator in spikes, voltages,
weight samples and the weights after the run for Book 1's LIF neuron and Book 2's topics 1, 2, 3,
5, 6 and 9; and for 1,024 inputs onto 4 neurons (4,096 learning synapses, kept in PSRAM) and onto
2 neurons that wait for a reward (2,048 synapses, 12 KB in PSRAM). See `docs/06-test-log.md`.

2026-11-20, the same Feather, firmware `9eae90c`, with the breadboard tile plugged in beside it:
`pspinn run --solo` identical for Book 1's LIF neuron and Book 2's topics 1, 5, 6 and 9; from
the page through `pspinn bridge --solo`, Book 2's topics 1, 5 and 9 fitted with the button, run
and identical, weights included. The desktop application's **Use the single node** has been
compiled and not yet clicked on real hardware.

Later the same day, from the page: all 18 notebook experiments that fit one node identical, a
sweep of three values identical, a one-hour soak identical, and the desktop application's
self-test changing from the tile to the node and back (`docs/06-test-log.md`).
