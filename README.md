<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# PicoSpinn

A small spiking neural network machine for teaching: four RP2350 boards in a 2 × 2 torus that run
networks of spiking neurons in real time, spike for spike as its simulator does. Inspired by
SpiNNaker, and built from parts anyone can buy.

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.25735984.svg)](https://doi.org/10.5281/zenodo.25735984)

| | |
|---|---|
| Nodes | 4 × Adafruit Feather RP2350 on a carrier board, joined as a 2 × 2 torus; tiles are meant to cable into larger tori |
| Tile controller | A fifth Feather: one USB port for the whole tile, programs the nodes, keeps the step, carries spikes to and from the host |
| Links | Point-to-point serial links between neighbours, driven by PIO, at 5 Mbit/s |
| Routing | SpiNNaker-style multicast: a key/mask table on every node |
| Time | A 1 ms step, kept by all nodes together |
| Neurons | LIF and Izhikevich: about 2,300 LIF or 900 Izhikevich neurons a node in real time |
| Learning | Spike-timing-dependent plasticity on the nodes, with reward and homeostasis |
| Exactness | A run on the tile gives the spikes, voltages and weights the simulator gives, bit for bit |

[`docs/measurements.md`](docs/measurements.md) has the measurements behind these figures.

## Using it

**PicoSpinn Studio** is the graphical application: it edits experiments, runs them in a simulator
in the browser, and runs them on a tile over USB. It is at <https://tessercode.com/picospinn/> and
needs nothing installed.

**The notebooks** are three short books of experiments, each a PDF with the experiment files beside
it:

| | |
|---|---|
| [Notebook 1](notebook/book1/dist/PicoSpinn-Notebook-1.pdf) | Spiking Circuits: sixteen small neural circuits to build and run |
| [Notebook 2](notebook/book2/dist/PicoSpinn-Notebook-2.pdf) | Learning: thirteen experiments in which synapses change |
| [Notebook 3](notebook/book3/dist/PicoSpinn-Notebook-3.pdf) | Applications: nine experiments in which a network senses, acts and learns in a world |

## What is here

| | |
|---|---|
| [`firmware/`](firmware/README.md) | The nodes' and the controller's firmware, the simulator (psim) built from the same code, and their tests |
| [`hardware/`](hardware/) | The tile carrier: schematic, layout, fabrication files and bill of materials (KiCad) |
| [`nib/`](nib/README.md) | A small C library for a Neuromorphic Interface Board: a board of sensors and actuators that speaks spikes with a tile (`docs/25-nib-protocol.md`) |
| [`tools/loader/`](tools/loader/README.md) | `psload.py`: an experiment as JSON to the nodes; start, stop, record |
| [`tools/flash/`](tools/flash/README.md) | `flash_all.py`: the firmware onto every board over USB |
| [`notebook/`](notebook/) | The notebooks and their experiment files |
| `tools/worlds/`, `tools/cartpole/`, `studio/testdata/` | The scripts and files the tests are checked against |

Documents:

| | |
|---|---|
| [`docs/01-bom-and-cost.md`](docs/01-bom-and-cost.md) | Parts and cost |
| [`docs/11-carrier-assembly.md`](docs/11-carrier-assembly.md), [`docs/16-carrier-bring-up-tests.md`](docs/16-carrier-bring-up-tests.md) | Building a tile: assembly, and the tests before power |
| [`docs/13-learning.md`](docs/13-learning.md), [`docs/15-worlds.md`](docs/15-worlds.md), [`docs/22-learned-inhibition.md`](docs/22-learned-inhibition.md), [`docs/23-reset-projection.md`](docs/23-reset-projection.md) | What an experiment file may say: learning, worlds a network lives in, and two kinds of projection |
| [`docs/12-standalone.md`](docs/12-standalone.md), [`docs/14-one-node.md`](docs/14-one-node.md) | A tile that runs by itself from power-up; a tile of one board |
| [`docs/25-nib-protocol.md`](docs/25-nib-protocol.md) | The protocol between a tile and a board of sensors and actuators |
| [`docs/measurements.md`](docs/measurements.md) | What a tile was measured to do |

The documents are numbered as they were written, and not all are published: a comment or a
document here that names one that is absent (`docs/08`, `docs/17`, the test log, `SPEC.md`) names the author's
working notes. Nothing needs them to build, test or use a tile. (One option of the controller's
firmware, its small language model, needs a model file that is not published: without it the
controller's image carries no model.)

## Building and testing

The host tests need only CMake, a C compiler and Python 3; they build the simulator and run every
notebook experiment against recorded results. (A few of the author's tests check the notebooks'
pages and the controller's chat model against files that are not published; the build says which
it leaves out.)

```sh
cmake -S firmware/tests -B build-tests
cmake --build build-tests
ctest --test-dir build-tests --output-on-failure
```

[`firmware/README.md`](firmware/README.md) has the firmware build for the boards.

## Licence

The software is under Apache 2.0, the hardware design under CERN-OHL-P v2 and the documents under
CC BY 4.0: all open. The notebooks are under CC BY-NC-SA 4.0: free to share, print and adapt, but not
to sell. [`LICENSING.md`](LICENSING.md) says what is covered by which, and what is not (the name and
the logos).

## Citing it

Each release from v1.3.0 on, the first with its source, is archived at Zenodo. To cite PicoSpinn as a whole, use
[doi:10.5281/zenodo.25735984](https://doi.org/10.5281/zenodo.25735984), which always leads to the
latest release; each release has a DOI of its own there, for work that depends on one version.
[`CITATION.cff`](CITATION.cff) has the same as data.

## What this is not

Not a SpiNNaker clone. A SpiNN-5 board is 48 chips on a triangular lattice with six links a chip
and asynchronous signalling; a PicoSpinn tile is four microcontrollers on a 4-connected torus with
clocked serial links. The simplifications are deliberate: the aim is a machine a student can build,
hold and understand.
