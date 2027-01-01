<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# Measurements on the tile

What a PicoSpinn tile was measured to do, on 2026-12-27 (the section on a board feeding a run and a note on a node's free
SRAM are later, and say so). The tile is the carrier board
(`hardware/carrier/`) with four Adafruit Feather RP2350 nodes, PSRAM on every node, a tile
controller, and links at 5 Mbit/s. The step is 1 ms. The simulator is psim (`firmware/tests/psim.c`):
the nodes' own code built for the host, so a run on the tile and the same run in psim can be
compared spike for spike.

**Everything compared was identical to the simulator, except the one run that is meant to fall
behind.**

## How many neurons a node steps in 1 ms

`tools/loader/scale.py --norec`, 5 s for each size, the nodes sending no spikes to the host. Busy
time in each 1 ms step, average / maximum, in µs. The four nodes agree within 1 % on the average;
the maximum is given as the range over the nodes. A node counts an **overrun** when it begins a
step more than one step late; a step that runs a little over 1 ms and is made up in the next is not
one. Every size whose longest step is well over 1 ms overran, marked or not.

| Series | 256 | 512 | 1,024 | 2,048 | 4,096 |
|---|---|---|---|---|---|
| Q: LIF, quiet | 82 / 105–114 | 162–163 / 206–214 | 320–321 / 401–409 | 638 / 795–801 | 1,146 / 1,583–1,588, overruns |
| F: LIF, firing at 10 Hz | 85 / 113–117 | 167 / 217–219 | 329–330 / 420–426 | 655 / 832–833 | 1,167 / 1,639–1,649, overruns |
| Z: Izhikevich, regular spiking | 229 / 287–295 | 455–456 / 574–575 | 888 / 1,134–1,140, overruns | 1,466 / 2,257–2,262 | 2,172–2,186 / 4,495–4,499 |
| X: F, with one_to_one to the next node | 88 / 119–120 | 171–172 / 228–230 | 338–339 / 440–443 | 673–674 / 863–867 | 1,183–1,185 / 1,690–1,705, overruns |

- **LIF with Poisson input to every neuron:** 311 ns a neuron a step (638 µs for 2,048; the update
  itself is 178 ns). **Izhikevich:** 867 ns a neuron a step (888 µs for 1,024; the update is 736
  ns).
- The longest step is about 1.25 times the average.
- Firing costs 3 % over quiet (F against Q), and sending to the next node 5 to 6 % (X against Q).
- Figures past 1 ms are averages taken while a node is behind, and measure nothing cleanly.

## Where a node falls behind

The same series at sizes between those above. Busy average / maximum, µs; overruns in about 5,000
steps; steps behind at worst.

| Series | 2,304 | 2,560 | 2,816 | 3,072 | 3,328 |
|---|---|---|---|---|---|
| Q | 717 / 901; 0; 0 | 796 / 1,000; 0; 1 | 863 / 1,097; 3,861; 342 | 923 / 1,197; 3,547; 660 | 983 / 1,294; 3,281; 933 |
| F | 735 / 938; 0; 0 | 816 / 1,043; 4,084; 66 | 881 / 1,140; 3,764; 440 | 943 / 1,242; 3,456; 753 | 1,002 / 1,343; 3,193; 1,018 |
| X | 755 / 967; 0; 0 | 835 / 1,080; 4,012; 182 | 897 / 1,178; 3,685; 526 | 958 / 1,284; 3,388; 826 | 1,017 / 1,387; 3,133; 1,084 |

| Series | 768 | 832 | 896 | 960 | 1,088 |
|---|---|---|---|---|---|
| Z | 681 / 857; 0; 0 | 738 / 926; 0; 0 | 794 / 998; 0; 1 | 843 / 1,066; 3,967; 230 | 930 / 1,208; 3,512; 696 |

**A node falls behind as soon as its longest step passes 1 ms**, not when its average does, and
then by hundreds of steps in 5 s. So a node steps **about 2,300 LIF or 900 Izhikevich neurons in
real time** (LIF with a Poisson input to every neuron, firing at 10 Hz). Sending every spike to the
host as it happens costs about 70 µs of a step at these sizes: with it, the X series is behind at
2,304 and not at 2,048.

## The same runs, recorded and compared

`scale.py F X`, 5 s for each size, the spikes recorded through the controller and compared with
psim's.

| | 256 | 512 | 1,024 | 2,048 | 4,096 |
|---|---|---|---|---|---|
| F | identical, 41,011 spikes | identical, 82,128 | identical, 163,332 | identical, 324,863 | identical, 361,164 (see below) |
| X | identical, 40,924 | identical, 80,962 | identical, 163,001 | identical, 325,315 | **different: the nodes fell behind** (1,844 steps) |

At 4,096 neurons a node cannot finish a step in 1 ms. In F no spike crosses between nodes, so each
node's spikes are still the simulator's, with fewer steps done when the 5 s ended (2,243 overruns,
1,777 steps behind). In X spikes cross between nodes that are behind by different amounts, and the
run differs: this is the run that is meant to fall behind. No recording was dropped and no line was
damaged in any of the ten runs.

## Spikes between nodes

128 neurons on one node, every one firing in every step from step 11 to step 1,800 and sending to a
neighbour, 2,000 steps, recorded on the nodes: 458,240 spikes, identical. That is 128 spikes a step
from one node. On a 2 × 2 torus the spikes to a neighbour go half by one port and half by the
opposite one: 64 packets a step, 64,000 a second, on each of the two ports.

## Larger networks, recorded whole

Three networks of a Morse-code decoder, each run for 122,171 steps with every spike of every node
recorded. Where a node's PSRAM log filled before the end, the run was made again to record the rest.

| Network | Neurons, populations | Spikes | Busiest step, µs, on (0,0) (1,0) (0,1) (1,1) | Overruns | Steps behind, at worst |
|---|---|---|---|---|---|
| A | 804, 35 | 12,986,659, identical | 834, 903, 698, 832 | 0 | 0 |
| B | 877, 36 | 12,901,355, identical | 702, 902, 1,210, 716 | 0 | 1, on (0,1) |
| C | 694, 34 | 1,625,119, identical | 1,133, 570, 1,057, 1,168 | 0 | 1 |

In B and C a few steps ran over 1 ms; the node was one step behind at worst and caught up, which
is not an overrun, and the spikes are the simulator's.

## One hour with learning

Book 2's sequence in the ring (`notebook/book2/12-sequence/sequence.json`) with learning until step
3,500,000, run for 3,600,000 steps on four nodes: **identical**. 14,964,784 spikes, 3,600,000
voltages, 720,000 weight samples, and the 512 weights after the run. Busy 26 to 27 µs on average, 67
µs at worst; no overruns, no drops, no late spikes.

## Every notebook experiment

Every experiment file of the three notebooks, run on the tile from the Studio page at the length
its book gives it: **46 of 46 identical** (Book 1's 16 files, Book 2's 13, Book 3's 17; 1,762,300
steps in all, the longest run 240,000), and Book 1's parameter sweep 3 of 3.

## A board feeding a run, for hours

Measured on 2026-12-31 and 2027-01-01, on later firmware than the rest of this page (experiment level 13, and
a node's learning weights in SRAM). A live world (`docs/25-nib-protocol.md`) with a real board on the controller's link
sending every input event, each run recorded on the tile and compared with psim replaying the controller's log
of those events (`tools/nib/fake.py`). Two Morse-code decoders: one fed key-down and key-up (871 neurons in 35
populations), and network C above, fed dots and dashes (694 neurons). Run 17 was keyed by radio through a
receiver board; in the others a board keyed text as events, 300 transmissions in each of the last six.

| Run | Decoder | Steps | Spikes | Events in | Longest step, µs, on (0,0) (1,0) (0,1) (1,1) | Steps behind, at worst |
|---|---|---|---|---|---|---|
| 17 | key-down and key-up | 2,700,000 | 24,927,706, identical | 8,362 | 722, 576, 871, 763 | 0 |
| 18 | key-down and key-up | 1,800,000 | 21,744,594, identical | 8,450 | 743, 693, 871, 779 | 0 |
| A1 | key-down and key-up | 3,900,000 | 61,469,040, identical | 26,146 | 742, 693, 875, 784 | 0 |
| A2 | key-down and key-up | 3,600,000 | 55,471,879, identical | 22,584 | 731, 704, 884, 772 | 0 |
| A3 | key-down and key-up | 4,100,000 | 65,210,274, identical | 28,232 | 750, 804, 883, 797 | 0 |
| B1 | dots and dashes (C) | 3,900,000 | 49,522,344, identical | 13,073 | 1,240, 610, 1,185, 1,244 | 1 |
| B2 | dots and dashes (C) | 3,600,000 | 44,846,263, identical | 11,292 | 1,205, 608, 1,206, 1,235 | 1 |
| B3 | dots and dashes (C) | 4,100,000 | 52,328,667, identical | 14,116 | 1,220, 613, 1,237, 1,242 | 1 |

**27,700,000 steps and 375,520,767 spikes, every one at the simulator's step.** No message on the link was
bad, late or dropped in either direction, no output spike was left out, and no node overran. What this compares
is the tile with psim given the events at the steps the controller logged them; it says nothing of how well the
decoders read the text.

Network C's steps over 1 ms are the network's, as in the table above: each spike of its register also goes
through a fixed all_to_all projection beside the one that learned, about 6 µs a spike to take in where the other
decoder's take 2.

## Power

The four nodes with PSRAM draw 0.10 A idle and 0.11 A at most from 5.20 V (measured 2026-12-01);
the controller draws about 0.02 A more.

## After the runs

A node's link receive rings held 183 words of 1,024 at most, and every node had 74,312 bytes of
SRAM free.

Since then 32 KiB of the SRAM of a node with PSRAM is set aside for its learning weights, which cost up
to half as much again to deliver from the PSRAM (`docs/13-learning.md`), and about 2 KiB has gone to later
features: on 2027-01-01 a node has 39,624 bytes free.
