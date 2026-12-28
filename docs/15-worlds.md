<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# Worlds

A **world** is what a network lives in when the tile controller closes a loop around it: the
controller turns the world's state into spikes for the tile, counts the spikes the tile's output
populations send back, and moves the world on by a step. The cart-pole and trials with a reward
(`docs/08-tile-controller.md` §7, `docs/13-learning.md`) were the first two. This page describes
the common shape they now share, the new kinds, and what was found when networks were made to
learn in them. Book 3 is built on it.

## One shape for every world

`firmware/include/picospinn/world.h` is the one place that says how a loop runs:

| | |
|---|---|
| **in** | At step T the world may make neurons of the external populations fire. What it shows of itself is as it was `lat_in` steps before |
| **out** | The nodes count the spikes of the world's output populations at every step (up to four populations) |
| **step** | Step T of the world is given the counts of step T - `lat_out`. It may then say something: a row for the record, a reward, that an episode ended |

The tile controller (`src/controller/env.c`) and the simulator (`src/sim/psim_lib.c`) drive a
world through these functions and nothing else, so the two give the same run to the bit. The
simulator can also run the controller's own code (`psim --ctrl-env`); both ways must agree.

A world keeps what it showed of itself at each of the last 8 steps. That is what makes inputs
that are `lat_in` steps late, and the dark between episodes, come out the same on the controller
(which works out a step's inputs three steps ahead) and in the simulator (which does not).

## Episodes

A world described by a WORLD record runs in episodes. When one ends (the pole falls, the ball
lands, the bug reaches the light) the world

1. says so: `@ep <number> <length> <how> <reward> <step>`, `how` being 1 well, 2 badly, 3 out of time;
2. gives every node the reward for that ending, three steps on, if there is one;
3. rests for `pause` steps, showing nothing;
4. starts again from a state drawn from the seed and the episode's number.

Learning carries on across episodes. The run is as long as was asked for, whatever happens in
the world. (An ENV record, as before, has no episodes: a fall ends the run.)

## A reward for each side

One reward given to the whole tile cannot teach steering. Rewarding a bug for getting nearer the
light strengthens every synapse alike, because a bug that wanders gets nearer as often as not
whatever its eyes are wired to; rewarding it for facing the light weakens every synapse alike,
because going forward past the light always turns it away. Both were tried.

So a world can say, every few steps, **which of its two outputs should be doing more**, as a
number from -1 to 1. The node output 1 is on gets `gain` times that as a reward; the node
output 0 is on gets the opposite. The two outputs must be on different nodes. A synapse's
eligibility still decides which synapses the reward lands on, so the network still has to find
out for itself which input matters for which output. This is how spiking steering controllers
are trained in the literature (reward-modulated STDP with a reward per motor).

| World | "Output 1 should do more" means |
|---|---|
| arena | the light is to the bug's left (the right motor turns it left); with `"shun"`, also that a poison near by is to its right, the more the nearer it is |
| paddle | the ball is to the right of the paddle |
| cart-pole | the pole leans to the right; `"follow"` adds as much of the pole's speed and the cart's place and speed as wanted |

## The kinds

All are in `firmware/src/core/worlds.c` (the cart-pole in `cartpole.c`), in integer arithmetic.

| Kind | What it is | In | Out | An episode |
|---|---|---|---|---|
| `cartpole` | The cart and pole of `docs/08` | Channels 0-7 as before; 8-11: one population for a variable, half firing for each sign | left, right | ends badly at a fall, well at `max_steps` |
| `arena` | A bug in a square with a light, and optionally a poison. It turns back from walls | Channel 0, 1: the left and right eye on the light; 2, 3: on the poison | left and right motor | ends well at the light (which moves), badly at the poison |
| `paddle` | A ball falls down a strip; a paddle moves under it | Channel 0: where the ball is; 1: where the paddle is; 2, 3: the ball is right, left of the paddle; 4: where the ball is as the paddle sees it (an eye that moves with the paddle) | move left, right | one ball: caught or missed |
| `patterns` | Pictures from the experiment, one after another | Channel 0: lit pixels; 2: dark pixels; 1: a teacher, neuron = label | none | none |

A world's own rows are `@wd <step> <kind> <seven numbers>`, every step for the arena and the
paddle and once a picture for patterns; the cart-pole's are still `@cp`. (`@w` is a node's
weight samples.) `psim --world FILE` writes them and the episodes' ends.

## In an experiment file

```json
"world": {"type": "arena", "outputs": ["LEFT", "RIGHT"], "seed": 1,
          "latency_in": 2, "latency_out": 2, "filter_shift": 4,
          "episodes": {"pause": 0, "reward": 1.0, "punish": -1.0, "max_steps": 8000},
          "sides": {"every": 20, "gain": 1.0},
          "rate_hz": 100, "speed": 0.004, "turn": 0.002, "reach": 0.12, "falloff": 1.0, "eye_deg": 40, "poison": false}
```

| Kind | Its own fields |
|---|---|
| `cartpole` | `scheme`, `rate_hz`, `force_max`, `follow`: three numbers |
| `arena` | `rate_hz`, `speed` (distance a step for one motor spike a step), `turn` (turns a step for one spike a step of difference), `reach`, `falloff`, `eye_deg`, `poison`; `shun` (how much turning from the poison counts in the sides' reward) and `shun_range` (from how far off; the poison is then smelt only from that near) |
| `paddle` | `rate_hz`, `fall_steps`, `speed`, `half_width`, `drift` |
| `patterns` | `pixels`, `labels`, `pictures`: `[{"pixels": "#..#", "label": 3}]`, `show`, `gap`, `rate_hz`, `teach_hz`, `teach_until`, `train` (how many of the pictures are for teaching; the rest are shown afterwards) |

An experiment has a `"world"` or an `"environment"`, not both. The blob gets a WORLD record
(type 11) and, for pictures, DATA records (type 12): `firmware/include/picospinn/experiment.h`.
The WORLD and DATA records are **experiment level 2**; an arena's `shun` and a paddle's eye are
**level 3**, so the nodes and the controller need firmware from `c829f01` on. Studio warns when one of them is behind. `tools/loader/psload.py` and the Rust encoder agree on
32,299 cases.

## In Studio

The experiments are in the library under **Notebook 3 · Applications** (the files in
`notebook/book3/`, which `tools/worlds/make.py` writes from the scripts). Below the figure the page shows what the world did:

| World | What is shown |
|---|---|
| arena | The square from above at one step: the bug, which way it faces, where it has been for three seconds, the light with its reach, the poison if there is one. The step is the one under the pointer in the figure, or the slider's; **Play** runs it in real time |
| paddle | The strip, the ball and the paddle at one step, the same way |
| cart-pole | The cart and pole as before; between attempts it stays as it last was and says so |
| patterns | How many of the pictures it had not seen were read right; the picture showing at the step under the pointer, with what it was read as; and a table of what was shown against what it was read as. The answer for a picture is the label whose neurons fired most while it showed; the naming populations are the tile's populations with one neuron a label |
| any with episodes | How each ended, in order, as a row of boxes; and, where their lengths differ, a bar for each: the learning shows as the bars change |

**Run on tile** compares the world with the simulator's as well: every row the controller gave
and every episode's end, over the steps both have (the controller's account stops a step or two
before the simulator's). A session file keeps the tile's account of the world.

## What learns, and how well

The experiments are built by the scripts in `tools/worlds/` (`basics.py`, `bug.py`, `paddle.py`,
`pole.py`, `digits.py`); `tools/worlds/make.py` writes the files Book 3 uses from them, into
`notebook/book3/`, and `notebook/tools/nbfacts3.py` checks each still shows its effect
(`notebook/README.md`, "Book 3"). The figures below are from the first attempts, in the
simulator; the book's own are in `notebook/book3/facts.json`. The same runs on the tile are
identical (`docs/06-test-log.md`, 2026-11-21).

| Application | Network | Result |
|---|---|---|
| Bug, hand-wired | Each eye to the motor on the other side | 13 to 28 lights a minute; wired the same side, none |
| Bug that learns | Each eye to both motors, 256 synapses that wait for a reward | Five seeds: crossed synapses grow to 0.99, the others fade to about 0.27; as many lights as hand-wired |
| Paddle | "Ball is right / left" to both motors | Every ball caught from the first quarter of the run (three seeds). With where the ball and paddle are instead: 78% rising to 97% (one seed) |
| Cart-pole | Four senses to two motors, 4,096 synapses | Reward following the pole's lean alone: holds the pole 10 to 60 s after three or four falls, until the cart runs off the track. Following the cart as well: five seeds of five hold the full 60 s after two or three falls |
| Digits that hold still | 64 lit and 64 dark pixels to 10 neurons, a teacher | 89 to 99% of unseen pictures over five seeds |
| Digits in either of two columns | The same | 57 to 62% |
| | two neurons a digit, each with its own teacher spikes | 87 to 93% |
| | three | 88 to 95% |

What the digit reader needed:

- **The dark pixels as inputs too.** With lit pixels alone, a figure that is part of another (a 3
  in an 8) answers for both. Worked out without spikes, templates of lit pixels reach 68% at best.
- **A steady pull-down** on the naming neurons, so that only a good fit fires.
- **Several neurons a digit that compete**, for digits that move. Each gets its own teacher
  spikes, too weak to make it fire alone: the one the picture fits best fires first and holds
  the others down, and comes to know one place the digit can be.

The digits are drawn by `digits.py` (a 5 x 7 figure in an 8 x 8 square, 4% of pixels flipped),
not taken from a dataset. Digits that move both across and down are not solved: four neurons a
digit reach 59%, where the best possible for that layout is 80 to 95%.

## Two that needed a second look

Both came out weak at first, and the reasons are worth knowing.

**Shying from a poison.** A bug with noses that only *steer* away takes the poison half as often
at best, even wired by hand (55 times down to 24, six seeds): turning by speeding up the motor
on the smell's side also carries it forward, and a poison dead ahead gives no reason to turn
either way. What works is to steer and brake at once. So the experiment builds one thing in, a
**flinch**: a smell from either nose slows both motors, through fixed synapses that know nothing
of sides. What is learned is the **swerve**: each nose's synapses to the motor on its own side
grow, and with the flinch underneath they make push on one side and pull on the other. Three
other things mattered:

- the smell has to be a near sense. Reaching across the arena it says nothing about which way to
  turn, and the noses learned the wrong wiring (the bug was drawn to the poison);
- the bug has to turn quickly (`turn` 0.004): that alone doubled the lights it reaches;
- it must not have kicks of noise on both motors. They were there for trying things out, which a
  single shared reward needs; with a reward for each motor the eyes' own spikes are enough to
  learn from, and the kicks walked the bug into the poison whatever its noses said. Wired by
  hand, kicks on both motors cost a third of the avoidance.

Once it has learned (after 80 s), six seeds take the poison 13 times with noses against 83
without, fewer on every seed. It reaches about half as many lights: caution costs.

**Catching a ball from where things are.** Given two maps of the strip, one of where the ball is
and one of where the paddle is, this network learns weights that are a step: each cell's
synapses say which *half* of the strip its thing is in. That is what a reward of this kind
teaches, and it is not enough, because catching depends on which side of the *paddle* the ball
is on: with both in the same half the two maps cancel and the paddle stays where it is. No
change of rates, sizes or noise mends it (the best was 70%). What mends it is what it senses:
an **eye that moves with the paddle** (channel 4), sixteen cells tuned to where the ball is as
the paddle sees it. For that, a step is the right answer (ball seen to the left, go left), and
the network learns it: from 28% of fast balls caught to all of them, six seeds of six, with a
picture of itself in its weights. The two maps stay in the book as the contrast.

## What is left

- The page's views are a first version (see "In Studio" above); nothing in them is yet drawn
  for print.
- The gaits have no view of their own (the raster of the four legs is the footfall diagram), and
  topic 1 shows balls caught and missed, which is beside its point.
- A tile of one node runs no world (it has no controller).
