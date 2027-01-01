<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# Learning: synapses that change

**Status, 2026-11-20.** Pair STDP with bounds, the homeostatic neuron, reward (eligibility traces,
a reward stimulus, and rewards from the controller's trials environment) all run in the simulator
and on the tile, where each example matched the simulator in every spike, weight sample and trial
(`docs/06-test-log.md`). Both encoders write the format. Studio draws the weights and the trials,
compares the tile's with the simulator's and can keep learned weights in the file. Normalisation
is planned and not built.

Source: `firmware/include/picospinn/plast.h`, `firmware/src/core/plast.c`; tests in
`firmware/tests/test_plast.c` and `test_experiment.c`.

## The rule

A projection that learns keeps one number per synapse: **g**, the fraction (0 to 1) of the
projection's `weight` that the synapse delivers. The projection's weight is the most a synapse
can reach, and a synapse never changes sign.

Each source neuron and each target neuron has a **trace**: set to 1 by a spike, decaying every
step with a time constant (`tau_plus` for sources, `tau_minus` for targets).

| When | What happens to the synapse |
|---|---|
| a source's spike is **due** at the target (sent + 1 + delay) | it delivers g × weight; g falls by `a_minus` × the target's trace (the target fired first) |
| the target fires | g rises by `a_plus` × the source's trace (the source came first) |

A source spike due on the very step the target fires counts as coming first.

Everything happens at a spike's due step, never when its packet arrives, and sources are taken in
ascending order. So the weights do not depend on the order or the moment packets arrive, and the
tile and the simulator will get the same weights to the last bit. `test_plast.c` proves this for
shuffled and early arrivals, and that a projection which does not learn equals a static one.

## In an experiment file

```json
"projections": [
  {"from": "IN", "to": "OUT", "conn": "all_to_all", "weight": 0.5, "delay": 2,
   "plasticity": {"a_plus": 0.02, "a_minus": 0.021, "tau_plus": 20, "tau_minus": 20,
                  "bounds": "soft", "pairing": "all", "init": {"uniform": [0.3, 0.7]}}}
],
"learning": {"until": 1500},
"weight_probes": [{"projection": 0, "pre": 0, "post": 0, "every": 10}]
```

| Field | Meaning | If absent |
|---|---|---|
| `a_plus`, `a_minus` | change in g for a trace of 1, as a fraction 0..1 | 0.01 |
| `tau_plus`, `tau_minus` | the traces' time constants, in steps | 20 |
| `bounds` | `"hard"`: g stops at 0 and 1. `"soft"`: a change is scaled by the distance left to the bound | hard |
| `pairing` | `"nearest"`: only the latest spike counts. `"all"`: traces add up | nearest |
| `init` | starting g: a number; `{"uniform": [low, high]}` (random, fixed by the experiment's id); or `{"g": [...]}`, every synapse as a whole number 0..32768, in the order source × targets + target | 0.5 |
| `learning.until` | weights stop changing at this step (delivery goes on). Needed to compare final weights between tile and simulator | never |
| `until` (in `plasticity`) | this projection's own step to stop at, in place of `learning.until` (a layer trained, then tested, while another goes on learning) | `learning.until` |
| `w_min` | the weight of a synapse at g = 0 (at g = 1 it is the projection's `weight`): see "Learned inhibition" below. Below the weight | 0 |
| `weight_probes` | record synapse `pre` → `post` of projection number `projection` (counted from 0 in the file's list) every `every` steps | every 10 |

A projection can learn if it is `one_to_one`, `all_to_all`, or `fixed_prob` without `delay_span`.

**Limits.** One node: 8 projections that learn (4 before experiment level 8), and 8 weight probes. The rest depends on the target:

| | `"tile"` (the default) | `"tile_psram"` | `"large"` |
|---|---|---|---|
| Sources and targets of one projection | 1,024 and 256 | 1,024 and 256 | 4,096 and 4,096 |
| Synapses that learn on one node, in all | 4,096 | 16,384 | 8,388,608 |
| In one projection | 4,096 | 16,384 | 4,194,304 |
| In one projection with `normalise` | 4,096 | 4,096 | 4,194,304 |
| In one projection with `rewire`: those it holds, `per_target` × targets | 4,096 | 16,384 | 4,194,304 |

The `"large"` column is the large build profile's (`firmware/include/picospinn/profile.h`; a host that
runs it may know the target by a name of its own as well, which its tools then take): a
Diehl & Cook layer, 784 inputs onto 400 (or 1,600) neurons, fits one node. Its state comes out of
the node's 32 MiB of neuron memory, and the limits change nothing a synapse does: an experiment
that fits the tile gives the same spikes and weights under either profile. One cost to know: a
projection with `normalise` (or `rewire`) and a `reward` works through every synapse on each step a
reward arrives, so a large one rewarded often is slow (313,600 synapses: 784 × 400). Without
`normalise`, a rewarded projection brings its rows up to date only when they are needed.

On a tile node without PSRAM, the weights come out of its 172 KiB of neuron memory. With PSRAM
they have 32 KiB of SRAM of their own (room for 16,384 plain synapses; a rewarded synapse takes 6
bytes and one held by a projection that rewires 4) and a projection's go to the PSRAM only where that
no longer holds them; the traces and the ring of sources due stay in SRAM. (Until
2026-12-31 they were all in the PSRAM, which cost up to half as much again to deliver once a node's
weights outgrew its 16 KB cache.) `normalise`
keeps 4,096 everywhere: it works on a whole column at once, and that many weights fit the 16 KB
cache in front of the PSRAM (`docs/17`, step 1b). A projection that rewires keeps only the
synapses it holds (`docs/20`). Its limit is on those: `per_target` × targets, counted twice with a
reward, as every other learning synapse is. It may have any 1,024 sources and 256 targets,
262,144 possible synapses.

On the tile, 16,384 synapses on every node, with every source and target firing at 20 Hz, take
about 300 µs a step on average. The busiest steps take up to 1.1 ms, and the node catches up on
the next step. At 5 Hz the busiest step takes under 0.5 ms (`docs/06`, 2026-12-02).

## Seeing the weights

```
psload.py sim X.json --steps 2000 -o spikes.csv --wcsv probes.csv --weights final.csv
psload.py run X.json --seconds 3 -o hw.csv --wcsv hw_probes.csv --weights hw_final.csv
psload.py compare hw_probes.csv probes.csv
```

- `--wcsv`: the probes' samples, `step,x,y,pop,proj,pre,post,g` (g 0..32768).
- `--weights`: every learning synapse at the end, `proj,x,y,pop,pre,post,g`.

Examples: `tools/loader/examples/stdp_pair.json` (one synapse, a staircase up to the bound) and
`stdp_layer.json` (sixteen random inputs onto two other nodes).

## Reward: the third factor

```json
"plasticity": {"a_plus": 0.1, "a_minus": 0.1, "init": 0.5, "reward": {"tau_e": 100}}
```

With `"reward"`, a pairing no longer changes the synapse. The change goes into an **eligibility**
per synapse, which fades with the time constant `tau_e` (steps; 200 if absent). When a reward R
arrives for the target population, every synapse moves by what its eligibility is worth times R:
a reward soon after a pairing does what plain STDP would have done, a late one does little, none
does nothing, and a negative one (a punishment) does the opposite. Synapses that wait for a
reward count twice toward a node's limit (4,096, or 16,384 with PSRAM).

An eligibility is kept as the value it was set to and the step that was. What it is worth n steps
later is that value times d to the power n, where d = exp(-1/tau_e) as a 16-bit fraction and the
power is built from d's powers 1, 2, 4, ... with each product rounded down; after 49,152 steps it
is worth nothing. A pairing sets it to what it is worth now plus the change. So nothing is done
to an eligibility between pairings, however many synapses there are.

A reward can come from two places.

**A stimulus in the file**, for the projections into one population:

```json
{"pop": "POST", "kind": "reward", "at": 320, "period": 0, "weight": 1.0}
```

Example: `reward_pair.json` ("Reward decides" in Studio's list).

**A trials environment**, run by the tile controller (and by the simulator), which rewards every
projection on the tile that waits for one:

```json
"external_populations": [{"name": "CUE", "at": [0, 0], "pop": 1, "n": 8, "channel": 0}],
"environment": {"type": "trials", "period": 200, "offset": 100, "window": 20,
                "a": "OUT", "p_a": 1.0, "reward": 1.0, "seed": 3}
```

| Field | Meaning | If absent |
|---|---|---|
| `period`, `offset` | a cue every `period` steps, the first at step `offset`: every neuron of the external populations on channel 0 fires once | 200, 50 |
| `window` | steps from the cue in which an answer counts | 20 |
| `a`, `b` | the two output populations. The first to fire is the choice. Leave `b` out for one arm | `b`: the same as `a` |
| `p_a`, `p_b` | the chance that choosing A (or B) is rewarded | 1 |
| `reward`, `miss` | what a rewarded choice gets, and an unrewarded one (-8 to 7.94, in steps of 1/16) | 1, 0 |
| `seed` | fixes which choices are the lucky ones | 1 |

No answer in the window gets nothing. The reward lands `latency_out` + 3 steps after the window
closes (25 steps after the cue with the values above), on the tile and in the simulator alike.
One arm with `p_a` 1 is conditioning (`conditioning.json`: a neuron learns to answer a cue over a
dozen trials); two arms with different chances is a two-armed bandit.

`psim --trials FILE` writes how each trial ended, as `trial,cue,choice,reward_q16,step`
(`psload.py sim` does not offer it yet). Studio lists the trials as a row of boxes, and a run on the
tile compares them with the simulator's.

## Normalisation: inputs that compete

```json
"plasticity": {"a_plus": 0.02, "a_minus": 0.021, "init": 0.25, "normalise": {"total": 4, "every": 10}}
```

Timing alone lets every input of a neuron grow, or none. With `"normalise"`, each target neuron's
incoming synapses of this projection are scaled by one factor so that their g add up to `total`:
what one input gains, the others pay for.

| Field | Meaning | If absent |
|---|---|---|
| `total` | the sum of the neuron's incoming g, so in units of the projection's weight: 4 is as much as four synapses at full weight. More than 0, at most the number of sources | required |
| `every` | each neuron is scaled once every `every` steps: neuron j at the start of the steps with step % every = j, so one neuron a step. At least the number of target neurons, at most 65535 | 100 |

- Scaling rounds down and a synapse stops at g = 1, so the sum can sit a little under `total`;
  between two scalings learning moves it away again.
- A neuron whose inputs are all 0 is left alone. Scaling stops with learning (`learning.until`).
- Not for `one_to_one` (one input per neuron: nothing to share). With `fixed_prob`, only the
  synapses that exist count. Each projection is normalised by itself: inputs compete only with
  the others of the same projection.
- It costs one pass over a neuron's inputs a step and no memory: about 140 us of the 1 ms step
  for the most a projection allows, 1,024 inputs (measured on the tile).

Example: `stdp_competition.json` ("Competition: a fixed total" in Studio's list). Sixteen inputs
fire at random and eight of them also fire together; with a total of 4, the eight end near 0.5
each and the others near 0. Without `"normalise"` all sixteen grow. Test:
`firmware/tests/test_plast.c`.

## Learned inhibition: a range that crosses zero

A synapse delivers `weight × g`, so every synapse of a projection has the sign of its weight: it
learns to excite more or less, or to inhibit more or less. With `"w_min"` in its `plasticity`, a
projection says the weight at both ends of g, and a synapse delivers

    w_min + (weight − w_min) × g

`"weight": 0.4` with `"w_min": -0.4` gives every synapse a weight between −0.4 and 0.4: 0 at
g = 0.5, exciting above it, inhibiting below. Learning takes a synapse across zero.

- Learning is about g, as without it: the rule, the bounds (soft bounds slow a synapse near
  `w_min` and near `weight`), reward, and `init` (a g, 0..1) are unchanged.
- `normalise` still makes a neuron's g add up to its total; with a range that crosses zero, the
  weights delivered may add up to anything.
- A synapse that rewiring has taken away delivers nothing (not `w_min`).
- Weight probes, the weights after a run and `{"g": [...]}` are g, as ever. Studio draws a probed
  weight as what is delivered, from `w_min` to `weight`.
- `w_min` must be below `weight`, and no more than 32767 below it. A `w_min` of 0 is as none.

`tools/loader/examples/learned_inhibition.json`: GO fires 3 ms before OUT is made to fire, NOISE at
random. Both project to OUT with the range −0.4 .. 0.4, starting at 0. After 4 s, GO's synapses are at
+0.31 and NOISE's near −0.29. Tested in `firmware/tests/test_psim_lib.c` (`range`): the ends and
the middle, and that a network with a range gives the same spikes and the same g as the pair of
projections it stands for (one that learns with weight `weight − w_min`, and a fixed one of `w_min`).

It needs firmware at **experiment level 9**: older firmware refuses the record, and psload and
Studio warn. A file without `w_min` encodes to the same blob as before. Design: `docs/22-learned-inhibition.md`.

## Rewiring: synapses that come and go

Spike timing changes synapses that are there; it makes none. A projection that rewires has its
synapses taken away and new ones made as the run goes, each target neuron keeping at most
`per_target` of them. It can then begin with few synapses among many possible ones and keep those
that matter: weak ones go, and new ones are tried in their place.

```json
"plasticity": {"a_plus": 0.03, "a_minus": 0.036,
               "rewire": {"per_target": 4, "every": 50, "prune_below": 0.08, "start": 0.15, "choose": "active"}}
```

| Field | Meaning | If absent |
|---|---|---|
| `per_target` | the most synapses a target neuron keeps (1 to the sources) | (needed) |
| `every` | target neuron j is rewired at every step with step % every == j (at least the targets) | 100, or the targets if more |
| `prune_below` | a synapse below this g is taken away | 0.05 |
| `start` | a new synapse's g (at least `prune_below`) | 0.1 |
| `choose` | `"random"`: a new synapse from any source it lacks; `"active"`: only from one whose trace is not 0 (it fired lately), so that synapses grow toward what is active | random |

**What happens.**
- **At the start:** each target neuron has `per_target` synapses. They are the sources with the
  smallest `hash(seed, source, target)`, the rest absent.
- **When neuron j's turn comes (while learning):**
  1. each of its synapses below `prune_below` is taken away, its eligibility with it;
  2. while it has fewer than `per_target`, one is made at `start`, chosen by a hash among the absent
     sources (with `"active"`, among those that fired lately);
  3. if there are none to choose from, it stays short.
- **Where in the step:** after the traces fade and before anything is delivered.

It is the same in psim, in the large profile and on the tile, to the last bit.

**Limits.**
- The projection must be all-to-all: every pair is a possible synapse.
- It can't be combined with `normalise`.
- Its weights are kept up to date eagerly (no lazy rows), since the rule works on a column at once.
- The limits of a projection that learns hold for the possible synapses: at most 4,096 a projection,
  on every target.
- A weight probe must name a synapse that is there at the start. Once one is taken away its samples
  read 65535 (absent), and Studio's charts show a gap.
- Starting weights written out (`"init": {"g": [...]}`, as Studio's "Keep" writes them) say which
  synapses there are at the start, 65535 where there is none, in place of the hash's choice. They
  may give a target at most `per_target`. So a run's weights, kept, start the next run with the very
  synapses it ended with.

`tools/loader/examples/rewire_discovery.json` shows it. SRC has 32 neurons, all firing at random,
and 0 to 3 are struck together 2 steps before a teacher strikes T. After 20,000 steps:

| | Synapses | On sources 0 to 3 |
|---|---|---|
| rewiring, `"active"` | 32 (4 for each of T's 8) | 26 (81 %) |
| rewiring, `"random"` | 32 | 27 (84 %) |
| no rewiring (all-to-all) | 256 | 32 (12.5 %, as by chance), every one of the 256 grown strong |

## Homeostasis: a neuron that keeps its own rate

```json
{"name": "H", "at": [0, 0], "pop": 1, "n": 1,
 "model": {"type": "homeostatic", "target_hz": 20, "up": 0.1, "min": -0.5, "max": 3.0}}
```

A LIF neuron whose threshold is `v_th` plus an offset. The offset sinks a little every step and
rises by `up` at every spike, kept within [`min`, `max`]; the sinking is set so that the two
balance at `target_hz`. Driven harder, the neuron fires more, its threshold climbs, and its rate
comes back to the target; driven less, it falls silent until the threshold has sunk again.
`up` sets how fast it adapts (and how much the rate wobbles). If absent: `up` 0.02, `min` -0.5,
`max` 2.0. Example: `tools/loader/examples/homeostasis.json`. Test: `firmware/tests/test_lif.c`
(20 spikes a second under a current of 0.08 and of 0.3 alike).

`target_hz` is each neuron's own rate, and each neuron pulls toward it alone. In a competitive
(winner-take-all) layer the inhibition sets the whole layer's output instead, so set `target_hz` to
that total rate divided by the number of neurons. Asked for more than the layer can give, nearly
every offset sinks to `min`, and the few best-wired neurons win for good (a winner's offset stops
rising once it fires at its target). Keep `v_th + min` above `v_rest` too (with the default LIF,
`min` above -1). At or below it, a neuron at rest is already over its threshold and fires by itself
whenever its refractory time ends. A large host's project (a Diehl & Cook MNIST layer, about 10-20
spikes a picture) is an example. Asking 0.5-5 Hz of each of 100 neurons left 96 of the offsets at `min`
and only 5 neurons firing.
With 400 neurons, `target_hz` 0.05, `up` 0.2, `min` -0.9 and `max` 20, it learnt about as well as
alif thresholds (74.9 % against 75.8 % assigned at 20,000 pictures). A small `target_hz` makes a
small sinking step, kept in whole Q8.24 units (`up * target_hz * dt_ms / 1000`), so the rate kept is
only as close to the target as that rounding allows, and psload refuses a step that rounds to 0.
Raise `up` with a small target, as the example's 0.2 does.

### Adaptation that stops: a test after training

```json
"model": {"type": "alif", "tau_a": 200, "da": 0.05, "until": 60000}
```

`until` (with `"alif"` or `"homeostatic"`) is the step from which the threshold offset stays where
it is: no more decay or sinking, and no rise at a spike. With `learning.until` (or a projection's
own `until`) at the same step, a network trains and is then tested with what it learnt, weights and
thresholds alike. In the blob it is the MODEL record's flag 0x10 (`PS_MODEL_UNTIL`) with the step
in p4; firmware older than this refuses such a blob instead of running it without the stop.
Example: `tools/loader/examples/adapt_until.json`. Test: `firmware/tests/test_experiment.c`
(`test_adapt_until`).

### Stopping now: when training's length is not known ahead

Some training runs decide as they go how long they are: Diehl & Cook show a picture again, brighter,
when the network answers it with too few spikes, so the step at which training ends depends on the
run. A host stops learning and adaptation then, between steps:

```c
psim_stop(sim, step, PS_STOP_LEARNING | PS_STOP_ADAPT);    /* picospinn/psim.h */
ps_net_stop(&net, r, what);                                /* each node's net (picospinn/net.h) */
```

It lowers every later `until` (each learning projection's, each population's adapt_until) to the step,
and never raises one; `step` must be no earlier than the next step to run. It changes what is loaded
at the time: a network grown in later (psim_extend) brings its own untils, as its blob says. A run stopped at S is the
same as the blob with those untils set to S from the start (each step decides from `step < until`
whether it learns and whether the threshold moves, and nothing is decided ahead), which is how a run
is replayed: write the experiment with its untils at S. `firmware/tests/test_psim_lib.c` checks it
spike for spike and weight for weight on pair STDP, rewards, fixed totals, rewiring, ALIF and
homeostasis, stopping learning, adaptation or both at two steps. It is a call, not a blob or link
record: the tile builds it, nothing on the tile calls it yet. The large host is to send it to its processors as
a wire message (SIM_STOP).

## In Studio

- **The figure** gains a panel for each weight probe: what the synapse delivers (its share times
  the projection's weight), with the projection's weight as a dashed line.
- **Weights that learn**, under the figure: every synapse before the run and after it. One target
  neuron (or one-to-one) is drawn as pairs of bars, a layer as two grids with a source to each
  column and a target to each row.
- **Keep learned weights** writes a projection's weights after the run into the file as
  `"init": {"g": [...]}`, so the next run goes on from there.
- **Where it lives** draws a projection that learns as a double line.
- **Run on tile** records the weight probes, asks every node for its weights when the run is over,
  and counts both in "Identical to the simulator". The weights after the run are compared only if
  `"learning": {"until"}` falls inside the run; otherwise the page says they are not, and why.
- `pspinn run` prints the same two comparisons.
- Examples in the list: "A synapse that learns", "The STDP window", "A layer that learns", "A neuron that keeps
  its rate", "Competition: a fixed total", "Reward decides", "Conditioning: learning to answer a cue".
- **Sweeps** can plot a weight after the run, or its change: the STDP window is one sweep.

## How the weights are kept

A projection's weights are on the node of its target, source by source. For plain STDP (no
reward, no fixed total) a target's spike is only noted, in a history of which targets fired on
each of the last steps; a source's row replays what it missed when the row is needed: when that
source's spike is due, when a weight is read, and once every so many steps (as many as there are
sources) in any case. What anyone can see is exactly what changing every weight at once would
give, and `firmware/tests/test_plast.c` holds the two ways together. It costs a little memory
(4 bytes a source, and the history: one bit a target for each of the last steps), which both
encoders count. A node with PSRAM keeps the weights in SRAM set aside for them, or in the PSRAM where they do not fit.

## In the blob

Three records after the existing seven (`firmware/include/picospinn/experiment.h`): PLAST (8)
directly after the PROJ it makes learn (its last two words hold the normalisation; firmware from
before it refuses them unless both are zero), WEIGHTS (9) for starting weights written out, WPROBE (10).
Firmware without learning refuses them as a bad record, as older firmware does. Blobs without
them are unchanged, and so are their golden files. A projection that rewires has PLAST's flags 8 and three words more (a body of
11: per_target and every, prune_below and start, choose). Firmware before it (experiment level 4)
refuses such a record. A range has PLAST's flags 16 and one word more, the body's last: `w_min`
(experiment level 9).

## Seeds: the same draws wherever a network is placed

A network's random draws (fixed-probability wiring and its delays, random initial weights, rewiring's start, a
Poisson stimulus) come from a seed. Without one, as ever, the seed is a hash of the experiment's `id` and where the
projection or stimulus is placed, so the same network under another id or at other nodes draws otherwise.
The large host composes many networks into one experiment per torus, under an id of its own, so a network placed on
another such system, at another place, or after it has emptied drew otherwise there.

A projection or a stimulus may say `"seed": N` (0 to 2^32 - 1): its own seed, written as a 5th word of its record.
Its draws are then the same wherever it is placed and under any experiment id. An experiment may say `"seed": S`:
every projection and stimulus without its own that draws something (fixed-probability wiring, `"init":
{"uniform": ...}`, rewiring, a Poisson stimulus; the rest need no seed and keep 4-word records) gets one from S
and its names, the k-th projection from `a` to `b`
`hash3(S, 0x5EED0001, fnv1a("a\0b\0k"))` and the k-th stimulus of a kind on a population `hash3(S, 0x5EED0002,
fnv1a("pop\0kind\0k"))` (`psload.seeded`), so adding a projection leaves the others' draws as they were (but for
those of its own pair of populations after it: k counts within the pair).

- A Poisson stimulus's draws also take in the step (`stim_row`: its seed and the network's own step), so they are
  the same counted from the same step of its own: from its start, or on the large host from its arrival.
- Without a seed nothing changes: 4-word records, the same blob, the same draws (every golden digest as it was).
- A seeded record needs firmware at experiment level 5 (seeds): older firmware (a tile, the large host, PicoSpinn Studio
  before them) refuses the experiment with a record error rather than drawing otherwise. psload and Studio warn of it for
  a tile target (Studio's tile session shows each node's level).
- Without a seed, two records that draw can share one: the default takes in the record's place (a projection's two
  populations and its conn, a stimulus's population and kind) but not `p`, the weight or the rate. A
  fixed-probability synapse is there where `hash3(seed, pre, post)` is under `p`, so of two such projections between
  one pair of populations the lower `p`'s synapses are all among the higher's (an excitatory projection at p 0.1 and
  an inhibitory one at p 0.2 cancel where they meet); two projections with random starting weights or rewiring start
  alike; and of two Poisson stimuli on one population the lower rate's spikes are all among the higher's. psload and
  Studio warn of each within an experiment; an experiment's `"seed"` keys them apart. The default is left as it is,
  so every unseeded experiment draws as before. (A projection or stimulus added to a running network, unseeded, can
  share a draw with one already there too: not warned, as the encoder sees one blob at a time.)
- Two records given the same explicit seed draw alike (two fixed-probability projections onto populations of
  one size get one mask): give each its own, or let the experiment's seed key them by name.
- A world or an environment (its encoder's spikes, the trials) draws from its own `"seed"` mixed with the
  experiment's id. With an experiment's `"seed"` S, psload gives it a `"salt"` of `hash3(S, 0x5EED0003, 0)`,
  written as a SALT record (type 16, one word), which the firmware mixes in place of the id: a world network then
  draws alike under any id, as the large host composes it. A world may say `"salt": N` (0 to 2^32 - 1) itself. Without
  either, no record and the id, as before. A SALT record needs firmware at experiment level 6; psload and Studio
  warn of it for a tile target. (The episodes' own draws, from the world's `"seed"` alone, never took in the id.)

## Book 2's experiments

One experiment for each of the notebook's thirteen topics is in `notebook/book2/`, with the numbers
each shows in `facts.json` (`notebook/README.md` lists them; `notebook/tools/nbfacts2.py` checks
them in psim, and ctest runs it). All thirteen are identical on the tile. Topic 13,
`13-learned-inhibition/inhibition.json`, is the one that uses `w_min`: a cue that comes to hold an answer back.

## What is left

- **Limits.** The limits above are bound by the step time, not by memory. Projections without a
  fixed total bring a row of weights up to date when its source next fires (lazy rows), and on
  the bench 16,384 plain synapses fit the step, in internal RAM or in PSRAM
  (`docs/06-test-log.md`, 2026-11-20). The limits have not been raised yet. A synapse that waits
  for a reward costs about three times a plain one. A projection that keeps a fixed total still
  changes a whole column at once, and should stay small.
- **On the tile, by hand:** `psload.py run X.json --wcsv probes.csv --weights final.csv`, then
  `psload.py compare` with the simulator's files. Nodes print `@w` lines for the probes while
  recording, and every weight on `!weights` once stopped.
- **Learning to balance the cart-pole** needed episodes (start again after a fall) and a reward for each motor: both are in `docs/15-worlds.md`, where it learns.
