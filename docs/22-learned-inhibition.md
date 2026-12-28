<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# 22. Learned inhibition: a weight range for synapses that learn

2026-12-21. Built as designed: the decisions in section 7 were taken as recommended. How to use it is in
`docs/13-learning.md` (Learned inhibition). Section 8 is not built.

## 1. Why

A synapse that learns keeps g, from 0 to 1, and delivers `weight * g`. Every synapse of a
projection therefore has the sign of the projection's one weight: a projection learns to excite
more or less, or to inhibit more or less, and never crosses zero.

A network that needs a signed weight per synapse writes it today as two projections from the same
source to the same target: the one that learns (`wmax * g`) and a fixed all-to-all twin of weight
`-c`. That works, and costs:

- a second pass over the target's neurons for every source spike (the Tempo reader's reading
  steps on the tile: about 3,000 learned and 3,000 fixed deliveries a step, and steps of 1.4 ms);
- one of the node's 32 incoming projections for every twin;
- a network whose file does not say what it means.

## 2. What changes

A projection that learns may give the weight at both ends of g:

| | today | with a range |
|---|---|---|
| weight at g = 1 | `weight` | `weight` |
| weight at g = 0 | 0 | `w_min` |
| a synapse delivers | `weight * g` | `w_min + (weight - w_min) * g` |

In an experiment file:

```json
{"from": "RE", "to": "H1", "conn": "all_to_all", "weight": 0.5, "delay": 1,
 "plasticity": {"a_plus": 0.02, "a_minus": 0.021, "tau_plus": 20, "tau_minus": 20, "w_min": -0.5}}
```

Each synapse of this projection lies between -0.5 and +0.5, and learning moves it across zero.

Without `w_min` nothing changes: every existing file gives the same spikes and weights, to the
last bit. With it, `w_min` must be below `weight`.

## 3. What does not change

Learning works on g, as now. So these stay exactly as they are:

- STDP, hard and soft bounds (soft bounds slow a synapse near g = 0 and g = 1: near `w_min` and
  near `weight`);
- reward and eligibility;
- normalisation: a target neuron's g still add up to the total (see decision 2);
- rewiring: it prunes by g and makes synapses at a starting g (see decision 1);
- everything that stores or reports g: WEIGHTS records, weight probes, whole-projection
  snapshots, the `@W` lines, saved state, `"init"`.

Memory: none per synapse. One word per projection that uses it. The limits of a node (9 / 32 / 8)
do not move.

## 4. In the core

`firmware/src/core/plast.c` delivers in two places (`arrive`, and `row_arrive` for the lazy rows).
Both become:

```c
w = w_min + (ps_q16_t)(((int64_t)g * (weight - w_min)) >> 15)     /* (the difference in 64 bits) */
```

With `w_min` 0 that is today's expression. The cost is one addition a synapse. The tile, psim,
Studio's simulator and the large host's processors build the same file, so they agree as before.

`ps_plast_t` gains `w_min` (Q16.16). `ps_plast_step` already takes the projection's weight.

## 5. In the blob: experiment level 9

A PLAST record has no spare word. As rewiring did (flags 8, three words more), a range adds a flag
and a word:

- flags 16 (`PS_PLAST_RANGE`): one word more, last in the body: `w_min`, Q16.16.
- A PLAST body is then 8, 9, 11 or 12 words.
- `PS_EXP_LEVEL` 9. Level-8 firmware refuses a blob with the flag (a body length it does not
  know); the tools say so before sending, as they do for level 8's limits. A blob without the flag
  is the same blob as before, byte for byte.

## 6. What it touches

| Where | What |
|---|---|
| `plast.h`, `plast.c` | `w_min`, the two deliveries |
| `experiment.h`, `experiment.c` | flag 16, the body lengths, level 9, the writer |
| `tools/loader/psload.py` | `"w_min"`, its checks, the level warning |
| `studio/crates/ps-core` | the encoder and checks (the golden cases must match psload) |
| Studio app | the projection's editor, and every figure that turns g into a weight |
| `pspinn` | weight outputs that turn g into a weight |
| Tests | C tests of both deliveries and the record; psim against psload goldens; Studio unit and browser tests; the tile against the simulator |
| Docs and books | `docs/13-learning.md`; Book 2 (a page or an exercise on learned inhibition) |
| The large host | its daemon and its composer of networks accept `"w_min"`; golden and bench; it takes this version as its own step |

Order of work: core and psload, then Studio, then the tile (flash, every workbook and the page
books), then the pull request; the large host takes this version after it, as its own step.

## 7. Decisions

1. **A synapse that rewiring took away delivers nothing**, not `w_min`. It is not there.
2. **Normalisation keeps adding up g**, not the weights delivered. (With a range that crosses
   zero, the delivered weights of a neuron may add up to anything.)
3. **Tools show the delivered weight** (`w_min + (weight - w_min) * g`) where they show a weight
   today, and g where they show g today.
4. **The name**: `"w_min"`, beside the projection's `"weight"` (which stays the weight at g = 1).

## 8. With it, not part of the format: fixed all-to-all in one addition

A fixed all-to-all projection adds one weight to every neuron of its target for every source
spike. A total per target population and step, added to every neuron once when the population
steps, makes that one addition a spike. It speeds up every network with all-to-all inhibition,
and needs no change to any file.

The one difference: each addition stops at the 32-bit limit today, in arrival order; a total
stops once. Results differ only for an input that reaches about 32,768 in a neuron's units. The
simulators and the tile run the same code, so they would still agree with each other; an old
recording of such a network would not. It is a separate pull request, after this one, and only if
wanted.

## 9. Looked at, and left alone

Level 9 is a chance to change more. I looked for fields that are close to their limits:

- PLAST flags: 4 of 8 bits used before this, 5 after.
- PROJ: delay in 8 bits (255 steps), probability in 8 bits (steps of 1/256).

Neither is in anyone's way today, and a wider field can be added later the way a seed word was.
More populations or projections a node (the Tempo reader asked about 12 / 12 / 40) is a question
of neuron memory, not of the format; with a range the reader's twins go away, which halves its
incoming projections.
