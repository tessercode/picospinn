<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# 23. A projection that resets: emptying neurons without a spike

2026-12-22. Built. Asked for by the TEMPO decoder, whose registers and timers
are membranes that have to be emptied between uses.

## 1. Why

The only way to clear a membrane was to make its neuron fire: a strong weight, a spike, and the
neuron goes to `v_reset`. The spike then goes everywhere the population projects, and every
synapse it reaches is delivered, although it says nothing. In the decoder those spikes were most
of its longest steps on the tile: 64 forced spikes through a 64 x 64 learned projection, twice over
for each move of the register, and 64 timers restarted the same way.

## 2. What it is

A projection may say `"reset": true` in place of a weight:

```json
{"from": "CLEAR", "to": "COUNT", "conn": "all_to_all", "reset": true, "delay": 1}
```

When a spike arrives through it, every neuron it reaches takes `v_reset` on that step and does not
fire.

- It works wherever the neuron's voltage was: just under the threshold, or far below rest.
- The step's other input to that neuron is discarded with it. (A forced spike did the same.)
- The neuron is not refractory afterwards: it counts again from the next step.
- A neuron that is refractory on that step stays as it was (it is at `v_reset` already), and its
  refractory time runs on.
- An adaptive threshold ("alif", "homeostatic") goes on as on a step that brought nothing.
- Any `conn` but `ramp`, any delay, a `seed`; no `"plasticity"`. It counts as one of the node's
  incoming projections, and is not one that learns.
- Not for an Izhikevich population (it has no refractory count to do it with).

`tools/loader/examples/reset.json` shows it: a population that counts spikes and is emptied every
40 ms, so that it fires only when five come within one window.

## 3. How

Nothing new travels, and nothing new is stored. The neuron's input for a step is already one sum a
neuron (Q16.16), and sums saturate. So:

- A population that is the target of a projection that resets **takes resets**
  (`PS_POP_RESETS`, bit 16 of its POP record's last word; `pop->resets`).
- In such a population, a neuron whose summed input for a step is -8192.0 or below
  (`PS_RESET_AT`) is emptied on that step.
- A projection that resets is an ordinary fixed projection of weight -16384.0
  (`PS_RESET_WEIGHT`). Every delivery path is as it was.

In `ps_pop_step` a population that takes resets has one pass more over its input row before the
step: a neuron with such a sum, and not refractory, is marked refractory for that one step. The
step itself then does what it does for any refractory neuron: `v = v_reset`, the count down to 0,
the input dropped, no spike. No neuron loop is changed, so a population that takes no resets costs
one test a step and the four-at-a-time step of the large profile serves both.

Two consequences to know:

- **Other input on the step of a reset.** What is promised: with the step's other input to that
  neuron within -8192 and +8192, a reset resets, however many resets arrive on the step. Beyond
  that it is a matter of sums. One reset is undone by more than +8192 of other input; two sum to
  -32768 and take more than +24576. From three on the sum saturates at -32768, and then what a
  large positive input does depends on whether it was added before or after the saturation, that
  is on the order of arrival (the same on the tile and in the simulator, but nothing a file should
  lean on).
- **Any input of -8192.0 or below** resets a neuron of a population that takes resets, whatever
  projection it came through. A strong hold-down (several inhibitory inputs that together pass
  -8192) into such a population empties it. psload and Studio warn of a single projection whose
  weight (or `w_min`) is that low into such a population; they cannot see sums. Populations that
  are no target of a resetting projection are as before: the same sum is a large negative input.
- **A running network** (`psim_extend`, `psim_shrink`, the large host's live edits) cannot gain its
  first resetting projection into a population it already has, or lose its last: that changes the
  population's POP record, and a node's populations must stay as they were. A network that comes
  with its resetting projections is added and taken out as any other.

## 4. In the blob: experiment level 10

- POP record, last word: bit 16 (`PS_POP_RESETS`). The bits above stay 0.
- `PS_EXP_LEVEL` 10. Level-9 firmware refuses a blob with the bit ("bad record"); the tools warn
  before sending, as for levels 8 and 9. A file with no resetting projection gives the same blob as
  before, byte for byte.
- A MODEL record of Izhikevich's for such a population is refused when the node builds it.

## 5. Cost

- A population that takes no resets: one test a step.
- One that does: one pass over its input row a step (a compare a neuron).
- A reset delivered: what a fixed synapse costs on the tile. Not measured on the large profile:
  there `take_in_batch` (net.c) bounds a row by the sum of the weights that may land in it, and two
  resets for one step reach that bound, so such a step's deliveries may leave the fast path (the
  result is the same). To be looked at with the large host's bench when it takes this version.
- Tile node firmware: 136 bytes of RAM (412 left). The pass is a function of its own: written inside
  `ps_pop_step` it cost every neuron of every population about a cycle on the tile (2 to 3 us a step
  on a node of the Tempo decoder), and apart from it nothing.

## 6. What it touches

| Where | What |
|---|---|
| `lif.h`, `lif.c` | `resets`, the bound and the weight, the pass before the step |
| `experiment.h`, `experiment.c` | the POP bit, level 10, the writer (`ps_exp_pop_resets`) |
| `tools/loader/psload.py` | `"reset"`, its checks, the level warning |
| `studio/crates/ps-core` | the same in the Rust encoder (the golden cases match psload) |
| Studio app | the diagram: a resetting projection is labelled "reset" |
| Tests | `test_lif.c` (the rule, three models), `test_lif_simd.c`, `test_psim_lib.c` (a network; what a blob may not say), the golden encode cases, the example against its golden output |

## 7. Not built

- "Set v to a value" other than `v_reset`.
- Resets for an Izhikevich population.
- A resetting projection added to, or taken from, a population of a running network (section 3).
- The large host: taking this version, and `"reset"` on a link between networks (its composer), follow as
  their own step.
  A link is added to populations that are running, so it meets the limit above.
