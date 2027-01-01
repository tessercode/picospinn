# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""The tile controller's log of a live world (docs/24 §7, docs/25), and what can be made from it.

A live run prints three kinds of line:

    @ev T node pop neuron [node pop neuron ...]   spikes put in at step T (the NIB's
                                                  events, stamped two steps after they arrived)
    @out T channel neuron [channel neuron ...]    the outputs' spikes at step T, as sent to the NIB (an output's
                                                  channel is its place in the world's list); as many lines as
                                                  they take, and none for a step with no spikes
    @outn T dropped channel count [...]           a step whose spikes did not all go: how many did not, and each
                                                  firing output's true count (what the NIB's COUNTS message says)

T counts from the run's start, as recordings do. `write_inject` turns the @ev lines into a
psim --inject file (rows step,x,y,pop|128,neuron), which replays the run without the
NIB: the same inputs at the same steps give the same spikes.
"""


class LiveLog:
    def __init__(self):
        self.events = []        # (step, node, pop, neuron), in the order they went in
        self.outs = []          # (step, channel, neuron), in the order they were sent
        self.outn = []          # (step, dropped, {channel: count})
        self.other = []         # every other line


def parse(lines):
    L = LiveLog()
    for line in lines:
        line = line.strip()
        f = line.split()
        if f[:1] == ["@ev"] and len(f) >= 5 and (len(f) - 2) % 3 == 0:
            T = int(f[1])
            v = list(map(int, f[2:]))
            L.events.extend((T, v[i], v[i + 1], v[i + 2]) for i in range(0, len(v), 3))
        elif f[:1] == ["@out"] and len(f) >= 4 and len(f) % 2 == 0:
            T = int(f[1])
            v = list(map(int, f[2:]))
            L.outs.extend((T, v[i], v[i + 1]) for i in range(0, len(v), 2))
        elif f[:1] == ["@outn"] and len(f) >= 3 and len(f) % 2 == 1:
            v = list(map(int, f[3:]))
            L.outn.append((int(f[1]), int(f[2]), {v[i]: v[i + 1] for i in range(0, len(v), 2)}))
        elif line:
            L.other.append(line)
    return L


def inject_rows(L, w=2):
    """The @ev spikes as psim --inject rows (step, x, y, pop | 128, neuron)."""
    return [(T, node % w, node // w, pop | 128, n) for T, node, pop, n in L.events]


def write_inject(L, path, w=2):
    with open(path, "w") as f:
        f.write("step,x,y,pop,neuron\n")
        f.writelines(f"{T},{x},{y},{p},{n}\n" for T, x, y, p, n in inject_rows(L, w))


# What the tile controller sends a NIB of a step's output spikes (env.c's nib_out, env.h's limits): the link carries
# 100 bytes in a step, and a step's OUT with its COUNTS is 96 at most.
NODE_OUT = 32           # frame.h's PS_OUT_SPIKES_NODE: the output spikes a node reports for a step
OUT_MAX = 28            # env.h's ENV_NIB_OUT_MAX: a step's spikes in an OUT by itself


def sent_of_step(full):
    """Of a step's output spikes, sorted (node, channel, neuron): the ones the controller's OUT holds. All, if no node
    had more than NODE_OUT and they are OUT_MAX at most; else what fits beside the step's COUNTS."""
    reported = [e for node in range(4) for e in [f for f in full if f[0] == node][:NODE_OUT]]
    if len(reported) == len(full) and len(full) <= OUT_MAX:
        return reported
    fired = len({ch for _, ch, _ in full})
    return reported[:(96 - 11 - (10 + 3 * fired)) // 3]
