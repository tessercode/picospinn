#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""Book 3's hand-wired experiments: a number as spikes, spikes as action, and four legs in step.
See firmware/src/core/worlds.c for the paddle world the first two use.

    python3 tools/worlds/basics.py encodings | action | walk | trot | bound  [-o FILE.json]
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "loader"))
import nbsim  # noqa: E402

LIF = {"v_rest": 0.0, "v_reset": 0.0, "v_th": 1.0, "tau": 20, "refrac": 2}
MOTORS = [{"name": "LEFT", "at": [0, 1], "pop": 1, "n": 8}, {"name": "RIGHT", "at": [1, 1], "pop": 1, "n": 8}]


def strip(seed, fall, drift, **more):
    return {"type": "paddle", "outputs": ["LEFT", "RIGHT"], "seed": seed, "rate_hz": 100, "fall_steps": fall, "speed": 0.003,
            "half_width": 0.1, "drift": drift, "filter_shift": 4, "episodes": {"pause": 100}, **more}


def encodings(seed=1):
    """One number, the ball's place across the strip, written two ways: by which neuron fires, and by how fast."""
    return {
        "id": 601, "dims": [2, 2], "lif": LIF,
        "_about": "A ball drifts across a strip as it falls, and its place is turned into spikes in two ways. WHERE has sixteen "
                  "neurons, each tuned to one place: the ones that fire say where the ball is. RIGHT_OF and LEFT_OF say which side "
                  "of the middle it is on, and fire faster the further it is. Nothing is connected: the paddle stays in the middle.",
        "external_populations": [
            {"name": "WHERE", "at": [0, 0], "pop": 1, "n": 16, "channel": 0},
            {"name": "RIGHT_OF", "at": [1, 0], "pop": 1, "n": 8, "channel": 2},
            {"name": "LEFT_OF", "at": [1, 0], "pop": 2, "n": 8, "channel": 3}],
        "populations": MOTORS,
        "world": strip(seed, 3000, 0.0004),
    }


def action():
    """The other way round: two populations' spikes move the paddle. First RIGHT is driven, then LEFT, then both."""
    drive = lambda pop, at, until: {"pop": pop, "kind": "current", "at": at, "until": until, "weight": 0.08}
    return {
        "id": 602, "dims": [2, 2], "lif": LIF,
        "_about": "Spikes become movement. RIGHT is driven from step 500 to 1500, LEFT from 2500 to 4500, and both from 5500 to 6500. "
                  "The paddle goes right while RIGHT fires, twice as far left while LEFT does, and stays still when both do: what "
                  "moves it is the difference between the two, smoothed over a few steps.",
        "populations": MOTORS,
        "probes": [{"pop": "RIGHT", "neuron": 0}],
        "stimuli": [drive("RIGHT", 500, 1500), drive("LEFT", 2500, 4500), drive("LEFT", 5500, 6500), drive("RIGHT", 5500, 6500)],
        "world": strip(1, 100000, 0.0, speed=0.0005),
    }


LEGS = {"LF": [0, 0], "RF": [1, 0], "LH": [0, 1], "RH": [1, 1]}       # left and right, fore and hind: one a node
GAITS = {
    "walk": [["LH"], ["LF"], ["RH"], ["RF"]],        # one foot at a time
    "trot": [["LF", "RH"], ["RF", "LH"]],            # the diagonal pairs
    "bound": [["LF", "RF"], ["LH", "RH"]],           # the fore pair, then the hind pair
}


def gait(kind="walk", stride=400):
    """Four populations, one for each leg and one on each node. Each fires as its foot comes down and, a while later,
    sets off the legs that come next. Which legs those are is the whole of the gait."""
    order = GAITS[kind]
    delay = stride // len(order)
    assert 1 <= delay <= 255
    projections = []
    for k, phase in enumerate(order):
        after = order[(k + 1) % len(order)]
        for a in phase:
            for b in after:
                projections.append({"from": a, "to": b, "conn": "all_to_all", "weight": round(0.3 / len(phase), 3), "delay": delay})
    said = {"walk": "one foot at a time: left hind, left fore, right hind, right fore",
            "trot": "the diagonal pairs together: left fore with right hind, then right fore with left hind",
            "bound": "the fore pair together, then the hind pair"}[kind]
    return {
        "id": 603 + list(GAITS).index(kind), "dims": [2, 2], "lif": LIF,
        "_about": f"Four legs, one population on each node. Each fires as its foot comes down and, {delay} steps later, sets off the "
                  f"legs that come next. Here that is a {kind}, {said}; a stride takes {stride} steps. Only the list of which leg "
                  "sets off which is different from the other gaits.",
        "populations": [{"name": name, "at": at, "pop": 1, "n": 8} for name, at in LEGS.items()],
        "projections": projections,
        "stimuli": [{"pop": leg, "at": 10, "period": 0, "weight": 2.0} for leg in order[0]],
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["encodings", "action", *GAITS])
    ap.add_argument("-o")
    a = ap.parse_args()
    e = encodings() if a.what == "encodings" else action() if a.what == "action" else gait(a.what)
    if a.o:
        json.dump(e, open(a.o, "w"), indent=1)
    run = nbsim.sim(e, 8000)
    print({k: len(v) for k, v in run.spikes.items()})
    if a.what in GAITS:
        for leg in LEGS:
            print(leg, sorted(set(run.steps(leg)))[:8])
    if a.what == "action":
        x = {step: v[2] / 65536 for kind, step, v in run.world}
        print("paddle at steps 400, 1600, 2400, 4600, 5400, 6600:", [round(x[s], 3) for s in (400, 1600, 2400, 4600, 5400, 6600)])
    if a.what == "encodings":
        ball = {step: v[0] / 65536 for kind, step, v in run.world}
        for t in (500, 1500, 2500):
            near = [n for s, n in run.spikes["WHERE"] if t <= s < t + 200]
            print(f"steps {t}..{t + 200}: ball at {ball[t]:.2f}..{ball[t + 199]:.2f}; WHERE fires around neuron {sum(near) / max(1, len(near)):.1f} of 0..15;"
                  f" RIGHT_OF {sum(1 for s, n in run.spikes['RIGHT_OF'] if t <= s < t + 200)}, LEFT_OF {sum(1 for s, n in run.spikes['LEFT_OF'] if t <= s < t + 200)} spikes")
