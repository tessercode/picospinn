#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""The paddle game (a paddle world), learning: build the experiment, run it in psim, say how it did.
Feasibility for Book 3; see firmware/src/core/worlds.c for the world.

    python3 tools/worlds/paddle.py [--steps N] [--seed S] [--places] [-o FILE.json]
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "loader"))
import nbsim  # noqa: E402

LIF = {"v_rest": 0.0, "v_reset": 0.0, "v_th": 1.0, "tau": 20, "refrac": 2}


def game(seed=1, places=False, a_plus=0.005, tau_e=100, gain=1.0, every=20, wmax=0.3, noise=8.0, fall=1500, drift=0.0, n=8, eye=0):
    """A ball falls; the paddle must be under it when it lands. Inputs either say which side of the paddle the
    ball is on (two populations), or where each is across the strip (two populations of tuned neurons)."""
    learn = {"rule": "stdp", "a_plus": a_plus, "a_minus": 0.0, "tau_plus": 20, "tau_minus": 20, "init": 0.5,
             "bounds": "soft", "reward": {"tau_e": tau_e}}
    names = ("BALL", "PADDLE") if places else ("BALL_RIGHT", "BALL_LEFT")
    chans = (0, 1) if places else (2, 3)
    if eye:                                             # one population: where the ball is as the paddle sees it
        names, chans, n = ("EYE",), (4,), eye
    return {
        "id": 503, "dims": [2, 2], "lif": LIF,
        "_about": "A ball falls down a strip and a paddle on the floor has to be under it when it lands. The inputs are "
                  + ("where the ball is as the paddle sees it: an eye of sixteen cells that moves with the paddle. " if eye else
                     "where the ball is and where the paddle is. " if places else "which side of the paddle the ball is on. ")
                  + "Every synapse from them to the two motors starts the same and waits for a reward.",
        "external_populations": [{"name": name, "at": [k, 0], "pop": 1, "n": n, "channel": chans[k]} for k, name in enumerate(names)],
        "populations": [
            {"name": "LEFT", "at": [0, 1], "pop": 1, "n": 8},
            {"name": "RIGHT", "at": [1, 1], "pop": 1, "n": 8}],
        "projections": [{"from": src, "to": motor, "conn": "all_to_all", "weight": wmax, "delay": 1, "plasticity": dict(learn)}
                        for src in names for motor in ("LEFT", "RIGHT")],
        "stimuli": [{"pop": m, "kind": "poisson", "rate_hz": noise, "weight": 1.2} for m in ("LEFT", "RIGHT")] if noise else [],
        "world": {"type": "paddle", "outputs": ["LEFT", "RIGHT"], "seed": seed, "rate_hz": 100, "fall_steps": fall, "speed": 0.003,
                  "half_width": 0.1, "drift": drift, "filter_shift": 4,
                  "episodes": {"pause": 100}, "sides": {"every": every, "gain": gain}},
    }


def caught(run, parts=4):
    """The share of balls caught in each part of the run."""
    n = len(run.episodes)
    out = []
    for k in range(parts):
        part = run.episodes[k * n // parts:(k + 1) * n // parts]
        out.append(round(sum(1 for e in part if e[2] == "good") / max(1, len(part)), 2))
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=240000)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--places", action="store_true")
    ap.add_argument("-o")
    a = ap.parse_args()
    e = game(a.seed, a.places)
    if a.o:
        json.dump(e, open(a.o, "w"), indent=1)
    run = nbsim.sim(e, a.steps)
    print(f"{len(run.episodes)} balls; caught in each quarter: {caught(run)}")
    mean = lambda k: sum(run.weights[k].values()) / max(1, len(run.weights[k]))
    print("weights:", {f"{p['from']}->{p['to']}": round(mean(k), 2) for k, p in enumerate(e["projections"])})
