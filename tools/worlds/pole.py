#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""The cart-pole, learned: build the experiment, run it in psim, say how the episodes went.
Feasibility for Book 3. The world is the cart-pole of firmware/src/core/cartpole.c, with episodes.

    python3 tools/worlds/pole.py [--steps N] [--seed S] [-o FILE.json]
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "loader"))
import nbsim  # noqa: E402

LIF = {"v_rest": 0.0, "v_reset": 0.0, "v_th": 1.0, "tau": 20, "refrac": 2}
VARS = ["THETA", "THETA_DOT", "X", "X_DOT"]


def pole(seed=1, follow=(0, 0, 0), wmax=(0.25, 0.25, 0.25, 0.25), a_plus=0.005, tau_e=100, gain=1.0, every=20, noise=300.0,
         noise_w=0.064, cap=20000, pause=200, n=16, motor=32, init=0.5, punish=0.0):
    """Four populations say where the pole and the cart are (half of each fires for one sign, half for the
    other); each drives both motors through synapses that wait for a reward."""
    learn = {"rule": "stdp", "a_plus": a_plus, "a_minus": 0.0, "tau_plus": 20, "tau_minus": 20, "init": init,
             "bounds": "soft", "reward": {"tau_e": tau_e}}
    at = [[0, 0], [1, 0], [0, 1], [1, 1]]
    return {
        "id": 504, "dims": [2, 2], "lif": LIF,
        "_about": "The cart and pole of Book 3's topic 3, with nothing decided: every synapse from the four senses to the two "
                  "motors starts the same and waits for a reward. When the pole falls, the world sets it up again.",
        "external_populations": [{"name": v, "at": at[k], "pop": 2, "n": n, "channel": 8 + k} for k, v in enumerate(VARS)],
        "populations": [{"name": "L", "at": [0, 0], "pop": 1, "n": motor}, {"name": "R", "at": [1, 0], "pop": 1, "n": motor}],
        "projections": [{"from": v, "to": m, "conn": "all_to_all", "weight": wmax[k], "delay": 1, "plasticity": dict(learn)}
                        for k, v in enumerate(VARS) for m in ("L", "R")],
        "stimuli": [{"pop": m, "kind": "poisson", "rate_hz": noise, "weight": noise_w} for m in ("L", "R")],
        "world": {"type": "cartpole", "scheme": "signed", "outputs": ["L", "R"], "seed": seed, "rate_hz": 200, "force_max": 10.0,
                  "filter_shift": 3, "follow": list(follow),
                  "episodes": {"pause": pause, "max_steps": cap, "punish": punish}, "sides": {"every": every, "gain": gain}},
    }


def halves(run, e):
    """For each projection: the mean weight from the half that fires for + and from the half that fires for -."""
    out = {}
    for k, p in enumerate(e["projections"]):
        n = next(x["n"] for x in e["external_populations"] if x["name"] == p["from"])
        w = run.weights[k]
        pos = [g for (pre, post), g in w.items() if pre < n // 2]
        neg = [g for (pre, post), g in w.items() if pre >= n // 2]
        out[f"{p['from']}->{p['to']}"] = (round(sum(pos) / len(pos), 2), round(sum(neg) / len(neg), 2))
    return out


def lengths(run, parts=5):
    """The median episode length in each part of the run, and the longest."""
    n = len(run.episodes)
    med = []
    for k in range(parts):
        part = sorted(e[1] for e in run.episodes[k * n // parts:(k + 1) * n // parts])
        med.append(part[len(part) // 2] if part else 0)
    return med, max((e[1] for e in run.episodes), default=0)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=300000)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--follow", type=float, nargs=3, default=[0, 0, 0])
    ap.add_argument("-o")
    a = ap.parse_args()
    e = pole(a.seed, follow=a.follow)
    if a.o:
        json.dump(e, open(a.o, "w"), indent=1)
    run = nbsim.sim(e, a.steps)
    med, longest = lengths(run)
    print(f"{len(run.episodes)} episodes; median length in each fifth {med}; longest {longest}; balanced to the limit {sum(1 for x in run.episodes if x[2] == 'good')}")
    print(halves(run, e))
