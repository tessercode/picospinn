#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""The digit reader (a patterns world): build the experiment, run it in psim, say how many it reads right.
Feasibility for Book 3; see firmware/src/core/worlds.c for the world.

The digits are drawn here: a 5 x 7 figure for each of 0 to 9, put somewhere in an 8 x 8 square
and speckled (each pixel flipped with a small chance), all from a seed. No two are quite alike.

    python3 tools/worlds/digits.py [--seed S] [--train N] [--test N] [-o FILE.json]
"""
import argparse
import json
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "loader"))
import nbsim  # noqa: E402

LIF = {"v_rest": 0.0, "v_reset": 0.0, "v_th": 1.0, "tau": 20, "refrac": 2}
FIGURES = [
    ".###.#...##..###.#.###..##...#.###.", "..#...##....#....#....#....#...###.", ".###.#...#....#...#...#...#...#####",
    ".###.#...#....#..##.....##...#.###.", "...#...##..#.#.#..#.#####...#....#.", "######....####.....#....##...#.###.",
    "..##..#...#....####.#...##...#.###.", "#####....#...#...#...#....#....#...", ".###.#...##...#.###.#...##...#.###.",
    ".###.#...##...#.####....#...#..##..",
]


def picture(rng, digit, speckle=0.04, wander=0):
    """wander 0: always in the same place. 1: a column further right as often as not. 2: or a row down as well."""
    dx, dy = 1 + rng.randrange(1 + min(wander, 1)), rng.randrange(2 if wander > 1 else 1)
    lit = [[False] * 8 for _ in range(8)]
    for r in range(7):
        for c in range(5):
            lit[r + dy][c + dx] = FIGURES[digit][r * 5 + c] == "#"
    return {"pixels": "".join("#" if (v != (rng.random() < speckle)) else "." for row in lit for v in row), "label": digit, "where": [dx, dy]}


def reader(seed=1, train=150, test=100, shows=400, show=150, gap=50, wmax=0.1, total=10.0, a_plus=0.02, a_minus=0.0,
           teach_w=None, inhibit=-2.0, tested=150, speckle=0.04, rate_hz=100, teach_hz=None, wander=0, hold=0.09, per=1):
    """per: how many neurons there are for each digit. With one, the teacher makes it fire; with several, the
    teacher only helps all of them along, and the one the picture fits best fires first and holds the others down."""
    rng = random.Random(seed)
    pics = [picture(rng, k % 10, speckle, wander) for k in range(train + test)]
    learn = {"rule": "stdp", "a_plus": a_plus, "a_minus": a_minus, "tau_plus": 20, "tau_minus": 20, "bounds": "soft",
             "init": {"uniform": [0.1, 0.2]}, "normalise": {"total": total, "every": 10}}
    until = shows * (show + gap)
    names = ["NAMES"] if per == 1 else [f"NAMES{k + 1}" for k in range(per)]
    where = [[0, 1], [0, 1], [1, 0], [1, 0], [1, 1], [1, 1]]
    if teach_hz is None:
        teach_hz = 60 if per == 1 else 200
    if teach_w is None:
        teach_w = 2.0 if per == 1 else 0.3
    return {
        "id": 505 if per == 1 else 506, "dims": [2, 2], "lif": LIF,
        "_about": "Ten neurons learn to read the digits 0 to 9 from 8 by 8 pictures. While it is taught, a teacher makes the "
                  "right neuron fire with each picture, and its synapses from that picture's pixels grow: from the lit ones, and "
                  "from the dark ones. Then the teacher stops and pictures it has never seen are shown: the neuron that fires "
                  "most is its answer." if per == 1 else
                  f"The digit reader with {per} neurons for each digit. The teacher only helps a digit's neurons along; the one "
                  "the picture fits best fires first and holds the others down, so each comes to know one way the digit can lie.",
        "external_populations": [
            {"name": "PIXELS", "at": [0, 0], "pop": 1, "n": 64, "channel": 0},
            {"name": "DARK", "at": [1, 1], "pop": 3, "n": 64, "channel": 2},
            # a teacher for each population of names: each gives its own spikes, so that a digit's neurons are
            # not all pushed at the same instant, and the one the picture fits best can get ahead
            *[{"name": "TEACHER" + n[5:], "at": [k % 2, 0], "pop": 4 + k, "n": 10, "channel": 1} for k, n in enumerate(names)]],
        "populations": [{"name": n, "at": where[k], "pop": 1 + k % 2, "n": 10} for k, n in enumerate(names)],
        "projections": [p for n in names for p in (
            {"from": "PIXELS", "to": n, "conn": "all_to_all", "weight": wmax, "delay": 1, "plasticity": dict(learn)},
            {"from": "DARK", "to": n, "conn": "all_to_all", "weight": wmax, "delay": 1, "plasticity": dict(learn)},
            {"from": "TEACHER" + n[5:], "to": n, "conn": "one_to_one", "weight": teach_w, "delay": 1})]
        + [{"from": a, "to": b, "conn": "all_to_all", "weight": inhibit, "delay": 1} for a in names for b in names],
        # a steady pull down on every name: only one whose picture really fits gets over it
        "stimuli": [{"pop": n, "kind": "current", "weight": -hold, "at": 0, "until": 10 ** 9} for n in names],
        "learning": {"until": until},
        "world": {"type": "patterns", "outputs": [], "seed": seed, "pixels": 64, "labels": 10, "pictures": pics, "show": show, "gap": gap,
                  "rate_hz": rate_hz, "teach_hz": teach_hz, "teach_until": until, "train": train},
    }, until + tested * (show + gap)


def read(run, e):
    """For each showing after the teaching: (label, answer or None). The answer is the digit whose neurons fired most."""
    show = e["world"]["show"]
    spikes = sorted(s for p in e["populations"] for s in run.spikes[p["name"]])
    out, at = [], 0
    for kind, step, v in run.world:
        if v[3]:                                    # taught
            continue
        counts = [0] * 10
        while at < len(spikes) and spikes[at][0] < step:
            at += 1
        k = at
        while k < len(spikes) and spikes[k][0] < step + show + 10:
            counts[spikes[k][1]] += 1
            k += 1
        best = max(counts)
        out.append((v[2], counts.index(best) if best and counts.count(best) == 1 else None))
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--train", type=int, default=150)
    ap.add_argument("--test", type=int, default=100)
    ap.add_argument("--wander", type=int, default=0, help="1: the digits lie a column further right as often as not; 2: or a row down as well")
    ap.add_argument("--per", type=int, default=1, help="neurons for each digit")
    ap.add_argument("-o")
    a = ap.parse_args()
    e, steps = reader(a.seed, a.train, a.test, wander=a.wander, per=a.per)
    if a.o:
        json.dump(e, open(a.o, "w"), indent=1)
    run = nbsim.sim(e, steps)
    got = read(run, e)
    right = sum(1 for label, ans in got if ans == label)
    print(f"{steps} steps; {len(got)} pictures it had not seen: {right} read right ({100 * right // max(1, len(got))}%), "
          f"{sum(1 for _, ans in got if ans is None)} with no answer")
