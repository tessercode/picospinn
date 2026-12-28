#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""The light-seeking bug (an arena world), hand-wired and learning: build the experiment, run it in
psim, and say how it did. Feasibility for Book 3; see firmware/src/core/worlds.c for the world.

    python3 tools/worlds/bug.py wired [--steps N] [--seed S] [-o FILE.json]
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "loader"))
import nbsim  # noqa: E402

LIF = {"v_rest": 0.0, "v_reset": 0.0, "v_th": 1.0, "tau": 20, "refrac": 2}


def wired(seed=1, crossed=True, weight=0.25, wander=4.0, max_steps=8000):
    """Two eyes, two motors. Crossed (left eye drives the right motor) it turns to the light and runs at it."""
    l, r = ("RIGHT", "LEFT") if crossed else ("LEFT", "RIGHT")
    return {
        "id": 501, "dims": [2, 2], "lif": LIF,
        "_about": "A bug with two eyes and two motors in a square arena. Each eye drives the motor on the other side, "
                  "so the side that sees more light is pushed harder from behind: it turns to the light and runs at it.",
        "external_populations": [
            {"name": "EYE_L", "at": [0, 0], "pop": 1, "n": 8, "channel": 0},
            {"name": "EYE_R", "at": [1, 0], "pop": 1, "n": 8, "channel": 1}],
        "populations": [
            {"name": "LEFT", "at": [0, 1], "pop": 1, "n": 8},
            {"name": "RIGHT", "at": [1, 1], "pop": 1, "n": 8}],
        "projections": [
            {"from": "EYE_L", "to": l, "conn": "all_to_all", "weight": weight, "delay": 1},
            {"from": "EYE_R", "to": r, "conn": "all_to_all", "weight": weight, "delay": 1}],
        # with nothing in sight it circles slowly, until something is
        "stimuli": [{"pop": "LEFT", "kind": "poisson", "rate_hz": wander, "weight": 1.2}],
        "world": {"type": "arena", "outputs": ["LEFT", "RIGHT"], "seed": seed, "rate_hz": 100, "speed": 0.004, "turn": 0.004,
                  "reach": 0.12, "falloff": 1.0, "eye_deg": 40, "filter_shift": 4,
                  "episodes": {"pause": 0, "reward": 1.0, "max_steps": max_steps}},
    }


def learner(seed=1, a_plus=0.02, a_minus=0.0, tau_e=100, gain=1.0, every=20, wmax=0.25, max_steps=8000, until=0):
    """The same bug with nothing decided: each eye drives both motors, by synapses that wait for a reward. The
    world tells each motor, every few steps, whether it should be doing more: a reward for the motor on the
    side away from the light, the opposite for the other."""
    learn = {"rule": "stdp", "a_plus": a_plus, "a_minus": a_minus, "tau_plus": 20, "tau_minus": 20, "init": 0.5,
             "bounds": "soft", "reward": {"tau_e": tau_e}}
    e = wired(seed, max_steps=max_steps)
    e["id"] = 502
    e["_about"] = ("The bug before it knows anything: each eye drives both motors equally, through synapses that wait for a "
                   "reward. Every few steps the world rewards the motor that should be doing more to turn it to the light, and "
                   "takes from the other. The crossed synapses grow and the others fade.")
    e["projections"] = [{"from": eye, "to": motor, "conn": "all_to_all", "weight": wmax, "delay": 1, "plasticity": dict(learn)}
                        for eye in ("EYE_L", "EYE_R") for motor in ("LEFT", "RIGHT")]
    # (It keeps the hand-wired bug's slow circling when nothing is in sight, and needs nothing more to learn from:
    # each motor has its own reward, so the eyes' own spikes are enough. Kicks on both motors, which a single
    # shared reward would need for trying things out, only make it harder to stop near a poison.)
    e["world"]["sides"] = {"every": every, "gain": gain}
    if until:
        e["learning"] = {"until": until}
    return e


def shy(seed=1, noses=True, shun=4.0, shun_range=1.0, nose_w=0.3, brake=0.15, **kw):
    """The learner in an arena with a poison as well. It has two noses that smell the poison as its eyes see the
    light, wired like the eyes to both motors through synapses that wait for a reward; and the reward for each
    motor now counts turning from the poison when it is near. One thing is built in: a smell slows both motors
    (a flinch that knows nothing of sides). What it learns is which way to swerve."""
    e = learner(seed, **kw)
    e["id"] = 503
    e["_about"] = ("The bug that learns, in an arena with a poison in it. Two noses smell the poison as the eyes see the light, and "
                   "drive both motors through synapses that wait for a reward. A smell also slows both motors, whichever nose it "
                   "comes from: that much is built in. Near the poison, the motor that turns the bug away is the one rewarded: "
                   "each nose's synapses to the motor on its own side grow, and the flinch becomes a swerve.")
    if noses:
        e["external_populations"] += [{"name": "NOSE_L", "at": [0, 0], "pop": 2, "n": 8, "channel": 2},
                                      {"name": "NOSE_R", "at": [1, 0], "pop": 2, "n": 8, "channel": 3}]
        learn = e["projections"][0]["plasticity"]
        e["projections"] += [{"from": nose, "to": motor, "conn": "all_to_all", "weight": nose_w, "delay": 1,
                              "plasticity": dict(learn)} for nose in ("NOSE_L", "NOSE_R") for motor in ("LEFT", "RIGHT")]
        if brake:
            e["projections"] += [{"from": nose, "to": motor, "conn": "all_to_all", "weight": -brake, "delay": 1}
                                 for nose in ("NOSE_L", "NOSE_R") for motor in ("LEFT", "RIGHT")]
    e["world"].update(poison=True, shun=shun, shun_range=shun_range)
    return e


def crossing(run):
    """The mean weight of the crossed synapses and of the others (projections in the learner's order)."""
    mean = lambda k: sum(run.weights[k].values()) / max(1, len(run.weights[k]))
    return (mean(1) + mean(2)) / 2, (mean(0) + mean(3)) / 2


def report(run, steps):
    good = [e for e in run.episodes if e[2] == "good"]
    lengths = [e[1] for e in good]
    print(f"{steps} steps: {len(good)} lights reached, {sum(1 for e in run.episodes if e[2] == 'time')} given up, "
          f"{sum(1 for e in run.episodes if e[2] == 'bad')} poisoned; "
          f"median {sorted(lengths)[len(lengths) // 2] if lengths else '-'} steps to a light")
    return len(good)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["wired", "uncrossed", "learn", "shy", "blind"])
    ap.add_argument("--steps", type=int, default=60000)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("-o")
    a = ap.parse_args()
    e = (learner(a.seed, a_plus=0.005) if a.what == "learn" else shy(a.seed, a_plus=0.005) if a.what == "shy"
         else shy(a.seed, noses=False, a_plus=0.005) if a.what == "blind" else wired(a.seed, crossed=a.what == "wired"))
    if a.o:
        json.dump(e, open(a.o, "w"), indent=1)
    run = nbsim.sim(e, a.steps)
    report(run, a.steps)
    print("spikes:", {k: len(v) for k, v in run.spikes.items()})
    if a.what in ("shy", "blind"):
        mean = lambda k: sum(run.weights[k].values()) / max(1, len(run.weights[k]))
        print("weights:", {f"{p['from']}->{p['to']}": round(mean(k), 2) for k, p in enumerate(e["projections"])})
    if a.what == "learn":
        third = a.steps // 3
        print("lights in each third:", [sum(1 for ep in run.episodes if ep[2] == "good" and k * third <= ep[3] < (k + 1) * third) for k in range(3)])
        print("weights: crossed %.2f, uncrossed %.2f" % crossing(run))
