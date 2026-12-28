# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""Run an experiment in psim and read back everything a learning experiment produces.

Used by the scripts that write and check the notebooks' experiments (tools/worlds, and the books' own).
psim is the host build of the nodes' own code.
"""
import contextlib
import csv
import io
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import psload  # noqa: E402


class Run:
    """spikes[name] = [(step, neuron), ...]; volts[name] = {step: v}; probes[k] = [(step, g 0..1), ...] for
    the file's k-th weight probe; weights[projection number] = {(pre, post): g 0..1} after the run;
    trials = [(trial, cue step, 'A' | 'B' | '-', reward, step), ...]."""

    def steps(self, name, neuron=None):
        return [s for s, n in self.spikes[name] if neuron is None or n == neuron]


def sim(e, steps, inject=None, psim=None, ctrl_env=False):
    d = tempfile.mkdtemp()
    extra = ["--vcsv", d + "/v.csv", "--wcsv", d + "/w.csv", "--weights", d + "/f.csv", "--trials", d + "/t.csv", "--world", d + "/o.csv", "--traj-raw", d + "/c.csv"]
    if ctrl_env:
        extra += ["--ctrl-env"]
    if inject:
        extra += ["--inject", inject]
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        psload.run_sim(psload.encode(e), steps, d + "/s.csv", psim, extra)
    pops = e.get("populations", [])
    ext = e.get("external_populations", [])
    name = {(tuple(p["at"]), p.get("pop", 0)): p["name"] for p in pops}
    name.update({(tuple(p["at"]), p.get("pop", 0) | 128): p["name"] for p in ext})
    r = Run()
    r.spikes = {p["name"]: [] for p in pops + ext}
    for row in csv.DictReader(open(d + "/s.csv")):
        r.spikes[name[((int(row["x"]), int(row["y"])), int(row["pop"]))]].append((int(row["step"]), int(row["neuron"])))
    r.volts = {}
    if os.path.exists(d + "/v.csv"):
        for row in csv.DictReader(open(d + "/v.csv")):
            r.volts.setdefault(name[((int(row["x"]), int(row["y"])), int(row["pop"]))], {})[int(row["step"])] = int(row["v_q16"]) / 65536
    learners = [k for k, j in enumerate(e.get("projections", [])) if "plasticity" in j]     # the files count learners only
    r.weights = {k: {} for k in learners}
    if os.path.exists(d + "/f.csv"):
        for row in csv.DictReader(open(d + "/f.csv")):
            k = learners[int(row["proj"])]
            r.weights[k][(int(row["pre"]), int(row["post"]))] = int(row["g"]) / 32768
    r.probes = [[] for _ in e.get("weight_probes", [])]
    # a whole projection's weights ("synapses": "all"; docs/19): {projection: {step: {(pre, post): g}}}
    r.snapshots = {wp["projection"]: {} for wp in e.get("weight_probes", []) if "synapses" in wp}
    if os.path.exists(d + "/w.csv"):
        index = {}
        for i, wp in enumerate(e.get("weight_probes", [])):
            if "synapses" not in wp:
                index[(wp["projection"], wp.get("pre", 0), wp.get("post", 0))] = (i, wp.get("every", 10))
        taken = set()
        for row in csv.DictReader(open(d + "/w.csv")):
            k, step = learners[int(row["proj"])], int(row["step"])
            key, g = (k, int(row["pre"]), int(row["post"])), int(row["g"]) / 32768
            probe = index.get(key)
            # psim gives a step's single probes first, then the snapshots (which may hold the same synapse)
            if probe and step % probe[1] == 0 and (key, step) not in taken:
                taken.add((key, step))
                r.probes[probe[0]].append((step, g))
            elif k in r.snapshots:
                r.snapshots[k].setdefault(step, {})[key[1:]] = g
    r.trials = []
    if os.path.exists(d + "/t.csv"):
        for row in csv.DictReader(open(d + "/t.csv")):
            c = row["choice"]
            r.trials.append((int(row["trial"]), int(row["cue"]), {"0": "-", "1": "A", "2": "B"}.get(c, c), int(row["reward_q16"]) / 65536, int(row["step"])))
    # the cart and pole, a row a step: (step, x, x-dot, theta, theta-dot, force), all Q8.24
    r.cart = []
    if os.path.exists(d + "/c.csv"):
        r.cart = [tuple(int(v) for v in line.split(",")) for line in open(d + "/c.csv").read().split("\n")[1:] if line and line[0].isdigit()]
    # a world's own rows as (kind, step, [v0..v6]), and how each episode ended: (number, length, how, step)
    r.world, r.episodes = [], []
    if os.path.exists(d + "/o.csv"):
        for row in csv.DictReader(open(d + "/o.csv")):
            v = [int(row[f"v{k}"]) for k in range(7)]
            if int(row["type"]) == 255:
                r.episodes.append((v[0], v[1], {1: "good", 2: "bad", 3: "time"}.get(v[2], "?"), int(row["step"])))
            else:
                r.world.append((int(row["type"]), int(row["step"]), v))
    return r
