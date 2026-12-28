#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""Compare and tune the cart-pole encodings in psim (docs/08 §7.6).

  search.py sweep [--samples 200]      robustness: share of random gain sets that balance
  search.py tune --scheme gauss        evolution strategy on the gains; writes the best experiment

Every episode runs in psim, which matches the tile spike for spike, so a gain
set found here behaves the same on the hardware. Episodes use several seeds
(different starting states and spike trains); cost = mean over seeds of
  (steps not survived) / steps + RMS(theta)/0.21 + RMS(x)/2.4 + 0.02 * mean|F|/10.
"""
import argparse
import json
import math
import multiprocessing as mp
import os
import random
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "loader"))
import psload  # noqa: E402
from make_cartpole import build  # noqa: E402

PSIM = psload.find_psim(None)


def episode(scheme, gains, bias_w, seed, steps):
    words = psload.encode(build(scheme, gains, bias_w, seed=seed))
    with tempfile.TemporaryDirectory() as d:
        blob, traj = os.path.join(d, "b.bin"), os.path.join(d, "t.csv")
        with open(blob, "wb") as f:
            f.write(struct.pack(f"<{len(words)}I", *words))
        r = subprocess.run([PSIM, blob, str(steps), "-", "--traj", traj], capture_output=True, text=True)
        th2 = x2 = fa = 0.0
        n = 0
        with open(traj) as f:
            next(f)
            for line in f:
                _, x, _, th, _, F = line.split(",")
                th2 += float(th) ** 2; x2 += float(x) ** 2; fa += abs(float(F)); n += 1
        spikes = 0
        for line in r.stdout.splitlines():
            if line.startswith("  network:"):
                spikes = int(line.split()[1])
    n = max(n, 1)
    return {"survived": n, "rms_theta": math.sqrt(th2 / n), "rms_x": math.sqrt(x2 / n), "mean_f": fa / n,
            "spikes_per_s": spikes / (n / 1000.0)}


def cost(scheme, gains, bias_w, seeds, steps):
    tot, eps = 0.0, []
    for s in seeds:
        e = episode(scheme, gains, bias_w, s, steps)
        eps.append(e)
        tot += (steps - e["survived"]) / steps + e["rms_theta"] / 0.21 + e["rms_x"] / 2.4 + 0.02 * e["mean_f"] / 10
    return tot / len(seeds), eps


def _sweep_one(args):
    scheme, gains, bias_w, seeds, steps = args
    ok = all(episode(scheme, gains, bias_w, s, steps)["survived"] >= steps for s in seeds)
    return ok


def sweep(a):
    rng = random.Random(a.rng)
    # log-uniform magnitudes, positive signs (the controller's signs are known), x gains may be zero-ish
    sets = []
    for _ in range(a.samples):
        g = [10 ** rng.uniform(-2, 0), 10 ** rng.uniform(-2, 0), 10 ** rng.uniform(-3, -0.5), 10 ** rng.uniform(-3, -0.5)]
        sets.append((g, 10 ** rng.uniform(-2, -0.7)))
    seeds = list(range(1, a.seeds + 1))
    with mp.Pool() as pool:
        for scheme in ("gauss", "signed"):
            res = pool.map(_sweep_one, [(scheme, g, b, seeds, a.steps) for g, b in sets])
            print(f"{scheme:7s}: {sum(res)}/{len(res)} random gain sets balance {a.steps / 1000:.0f} s on all {len(seeds)} seeds "
                  f"({100 * sum(res) / len(res):.0f} %)")


def _cost_one(args):
    return cost(*args)[0]


def tune(a):
    rng = random.Random(a.rng)
    seeds = list(range(1, a.seeds + 1))
    x = [math.log(v) for v in [0.3, 0.2, 0.05, 0.1, 0.05]]   # log gains + log bias weight
    sigma, lam = 0.5, 12
    f = lambda v: (a.scheme, [math.exp(t) for t in v[:4]], math.exp(v[4]), seeds, a.steps)
    with mp.Pool() as pool:
        best = pool.map(_cost_one, [f(x)])[0]
        print(f"start cost {best:.4f}")
        for gen in range(a.gens):
            cands = [[t + sigma * rng.gauss(0, 1) for t in x] for _ in range(lam)]
            cs = pool.map(_cost_one, [f(c) for c in cands])
            i = min(range(lam), key=lambda k: cs[k])
            if cs[i] < best:
                best, x = cs[i], cands[i]
                sigma *= 1.2
            else:
                sigma *= 0.85
            print(f"gen {gen + 1:2d}: best {best:.4f}  sigma {sigma:.3f}  gains "
                  + ", ".join(f"{math.exp(t):.4g}" for t in x[:4]) + f"  bias {math.exp(x[4]):.4g}")
    gains, bias = [math.exp(t) for t in x[:4]], math.exp(x[4])
    c, eps = cost(a.scheme, gains, bias, list(range(101, 111)), 60000)
    print(f"validation, 10 new seeds x 60 s: cost {c:.4f}")
    for k in ("survived", "rms_theta", "rms_x", "mean_f", "spikes_per_s"):
        vals = [e[k] for e in eps]
        print(f"  {k:12s} mean {sum(vals) / len(vals):.4g}  min {min(vals):.4g}  max {max(vals):.4g}")
    out = a.out or os.path.join(HERE, f"cartpole_{a.scheme}.json")
    with open(out, "w") as fh:
        json.dump(build(a.scheme, [round(g, 5) for g in gains], round(bias, 5)), fh, indent=1)
    print(f"wrote {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("sweep"); c.add_argument("--samples", type=int, default=200)
    c.add_argument("--seeds", type=int, default=3); c.add_argument("--steps", type=int, default=20000)
    c.add_argument("--rng", type=int, default=1)
    c = sub.add_parser("tune"); c.add_argument("--scheme", choices=["gauss", "signed"], required=True)
    c.add_argument("--gens", type=int, default=25); c.add_argument("--seeds", type=int, default=4)
    c.add_argument("--steps", type=int, default=20000); c.add_argument("--rng", type=int, default=1)
    c.add_argument("-o", "--out")
    a = ap.parse_args()
    sweep(a) if a.cmd == "sweep" else tune(a)
