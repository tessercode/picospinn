#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""The both-layouts test for rewiring (docs/20): rewiring's store against the dense store, to the last bit.

    rewire_layouts.py STORE DENSE [--cases N] [--seed S] [--keep DIR] [--large STORE DENSE]

STORE and DENSE are rewire_layouts.c built with rewiring's store and with PS_PLAST_REWIRE_DENSE=1. Each runs
the same blobs: the example rewire_discovery.json, and random rewiring experiments (with and without a
reward, "random" and "active", hard and soft bounds, starting weights from the hash's choice, uniform or
given in full, learning that stops, weight probes and whole-projection snapshots, sizes up to 1,024 x 256
with 16 a target), some long enough for eligibilities to be forgotten (past 49,152 steps). Every spike, every
probe's sample, every learning projection's weights after every step and at the end must be the same; and
the same again with the weights in a second pool (--syn-pool, as a node with PSRAM keeps them). Some load
more live partway (psim_extend): a projection with a longer delay into the rewiring one's target, which
lengthens its ring, and a learning projection more on that node, counted with what it holds already.
"""
import json
import os
import random
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools", "loader"))
import psload  # noqa: E402


def experiment(rng, case):
    """A random experiment with one rewiring projection SRC -> T (and sometimes a second, on another node)."""
    big = case % 7 == 3
    if big:                                       # past the dense store's old cap: up to 1,024 x 256
        S = rng.choice([256, 512, 1024])
        T = rng.choice([64, 128, 256])
        K = rng.randint(1, min(16, 16384 // T // 2))
    else:
        S = rng.randint(1, 64)
        T = rng.randint(1, 32)
        K = rng.randint(1, S)
    reward = rng.random() < 0.5 or case % 11 == 5          # (the long ones: with a reward, so eligibilities are forgotten)
    pl = {"a_plus": round(rng.uniform(0, 0.06), 4), "a_minus": round(rng.uniform(0, 0.07), 4),
          "tau_plus": rng.choice([5, 20, 40]), "tau_minus": rng.choice([5, 20, 40]),
          "bounds": rng.choice(["hard", "soft"]), "pairing": rng.choice(["nearest", "all"])}
    prune = round(rng.uniform(0, 0.3), 3)
    pl["rewire"] = {"per_target": K, "every": rng.randint(T, max(T, 300)), "prune_below": prune,
                    "start": round(rng.uniform(prune, min(1, prune + 0.4)), 3), "choose": rng.choice(["random", "active"])}
    if reward:
        pl["reward"] = {"tau_e": rng.choice([20, 200, 2000])}
    init = rng.random()
    if init < 0.3:
        pl["init"] = round(rng.uniform(0, 1), 3)
    elif init < 0.7:
        lo = round(rng.uniform(0, 0.6), 3)
        pl["init"] = {"uniform": [lo, round(rng.uniform(lo, 1), 3)]}
    elif S * T <= 60000:                          # given in full: which there are, at most K a target, and their g
        g = [65535] * (S * T)
        for j in range(T):
            for i in rng.sample(range(S), rng.randint(0, K)):
                g[i * T + j] = rng.randint(0, 32768)
        pl["init"] = {"g": g}
    exp = {"id": rng.randint(1, 1 << 30), "dims": [2, 2], "target": "tile_psram",
           "lif": {"v_rest": 0.0, "v_reset": 0.0, "v_th": 1.0, "tau": 20, "refrac": 2},
           "populations": [{"name": "SRC", "at": [1, 0], "pop": 1, "n": S},
                           {"name": "T", "at": [1, 1], "pop": 1, "n": T}],
           "projections": [{"from": "SRC", "to": "T", "conn": "all_to_all", "weight": round(rng.uniform(0.05, 0.6), 3),
                            "delay": rng.randint(1, 4), "plasticity": pl}],
           "stimuli": [{"pop": "SRC", "kind": "poisson", "at": 0, "rate_hz": rng.choice([10, 40, 100]), "weight": 2.0},
                       {"pop": "T", "kind": "poisson", "at": 0, "rate_hz": rng.choice([0, 5, 20]), "weight": 2.0}]}
    if not exp["stimuli"][1]["rate_hz"]:
        exp["stimuli"].pop()
    if rng.random() < 0.3:
        exp["learning"] = {"until": rng.randint(100, 3000)}
    if reward:
        for _ in range(rng.randint(1, 6)):
            exp["stimuli"].append({"pop": "T", "kind": "reward", "at": rng.randint(1, 3000),
                                   "period": rng.choice([0, 0, 97, 500]), "weight": round(rng.uniform(-1.5, 1.5), 3)})
    # weight probes on synapses there at the start, and sometimes the whole projection
    if isinstance(pl.get("init"), dict) and "g" in pl["init"]:
        there = [(i, j) for i in range(S) for j in range(T) if pl["init"]["g"][i * T + j] != 65535]
    else:
        there = None
    probes = []
    if rng.random() < 0.5:
        probes.append({"projection": 0, "synapses": "all", "every": max(1, -(-S * T // 2048)) * rng.choice([1, 3]),
                       "per_step": 2048})
    exp["weight_probes"] = probes
    return exp, there


def add_wprobes(rng, exp, there):
    """Up to 4 weight probes on synapses held at the start (as psload works them out)."""
    pops = {p["name"]: p for p in exp["populations"]}
    if there is None:
        _, info = psload.plast_records(exp, exp["projections"][0], pops["SRC"], pops["T"], 1, 0, *proj_words(exp))
        S, T, K = pops["SRC"]["n"], pops["T"]["n"], exp["projections"][0]["plasticity"]["rewire"]["per_target"]
        there = [(i, j) for j in range(min(T, 8)) for i in sorted(psload.rewire_starts(info["seed"], S, j, K))]
    for i, j in rng.sample(there, min(4, len(there))):
        exp["weight_probes"].append({"projection": 0, "pre": i, "post": j, "every": rng.choice([1, 7, 50])})


def proj_words(exp):
    """The PROJ record's first two words of projection 0 (they seed its weights), as psload writes them."""
    words = psload.encode(dict(exp, weight_probes=[]))
    i, n = 5, words[3] >> 16
    for _ in range(n):
        if words[i] >> 24 == psload.REC_PROJ:
            return words[i + 1], words[i + 2]
        i += 1 + ((words[i] >> 16) & 0xFF)
    raise RuntimeError("no PROJ record")


def extended(exp):
    """The experiment with more loaded live: into T a projection from SRC with a longer delay (T's ring grows,
    and with it the rewiring projection's), and T onto itself one to one, learning."""
    big = json.loads(json.dumps(exp))
    big["projections"] += [{"from": "SRC", "to": "T", "conn": "all_to_all", "weight": 0.05, "delay": 40},
                           {"from": "T", "to": "T", "conn": "one_to_one", "weight": 0.1, "delay": 2,
                            "plasticity": {"a_plus": 0.02, "a_minus": 0.02}}]
    return big


def write(path, exp):
    with open(path, "wb") as f:
        f.write(b"".join(w.to_bytes(4, "little") for w in psload.encode(exp)))


def run(binary, blob, steps, pool, extend=None):
    args = [binary, blob, str(steps)] + (["--syn-pool"] if pool else []) + (list(extend) if extend else [])
    r = subprocess.run(args, capture_output=True)
    if r.returncode:
        raise RuntimeError(f"{os.path.basename(binary)} {os.path.basename(blob)}: {r.stderr.decode().strip()}")
    return r.stdout


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("store"); ap.add_argument("dense")
    ap.add_argument("--cases", type=int, default=40)
    ap.add_argument("--seed", type=int, default=20261203)
    ap.add_argument("--keep", help="write the blobs and both outputs of a case that differs here")
    ap.add_argument("--large", nargs=2, metavar=("STORE", "DENSE"),
                    help="the same built in the large profile: 1,024 x 256 with its starting weights given in full")
    a = ap.parse_args()
    rng = random.Random(a.seed)
    cases = [("rewire_discovery", json.load(open(os.path.join(HERE, "..", "..", "tools", "loader", "examples", "rewire_discovery.json"))), 20000)]
    for c in range(a.cases):
        exp, there = experiment(rng, c)
        add_wprobes(rng, exp, there)
        S, T = exp["populations"][0]["n"], exp["populations"][1]["n"]
        long = c % 11 == 5 and S * T <= 2048        # long enough for an eligibility to be forgotten, and its step to wrap
        steps = 140000 if long else (3000 if S * T > 20000 else 6000)
        cases.append((f"case{c}", exp, steps, a.store, a.dense, c % 4 == 1))
    if a.large:                                   # the large profile's size: 262,144 possible, 4,096 held, given in full
        for c, reward in ((0, False), (1, True)):
            exp, _ = experiment(rng, 3)
            exp["target"] = psload.LARGE
            exp["weight_probes"] = []
            exp["populations"][0]["n"], exp["populations"][1]["n"] = 1024, 256
            p = exp["projections"][0]["plasticity"]
            p["rewire"]["per_target"], p["rewire"]["every"] = 16, 256
            p.pop("reward", None)
            exp["stimuli"] = [st for st in exp["stimuli"] if st.get("kind") != "reward"]
            if reward:
                p["reward"] = {"tau_e": 200}
                exp["stimuli"] += [{"pop": "T", "kind": "reward", "at": 500, "period": 300, "weight": 0.7}]
            g = [65535] * (1024 * 256)
            for j in range(256):
                for i in rng.sample(range(1024), rng.randint(8, 16)):
                    g[i * 256 + j] = rng.randint(2000, 32768)
            p["init"] = {"g": g}
            cases.append((f"large{c}", exp, 2000, a.large[0], a.large[1], True))
    cases[0] = cases[0] + (a.store, a.dense, True)
    bad = 0
    with tempfile.TemporaryDirectory() as tmp:
        for name, exp, steps, store, dense, grow in cases:
            blob, blob2 = os.path.join(tmp, name + ".bin"), os.path.join(tmp, name + ".more.bin")
            try:
                write(blob, exp)
                if grow:
                    write(blob2, extended(exp))
            except psload.ExperimentError as e:
                print(f"{name}: psload refused it: {e}"); bad += 1; continue
            for pool in (False, True):
                if pool and name.startswith("large"):
                    continue                              # (the dense store's 1.5 MB do not fit psim's second pool)
                ext = (["--extend", blob2, str(steps // 3)] if grow else None)
                try:
                    one, two = run(store, blob, steps, pool, ext), run(dense, blob, steps, pool, ext)
                except RuntimeError as e:
                    print(f"{name}: {e}"); bad += 1; continue
                tag = f"{name}{' --syn-pool' if pool else ''}{' --extend' if grow else ''}"
                p = next(j["plasticity"] for j in exp["projections"] if "plasticity" in j)
                what = (f"{exp['populations'][0]['n']} x {exp['populations'][1]['n']}, K {p['rewire']['per_target'] if 'rewire' in p else '-'}, "
                        f"{'reward' if 'reward' in p else 'no reward'}, {p.get('rewire', {}).get('choose', '')}, {steps} steps")
                if grow and b"extended " not in one:
                    bad += 1; print(f"{tag}: not extended"); continue
                if one != two:
                    bad += 1
                    print(f"{tag}: DIFFERS ({what})")
                    if a.keep:
                        os.makedirs(a.keep, exist_ok=True)
                        for suffix, data in (("store.txt", one), ("dense.txt", two)):
                            open(os.path.join(a.keep, f"{name}.{suffix}"), "wb").write(data)
                        open(os.path.join(a.keep, f"{name}.json"), "w").write(json.dumps(exp))
                        if grow:
                            open(os.path.join(a.keep, f"{name}.more.json"), "w").write(json.dumps(extended(exp)))
                else:
                    lines = one.count(b"\n")
                    print(f"{tag}: same ({what}; {lines} lines)")
    print(f"{len(cases)} experiments, {'all the same in both layouts' if not bad else f'{bad} differ'}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
