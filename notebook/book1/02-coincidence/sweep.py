#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""Coincidence window: for each gap dt between A and B (B later when dt > 0), run psim
and record C's peak voltage and whether it fired. Writes window.csv."""
import copy, csv, json, os, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "tools", "loader"))
import psload  # noqa: E402

base = json.load(open(os.path.join(HERE, "coincidence.json")))
rows = []
with tempfile.TemporaryDirectory() as d:
    for dt in range(-15, 16):
        e = copy.deepcopy(base)
        a, b = (50, 50 + dt) if dt >= 0 else (50 - dt, 50)
        e["stimuli"] = [{"pop": "A", "at": a, "weight": 2.0}, {"pop": "B", "at": b, "weight": 2.0}]
        sp, vp = os.path.join(d, "s.csv"), os.path.join(d, "v.csv")
        words = psload.encode(e)
        psload.run_sim(words, 150, sp, None, ["--vcsv", vp])
        fired = any(r["pop"] == "3" for r in csv.DictReader(open(sp)))
        peak = max(int(r["v_q16"]) for r in csv.DictReader(open(vp))) / 65536
        rows.append((dt, int(fired), round(peak, 4)))
with open(os.path.join(HERE, "window.csv"), "w") as f:
    f.write("dt_ms,c_fired,c_peak_v\n")
    for r in rows:
        f.write(",".join(str(v) for v in r) + "\n")
print("\n".join(f"{dt:+3d} ms  {'FIRE' if fr else '    '}  peak {pk:.3f}" for dt, fr, pk in rows))
