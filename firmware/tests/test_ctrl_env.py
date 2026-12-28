# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""psim's built-in cart-pole loop and the tile controller's env.c (psim --ctrl-env, with the
hardware's frame schedule) must give the same trajectory, bit for bit.

    python3 test_ctrl_env.py PSIM
"""
import json
import os
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools", "loader"))
import psload  # noqa: E402

psim = sys.argv[1]
fails = 0
for scheme in ("gauss", "signed"):
    exp = json.load(open(os.path.join(HERE, "..", "..", "tools", "cartpole", f"cartpole_{scheme}.json")))
    words = psload.encode(exp)
    with tempfile.TemporaryDirectory() as d:
        blob, a, b = (os.path.join(d, n) for n in ("b.bin", "a.csv", "c.csv"))
        open(blob, "wb").write(struct.pack(f"<{len(words)}I", *words))
        subprocess.run([psim, blob, "5000", "-", "--traj-raw", a], check=True, capture_output=True)
        subprocess.run([psim, blob, "5000", "-", "--traj-raw", b, "--ctrl-env"], check=True, capture_output=True)
        ra, rb = open(a).read(), open(b).read()
        ok = ra == rb and ra.count("\n") == 5001
        print(f"{'ok  ' if ok else 'FAIL'} {scheme}: {ra.count(chr(10)) - 1} steps, controller code {'identical' if ra == rb else 'DIFFERENT'}")
        fails += not ok
sys.exit(1 if fails else 0)
