# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""The board library (nib/nib_core.c) against the tile controller's code, in psim (docs/25, step P2).

    python3 test_nib_core.py NIB_SIM

nib_sim (nib_sim.c) puts a board made with the library on one end of a serial link and psim's controller
(env.c) on the other, with a live world between them. The test checks
  1. the library's own checks (nib_sim --unit): framing, versions, the watchdog, WHO, event batching;
  2. HELLO and WELCOME: the controller logs the board, the board gets the limits;
  3. events from the board go in as events handed straight to the controller do (test_ctrl_live): stamped two
     steps after they arrive, 64 a step at most, none lost;
  4. the board is given every step's output spikes, the ones the controller logs and the network fired, and
     the true counts of a step that was clipped;
  5. the run's ends: RUN 1, an OUT for every step, and for a world that ends RUN 0 with the actuators made safe;
  6. a WHO in the middle of a run: safe, HELLO, WELCOME, and running again at once;
  7. the link cut for 50 steps: safe after the watchdog's 20 ms, and running again once it is back;
  8. an EV frame lost on the wire: the controller counts it.
"""
import collections
import os
import random
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools", "loader"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools", "nib"))
import psload  # noqa: E402
import livelog  # noqa: E402

STEPS = 3000
EXP = {
    "id": 763, "dims": [2, 2],
    "lif": {"v_rest": 0.0, "v_reset": 0.0, "v_th": 1.0, "tau": 20, "refrac": 2},
    "external_populations": [
        {"name": "SENSE_A", "at": [0, 0], "pop": 1, "n": 8, "channel": 0},
        {"name": "SENSE_B", "at": [1, 0], "pop": 1, "n": 4, "channel": 1},
        {"name": "SENSE_W", "at": [0, 1], "pop": 2, "n": 300, "channel": 2},
    ],
    "populations": [
        {"name": "OUT_A", "at": [1, 1], "pop": 1, "n": 8},
        {"name": "OUT_B", "at": [0, 1], "pop": 1, "n": 4},
        {"name": "OUT_W", "at": [1, 1], "pop": 2, "n": 300},
        {"name": "OUT_V", "at": [0, 1], "pop": 3, "n": 300},
    ],
    "projections": [
        {"from": "SENSE_A", "to": "OUT_A", "conn": "one_to_one", "weight": 1.5, "delay": 1},
        {"from": "SENSE_B", "to": "OUT_B", "conn": "one_to_one", "weight": 1.5, "delay": 3},
        {"from": "SENSE_W", "to": "OUT_W", "conn": "one_to_one", "weight": 1.5, "delay": 1},
        {"from": "SENSE_W", "to": "OUT_V", "conn": "one_to_one", "weight": 1.5, "delay": 1},
    ],
    "world": {"type": "live", "outputs": ["OUT_A", "OUT_B", "OUT_W", "OUT_V"]},
}
OUTS = {(1, 1, 1): 0, (0, 1, 1): 1, (1, 1, 2): 2, (0, 1, 3): 3}
POPS = [(0, 8, 0, 1), (1, 4, 1, 1), (2, 300, 2, 2)]       # channel, n, node, pop
LAT_OUT, STEP_MAX, NODE_OUT, OUT_MAX = 2, 64, 32, 64

rng = random.Random(7)
events = []
for t in range(10, STEPS - 10):
    for _ in range(rng.choice((0, 0, 0, 1, 2, 5))):
        events.append((t, 0, rng.randrange(8)))
    if rng.random() < 0.05:
        events.append((t, 1, rng.randrange(4)))
    if rng.random() < 0.03:
        events.append((t, 2, rng.randrange(300)))
    if rng.random() < 0.01:
        events.append((t, 9, 0))                # a channel no population listens on
    if t == 1500:                               # more than one EV message holds, and more than a step takes
        events.extend((t, 0, rng.randrange(8)) for _ in range(150))
    if t == 2000:                               # more output spikes than a node reports
        events.extend((t, 2, 260 - 5 * k) for k in range(40))

sim = sys.argv[1]
fails = 0


def check(ok, what):
    global fails
    print(f"{'ok  ' if ok else 'FAIL'} {what}")
    fails += not ok


def board_log(path):
    B = collections.defaultdict(list)
    for line in open(path):
        f = line.split()
        B[f[0]].append(f[1:])
    return B


words = psload.encode(EXP)
with tempfile.TemporaryDirectory() as d:
    blob, ev = os.path.join(d, "b.bin"), os.path.join(d, "ev.csv")
    open(blob, "wb").write(struct.pack(f"<{len(words)}I", *words))
    with open(ev, "w") as f:
        f.write("step,channel,neuron\n")
        f.writelines(f"{t},{c},{n}\n" for t, c, n in events)

    def run(name, *more):
        csv, clog, blog = (os.path.join(d, f"{name}.{x}") for x in ("csv", "ctrl", "board"))
        subprocess.run([sim, blob, str(STEPS), ev, csv, clog, blog, *more], check=True, capture_output=True)
        lines = open(clog).read().splitlines()
        return open(csv).read(), livelog.parse(lines), lines, board_log(blog)

    # 1. the library's own checks
    r = subprocess.run([sim, "--unit", blob], capture_output=True, text=True)
    print(r.stdout, end="")
    check(r.returncode == 0 and r.stdout.count("ok ") >= 23 and "FAIL" not in r.stdout, f"the library's own checks ({r.stdout.count('ok ')})")

    spikes, L, lines, B = run("plain")

    # 2. HELLO and WELCOME
    check("@nib hello version 1 level 0 kind 1 fw 7 in 3 out 4" in lines, "the controller logs the board's HELLO")
    check(B["welcome"] == [["1", "1", "1000", str(STEP_MAX), str(OUT_MAX), "1", "20"]], f"the board's WELCOME: {B['welcome']}")

    # 3. the board's events, stamped as the controller stamps them
    want, queue, k = [], collections.deque(), 0
    for T in range(STEPS + 3):
        while k < len(events) and events[k][0] + 2 <= T:
            queue.append(events[k]); k += 1
        took = 0
        while queue and took < STEP_MAX:
            _, c, n = queue.popleft()
            for ch, size, node, pop in POPS:
                if ch == c and n < size:
                    want.append((T, node, pop, n)); took += 1
    stats = dict(zip(B["stats"][0][::2], map(int, B["stats"][0][1::2])))
    check(L.events == want and stats["ev_sent"] == len(events) and stats["ev_refused"] == 0,
          f"{len(events)} events from the board, {len(want)} spikes stamped at arrival + 2 or, past {STEP_MAX} a step, later")

    # 4. every step's output spikes reach the board
    last = STEPS - 3 - LAT_OUT
    by_step = collections.defaultdict(list)
    for row in spikes.splitlines()[1:]:
        s, x, y, pop, n = map(int, row.split(","))
        if (x, y, pop) in OUTS and s <= last:
            by_step[s].append((x + 2 * y, OUTS[(x, y, pop)], n))
    want_out, want_n = {}, {}
    for s, full in by_step.items():
        full.sort()
        sent = [e for node in range(4) for e in [f for f in full if f[0] == node][:NODE_OUT]][:OUT_MAX]
        want_out[s] = (len(full) - len(sent), [(ch, n) for _, ch, n in sent])
        if len(sent) < len(full):
            want_n[s] = dict(collections.Counter(ch for _, ch, _ in full))
    got_out = {int(f[0]): (int(f[1]), list(zip(map(int, f[2::2]), map(int, f[3::2])))) for f in B["out"]}
    got_n = {int(f[0]): dict(zip(map(int, f[1::2]), map(int, f[2::2]))) for f in B["counts"]}
    ctrl_out = collections.defaultdict(list)
    for s, ch, n in L.outs:
        ctrl_out[s].append((ch, n))
    check({s: v for s, v in got_out.items() if v != (0, [])} == want_out and {s: v[1] for s, v in want_out.items() if v[1]} == dict(ctrl_out) and len(want_out) > 1000,
          f"the board is given the outputs' spikes of {len(want_out)} steps ({sum(len(v[1]) for v in want_out.values())} spikes): the network's, and the controller's log's")
    check(got_n == want_n and len(want_n) == 1 and {s: c for s, _, c in L.outn} == want_n,
          f"and the true counts of the step that was clipped: {want_n}")

    # 5. the run's ends
    steps_out = sorted(got_out)
    check(steps_out == list(range(steps_out[0], last + 1)) and steps_out[0] == 0 and stats["out_gaps"] == 0 and stats["out_back"] == 0 and stats["watchdogs"] == 0,
          f"an OUT for every step, {steps_out[0]} to {steps_out[-1]}, and no watchdog")
    check(B["run"] == [["1", "0"]] and not B["safe"] and stats["state"] == 2, "RUN 1 at the start, and still running when the simulator's steps are done")
    _, Le, le, Be = run("ends", "--world-steps", "2500")       # a world that ends: RUN 0, the actuators safe first
    check(Be["run"] == [["1", "0"], ["0", "2500"]] and Be["safe"] == [["2500"]] and "@wd end 2500 done missing 0 inputs" in " ".join(le)
          and max(int(f[0]) for f in Be["out"]) == 2500 - 1 - LAT_OUT,
          "a world of 2,500 steps: RUN 0 as it ends, the actuators made safe, the last OUT for step 2497")

    # 6. WHO in the middle of a run
    _, Lw, lw, Bw = run("who", "--who-at", "1200")
    outs_w = sorted(int(f[0]) for f in Bw["out"])
    gap = [b for a, b in zip(outs_w, outs_w[1:]) if b - a > 1]
    check(lw.count("@nib hello version 1 level 0 kind 1 fw 7 in 3 out 4") == 2 and [r[0] for r in Bw["run"]] == ["1", "0", "1"]
          and Bw["safe"] == [["1200"]] and [r[1] for r in Bw["run"]] == ["0", "1200", "1200"] and not gap,
          "WHO at step 1200: actuators safe, HELLO and WELCOME again, running again in the same step with no OUT missed")

    # 7. the link cut for 50 steps: the watchdog, and back
    _, Lc, lc, Bc = run("cut", "--cut-at", "1000", "50")
    sc = dict(zip(Bc["stats"][0][::2], map(int, Bc["stats"][0][1::2])))
    safe_at = int(Bc["safe"][0][0])
    back = [int(r[1]) for r in Bc["run"] if r[0] == "1"]
    check(sc["watchdogs"] == 1 and 1019 <= safe_at <= 1022 and any(l.startswith("@nibf") and l.split()[2:] == ["1", "0"] for l in lc)
          and len(back) == 2 and 1050 <= back[1] <= 2060 and sc["state"] == 2,
          f"the link out from step 1000: actuators safe after step {safe_at}, FAULT logged, running again after step {back[1] if len(back) > 1 else '?'}")

    # 8. an EV frame lost on the wire
    _, Ll, ll, Bl = run("lose", "--lose-ev", "100")
    nibline = [l for l in ll if l.startswith("@env nib:")]
    nibplain = [l for l in lines if l.startswith("@env nib:")]
    check(len(nibline) == 1 and "(lost 1, ignored 0)" in nibline[0] and "(lost 0, ignored 0)" in nibplain[0] and len(Ll.events) < len(L.events),
          f"an EV frame lost: {nibline[0][10:] if nibline else '?'}")

sys.exit(1 if fails else 0)
