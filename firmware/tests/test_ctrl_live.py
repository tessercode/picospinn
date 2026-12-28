# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""A live world (docs/24 and docs/25, step P1): the NIB's events go in through the tile
controller's env.c, stamped two steps after they arrive, its outputs' spikes come back out, and its log
replays the run.

    python3 test_ctrl_live.py PSIM

psim --ctrl-env --nib-events stands in for the NIB. The test checks that
  1. every event is stamped at its arrival step + 2, and none is lost or invented
     (an event for a channel with no population is dropped, not logged);
  2. the `@ev` log, turned into an --inject file, replays the run spike for spike
     without the controller's code;
  3. the `@out` lines are the outputs' spikes at each step, each with its channel and neuron, in the order of
     node, output and neuron; a node reports 32 a step at most, and `@outn` then gives what was left out
     and the true counts;
  4. a neuron above 255 goes in and comes out (an external population of 300).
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
    "id": 760, "dims": [2, 2],
    "lif": {"v_rest": 0.0, "v_reset": 0.0, "v_th": 1.0, "tau": 20, "refrac": 2},
    "external_populations": [
        {"name": "SENSE_A", "at": [0, 0], "pop": 1, "n": 8, "channel": 0},
        {"name": "SENSE_B", "at": [1, 0], "pop": 1, "n": 4, "channel": 1},
        {"name": "SENSE_A2", "at": [1, 0], "pop": 2, "n": 2, "channel": 0},     # a second one on channel 0
        {"name": "SENSE_W", "at": [0, 1], "pop": 2, "n": 300, "channel": 2},    # wider than a byte counts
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
OUTS = {(1, 1, 1): 0, (0, 1, 1): 1, (1, 1, 2): 2, (0, 1, 3): 3}     # (x, y, pop) -> output channel: its place in the world's list
LAT_OUT = 2                                     # a world's "latency_out" when the file has none
STEP_MAX = 64                                   # env.c's NIB_STEP_MAX: the spikes put in in a step at most
NODE_OUT = 32                                   # frame.h's PS_OUT_SPIKES_NODE: the output spikes a node reports for a step
OUT_MAX = 64                                    # env.c's NIB_OUT_MAX: the output spikes of a step sent to the NIB

rng = random.Random(4)
events = []                                     # (arrival step, channel, neuron)
for t in range(10, STEPS - 10):
    for _ in range(rng.choice((0, 0, 0, 1, 2, 5))):
        events.append((t, 0, rng.randrange(8)))
    if rng.random() < 0.05:
        events.append((t, 1, rng.randrange(4)))
    if rng.random() < 0.01:
        events.append((t, 7, 0))                # no population listens on channel 7
    if rng.random() < 0.01:
        events.append((t, 1, 6))                # SENSE_B has only 4 neurons
    if rng.random() < 0.03:
        events.append((t, 2, rng.randrange(300)))
    if t in (1500, 1501):                       # a burst: more than a step takes, so some of it waits
        events.extend((t, 0, rng.randrange(8)) for _ in range(150))
    if t in (2000, 2010):                       # 40 of OUT_W and of OUT_V fire in one step: more than a node reports, and with
        events.extend((t, 2, 260 - 5 * k) for k in range(40))   # the others' more than a step sends (2010: with OUT_A's)
    if t == 2010:
        events.extend((t, 0, k) for k in range(8))

psim = sys.argv[1]
fails = 0


def check(ok, what):
    global fails
    print(f"{'ok  ' if ok else 'FAIL'} {what}")
    fails += not ok


words = psload.encode(EXP)
with tempfile.TemporaryDirectory() as d:
    blob, ev, log, live_csv, inj, replay_csv = (os.path.join(d, n) for n in
                                                ("b.bin", "ev.csv", "log.txt", "live.csv", "inj.csv", "replay.csv"))
    open(blob, "wb").write(struct.pack(f"<{len(words)}I", *words))
    with open(ev, "w") as f:
        f.write("step,channel,neuron\n")
        f.writelines(f"{t},{c},{n}\n" for t, c, n in events)
    subprocess.run([psim, blob, str(STEPS), live_csv, "--ctrl-env", "--nib-events", ev, "--ctrl-log", log],
                   check=True, capture_output=True)
    L = livelog.parse(open(log).read().splitlines())

    # 1. stamping: each event at arrival + 2 in the order it arrived, a spike for every population on its channel
    # that has the neuron; a step takes STEP_MAX spikes (counted before each event), and what is over waits
    pops = [(0, 8, 0, 1), (1, 4, 1, 1), (0, 2, 1, 2), (2, 300, 2, 2)]       # channel, n, node, pop: in the file's order
    want, queue, k = [], collections.deque(), 0
    for T in range(STEPS + 3):
        while k < len(events) and events[k][0] + 2 <= T:
            queue.append(events[k]); k += 1
        took = 0
        while queue and took < STEP_MAX:
            _, c, n = queue.popleft()
            for ch, size, node, pop in pops:
                if ch == c and n < size:
                    want.append((T, node, pop, n)); took += 1
    none = sum(1 for t, c, n in events if not any(ch == c and n < size for ch, size, _, _ in pops))
    late = len({T for T, *_ in want if sum(1 for w in want if w[0] == T) >= STEP_MAX})
    check(L.events == want and late >= 2, f"{len(want)} spikes stamped at arrival + 2 or, past {STEP_MAX} a step, later "
          f"({late} full steps; {none} events for no population dropped), logged {len(L.events)}")

    # 2. the log replays the run without the controller
    livelog.write_inject(L, inj)
    subprocess.run([psim, blob, str(STEPS), replay_csv, "--inject", inj], check=True, capture_output=True)
    a, b = open(live_csv).read(), open(replay_csv).read()
    check(a == b and a.count("\n") > 1000, f"replay from the log: {a.count(chr(10))} spikes, {'identical' if a == b else 'DIFFERENT'}")

    # 3. @out: the outputs' spikes of each step, by node (x + 2 y), output and neuron; a node's first NODE_OUT
    last = STEPS - 3 - LAT_OUT                  # the last step whose outputs the controller sends (plant_step runs to STEPS - 3)
    by_step = collections.defaultdict(list)
    for row in a.splitlines()[1:]:
        s, x, y, pop, n = map(int, row.split(","))
        if (x, y, pop) in OUTS and s <= last:
            by_step[s].append((x + 2 * y, OUTS[(x, y, pop)], n))
    want_out, want_outn = [], []
    for s in sorted(by_step):
        full = sorted(by_step[s])
        sent = [e for node in range(4) for e in [f for f in full if f[0] == node][:NODE_OUT]][:OUT_MAX]
        want_out.extend((s, ch, n) for _, ch, n in sent)
        if len(sent) < len(full):
            want_outn.append((s, len(full) - len(sent), dict(collections.Counter(ch for _, ch, _ in full))))
    check(L.outs == want_out and len(want_out) > 1000, f"@out: {len(L.outs)} output spikes on {len(by_step)} steps, each with its channel and neuron")
    check(L.outn == want_outn and len(want_outn) == 2 and want_outn[0][1] >= 16 and want_outn[1][1] > want_outn[0][1],
          f"@outn: two steps of over 80 spikes, of which {[w[1] for w in want_outn]} were left out (a node reports {NODE_OUT}, a step sends "
          f"{OUT_MAX}), with the true counts {want_outn[-1][2] if want_outn else '?'}")

    # the same with the outputs a step later (latency_out 3): the same spikes, for the steps it reaches
    exp3 = dict(EXP, world=dict(EXP["world"], latency_out=3))
    w3 = psload.encode(exp3)
    blob3, log3, csv3 = (os.path.join(d, n) for n in ("b3.bin", "log3.txt", "live3.csv"))
    open(blob3, "wb").write(struct.pack(f"<{len(w3)}I", *w3))
    subprocess.run([psim, blob3, str(STEPS), csv3, "--ctrl-env", "--nib-events", ev, "--ctrl-log", log3], check=True, capture_output=True)
    L3 = livelog.parse(open(log3).read().splitlines())
    check(L3.outs == [o for o in want_out if o[0] <= last - 1] and len(L3.outs) > 1000, f"latency_out 3: the same {len(L3.outs)} output spikes")

    # 4. neurons above 255, in and out
    wide_in = sum(1 for e in L.events if e[3] > 255)
    wide_out = sum(1 for o in L.outs if o[2] > 255)
    check(wide_in > 5 and wide_out > 5, f"neurons above 255: {wide_in} put in, {wide_out} sent out")

# 5. a row psim refuses (a neuron over 65535) leaves an earlier run's files as they were
with tempfile.TemporaryDirectory() as d:
    blob, ev, out = (os.path.join(d, n) for n in ("b.bin", "ev.csv", "out.csv"))
    open(blob, "wb").write(struct.pack(f"<{len(words)}I", *words))
    open(ev, "w").write("step,channel,neuron\n5,0,65536\n")
    open(out, "w").write("kept\n")
    r = subprocess.run([psim, blob, "100", out, "--ctrl-env", "--nib-events", ev], capture_output=True, text=True)
    check(r.returncode == 2 and "0 to 65535" in r.stderr and open(out).read() == "kept\n", "a neuron over 65535 is refused, nothing written")

sys.exit(1 if fails else 0)
