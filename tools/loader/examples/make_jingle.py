#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""Jingle Bells: the tile learns a tune, then plays it by itself.

    python3 make_jingle.py                       -> jingle_bells.json, jingle_bells_score.csv
    python3 make_jingle.py check SPIKES          how each round of a run went: notes hit, missed, extra
    python3 make_jingle.py wav SPIKES -o out.wav the bells as sound (all of the run, or --rounds 8-10)
    python3 make_jingle.py test PSIM             run the whole thing in psim and check it (ctest)

The chorus (second ending: "...in a one-horse open sleigh") at 15 ms an eighth note, so the whole
tune takes 960 steps; `wav` slows it down 16 times, to 125 beats a minute.

    (0,0) BELLS: C D E F G, one neuron a note; SEED0, CLOCK0     SCORE: the teacher (external)
    (1,0) CUE, SEED1, CLOCK1     (1,1) SEED2, CLOCK2     (0,1) SEED3, CLOCK3

Every 1200 steps a pulse fires CUE. CUE fires SEED0's neurons at random moments over the next
240 steps (fixed_prob, delays 1..240; 23 of the 32 get an input from CUE's 4), and SEED0 hands
the same pattern on round the ring, 240 steps later each time, so SEED1..3 cover the next three
quarters of the tune. Each SEEDi fires its CLOCKi's neurons after another random 1..60 steps
(1,294 of the 1,920 get an input). Seeds and clocks are held refractory for 250 steps, so each
fires on its first input of a round, nearly all of them just once (5 clocks tick twice, when their
seeds are more than 250 steps apart): about 1,300 ticks at scattered times across the tune, the
same every round.

CLOCK0..3 -> BELLS learn (STDP, starting at 0). For the first 8 rounds SCORE (spikes from
jingle_bells_score.csv, replayed by the tile controller) rings each note's neuron at its time, and
a steady negative current keeps BELLS from ringing by itself, so only the teacher rings it. The
clocks that tick just before a note grow onto its neuron; those that tick just after shrink. Then
learning stops, the current and the teacher go, and for the last 3 rounds the bells ring from
the clocks alone: the same 25 notes, within a few steps of the score.

Fixed-probability wiring is a hash of the experiment's id (1225), the projection and the two
neurons, so the clocks' times are fixed by the file. This wiring was chosen, among those tried,
for leaving at least four clocks in the few steps before every note; edit the numbers below and
the clocks fall elsewhere (`check` says how well the new ones learn).
"""
import argparse
import csv
import json
import math
import os
import struct
import sys
import wave

HERE = os.path.dirname(os.path.abspath(__file__))

NOTES = "CDEFG"
HZ = {"C": 523.25, "D": 587.33, "E": 659.26, "F": 698.46, "G": 783.99}   # C5..G5
# (note, start in eighth notes)
SONG = [("E", 0), ("E", 2), ("E", 4),                                   # Jin-gle bells,
        ("E", 8), ("E", 10), ("E", 12),                                 # jin-gle bells,
        ("E", 16), ("G", 18), ("C", 20), ("D", 23), ("E", 24),          # jin-gle all the way:
        ("F", 32), ("F", 34), ("F", 36), ("F", 39),                     # oh what fun it
        ("F", 40), ("E", 42), ("E", 44), ("E", 46), ("E", 47),          # is to ride in a
        ("G", 48), ("G", 50), ("F", 52), ("D", 54), ("C", 56)]          # one-horse o-pen sleigh!
EIGHTH = 15          # steps
START = 100          # the first cue
PERIOD = 1200        # steps from one cue to the next: the tune and a rest
LEAD = 40            # steps from the cue to the first note
LESSONS = 8          # rounds with the teacher
ALONE = 3            # rounds without
STEPS = START + (LESSONS + ALONE) * PERIOD
SEGMENT = 240        # steps of the tune each CLOCK covers
RING = [(0, 0), (1, 0), (1, 1), (0, 1)]


def build():
    once = {"refrac": 250}
    pops = [{"name": "BELLS", "at": [0, 0], "pop": 1, "n": len(NOTES), "lif": {"tau": 3, "refrac": 5}},
            {"name": "CUE", "at": [1, 0], "pop": 8, "n": 4}]
    for i, (x, y) in enumerate(RING):
        pops.append({"name": f"SEED{i}", "at": [x, y], "pop": 2, "n": 32, "lif": once})
        pops.append({"name": f"CLOCK{i}", "at": [x, y], "pop": 3, "n": 480, "lif": once})
    proj = [{"from": "SCORE", "to": "BELLS", "conn": "one_to_one", "weight": 4.0, "delay": 1},
            {"from": "CUE", "to": "SEED0", "conn": "fixed_prob", "p": 0.25, "weight": 1.5, "delay": 1, "delay_span": SEGMENT - 1}]
    for i in range(4):
        if i:
            proj.append({"from": f"SEED{i - 1}", "to": f"SEED{i}", "conn": "one_to_one", "weight": 2.0, "delay": SEGMENT})
        proj.append({"from": f"SEED{i}", "to": f"CLOCK{i}", "conn": "fixed_prob", "p": 12 / 256, "weight": 1.5, "delay": 1, "delay_span": 59})
    for i in range(4):
        proj.append({"from": f"CLOCK{i}", "to": "BELLS", "conn": "all_to_all", "weight": 0.5, "delay": 1,
                     "plasticity": {"a_plus": 0.2, "a_minus": 0.2, "tau_plus": 4, "tau_minus": 8, "init": 0.0}})
    lessons_end = START + LESSONS * PERIOD
    return {
        "_about": ("Jingle Bells (tools/loader/examples/make_jingle.py). For 8 rounds SCORE, the teacher, rings each of BELLS' "
                   "notes C D E F G at its time while about 1,300 clock neurons tick at scattered moments, the same every round; the "
                   "clocks that tick just before a note grow onto it. Then the teacher goes, and for the last 3 rounds a single "
                   "kick to CUE plays the tune from the clocks alone. Read BELLS like a piano roll; make_jingle.py wav makes "
                   "it a sound file."),
        "_labels": {"BELLS": NOTES, "SCORE": NOTES},
        "id": 1225,
        "target": "tile_psram",
        "dims": [2, 2],
        "lif": {"v_rest": 0.0, "v_reset": 0.0, "v_th": 1.0, "tau": 20, "refrac": 2},
        "populations": pops,
        "external_populations": [{"name": "SCORE", "at": [0, 0], "pop": 1, "n": len(NOTES), "channel": 0}],
        "projections": proj,
        "learning": {"until": lessons_end - 50},
        "stimuli": [{"pop": "CUE", "at": START, "period": PERIOD, "weight": 2.0},
                    {"pop": "BELLS", "kind": "current", "at": 0, "until": lessons_end - 250, "weight": -0.25}],
        "probes": [{"pop": "BELLS", "neuron": NOTES.index("E")}],
    }


def tune_at(r):
    """(step, note index) of every note of round r, as the score has it."""
    t0 = START + r * PERIOD + LEAD
    return [(t0 + e * EIGHTH, NOTES.index(n)) for n, e in SONG]


def score():
    """The teacher's spikes: each note one step early, for the projection's delay."""
    return sorted((t - 1, 0, 0, 1 | 128, k) for r in range(LESSONS) for t, k in tune_at(r))


def bells(path):
    """BELLS' spikes in a spike file (psload/pspinn/Studio CSV): [(step, note index)]."""
    with open(path, newline="") as f:
        return [(int(r["step"]), int(r["neuron"])) for r in csv.DictReader(f)
                if (int(r["x"]), int(r["y"]), int(r["pop"])) == (0, 0, 1)]


def check(path, near=7):
    """Each round: notes hit (a spike of the right neuron within `near` steps), missed, extra. True when
    every round alone has all the notes and nothing else."""
    got = bells(path)
    ok = True
    for r in range(LESSONS + ALONE):          # every round, rung or not: a run cut short misses notes
        lo, hi = START + r * PERIOD, START + (r + 1) * PERIOD
        mine = [(t, k) for t, k in got if lo <= t < hi]
        used, errs = set(), []
        for t, k in tune_at(r):
            c = [(abs(s - t), i) for i, (s, n) in enumerate(mine) if n == k and i not in used and abs(s - t) <= near]
            if c:
                i = min(c)[1]
                used.add(i)
                errs.append(mine[i][0] - t)
        hit, extra = len(errs), len(mine) - len(used)
        when = "taught" if r < LESSONS else "alone "
        timing = f"  {min(errs):+d}..{max(errs):+d} steps from the score" if errs else ""
        print(f"round {r:2d} {when}: {hit:2d}/{len(SONG)} notes, {extra} extra{timing}")
        ok &= r < LESSONS or (hit == len(SONG) and extra == 0)
    return ok


def bell(f, rate, seconds=1.6):
    """One struck bell: a few inharmonic partials, each dying away."""
    n = int(rate * seconds)
    parts = [(1.0, 1.0, 1.4), (2.0, 0.5, 0.9), (3.0, 0.25, 0.5), (4.2, 0.18, 0.3), (5.4, 0.1, 0.2)]
    out = []
    for i in range(n):
        t = i / rate
        attack = min(1.0, t / 0.004)
        out.append(attack * sum(a * math.exp(-t / d) * math.sin(2 * math.pi * f * m * t) for m, a, d in parts))
    return out


def wav(path, out, rounds=None, slow=16, rate=22050):
    got = bells(path)
    if rounds:
        lo, hi = START + rounds[0] * PERIOD, START + (rounds[1] + 1) * PERIOD
        got = [(t, k) for t, k in got if lo <= t < hi]
    if not got:
        sys.exit(f"{path}: BELLS never rang in those steps")
    first = min(t for t, _ in got) - 20
    sounds = {k: bell(HZ[n], rate) for k, n in enumerate(NOTES)}
    length = int((max(t for t, _ in got) - first) * slow / 1000 * rate) + len(sounds[0])
    mix = [0.0] * length
    for t, k in got:
        at = int((t - first) * slow / 1000 * rate)
        for i, v in enumerate(sounds[k]):
            mix[at + i] += v
    peak = max(abs(v) for v in mix) or 1.0
    with wave.open(out, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(b"".join(struct.pack("<h", int(v / peak * 0.8 * 32767)) for v in mix))
    print(f"{out}: {len(got)} notes, {length / rate:.1f} s")


def test(psim):
    """Build the files afresh in a scratch folder, run them for the whole STEPS in psim with the
    score, and check the run: the tune learned and played alone (ctest jingle_bells)."""
    import tempfile
    sys.path.insert(0, os.path.dirname(HERE))
    import psload
    with tempfile.TemporaryDirectory() as d:
        exp, sc, out = (os.path.join(d, f) for f in ("j.json", "s.csv", "spikes.csv"))
        write(exp, sc)
        with open(exp) as f, open(os.path.join(HERE, "jingle_bells.json")) as g:
            if f.read() != g.read():
                print("jingle_bells.json is not what make_jingle.py writes: run it again")
                return False
        psload.run_sim(psload.encode(psload.load_json(exp)), STEPS, out, psim, ["--inject", sc])
        return check(out)


def write(out, score_path):
    with open(out, "w") as f:
        json.dump(build(), f, indent=1)
        f.write("\n")
    rows = score()
    with open(score_path, "w") as f:
        f.write("step,x,y,pop,neuron\n")
        f.writelines(f"{t},{x},{y},{p},{n}\n" for t, x, y, p, n in rows)
    return rows


def rounds_arg(text):
    """--rounds: N or FIRST-LAST, within the run's rounds."""
    last = LESSONS + ALONE - 1
    parts = text.split("-")
    if not 1 <= len(parts) <= 2 or not all(p.isdigit() for p in parts):
        raise argparse.ArgumentTypeError(f"rounds are N or FIRST-LAST, for example 8-10 (not {text!r})")
    a, b = int(parts[0]), int(parts[-1])
    if not a <= b <= last:
        raise argparse.ArgumentTypeError(f"rounds go from 0 to {last}, the first no later than the last (not {text!r})")
    return a, b


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd")
    c = sub.add_parser("check", help="how each round of a run went")
    c.add_argument("spikes")
    w = sub.add_parser("wav", help="the bells as a sound file")
    w.add_argument("spikes")
    w.add_argument("-o", "--out", default="jingle_bells.wav")
    w.add_argument("--rounds", type=rounds_arg, help="N or FIRST-LAST, counting from 0 (taught: 0-7, alone: 8-10); default all")
    w.add_argument("--slow", type=float, default=16, help="how many times slower than the tile (default 16)")
    t = sub.add_parser("test", help="run the whole thing in psim and check it")
    t.add_argument("psim")
    ap.add_argument("--json", default=os.path.join(HERE, "jingle_bells.json"), help="the experiment to write")
    ap.add_argument("--score", default=os.path.join(HERE, "jingle_bells_score.csv"), help="the teacher's spikes to write")
    a = ap.parse_args()
    if a.cmd == "check":
        sys.exit(0 if check(a.spikes) else 1)
    if a.cmd == "test":
        sys.exit(0 if test(a.psim) else 1)
    if a.cmd == "wav":
        wav(a.spikes, a.out, a.rounds, a.slow)
        return
    rows = write(a.json, a.score)
    print(f"{a.json}; {a.score}: {len(rows)} notes over {LESSONS} rounds; run it for {STEPS} steps")


if __name__ == "__main__":
    main()
