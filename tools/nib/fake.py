# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""The host as the NIB (docs/24, milestone I2; docs/25, step P1): a live world on the real tile, with no
NIB board yet.

    python3 fake.py EXPERIMENT.json EVENTS.csv [--steps N] [--out DIR]
    python3 fake.py EXPERIMENT.json EVENTS.csv --sim          # the same in psim, no tile

EXPERIMENT.json has a world of type "live"; EVENTS.csv has rows step,channel,neuron: an event
on that NIB channel (an external population's "channel") for that neuron, due at that
step of the run. The host sends each one to the tile controller (`!nib ev`) when it is due, as
the NIB will over its own link, and the controller stamps it on arrival. Over USB the
arrival is a few steps late and jitters; the report says by how much. That is the host's
latency, not the NIB's (I3 measures that one).

When the run is over it writes, in DIR (default live_run/):
    log.txt        the controller's @ev, @out and @outn lines (docs/24 §7, docs/25)
    inject.csv     the @ev spikes as a psim --inject file
    hardware.csv   the spikes recorded on the tile
    psim.csv       psim's run from inject.csv
and compares the last two spike for spike, as psload compare does. A match means the run on
the tile is the run psim gets from its log, which is what I1 shows psim gets in its own loop.
It also checks the outputs' spikes the controller says it sent the NIB (@out: each with its channel and
neuron) against the recording: every spike of an output population, in the order of node, output and neuron,
but for what a node (32 a step) or the controller (what a step of its link carries: 28, fewer beside the step's
counts) leaves out, which @outn must then account for.

--board PORT sends the events through a real board on the controller's link (docs/25, step P3): a Feather with
firmware picospinn_nib, whose USB console is PORT. It also checks that the output spikes the board was given are the
ones the controller says it sent, and writes what the board printed to board_log.txt.

--sim runs psim --ctrl-env --nib-events instead of the tile (arrival exactly at the step due),
so the whole chain can be tried with no tile. On the tile it ran on 2026-12-23 (docs/06-test-log.md):
identical.
"""
import argparse
import os
import struct
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "loader"))
import psload  # noqa: E402
import livelog  # noqa: E402

LINE_MAX = 600                  # the controller's console takes lines up to 700 characters


def read_events(path):
    rows = []
    for line in open(path):
        f = line.strip().split(",")
        if len(f) == 3 and f[0].isdigit():
            rows.append((int(f[0]), int(f[1]), int(f[2])))
    rows.sort(key=lambda r: r[0])
    return rows


def nib_lines(batch, head="!nib ev"):
    """`!nib ev C N C N ...` lines for a batch of (channel, neuron), each under LINE_MAX (head: the command, which is
    `!ev` on a board's own console)."""
    out, cur = [], head
    for c, n in batch:
        pair = f" {c} {n}"
        if len(cur) + len(pair) > LINE_MAX:
            out.append(cur)
            cur = head
        cur += pair
    if cur != head:
        out.append(cur)
    return out


def drive(ctrl, events, t0, steps, log, done, board=None, board_log=None):
    """On the controller's console: send each event when it is due, keep every line it prints. With a board (its
    serial port, --board): the events go to the board's console instead, which sends them down its link, and what
    the board prints is kept too."""
    bbuf = b""                                  # (a board's line still arriving when this ends: board_tail)
    k, t_end = 0, t0 + steps / 1000 + 1.0
    while time.time() < t_end and not done.is_set():
        due = (time.time() - t0) * 1000
        batch = []
        while k < len(events) and events[k][0] <= due:
            batch.append(events[k][1:])
            k += 1
        if board is None:
            for line in nib_lines(batch):
                ctrl.send(line)
        else:
            for line in nib_lines(batch, "!ev"):
                board.write((line + "\n").encode())
            if board.in_waiting:
                bbuf += board.read(board.in_waiting)
                while b"\n" in bbuf:
                    raw, bbuf = bbuf.split(b"\n", 1)
                    board_log.append(raw.decode(errors="replace").strip())
        waiting = ctrl.s.in_waiting             # (only what has come: psload's lines() reads on until its time is up, and
        if waiting:                             #  a read of nothing waits for the port's timeout, 100 ms, while the
            ctrl.buf += ctrl.s.read(waiting)    #  events due meanwhile would go out late and together)
            while b"\n" in ctrl.buf:
                raw, ctrl.buf = ctrl.buf.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                if line.startswith("@"):
                    log.append(line)
                    if line.startswith("@wd end"):
                        done.set()
        else:
            time.sleep(0.0002)
    if k < len(events):
        print(f"warning: {len(events) - k} events were not sent before the run ended")
    if board_log is not None and bbuf:
        board_log.append(BoardTail(bbuf))


class BoardTail(bytes):
    """The part of a board's line that drive() had read when it ended: the rest comes with the last read."""


def run_tile(args, words, events, out):
    psload.need_serial()
    nodes = psload.find_nodes()
    root = next((b for i, b in nodes if i["root"]), None)
    if root is None:
        sys.exit("no root node found")
    ctrl = psload.open_controller()
    psload.send_blob_to_controller(ctrl, words)
    psload.do_load(root, words)
    r = root.ask(f"!start {args.delay}", ["@start"]).split()
    t0 = time.time() + args.delay / 1000        # step 0 of the run, near enough: stamps are on arrival anyway
    session, S = int(r[1]), int(r[2])
    print(ctrl.ask(f"!env start {S} {args.steps}", ["@env armed"])[1:])
    psload.wait_nodes(root, ("running",), session, 5 + args.delay / 1000)
    print(f"session {session} running from global step {S}; sending {len(events)} events ...")
    log, done = [], threading.Event()
    board, board_log = None, []
    if args.board:                              # a real NIB on the controller's link: the events go through it
        import serial
        board = serial.Serial(args.board, 115200, timeout=0.2)
        board.reset_input_buffer()
        board.write(b"!rate 0\n!echo 0\n!log 1\n")
    th = threading.Thread(target=drive, args=(ctrl, events, t0, args.steps, log, done, board, board_log))
    th.start()
    psload.record(nodes, args.delay / 1000 + args.steps / 1000 + 0.5, os.path.join(out, "hardware.csv"), start_step=S)
    th.join()
    if not done.is_set():                       # (every line up to its end: the last steps' @ev lines are the replay's too)
        ctrl.send("!env stop")
        for line in ctrl.lines(2.0):
            log.append(line)
            if line.startswith("@wd end"):
                break
    ctrl.send("!env status")
    log.extend(l for l in ctrl.lines(0.5) if l.startswith("@env"))
    ctrl.send("!nib link")
    log.extend(l for l in ctrl.lines(0.5) if l.startswith("@nib"))
    if board is not None:
        board.write(b"!log 0\n!st\n")
        time.sleep(0.5)
        tail = bytes(board_log.pop()) if board_log and isinstance(board_log[-1], BoardTail) else b""
        board_log.extend(l.strip() for l in (tail + board.read(board.in_waiting or 1)).decode(errors="replace").splitlines())
        board.close()
        with open(os.path.join(out, "board_log.txt"), "w") as f:
            f.writelines(l + "\n" for l in board_log)
        args.board_log = board_log
    return log


def run_sim(args, words, events, out):
    blob, ev, logf = (os.path.join(out, n) for n in ("blob.bin", "events.csv", "sim_log.txt"))
    open(blob, "wb").write(struct.pack(f"<{len(words)}I", *words))
    with open(ev, "w") as f:
        f.write("step,channel,neuron\n")
        f.writelines(f"{t},{c},{n}\n" for t, c, n in events)
    r = subprocess.run([psload.find_psim(args.psim), blob, str(args.steps), os.path.join(out, "hardware.csv"),
                        "--ctrl-env", "--nib-events", ev, "--ctrl-log", logf], capture_output=True, text=True)
    if r.returncode:
        sys.exit(r.stderr.strip())
    return open(logf).read().splitlines()




def check_outs(L, exp, recording, steps):
    """The @out and @outn lines against the recorded spikes of the world's output populations."""
    w = exp["dims"][0]
    pops = {p["name"]: p for p in exp["populations"]}
    chan = {(pops[name]["at"][0], pops[name]["at"][1], int(pops[name].get("pop", 0))): k
            for k, name in enumerate(exp["world"]["outputs"])}
    last = steps - 3 - int(exp["world"].get("latency_out", 2))     # the last step whose outputs the controller sends
    by_step = {}
    with open(recording) as f:
        next(f)
        for row in f:
            s, x, y, pop, n = map(int, row.split(","))
            if (x, y, pop) in chan and s <= last:
                by_step.setdefault(s, []).append((x + w * y, chan[(x, y, pop)], n))
    want, wantn = [], []
    for s in sorted(by_step):
        full = sorted(by_step[s])
        sent = livelog.sent_of_step(full)
        want.extend((s, ch, n) for _, ch, n in sent)
        if len(sent) < len(full):
            counts = {}
            for _, ch, _ in full:
                counts[ch] = counts.get(ch, 0) + 1
            wantn.append((s, len(full) - len(sent), counts))
    ok = L.outs == want and L.outn == wantn
    print(f"output spikes sent to the NIB: {len(L.outs)} on {len(by_step)} steps ({len(L.outn)} steps left some out): "
          + ("the recording's, each with its channel and neuron" if ok else "NOT what the tile recorded"))
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("json")
    ap.add_argument("events")
    ap.add_argument("--steps", type=int, default=10000)
    ap.add_argument("--delay", type=int, default=1000, help="ms from !start to step 0")
    ap.add_argument("--out", default="live_run")
    ap.add_argument("--psim", help="the psim binary (default: as psload finds it)")
    ap.add_argument("--sim", action="store_true", help="run in psim instead of on the tile")
    ap.add_argument("--board", metavar="PORT", help="a NIB's own USB console (firmware picospinn_nib, wired to the controller): "
                    "the events go to it (`!ev`) and down its link, not to the controller's console")
    args = ap.parse_args()
    if args.board and args.sim:
        ap.error("--board is for a run on the tile: psim has no board (leave out --sim)")

    exp = psload.load_json(args.json)
    if (exp.get("world") or {}).get("type") != "live":
        sys.exit(f"{args.json}: the world must be of type \"live\"")
    try:
        words = psload.encode(exp)
    except psload.ExperimentError as e:
        sys.exit(f"{args.json}: {e}")
    events = [e for e in read_events(args.events) if e[0] < args.steps]
    os.makedirs(args.out, exist_ok=True)

    lines = (run_sim if args.sim else run_tile)(args, words, events, args.out)
    with open(os.path.join(args.out, "log.txt"), "w") as f:
        f.writelines(l + "\n" for l in lines)
    L = livelog.parse(lines)
    inj = os.path.join(args.out, "inject.csv")
    livelog.write_inject(L, inj, w=exp["dims"][0])

    # how late each event went in: events with a population, in the order sent, against the stamps. An event is a
    # spike for every external population on its channel that has the neuron (env.c); the pairing by position holds
    # only when each has one and every one went in.
    ext = exp.get("external_populations", [])
    hits = [sum(1 for p in ext if p.get("channel", 0) == c and n < p["n"]) for t, c, n in events]
    sent = [t for (t, c, n), h in zip(events, hits) if h]
    print(f"{len(L.events)} of {sum(hits)} spikes went in ({len(sent)} events with a population, {len(events) - len(sent)} with none)")
    if len(L.events) == len(sent) == sum(hits) and sent:
        late = sorted(s - t for (s, *_), t in zip(L.events, sent))
        print(f"steps after due: min {late[0]}, median {late[len(late) // 2]}, max {late[-1]}")
    elif sent:
        print("steps after due: not measured (not every event went in once)")
    print(" ".join(l[1:] for l in L.other if l.startswith(("@wd end", "@env live"))))
    for l in L.other:
        if l.startswith(("@env nib", "@nib link")):
            print(l[1:])
    board_ok = True
    if getattr(args, "board_log", None) is not None:
        # what the board says it was given (its @out lines, steps counted from the controller's global step) against
        # what the controller says it sent
        B = livelog.parse(args.board_log)
        base = min((s for s, *_ in B.outs), default=0) - min((s for s, *_ in L.outs), default=0)
        got = [(s - base, c, n) for s, c, n in B.outs]
        board_ok = got == L.outs and bool(got)
        st = next((l for l in args.board_log if l.startswith("@st")), "")
        print(f"the board was given {len(got)} output spikes: " + ("the ones the controller sent" if board_ok else "NOT the ones the controller sent"))
        print(st[1:])
    outs_ok = check_outs(L, exp, os.path.join(args.out, "hardware.csv"), args.steps)

    sim = os.path.join(args.out, "psim.csv")
    psload.run_sim(words, args.steps, sim, args.psim, ["--inject", inj])
    # (the whole run: the recording begins before step 0 and ends after the last, on every node)
    return psload.compare(os.path.join(args.out, "hardware.csv"), sim, steps=args.steps) or (0 if outs_ok and board_ok else 1)


if __name__ == "__main__":
    sys.exit(main())
