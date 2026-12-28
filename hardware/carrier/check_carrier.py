#!/usr/bin/env python3
# SPDX-License-Identifier: CERN-OHL-P-2.0
# Copyright 2026 Lucas S. Hindman
"""
Check the carrier schematic from KiCad's own netlist (kicad-cli), against rules derived here
independently of gen_carrier.py:

  1. every pin is on the net gen_carrier.py intended (the drawing matches the table);
  2. each link: a node's DO/CO, through its series resistor, reaches the right receiver's DI/CI;
     inside the tile directly, at the edges through the connectors, simulated by joining two
     tiles (E of one to W of the next, N to S) with 1:1 ribbons, and one tile to itself (the
     2x2 torus of Phase 1);
  3. the controller pins match docs/08 §3.2 and every side channel and SWD line reaches its node;
  4. pull-downs on N/S/E inputs only, slot straps, SYNC fan-out, power feeds.

    python3 check_carrier.py [netlist]     (default: export one from carrier.kicad_sch)
"""
import json
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from kicad_gen import parse  # noqa: E402

fails = []


def check(cond, msg):
    if not cond:
        fails.append(msg)


def load_netlist(path):
    tree = parse(open(path).read())
    nets, comps = {}, {}
    for sec in tree[1:]:
        if isinstance(sec, list) and sec[0] == "components":
            for c in sec[1:]:
                ref = next(x[1] for x in c[1:] if isinstance(x, list) and x[0] == "ref")
                val = next((x[1] for x in c[1:] if isinstance(x, list) and x[0] == "value"), "")
                comps[ref] = val
        if isinstance(sec, list) and sec[0] == "nets":
            for n in sec[1:]:
                name = next(x[1] for x in n[1:] if isinstance(x, list) and x[0] == "name")
                nodes = set()
                for x in n[1:]:
                    if isinstance(x, list) and x[0] == "node":
                        ref = next(y[1] for y in x[1:] if isinstance(y, list) and y[0] == "ref")
                        pin = next(y[1] for y in x[1:] if isinstance(y, list) and y[0] == "pin")
                        nodes.add((ref, pin))
                nets[name.lstrip("/")] = nodes
    return nets, comps


def main():
    if len(sys.argv) > 1:
        path = sys.argv[1]
    else:
        path = os.path.join(tempfile.mkdtemp(), "carrier.net")
        subprocess.run(["kicad-cli", "sch", "export", "netlist", "-o", path, os.path.join(HERE, "carrier.kicad_sch")],
                       check=True, capture_output=True)
    nets, comps = load_netlist(path)
    pin_net = {p: n for n, ps in nets.items() for p in ps}

    # 1. the drawing matches the table
    want = json.load(open(os.path.join(HERE, "intended_nets.json")))
    for key, net in want.items():
        ref, pin = key.split(".", 1)
        if ref.startswith("#"):          # power flags are not in the netlist
            continue
        got = pin_net.get((ref, pin))
        got = None if got and got.startswith("unconnected") else got
        check(got == net, f"{ref}.{pin}: on {got}, intended {net}")

    def net_of(ref, pin):
        n = pin_net.get((ref, pin))
        return None if n is None or n.startswith("unconnected") else n

    def through_r(ref, pin):
        """the net on the far side of the 2-pin part(s) attached to this pin's net (series resistors)"""
        n = net_of(ref, pin)
        far = set()
        for (r, p) in nets.get(n, ()):
            if r.startswith("R") and r != ref:
                other = "2" if p == "1" else "1"
                far.add((r, net_of(r, other)))
        return far

    # 2. links -----------------------------------------------------------
    NODE_U = {(0, 0): "U1", (1, 0): "U2", (0, 1): "U3", (1, 1): "U4"}
    PINS = {"N": ("L5", "L6", "L7", "L8"), "S": ("L9", "L10", "L11", "L12"),
            "E": ("S5", "S6", "S7", "S8"), "W": ("S9", "S10", "S11", "S12")}
    STEP = {"N": (0, 1), "S": (0, -1), "E": (1, 0), "W": (-1, 0)}
    OPP = {"N": "S", "S": "N", "E": "W", "W": "E"}
    EDGE_J = {"N": "J8", "S": "J9", "E": "J10", "W": "J11"}

    def driven(n, port, k):           # the wire leaving node n's port signal k (0 DO, 1 CO)
        far = through_r(NODE_U[n], PINS[port][k])
        check(len(far) == 1, f"{n} {port} {'DO' if k == 0 else 'CO'}: expected one series resistor, found {far}")
        r, net = next(iter(far)) if far else (None, None)
        want_v = "33R"
        check(comps.get(r) == want_v, f"{n} {port}: series resistor {r} is {comps.get(r)}, expected {want_v}")
        return net

    def receiver_nets(n, port):
        return net_of(NODE_U[n], PINS[port][2]), net_of(NODE_U[n], PINS[port][3])

    # a tile graph: (tile, node) -> wire nets; tiles join through edge connector pins
    def edge_partner(edge):
        return {"E": "W", "W": "E", "N": "S", "S": "N"}[edge]

    def simulate(tiles_w, tiles_h):
        """Build tiles_w x tiles_h tiles joined into a torus by 1:1 ribbons; check every link."""
        W, H = 2 * tiles_w, 2 * tiles_h
        # union-find over (tile, net)
        parent = {}

        def find(a):
            parent.setdefault(a, a)
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        def union(a, b):
            parent[find(a)] = find(b)

        tiles = [(tx, ty) for tx in range(tiles_w) for ty in range(tiles_h)]
        for t in tiles:
            for edge, other in (("E", "W"), ("N", "S")):
                dx, dy = STEP[edge]
                nb = ((t[0] + dx) % tiles_w, (t[1] + dy) % tiles_h)
                for p in range(1, 21):
                    union((t, net_of(EDGE_J[edge], str(p))), (nb, net_of(EDGE_J[other], str(p))))
        for t in tiles:
            for n in NODE_U:
                gx, gy = 2 * t[0] + n[0], 2 * t[1] + n[1]
                for port in "NSEW":
                    dx, dy = STEP[port]
                    rx, ry = (gx + dx) % W, (gy + dy) % H
                    rt, rn = (rx // 2, ry // 2), (rx % 2, ry % 2)
                    for k, sig in ((0, "data"), (1, "clock")):
                        src = (t, driven(n, port, k))
                        dst = (rt, receiver_nets(rn, OPP[port])[k])
                        check(find(src) == find(dst),
                              f"{tiles_w}x{tiles_h} tiles: node ({gx},{gy}) {port} {sig} does not reach ({rx},{ry}) {OPP[port]}")
        # SYNC_BUS and CBUS are shared by all tiles; GND too
        roots = {find((t, "SYNC_BUS")) for t in tiles}
        check(len(roots) == 1, f"{tiles_w}x{tiles_h}: SYNC_BUS not shared by every tile")
        roots = {find((t, "CBUS")) for t in tiles}
        check(len(roots) == 1, f"{tiles_w}x{tiles_h}: CBUS not shared by every tile")

    for tw, th in ((1, 1), (2, 1), (1, 2), (2, 2), (4, 4)):
        simulate(tw, th)

    # edge connector: odd pins signals, even pins GND, every signal beside a ground in the ribbon
    for edge, j in EDGE_J.items():
        for p in range(2, 21, 2):
            check(net_of(j, str(p)) == "GND", f"{j} pin {p} is {net_of(j, str(p))}, expected GND")
        check(net_of(j, "17") == "SYNC_BUS", f"{j} pin 17 is not SYNC_BUS")
        check(net_of(j, "19") == "CBUS", f"{j} pin 19 is not CBUS")

    # pull-downs: 4.7k to GND on N/S/E receiver nets, none on W
    def pulldowns(net):
        return [r for (r, p) in nets.get(net, ()) if r.startswith("R") and comps.get(r) == "4.7k"
                and net_of(r, "2" if p == "1" else "1") == "GND"]
    for n in NODE_U:
        for port in "NSEW":
            for k, net in enumerate(receiver_nets(n, port)):
                pd = pulldowns(net)
                if port == "W":
                    check(not pd, f"{n} W input {net} has a pull-down {pd} (the Feather's I2C pull-ups are there)")
                else:
                    check(len(pd) == 1, f"{n} {port} input {net}: {len(pd)} pull-downs, expected 1")

    # slot straps: SX (L13, GPIO20) and SY (L16, GPIO8) via 4.7k to the node's own 3V (1) or GND (0)
    for n, u in NODE_U.items():
        for pin, bit in (("L13", n[0]), ("L16", n[1])):
            far = through_r(u, pin)
            check(len(far) == 1, f"{u}.{pin} strap: {far}")
            want_net = net_of(u, "L2") if bit else "GND"
            check(far and next(iter(far))[1] == want_net, f"{u}.{pin} strap goes to {far}, expected {want_net}")

    # 3. controller ------------------------------------------------------------
    C = "U5"
    side = {(0, 0): ("L15", "L14"), (1, 0): ("S5", "S10"), (0, 1): ("S8", "S7"), (1, 1): ("S6", "L13")}   # (TX, RX)
    for n, (tx, rx) in side.items():
        u = NODE_U[n]
        far = through_r(C, tx)
        check({x[1] for x in far} == {net_of(u, "L14")}, f"controller {tx} -> {n} RX: {far}")
        far = through_r(u, "L15")
        check({x[1] for x in far} == {net_of(C, rx)}, f"{n} TX -> controller {rx}: {far}")
    swdio = {(0, 0): "L11", (1, 0): "L12", (0, 1): "L9", (1, 1): "L10"}
    SWDJ = {(0, 0): "J4", (1, 0): "J5", (0, 1): "J6", (1, 1): "J7"}
    clk = through_r(C, "S9")
    for n, pin in swdio.items():
        far = through_r(C, pin)
        check({x[1] for x in far} == {net_of(SWDJ[n], "3")}, f"controller {pin} -> {n} SWDIO: {far}")
        check({x[1] for x in clk} == {net_of(SWDJ[n], "1")}, f"SWCLK -> {SWDJ[n]}")
        check(net_of(SWDJ[n], "2") == "GND", f"{SWDJ[n]} pin 2 not GND")
    check({x[1] for x in through_r(C, "S4")} == {"SYNC_BUS"}, "controller D13 -> SYNC_BUS")
    check({x[1] for x in through_r(C, "L8")} == {"CBUS"}, "controller A3 -> CBUS")
    check(net_of(C, "L16") == "NODE_PWR_EN", "controller PCS is not NODE_PWR_EN")
    check(net_of(C, "S3") == "VUSB_CTRL" and net_of(C, "S1") == "CTRL_BAT", "controller power pins")
    for n, u in NODE_U.items():
        check(net_of(u, "S2") is None and net_of(u, "S3") is None, f"{u}: EN and USB must be unconnected")
        check(net_of(u, "S1") == f"BAT_{n[0]}{n[1]}", f"{u}: BAT")
        # SYNC: node D13 <- 33R <- buffer output
        far = through_r(u, "S4")
        check(len(far) == 1 and comps.get(next(iter(far))[0]) == "33R", f"{u} D13 SYNC resistor: {far}")
    # power feeds
    for n, u in NODE_U.items():
        bat = net_of(u, "S1")
        fs = [r for (r, p) in nets.get(bat, ()) if r.startswith("F")]
        check(len(fs) == 1 and net_of(fs[0], "1") == "NODE_5V", f"{u} BAT feed: {fs}")
    check(net_of("F1", "1") == "VIN_OR" and net_of("F1", "2") == "CTRL_BAT", "F1: VIN_OR -> controller BAT")
    check(net_of("U9", "1") == "VIN_OR" and net_of("U9", "6") == "NODE_5V" and net_of("U9", "3") == "NODE_PWR_EN", "U9 node switch")
    check(net_of("U8", "1") == "EXT_D" and net_of("U8", "5") == "VIN_OR" and net_of("U8", "3") == "GND", "U8 OVP")
    check(net_of("D1", "2") == "EXT" and net_of("D1", "1") == "EXT_D", "D1: EXT -> EXT_D")
    check(net_of("D2", "2") == "VUSB_CTRL" and net_of("D2", "1") == "VIN_OR", "D2: USB -> VIN_OR")

    if fails:
        print(f"{len(fails)} problem(s):")
        for f in fails:
            print("  " + f)
        return 1
    n_pins = sum(len(v) for v in nets.values())
    print(f"OK: {len(comps)} parts, {len(nets)} nets, {n_pins} connections; links checked on 1x1, 2x1, 1x2, 2x2 and 4x4-tile tori")
    return 0


if __name__ == "__main__":
    sys.exit(main())
