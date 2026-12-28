#!/usr/bin/env python3
# SPDX-License-Identifier: CERN-OHL-P-2.0
# Copyright 2026 Lucas S. Hindman
"""
*** The board is now routed (2026-11-16, Freerouting in KiCad 9) and edited in KiCad. Running this
script overwrites carrier.kicad_pcb with the unrouted placement: write elsewhere first (OUT=...). ***

Place the carrier: writes carrier.kicad_pcb with every footprint placed and every pad on its net
(from intended_nets.json and parts.json, written by gen_carrier.py), a 4-layer stack-up with
ground planes on both inner layers, and the board outline. Routing is left to KiCad or an
autorouter. Run with KiCad's Python (import pcbnew):

    python3 gen_carrier.py && python3 gen_pcb.py

Layout (option A, 100 x 130 mm): the four nodes in a pinwheel, each turned 90 degrees from the
last with its USB end at the board edge, around a 28 mm square that holds the four SWD
connectors; an edge connector centred on each side, all with pin 1 toward the top-left so 1:1
ribbons join tiles; the controller and the power section in a strip along the bottom. Each node's
16 resistors and its fuse sit under it, between its socket rows; the controller's resistors and the
SYNC buffer under the controller.
"""
import json
import math
import os
import re
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
FP_DIRS = {"PicoSpinn": os.path.join(HERE, "..", "kicad", "PicoSpinn.pretty")}
STD = os.environ.get("KICAD_FOOTPRINT_DIR", "/usr/share/kicad/footprints")

W, H = 100.0, 130.0
C = (49.83, 49.83)                   # centre of the pinwheel
O = 12.0                             # pinwheel's top-left corner
FL, FW = 51.8, 23.86                 # Feather courtyard: length, width
F_MIN = (-6.85, -22.09)              # Feather courtyard corner in footprint coordinates

mm = pcbnew.FromMM


def V(x, y):
    return pcbnew.VECTOR2I(mm(x), mm(y))


def rot(x, y, deg):
    """footprint-local offset -> board offset for a footprint at orientation deg (KiCad: CCW, y down)"""
    a = math.radians(deg)
    return (x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a))


def about_c(x, y, k):
    """rotate a board point k quarter-turns clockwise about the pinwheel centre"""
    for _ in range(k % 4):
        dx, dy = x - C[0], y - C[1]
        x, y = C[0] - dy, C[1] + dx
    return x, y


def load_fp(fpid):
    lib, name = fpid.split(":", 1)
    path = FP_DIRS.get(lib, os.path.join(STD, f"{lib}.pretty"))
    fp = pcbnew.FootprintLoad(path, name)
    if fp is None:
        raise RuntimeError(f"footprint {fpid} not found in {path}")
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    return fp


NET_CLASSES = {
    "Default": {"clearance": 0.2, "track_width": 0.25, "via_diameter": 0.6, "via_drill": 0.3},
    "Power": {"clearance": 0.25, "track_width": 0.5, "via_diameter": 0.8, "via_drill": 0.4},
}
POWER_NETS = ["VIN_OR", "NODE_5V", "BAT_*", "EXT*", "VUSB_CTRL", "CTRL_BAT", "GND"]


def write_project():
    """net classes and board rules live in the project file (KiCad 7+)"""
    path = os.path.join(HERE, "carrier.kicad_pro")
    pro = json.load(open(path)) if os.path.exists(path) else {"meta": {"filename": "carrier.kicad_pro", "version": 1}}
    common = {"microvia_diameter": 0.3, "microvia_drill": 0.1, "diff_pair_width": 0.2, "diff_pair_gap": 0.25,
              "diff_pair_via_gap": 0.25, "bus_width": 12, "line_style": 0, "wire_width": 6,
              "pcb_color": "rgba(0, 0, 0, 0.000)", "schematic_color": "rgba(0, 0, 0, 0.000)"}
    pro["net_settings"] = {
        # KiCad 9's format (meta 4, a priority per class); KiCad 9 dropped the classes of the older form
        "meta": {"version": 4}, "net_colors": None, "netclass_assignments": None,
        "classes": [{"name": k, **common, **v, "priority": 2147483647 if k == "Default" else i}
                    for i, (k, v) in enumerate(NET_CLASSES.items())],
        "netclass_patterns": [{"netclass": "Power", "pattern": p} for p in POWER_NETS],
    }
    rules = pro.setdefault("board", {}).setdefault("design_settings", {}).setdefault("rules", {})
    rules.update({"min_clearance": 0.15, "min_track_width": 0.12, "min_via_diameter": 0.5,
                  "min_through_hole_diameter": 0.3, "min_copper_edge_clearance": 0.3, "min_hole_to_hole": 0.25})
    with open(path, "w") as f:
        json.dump(pro, f, indent=2)
        f.write("\n")


def fanout_vias(board, gnd, via_d=0.6, drill=0.3, clear=0.25):
    """Place a GND via next to each SMD GND pad, on the first side where it clears every other pad,
    and join them with a short 0.4 mm track."""
    pads = [p for fp in board.GetFootprints() for p in fp.Pads()]
    boxes = []
    for p in pads:
        bb = p.GetBoundingBox()
        boxes.append((p, pcbnew.ToMM(bb.GetLeft()), pcbnew.ToMM(bb.GetTop()), pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom())))
    placed = []

    def free(x, y, me):
        r = via_d / 2 + clear
        for p, l, t, rr, b in boxes:
            if p is me:
                continue
            dx = max(l - x, 0, x - rr)
            dy = max(t - y, 0, y - b)
            if (dx * dx + dy * dy) ** 0.5 < r:
                return False
        for vx, vy in placed:
            if ((vx - x) ** 2 + (vy - y) ** 2) ** 0.5 < via_d + clear:
                return False
        return 1.0 < x < W - 1.0 and 1.0 < y < H - 1.0
    n = 0
    for fp in board.GetFootprints():
        c = fp.GetPosition()
        cx, cy = pcbnew.ToMM(c.x), pcbnew.ToMM(c.y)
        for p in fp.Pads():
            if p.GetNetname() != "GND" or p.GetAttribute() != pcbnew.PAD_ATTRIB_SMD:
                continue
            q = p.GetPosition()
            px, py = pcbnew.ToMM(q.x), pcbnew.ToMM(q.y)
            dx, dy = px - cx, py - cy
            d = (dx * dx + dy * dy) ** 0.5 or 1.0
            ux, uy = dx / d, dy / d                         # outward from the part
            sx = pcbnew.ToMM(p.GetBoundingBox().GetWidth()) / 2
            sy = pcbnew.ToMM(p.GetBoundingBox().GetHeight()) / 2
            reach = abs(ux) * sx + abs(uy) * sy
            cands = [(px + ux * (reach + 0.9), py + uy * (reach + 0.9))]
            for k in (1.6, 2.2, 2.8):
                cands += [(px - uy * k, py + ux * k), (px + uy * k, py - ux * k)]
            cands += [(px + ux * (reach + 1.6), py + uy * (reach + 1.6))]
            for vx, vy in cands:
                if free(vx, vy, p):
                    v = pcbnew.PCB_VIA(board)
                    v.SetPosition(V(vx, vy))
                    v.SetWidth(mm(via_d))
                    v.SetDrill(mm(drill))
                    v.SetNet(gnd)
                    v.SetLocked(True)              # locked: exported to the router as fixed wiring
                    board.Add(v)
                    t = pcbnew.PCB_TRACK(board)
                    t.SetStart(V(px, py))
                    t.SetEnd(V(vx, vy))
                    t.SetWidth(mm(0.4))
                    t.SetLayer(pcbnew.F_Cu)
                    t.SetNet(gnd)
                    t.SetLocked(True)
                    board.Add(t)
                    placed.append((vx, vy))
                    n += 1
                    break
            else:
                print(f"  no room for a GND via at {fp.GetReference()} pad {p.GetNumber()}")
    print(f"  {n} GND fan-out vias")


def main():
    parts = json.load(open(os.path.join(HERE, "parts.json")))
    pinnets = json.load(open(os.path.join(HERE, "intended_nets.json")))
    nets_of = {}                                       # ref -> {pin: net}
    for key, net in pinnets.items():
        ref, pin = key.split(".", 1)
        nets_of.setdefault(ref, {})[pin] = net

    board = pcbnew.BOARD()
    board.SetCopperLayerCount(4)
    # inner layers are planes ("power"): KiCad exports them to an autorouter as planes, so no signal
    # is routed there (the first Freerouting run, with them as signal layers, cut them to islands)
    board.SetLayerType(pcbnew.In1_Cu, pcbnew.LT_POWER)
    board.SetLayerType(pcbnew.In2_Cu, pcbnew.LT_POWER)
    netinfo = {}
    for net in sorted(set(pinnets.values())):
        ni = pcbnew.NETINFO_ITEM(board, net)
        board.Add(ni)
        netinfo[net] = ni

    fps = {}
    for ref, p in parts.items():
        fp = load_fp(p["footprint"])
        fp.SetReference(ref)
        fp.SetValue(p["value"])
        for pad in fp.Pads():
            net = nets_of.get(ref, {}).get(pad.GetNumber())
            if net:
                pad.SetNet(netinfo[net])
        board.Add(fp)
        fps[ref] = fp

    def place(ref, x, y, deg=0.0):
        fp = fps[ref]
        fp.SetOrientationDegrees(deg)
        fp.SetPosition(V(x, y))

    # ------------------------------------------------ the four nodes: a pinwheel
    # (node, ref, orientation): top-left (0,1) at 0 deg, then clockwise around the centre
    NODES = [((0, 1), "U3", 0), ((1, 1), "U4", 270), ((1, 0), "U2", 180), ((0, 0), "U1", 90)]
    top_pos = (O - F_MIN[0], O - F_MIN[1])              # the 0-degree node's footprint origin
    node_frame = {}
    for k, (n, ref, deg) in enumerate(NODES):
        x, y = about_c(*top_pos, k)
        place(ref, x, y, deg)
        node_frame[ref] = (x, y, deg)
    ctrl_frame = (1.5 - F_MIN[0], 126.0, 0)              # controller: USB at the left edge, bottom strip
    place("U5", *ctrl_frame)
    node_frame["U5"] = ctrl_frame

    def at_local(ref, lx, ly, extra=0.0):
        x0, y0, deg = node_frame[ref]
        dx, dy = rot(lx, ly, deg)
        return x0 + dx, y0 + dy, (deg + extra) % 360

    # ------------------------------------------------ who owns each resistor
    feather_pins = {u: nets_of[u] for u in ("U1", "U2", "U3", "U4", "U5")}
    pin_owner = {}
    for u, pins in feather_pins.items():
        for pin, net in pins.items():
            if net not in ("GND", "+3V3") and not net.endswith("_3V3"):
                pin_owner.setdefault(net, set()).add(u)
    node_u = {"00": "U1", "10": "U2", "01": "U3", "11": "U4"}

    def owner(ref):
        a, b = nets_of[ref]["1"], nets_of[ref]["2"]
        for net in (a, b):
            m = re.match(r"n(\d\d)_", net)
            if m:
                return node_u[m.group(1)]
        if any(net.startswith(("c_", "SYNC_Y_", "SYNC_BUS", "CBUS", "NODE_PWR_EN")) for net in (a, b)):
            return "U5"
        for net in (a, b):                              # a pull-down: the node that receives on it
            if net in pin_owner and len(pin_owner[net]) == 1 and next(iter(pin_owner[net])) != "U5":
                return next(iter(pin_owner[net]))
        return "power"

    groups = {}
    for ref in parts:
        if ref.startswith("R"):
            groups.setdefault(owner(ref), []).append(ref)

    def refnum(r):
        return int(re.sub(r"\D", "", r))

    # under each Feather: three rows of resistors between the socket rows
    ROWS = (-4.8, -9.6, -14.4)

    def slots(skip=lambda x, y: False):
        for ly in ROWS:
            for i in range(10):
                lx = 2.5 + 3.9 * i
                if not skip(lx, ly):
                    yield lx, ly

    for u in ("U1", "U2", "U3", "U4"):
        it = slots()
        for ref in sorted(groups.get(u, []), key=refnum):
            lx, ly = next(it)
            place(ref, *at_local(u, lx, ly, 90))
        bat_fuse = [f for f in parts if f.startswith("F") and nets_of[f].get("2", "").startswith("BAT_")
                    and node_u[nets_of[f]["2"][-2:]] == u][0]
        place(bat_fuse, *at_local(u, 3.0, -17.8, 0))

    # controller: SYNC buffer (SOIC-14) and its capacitor at the far end, resistors in the rest
    place("U6", *at_local("U5", 33.0, -9.6, 0))
    place("C1", *at_local("U5", 33.0, -15.6, 0))
    it = slots(skip=lambda x, y: x > 26.5)
    for ref in sorted(groups.get("U5", []), key=refnum):
        lx, ly = next(it)
        place(ref, *at_local("U5", lx, ly, 90))

    # ------------------------------------------------ SWD connectors around the centre square
    swd_ref = {"U3": "J6", "U4": "J7", "U2": "J5", "U1": "J4"}
    for k, (n, ref, deg) in enumerate(NODES):
        x, y = about_c(47.0, 38.5, k)
        place(swd_ref[ref], x, y, deg)

    # ------------------------------------------------ edge connectors (pin 1 top / left; same on opposite edges)
    cy = C[1] - 11.43
    place("J11", 5.25, cy, 0)          # W
    place("J10", 93.25, cy, 0)         # E
    place("J8", C[0] - 11.43, 6.75, 90)    # N
    place("J9", C[0] - 11.43, 94.25, 90)   # S

    # ------------------------------------------------ mounting holes, APP header
    for ref, (x, y) in zip(("H1", "H2", "H3", "H4"), ((4, 4), (96, 4), (4, 98), (96, 98))):
        place(ref, x, y)
    place("J3", 6.0, 71.0, 0)

    # ------------------------------------------------ power section (bottom strip, right of the controller)
    place("U7", 95.46, 108.5, 180)     # #5807: USB-C at the bottom edge
    for ref, x in zip(("D3", "D4", "D5"), (56.5, 62.0, 67.5)):   # OVP, FAULT, NODES ON
        place(ref, x, 104.0, 0)
    place("D2", 59.5, 109.3, 0)        # USB -> VIN_OR
    place("U9", 68.0, 109.3, 0)        # TPS2553
    place("C5", 72.3, 109.3, 90)       # 100n at U9
    place("D1", 59.5, 114.3, 0)        # EXT -> EXT_D
    place("U8", 68.0, 114.3, 0)        # NCP361
    place("C2", 72.3, 114.3, 90)       # EXT_D 1u
    place("C3", 75.3, 114.3, 90)       # VIN_OR 1u
    place("J2", 56.5, 118.8, 90)       # SEL, horizontal: BENCH | EXT | PD
    place("F1", 66.5, 119.3, 0)        # controller BAT
    place("C4", 72.3, 119.3, 90)       # VIN_OR 10u
    place("C6", 75.3, 119.3, 90)       # NODE_5V 10u
    place("J1", 56.5, 125.4, 0)        # bench input at the bottom edge
    pw = sorted(groups.get("power", []), key=refnum)
    for ref, (x, y) in zip(pw, ((64.0, 125.0), (67.0, 125.0), (70.0, 125.0), (73.0, 125.0), (76.0, 125.0))):
        place(ref, x, y, 90)

    # ------------------------------------------------ outline, planes, text
    def seg(a, b):
        s = pcbnew.PCB_SHAPE(board)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(mm(0.1))
        s.SetStart(V(*a))
        s.SetEnd(V(*b))
        board.Add(s)
    pts = [(0, 0), (W, 0), (W, H), (0, H)]
    for a, b in zip(pts, pts[1:] + pts[:1]):
        seg(a, b)

    gnd = netinfo["GND"]
    # ground planes on both inner layers; add GND pours on the outer layers after routing, in
    # KiCad, so they fill around the tracks (and an autorouter sees routing layers, not planes)
    for layer in (pcbnew.In1_Cu, pcbnew.In2_Cu):
        z = pcbnew.ZONE(board)
        z.SetLayer(layer)
        z.SetNetCode(gnd.GetNetCode())
        z.SetLocalClearance(mm(0.3))
        z.SetMinThickness(mm(0.25))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        z.SetAssignedPriority(0)
        o = z.Outline()
        o.NewOutline()
        for x, y in ((0.5, 0.5), (W - 0.5, 0.5), (W - 0.5, H - 0.5), (0.5, H - 0.5)):
            o.Append(mm(x), mm(y))
        board.Add(z)

    def silk(txt, x, y, size=1.2, deg=0):
        t = pcbnew.PCB_TEXT(board)
        t.SetText(txt)
        t.SetPosition(V(x, y))
        t.SetLayer(pcbnew.F_SilkS)
        t.SetTextSize(V(size, size))
        t.SetTextThickness(mm(size * 0.15))
        t.SetTextAngleDegrees(deg)
        board.Add(t)
    silk("N", C[0] + 22, 6.75, 2.0)
    silk("S", C[0] + 22, 94.0, 2.0)
    silk("W", 6.0, C[1] + 22, 2.0)
    silk("E", 94.0, C[1] + 22, 2.0)
    for (n, ref, deg), corner in zip(NODES, ((16, 33), (84.5, 16), (84, 85), (15.5, 84.5))):
        silk(f"({n[0]},{n[1]})", corner[0], corner[1], 1.5)
    silk("PicoSpinn tile carrier", 14, 101.2, 1.2)
    silk("CUT CHG ON EVERY FEATHER", 14, 102.9, 0.8)
    silk("BENCH  PD", 59.0, 120.9, 0.8)
    for t, x in (("OVP", 56.5), ("FAULT", 62.0), ("ON", 67.5)):
        silk(t, x, 101.2, 0.8)
    silk("APP: 3V3 GND A0 A1 A2 SCL SDA", 9.0, 80.0, 0.8, 90)

    # ------------------------------------------------ GND fan-out: a via beside every surface-mount GND
    # pad, so it reaches the inner planes (the autorouter does not add these: the second run left
    # 44 SMD ground pads unconnected)
    fanout_vias(board, gnd)

    out = os.environ.get("OUT", os.path.join(HERE, "carrier.kicad_pcb"))
    pcbnew.SaveBoard(out, board)
    # fill the planes on a freshly loaded copy (filling the board built here crashes KiCad 7's
    # Python module: its connectivity is not set up until the board is loaded)
    b2 = pcbnew.LoadBoard(out)
    b2.BuildConnectivity()
    pcbnew.ZONE_FILLER(b2).Fill(b2.Zones())
    pcbnew.SaveBoard(out, b2)
    write_project()                    # after SaveBoard, which rewrites the project file with defaults
    print(f"carrier.kicad_pcb: {len(fps)} footprints, {len(netinfo)} nets, {W:g} x {H:g} mm, 4 layers")


if __name__ == "__main__":
    sys.exit(main())
