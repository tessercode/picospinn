#!/usr/bin/env python3
# SPDX-License-Identifier: CERN-OHL-P-2.0
# Copyright 2026 Lucas S. Hindman
"""
PicoSpinn Phase 2 tile carrier: the schematic, generated from one netlist table.

    python3 gen_carrier.py            writes carrier.kicad_sch (+ project and library tables)
    python3 check_carrier.py          exports the netlist with kicad-cli and checks every net

Design references: docs/02 §4.2-4.4 and §7 (pin map, links, pull-downs, edge connectors),
docs/03 Phase 2, docs/08 §3.2 (controller pin map), hardware/kicad/README.md (SWD, power path).
Decisions of 2026-11-16: hand-solderable parts only; the edge connector's old RESET_ALL pin is now
CBUS (controller-to-controller bus); slot pins SX (GPIO20, MISO) and SY (GPIO8, PCS) are strapped.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from kicad_gen import Schematic  # noqa: E402

PICO_LIB = os.path.join(HERE, "..", "kicad", "PicoSpinn.kicad_sym")

# ---------------------------------------------------------------- footprints
FP_R = "Resistor_SMD:R_0805_2012Metric_Pad1.20x1.40mm_HandSolder"
FP_C = "Capacitor_SMD:C_0805_2012Metric_Pad1.18x1.45mm_HandSolder"
FP_F = "Fuse:Fuse_1206_3216Metric_Pad1.42x1.75mm_HandSolder"
FP_D = "Diode_SMD:D_SMA_Handsoldering"
FP_LED = "LED_THT:LED_D3.0mm"
FP_IDC = "Connector_IDC:IDC-Header_2x10_P2.54mm_Vertical"
FP_DIP14 = "Package_SO:SOIC-14_3.9x8.7mm_P1.27mm"
FP_HOLE = "MountingHole:MountingHole_3.2mm_M3"

# ---------------------------------------------------------------- the tile
NODES = [(0, 0), (1, 0), (0, 1), (1, 1)]          # U1..U4, in this order everywhere
TAG = {n: f"{n[0]}{n[1]}" for n in NODES}

# Feather pins (PicoSpinn:Feather_RP2350): L1..L16 long header from the USB end, S1..S12 short
PORT_PINS = {   # port: (DO, CO, DI, CI)   docs/02 §4.2
    "N": ("L5", "L6", "L7", "L8"),        # A0 A1 A2 A3
    "S": ("L9", "L10", "L11", "L12"),     # D24 D25 SCK MOSI
    "E": ("S5", "S6", "S7", "S8"),        # D12 D11 D10 D9
    "W": ("S9", "S10", "S11", "S12"),     # D6 D5 SCL SDA
}
OPP = {"N": "S", "S": "N", "E": "W", "W": "E"}


def neighbour(n, port):
    """The node on the other end of a port inside the tile, or ('edge', edge, link)."""
    x, y = n
    if port == "E":
        return (1, y) if x == 0 else ("edge", "E", y)
    if port == "W":
        return (0, y) if x == 1 else ("edge", "W", y)
    if port == "N":
        return (x, 1) if y == 0 else ("edge", "N", x)
    return (x, 0) if y == 1 else ("edge", "S", x)


def out_net(n, port, sig):          # the wire a node drives, after its series resistor
    return f"{TAG[n]}{port}_{sig}"


def in_net(n, port, sig):           # the wire a node receives on
    nb = neighbour(n, port)
    if nb[0] == "edge":
        return f"{nb[1]}{nb[2]}_IN_{sig}"
    return out_net(nb, OPP[port], sig)


# Edge connectors, 2x10 IDC: odd pins signals, even pins GND (every ribbon signal beside a ground).
# E and N list outgoing signals first, W and S incoming first, so one 1:1 ribbon joins E to W (and
# N to S) of the next tile. Pin 17 SYNC_BUS, pin 19 CBUS.
def edge_pins(edge):
    first_out = edge in ("E", "N")
    driver = {"E": lambda k: (1, k), "W": lambda k: (0, k), "N": lambda k: (k, 1), "S": lambda k: (k, 0)}[edge]
    pins = {}
    for k in (0, 1):
        n = driver(k)
        outs = [out_net(n, edge, "D"), out_net(n, edge, "C")]
        ins = [f"{edge}{k}_IN_D", f"{edge}{k}_IN_C"]
        seq = outs + ins if first_out else ins + outs
        for i, net in enumerate(seq):
            pins[str(1 + 2 * (4 * k + i))] = net
    pins["17"] = "SYNC_BUS"
    pins["19"] = "CBUS"
    for p in range(2, 21, 2):
        pins[str(p)] = "GND"
    return pins


def build():
    s = Schematic("carrier", "PicoSpinn tile carrier (Phase 2)", paper="A1", libfiles={"PicoSpinn": PICO_LIB})
    R = iter(range(1, 200))
    C = iter(range(1, 50))

    def res(x, y, a, b, value, fp=FP_R):
        ref = f"R{next(R)}"
        s.place(ref, "Device:R", x, y, {"1": a, "2": b}, value=value, footprint=fp)
        return ref

    def cap(x, y, a, b, value):
        s.place(f"C{next(C)}", "Device:C", x, y, {"1": a, "2": b}, value=value, footprint=FP_C)

    # ------------------------------------------------ the four nodes
    s.text("NODES: Feather RP2350 #6000 in sockets. Series resistors at every driver (33R on DO and CO: Phase 1 found crosstalk on unterminated data wires), "
           "4.7k pull-downs on N/S/E inputs (W has the Feather's I2C pull-ups), slot straps SX=GPIO20 SY=GPIO8", 20, 20)
    for i, n in enumerate(NODES):
        x0 = 60 + 112 * i
        t = TAG[n]
        nets = {}
        for port, (do, co, di, ci) in PORT_PINS.items():
            nets[do] = f"n{t}_{port}_DO"
            nets[co] = f"n{t}_{port}_CO"
            nets[di] = in_net(n, port, "D")
            nets[ci] = in_net(n, port, "C")
        nets.update({"L1": None, "L2": f"n{t}_3V3", "L3": f"n{t}_3V3", "L4": "GND",
                     "L13": f"n{t}_SX", "L14": f"n{t}_RX", "L15": f"n{t}_TX", "L16": f"n{t}_SY",
                     "S1": f"BAT_{t}", "S2": None, "S3": None, "S4": f"SYNC_{t}"})
        s.text(f"U{i + 1}: node ({n[0]},{n[1]})", x0 - 20, 40, 2.0)
        s.place(f"U{i + 1}", "PicoSpinn:Feather_RP2350", x0, 70, nets, value=f"Feather RP2350 node ({n[0]},{n[1]})")
        # series resistors: 33R on DO and CO
        for k, port in enumerate("NSEW"):
            res(x0 - 38 + 19 * k, 120, f"n{t}_{port}_DO", out_net(n, port, "D"), "33R")
            res(x0 - 28.5 + 19 * k, 120, f"n{t}_{port}_CO", out_net(n, port, "C"), "33R")
        # pull-downs on N, S, E inputs
        for k, (port, sig) in enumerate([(p, q) for p in "NSE" for q in "DC"]):
            res(x0 - 38 + 12.7 * k, 150, in_net(n, port, sig), "GND", "4.7k")
        # slot straps (4.7k: erratum E9 wants a strong external pull)
        res(x0 + 40, 150, f"n{t}_SX", f"n{t}_3V3" if n[0] else "GND", "4.7k")
        res(x0 + 52.7, 150, f"n{t}_SY", f"n{t}_3V3" if n[1] else "GND", "4.7k")

    # ------------------------------------------------ the controller
    xc = 560
    s.text("CONTROLLER: Feather RP2350 #6000 (docs/08 §3.2). 100R at every driving end", xc - 40, 20)
    ctrl = {
        "L1": None, "L2": "+3V3", "L3": "+3V3", "L4": "GND",
        "L5": "APP_A0", "L6": "APP_A1", "L7": "APP_A2", "L8": "c_CBUS",
        "L9": "c_SWDIO_01", "L10": "c_SWDIO_11", "L11": "c_SWDIO_00", "L12": "c_SWDIO_10",
        "L13": "c_RX_11", "L14": "c_RX_00", "L15": "c_TX_00", "L16": "NODE_PWR_EN",
        "S1": "CTRL_BAT", "S2": None, "S3": "VUSB_CTRL", "S4": "c_SYNC",
        "S5": "c_TX_10", "S6": "c_TX_11", "S7": "c_RX_01", "S8": "c_TX_01",
        "S9": "c_SWCLK", "S10": "c_RX_10", "S11": "APP_SCL", "S12": "APP_SDA",
    }
    s.place("U5", "PicoSpinn:Feather_RP2350", xc, 70, ctrl, value="Feather RP2350 tile controller")
    # side channels: controller TX -> 100R -> node RX; node TX -> 100R (at the node) -> controller RX
    for k, n in enumerate(NODES):
        t = TAG[n]
        res(xc - 50 + 12.7 * k, 120, f"c_TX_{t}", f"n{t}_RX", "100R")
        res(xc - 50 + 12.7 * k, 150, f"n{t}_TX", f"c_RX_{t}", "100R")
    # SWD: one SWCLK resistor, star to the four connectors; SWDIO per node
    res(xc + 2, 120, "c_SWCLK", "SWCLK", "100R")
    for k, n in enumerate(NODES):
        res(xc + 14.7 + 12.7 * k, 120, f"c_SWDIO_{TAG[n]}", f"SWDIO_{TAG[n]}", "100R")
    # SYNC: controller -> 100R -> SYNC_BUS (edges, buffer); 100k keeps an undriven bus low
    res(xc + 2, 150, "c_SYNC", "SYNC_BUS", "100R")
    res(xc + 14.7, 150, "SYNC_BUS", "GND", "100k")
    # CBUS: open-drain shared line through every tile; 4.7k pull-up per tile
    res(xc + 27.4, 150, "c_CBUS", "CBUS", "100R")
    res(xc + 40.1, 150, "CBUS", "+3V3", "4.7k")
    # NODE_PWR_EN pull-up: nodes on by default; the controller pulls PCS low to power-cycle them
    res(xc + 52.8, 150, "NODE_PWR_EN", "+3V3", "10k")

    # ------------------------------------------------ SYNC buffer, gated by NODE_PWR_EN
    s.text("SYNC fan-out: 74HC126 (OE active high = NODE_PWR_EN), 33R per node; outputs are Hi-Z while the nodes are off", 20, 190)
    for u in range(4):
        n = NODES[u]
        oe, a, yp = [("1", "2", "3"), ("4", "5", "6"), ("10", "9", "8"), ("13", "12", "11")][u]
        s.place("U6", "74xx:74LS126", 40 + 45 * u, 215, {oe: "NODE_PWR_EN", a: "SYNC_BUS", yp: f"SYNC_Y_{TAG[n]}"},
                value="74HC126", footprint=FP_DIP14, unit=u + 1)
        res(40 + 45 * u + 20, 215, f"SYNC_Y_{TAG[n]}", f"SYNC_{TAG[n]}", "33R")
    s.place("U6", "74xx:74LS126", 220, 215, {"14": "+3V3", "7": "GND"}, value="74HC126", footprint=FP_DIP14, unit=5)
    cap(235, 215, "+3V3", "GND", "100n")

    # ------------------------------------------------ SWD connectors
    s.text("SWD to each node (cable to the Feather's JST SH): 1 SWCLK, 2 GND, 3 SWDIO", 280, 190)
    for k, n in enumerate(NODES):
        s.place(f"J{4 + k}", "PicoSpinn:Feather_SWD", 300 + 40 * k, 215,
                {"1": "SWCLK", "2": "GND", "3": f"SWDIO_{TAG[n]}"}, value=f"SWD ({n[0]},{n[1]})")

    # ------------------------------------------------ edge connectors
    s.text("EDGE CONNECTORS (frozen 2026-11-16): 2x10 IDC, odd pins signals, even pins GND; 17 SYNC_BUS, 19 CBUS. "
           "E/N list outgoing first, W/S incoming first: one 1:1 ribbon joins E to W, N to S", 20, 250)
    for k, (edge, ref) in enumerate([("N", "J8"), ("S", "J9"), ("E", "J10"), ("W", "J11")]):
        s.place(ref, "Connector_Generic:Conn_02x10_Odd_Even", 60 + 120 * k, 290, edge_pins(edge),
                value=f"Edge {edge}", footprint=FP_IDC)

    # ------------------------------------------------ application header
    s.place("J3", "Connector_Generic:Conn_01x07", 560, 290,
            {"1": "+3V3", "2": "GND", "3": "APP_A0", "4": "APP_A1", "5": "APP_A2", "6": "APP_SCL", "7": "APP_SDA"},
            value="APP: 3V3 GND A0 A1 A2 SCL SDA", footprint="Connector_PinHeader_2.54mm:PinHeader_1x07_P2.54mm_Vertical")

    # ------------------------------------------------ power
    s.text("POWER (hardware/kicad/README.md §2): host USB via the controller, or bench / USB-C PD (SEL jumper); "
           "Schottky OR; OVP 5.675 V on the external path; TPS2553 soft-start switch to the nodes (ILIM ~0.4 A)", 20, 325)
    y = 410
    s.place("J1", "PicoSpinn:Bench_5V_In", 40, y, {"1": "GND", "2": "EXT_BENCH"}, value="BENCH 5V")
    s.place("U7", "PicoSpinn:Adafruit_5807_HUSB238", 40, y + 40,
            {"1": None, "2": None, "3": "EXT_PD", "5": "GND", "6": None, "7": None}, value="Adafruit #5807 (5V jumper)")
    s.place("J2", "Connector_Generic:Conn_01x03", 100, y,
            {"1": "EXT_BENCH", "2": "EXT", "3": "EXT_PD"}, value="SEL: BENCH | PD",
            footprint="Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical")
    s.place("D1", "Device:D_Schottky", 145, y, {"2": "EXT", "1": "EXT_D"}, value="SS14", footprint=FP_D)
    cap(165, y + 10, "EXT_D", "GND", "1u")
    s.place("U8", "Power_Protection:NCP361SN", 200, y,
            {"1": "EXT_D", "2": "GND", "3": "GND", "4": "OVP_FLAG", "5": "VIN_OR"}, value="NCP361SNT1G")
    res(235, y - 40, "VIN_OR", "OVP_LED_A", "2.2k")
    s.place("D3", "PicoSpinn:LED", 255, y - 50, {"2": "OVP_LED_A", "1": "OVP_FLAG"}, value="red OVP", footprint=FP_LED)
    s.place("D2", "Device:D_Schottky", 145, y + 40, {"2": "VUSB_CTRL", "1": "VIN_OR"}, value="SS14", footprint=FP_D)
    cap(235, y + 15, "VIN_OR", "GND", "1u")
    cap(250, y + 15, "VIN_OR", "GND", "10u")
    s.place("F1", "Device:Polyfuse", 275, y + 15, {"1": "VIN_OR", "2": "CTRL_BAT"}, value="0.5A hold", footprint=FP_F)
    # node switch
    s.place("U9", "PicoSpinn:TPS2553DBV", 330, y,
            {"1": "VIN_OR", "2": "GND", "3": "NODE_PWR_EN", "6": "NODE_5V", "4": "NODE_FAULT", "5": "ILIM"},
            value="TPS2553DBVR")
    cap(300, y + 20, "VIN_OR", "GND", "100n")
    res(360, y + 20, "ILIM", "GND", "68k")
    res(375, y - 40, "VIN_OR", "FAULT_LED_A", "1k")
    s.place("D4", "PicoSpinn:LED", 395, y - 50, {"2": "FAULT_LED_A", "1": "NODE_FAULT"}, value="red FAULT", footprint=FP_LED)
    cap(375, y + 20, "NODE_5V", "GND", "10u")
    res(390, y + 20, "NODE_5V", "PWR_LED_A", "2.2k")
    s.place("D5", "PicoSpinn:LED", 410, y + 35, {"2": "PWR_LED_A", "1": "GND"}, value="green NODES ON", footprint=FP_LED)
    # per-node feeds: polyfuse (or a 0R link) from NODE_5V to each socket's BAT
    for k, n in enumerate(NODES):
        s.place(f"F{2 + k}", "Device:Polyfuse", 440 + 15 * k, y + 15, {"1": "NODE_5V", "2": f"BAT_{TAG[n]}"},
                value="0.5A hold or 0R", footprint=FP_F)
    # power flags for ERC: nets fed only by connectors or passive parts
    for k, net in enumerate(["GND", "+3V3", "EXT_D"]):
        s.place(f"#FLG{k + 1}", "power:PWR_FLAG", 530 + 15 * k, y, {"1": net}, value="PWR_FLAG")
    for k in range(4):
        s.place(f"H{k + 1}", "Mechanical:MountingHole", 600 + 12 * k, y, {}, value="M3", footprint=FP_HOLE)
    return s


def write_project():
    pro = os.path.join(HERE, "carrier.kicad_pro")
    if not os.path.exists(pro):
        with open(pro, "w") as f:
            f.write('{\n  "meta": {\n    "filename": "carrier.kicad_pro",\n    "version": 1\n  }\n}\n')
    with open(os.path.join(HERE, "sym-lib-table"), "w") as f:
        f.write('(sym_lib_table\n  (lib (name "PicoSpinn")(type "KiCad")(uri "${KIPRJMOD}/../kicad/PicoSpinn.kicad_sym")(options "")(descr "PicoSpinn carrier parts"))\n)\n')
    with open(os.path.join(HERE, "fp-lib-table"), "w") as f:
        f.write('(fp_lib_table\n  (lib (name "PicoSpinn")(type "KiCad")(uri "${KIPRJMOD}/../kicad/PicoSpinn.pretty")(options "")(descr "PicoSpinn carrier parts"))\n)\n')


if __name__ == "__main__":
    s = build()
    s.write(os.path.join(HERE, "carrier.kicad_sch"))
    write_project()
    import json
    with open(os.path.join(HERE, "intended_nets.json"), "w") as f:
        json.dump({f"{r}.{p}": n for (r, p), n in sorted(s.netmap.items())}, f, indent=0, sort_keys=True)
    # parts list, grouped by value and footprint (power flags left out)
    groups = {}
    for ref, (lib_id, value, fp) in s.refs.items():
        if ref.startswith("#"):
            continue
        L = s.lib(lib_id)
        fp = fp or L.props.get("Footprint", ("",))[0]
        value = value if value is not None else L.props.get("Value", ("",))[0]
        groups.setdefault((value, fp, lib_id), []).append(ref)

    def refkey(r):
        import re
        m = re.match(r"([A-Z#]+)(\d+)", r)
        return (m.group(1), int(m.group(2))) if m else (r, 0)
    parts = {}
    for (value, fp, lib_id), refs in groups.items():
        for r in refs:
            parts[r] = {"value": value, "footprint": fp}
    with open(os.path.join(HERE, "parts.json"), "w") as f:
        json.dump(parts, f, indent=0, sort_keys=True)
    with open(os.path.join(HERE, "bom.csv"), "w") as f:
        f.write("qty,value,footprint,symbol,references\n")
        for (value, fp, lib_id), refs in sorted(groups.items(), key=lambda kv: refkey(sorted(kv[1], key=refkey)[0])):
            refs = sorted(refs, key=refkey)
            f.write(f'{len(refs)},"{value}",{fp},{lib_id},"{" ".join(refs)}"\n')
    print(f"carrier.kicad_sch: {len(s.refs)} references, {len(set(s.netmap.values()))} nets; bom.csv: {len(groups)} lines")
