<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# PicoSpinn tile carrier (Phase 2): schematic

The carrier holds four Feather RP2350 nodes and the tile controller in sockets. It routes the
torus links between them and out to four edge connectors, and carries the side channels, SWD,
SYNC, `CBUS` and the power path.

[`carrier.pdf`](carrier.pdf) is the drawing. `carrier.kicad_pro` opens in KiCad 7 or later.

| File | What |
|---|---|
| `gen_carrier.py` | **The source.** One netlist table, from which it writes `carrier.kicad_sch`, `bom.csv` and `intended_nets.json` |
| `check_carrier.py` | Exports KiCad's own netlist (`kicad-cli`) and checks it against rules derived independently (below) |
| `kicad_gen.py` | Helper that writes KiCad 7 schematic files |
| `carrier.kicad_sch`, `carrier.kicad_pro`, `sym-lib-table`, `fp-lib-table` | The KiCad project. Its parts come from the KiCad libraries and `../kicad/PicoSpinn.*` |
| `bom.csv` | Parts list, grouped by value and footprint |

```
python3 gen_carrier.py      # after any change
python3 check_carrier.py    # needs kicad-cli
```

**Edit the script, not the schematic.** Every pin gets a short wire and a net label, so the drawing
follows the table. After layout starts, changes go into both: the script, so the checks stay
true; then *Update PCB from Schematic* in KiCad.

## What the check proves

- **The drawing matches the table:** every pin is on the net it was meant to be on.
- **Every link of every node reaches the right receiver,** in both directions (data and clock):
  - each node's DO/CO goes out through its series resistor, 33 Ω on both;
  - inside the tile, it lands on the neighbour's DI/CI;
  - across tiles, the check builds tori of 1×1, 2×1, 1×2, 2×2 and 4×4 tiles joined by 1:1 ribbons
    (E to W, N to S) and confirms every link through the edge connectors.
- **The edge connectors:** every even pin is GND, pin 17 is `SYNC_BUS` and pin 19 is `CBUS`, and
  both nets run through every tile.
- **Pull-downs and straps:** a 4.7 kΩ pull-down on every N, S and E input, and none on W (the
  Feather's I²C pull-ups are there). Slot straps on each node: SX (GPIO20) and SY (GPIO8), 4.7 kΩ
  to the node's own 3V for 1, to GND for 0.
- **Controller pins** match `docs/08` §3.2. Each side channel reaches its node through 100 Ω at the
  driving end, and each node's SWDIO and the shared SWCLK reach its SWD connector.
- **Power:** every node's `BAT` is fed from `NODE_5V` through its fuse, and EN and USB are left
  unconnected. The controller's `BAT` comes from `VIN_OR`, and its USB pin feeds `VIN_OR` through D2.

A deliberately broken schematic fails it. Swapping the W connector's pin order gives 200 errors;
fitting 0 Ω on the CO lines gives 400.

## Design decisions (2026-11-16)

- **Hand assembly:** everything is through-hole or easy SMD (SOT-23, TSOP-5, SMA, 0805, 1206).
- **The edge connector is frozen** (`docs/02` §4.3): a 2×10 IDC box header with signals on odd pins
  and GND on even pins, so every ribbon signal lies beside a ground.
  - **E and N** list outgoing signals first; **W and S** list incoming first. One 1:1 ribbon then
    joins E to W, or N to S.
  - Pin 17 is `SYNC_BUS`. Pin 19 is **`CBUS`**, which replaces `RESET_ALL`.
  - **Mount all four headers with pin 1 toward the same corner.**
- **`CBUS`** is one open-drain line through every tile: a half-duplex UART between tile
  controllers for multi-tile step sync. It is on controller A3 (GPIO29), with 100 Ω series and a
  4.7 kΩ pull-up per tile.
- **Slot straps** SX = GPIO20 (MISO) and SY = GPIO8 (PCS), so any Feather works in any socket
  without the serial-number inventory. The node firmware reads them at boot (`firmware/src/target/slot.c`).
- **SYNC:** the controller drives `SYNC_BUS` through 100 Ω, and a 100 kΩ pull-down holds an
  undriven bus low.
  - A 74HC126 fans it out to the four nodes, with 33 Ω per node.
  - The buffer's output enable is `NODE_PWR_EN`, so its outputs float while the nodes are powered
    off and never back-feed them.
  - In a multi-tile system, only one controller drives `SYNC_BUS`. The firmware already refuses to
    drive when it sees edges.
- **Power** follows `hardware/kicad/README.md` §2:
  - Two SS14 Schottky diodes combine the sources (host USB through the controller; bench or #5807
    through the `SEL` jumper).
  - An NCP361 over-voltage switch (5.675 V) protects the external path.
  - A TPS2553 switch feeds the nodes: soft start, 68 kΩ for a ~0.4 A limit, enabled by a 10 kΩ
    pull-up, and power-cycled by the controller's PCS.
  - LEDs: red `OVP`, red `FAULT`, green `NODES ON`.
- **`APP` header** (1×7): 3V3, GND, A0, A1, A2, SCL, SDA from the controller, for sensors and the
  OLED.
- **Firmware rule for power-cycling:** before pulling `NODE_PWR_EN` low, the controller floats its
  side-channel TX and SWD pins, so they can't back-feed unpowered nodes through their 100 Ω
  resistors. The SYNC buffer handles itself. This is `!power off|on|cycle` in `picospinn_ctrl`.
- **Assembly, reflow and bring-up:** `docs/11-carrier-assembly.md`.

## Sockets and parts

Each Feather socket is a 1×16 and a 1×12 female header, 0.8" apart. The `Feather_Socket_1x16_1x12`
footprint has the pin positions from Adafruit's board file. Five sockets take 5 × (16 + 12)
female header pins (or stacking headers, as in Phase 1).

`bom.csv` lists every carrier part: 130 in all, among them 90 resistors (0805), 6 capacitors,
2 Schottky diodes and 3 LEDs.

## Board (placement, 2026-11-16)

`carrier.kicad_pcb` is written by `gen_pcb.py`: every part is placed and every pad is on its net.
**It is not routed yet.**

```
python3 gen_carrier.py && python3 gen_pcb.py      # gen_pcb.py needs KiCad's Python module (pcbnew)
```

- **100 × 130 mm, 4 layers.** The stack is signal, GND, GND, signal. Both inner layers are solid
  ground planes. Add GND pours on the outer layers after routing.
- **The nodes sit in a pinwheel** in the top 100 × 100 mm. Each node is turned 90° from the last,
  with its USB end at the board edge, around a 28 mm square that holds the four SWD connectors.
  Each node's port pins face the neighbour or edge they link to.
- **Under each Feather**, between its socket rows: its 16 resistors and its `BAT` fuse. The
  Feather sits about 8.5 mm up on its sockets, so the socket footprint's courtyard is the two
  header strips only.
- **Edge connectors, one centred on each side.** E and W have pin 1 at the top; N and S have
  pin 1 at the left. Opposite edges match, so a 1:1 ribbon joins tiles.
- **Bottom strip:**
  - the controller, with its USB-C at the left edge, and the SYNC buffer and its resistors
    underneath it;
  - the power section: LEDs, Schottky diodes, TPS2553, NCP361, `SEL`, the bench input at the
    bottom edge;
  - the #5807, with its USB-C at the bottom edge.
- **M3 holes** at (4,4), (96,4), (4,98) and (96,98). The `APP` header sits on the left edge below
  the W connector.
- **Net classes** (in `carrier.kicad_pro`):
  - Default: 0.25 mm tracks, 0.2 mm clearance;
  - Power: 0.5 mm tracks for `VIN_OR`, `NODE_5V`, `BAT_*`, `EXT*`, `VUSB_CTRL`, `CTRL_BAT` and GND.
- **DRC on the placed board:** no courtyard overlaps or clearance errors. What remains is the 273
  unrouted connections and silkscreen cosmetics.

**Routing guidance:**
- Run each link's data and clock as a pair, with a ground via near any layer change.
- Keep link traces away from the USB-C connectors and the power section.
- Route the power nets wide. Every GND pad gets a via to the planes.

## Routing (2026-11-16)

Routed in KiCad 9 with the Freerouting plugin: 1,945 track segments and 194 vias, all on the outer
layers. Both inner ground planes are unbroken. DRC: **0 unconnected, no errors**; 33 warnings, all
silkscreen cosmetics or LED footprints that differ from KiCad 9's library copy.

- Power nets are 0.5 mm, with a few 0.375 mm neck-downs at pads. Signals are 0.25 mm, with a few
  0.19 mm neck-downs.
- Link traces are 9–91 mm. Over the planes they are clean transmission lines, series-terminated at
  the driver. Data/clock skew is under ~10 mm (~60 ps), negligible at link rates up to 25 Mbit/s.
- GND pours on both outer layers were added after routing; press B to refill after edits.
  `carrier.kicad_dru` accepts one thermal spoke on the outer pours, since every through-hole GND
  pin is joined solidly to both inner planes.
- **Final DRC (KiCad 9, 2026-11-16): 0 errors, 0 unconnected, 33 warnings.** The warnings are
  silkscreen overlap/clipping and three LED footprints that differ from KiCad 9's library copy.
- The routing came from three runs. The first used the inner layers for signals and cut the planes
  to islands. The second left the surface-mount GND pads without vias. The third, with planes
  marked as power layers and locked GND fan-out vias, completed. The attempts are kept in
  `carrier-backups/` on the Mac only.

**Back silkscreen** (2026-11-16): the TesserCode logo with "NEUROMORPHIC · RESEARCH" and "tessercode.com" under node
(0,1); a PicoSpinn title block under node (1,0); the ENDS Lab logo under the controller. All of it
is clear of every through-hole pad, and vias are tented. `hardware/kicad/make_logo.py` turned
`logos/` into silkscreen polygons:
- hairlines are thickened toward the 0.15 mm silkscreen minimum;
- the ENDS "B" is knocked out of the white soma, so it still reads in one colour.

The same logos are in the library as `PicoSpinn:Logo_TesserCode` and `PicoSpinn:Logo_ENDSLab`.

From here the board is edited in KiCad. `gen_pcb.py` would overwrite the routing, so it is kept as
the record of the placement.

## Fabrication (2026-11-16)

Ordered from **PCBWay**, product W107151AS1C3, rev A. Five boards plus a stencil, $126.66 in all:
- **Board:** 100 × 130 mm, 4 layers, FR-4 S1000H (Tg 150), 1.6 mm, 1 oz copper on outer and
  inner layers.
- **Rules ordered:** 5/5 mil track/space, 0.3 mm minimum hole, tented vias.
- **Finish:** HASL lead-free (ENIG allowed); green mask, white silkscreen; product number removed.
- **Order note:** stack-up F.Cu / In1.Cu (GND) / In2.Cu (GND) / B.Cu.
- **Files sent:** `pcbway_production/2026-11-16-15-15-32/`, made by the PCBWay Fabrication Toolkit
  plugin: Gerbers (X2), drill files, IPC netlist, BOM and placement. Checked before ordering:
  - 4 copper layers, outline 100 × 130 mm;
  - 251 paste openings (exactly the surface-mount pads), none on the back;
  - drills 0.3/0.4 mm vias, 0.9/1.0 mm pins, 2.7 mm for the #5807, 4 × 3.2 mm NPTH mounting holes.
- **Stencil:** top side, frameless, 0.12 mm, from F.Paste. Surface-mount parts are reflowed first;
  through-hole parts are soldered by hand after.

## Parts

`mouser_bom.csv` lists every carrier part by Mouser and manufacturer part number, with the
quantity per board and an order quantity for five boards plus spares. **Upload `mouser_upload.csv`**
to Mouser's BOM Tool: Mouser part number, quantity and an ASCII description only, so the tool
cannot map the wrong column to quantity. Every line was checked in stock at Mouser on 2026-11-16.

Substitutions made for stock (same footprint, same or better rating): 1 µF and 10 µF capacitors
→ Yageo CC0805; TPS2553DBVR → TPS2553DBVT (same part, small reel); Kingbright WP7104 LEDs
(obsolete) → WP710A10ID / WP710A10SGD; Sullins headers → Adafruit #2886 Feather header kit
(one 1×16 + one 1×12 per socket), Würth 61304011121 header strip and 60900213421 shunt.

Not in it:
- the Feathers;
- the Adafruit #5807 (optional);
- four JST SH 3-pin straight-through cables per board;
- M3 standoffs and screws.

## For the next revision

Found on rev A, to fix if there is another board revision:

- **J3 (`APP`) silkscreen labels are in reverse order.** Pin 1 (3V3, the square pad) is at the top
  of the column and pin 7 (SDA) at the bottom, but the label reads from the bottom up, so "3V3"
  sits beside pin 7 and "SDA" beside pin 1. The label is one string rotated 90°
  (`gen_pcb.py`, the `silk("APP: 3V3 GND A0 A1 A2 SCL SDA", ...)` line); rotate it 270° instead,
  or reverse the order. The pins themselves are right: from pin 1, the square pad, they are 3V3,
  GND, A0, A1, A2, SCL, SDA.
- **The nodes are in the opposite row order to Studio and the notebooks.** Rev A has y running
  upwards: (0,0) lower left, (1,0) lower right, (0,1) upper left, (1,1) upper right. Studio's
  **Where it lives**, the notebooks' tile grids and the Book 1 cover all put row y = 0 at the top:
  (0,0) upper left, (1,0) upper right, (0,1) lower left, (1,1) lower right. That order is the one
  to keep, so the board should change to match it.

  This is more than the silkscreen. A node's coordinates come from the tile controller, which
  answers by the side channel the node is wired to, or else from its slot straps (`SX`, `SY` in
  `gen_carrier.py`). The netlist has N meaning +y (`neighbour()`), with the N edge connector at
  the top (`gen_pcb.py`). To keep N meaning +y once y runs downwards, N has to point down. That
  means:
  - the `SY` straps are inverted, so the top row is y = 0;
  - the controller gives side channel *i* the slot (i & 1, i >> 1) (`ctrl_main.c`, where it
    answers `PS_CTRL_WHERE`). So either each channel is routed to its node's new socket, or that
    mapping changes with the board;
  - the N and S edge connectors change places (N at the bottom). Tiles still join with 1:1
    ribbons, N to S;
  - each node's N and S ports have to face the right way. The pinwheel turns every node so that
    its port pins face the neighbour or edge they link to, so `gen_pcb.py`'s `NODES` placement and
    the routing are redone;
  - the node labels (`silk(f"({n[0]},{n[1]})", ...)`) and the N/S edge labels follow.

  Run `check_carrier.py` afterwards. Swapping only the `SY` straps and the labels would also work
  on a single tile with its wrap ribbons fitted, because in a 2 × 2 torus a node's N and S ports
  both reach the other row. Without those ribbons, or between tiles, the N/S links would run the
  wrong way.
