<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# PicoSpinn KiCad library: carrier connectors for socketed Feathers

**SWD** is the one thing the Phase 2 carrier needs that is not on a Feather's headers: it is only
on the Feather's 3-pin JST SH debug connector. So each socket gets a `Feather_SWD` footprint
beside it: a JST SH connector and a 0.1" header with matching pads wired in parallel. Fit
either one, or both, and use whichever cable you have.

**Power reaches each Feather through its socket's `BAT` pin**, with no cable (§2). The tile's 5 V
comes from the host's USB through the controller, from a bench supply on a 0.1" header, or from a
USB-C charger through an Adafruit #5807 PD breakout. All three are combined safely on the carrier.
The `Feather_5V` footprint (a battery-jack cable) stays in the library only as a fallback (§3).

| File | What |
|---|---|
| `PicoSpinn.pretty/Feather_SWD_JST-SH_Header_1x03.kicad_mod` | JST SH 1.0 mm 3-pin, vertical (BM03B-SRSS-TB), plus a 1×03 2.54 mm header |
| `PicoSpinn.pretty/Feather_5V_JST-PH_Header_1x02.kicad_mod` | Fallback only (§3): JST PH 2.0 mm 2-pin, vertical, through-hole (B2B-PH-K-S), plus a 1×02 2.54 mm header |
| `PicoSpinn.pretty/Bench_5V_In_Header_1x02.kicad_mod` | Bench-supply input, 0.1" 2-pin (fits a keyed Molex KK 254 header) |
| `PicoSpinn.pretty/Adafruit_5807_HUSB238_Breakout.kicad_mod` | Adafruit #5807 USB-C PD dummy breakout, mounted flat: pin row and M2.5 holes |
| `PicoSpinn.pretty/Feather_Socket_1x16_1x12.kicad_mod` | A Feather in two female headers, pads L1–L16 (long header from the USB end) and S1–S12 (short header), positions from Adafruit's board file |
| `PicoSpinn.kicad_sym` | A symbol for each footprint, already linked to it, plus `Feather_RP2350` (every pin by its silkscreen name) and `TPS2553DBV` |
| `gen_picospinn_lib.py` | Regenerates the library |
| `preview/` | Plots of the footprints and symbols |

The files are in KiCad 7 format, so KiCad 7, 8 and 9 all open them. They were checked with
KiCad 7.0.11:
- the library loads;
- the footprints and symbols plot;
- DRC on a test board finds no footprint errors.

The JST pad geometry comes from KiCad's own `Connector_JST` footprints.

**Adding the library:** use *Preferences → Manage Footprint Libraries* and *Manage Symbol
Libraries*, with the nickname `PicoSpinn`. If the carrier project lives under `hardware/`, use
project-relative paths:
- `${KIPRJMOD}/../kicad/PicoSpinn.pretty`
- `${KIPRJMOD}/../kicad/PicoSpinn.kicad_sym`

## 1. SWD: `Feather_SWD` / `Feather_SWD_JST-SH_Header_1x03`

![SWD footprint](preview/Feather_SWD_JST-SH_Header_1x03.png)

| Pad | Signal | Feather debug connector |
|---|---|---|
| 1 | SWCLK | pin 1 |
| 2 | GND | pin 2 |
| 3 | SWDIO | pin 3 |

This order matches:
- the Feather's own connector;
- the Raspberry Pi 3-pin debug-connector specification;
- the Phase 1.5 wiring.

That means:
- **A straight-through JST SH 3-pin cable (pin 1 to pin 1) is correct.** The JST-SH-to-JST-SH
  cable that comes with the Raspberry Pi Debug Probe is one of these.
- **The header takes the JST-SH-to-0.1" cables you already use on the breadboard.** Check pin 1
  against the silkscreen labels `CK G IO`, not against wire colours.

The JST SH comes only as a surface-mount part. Its 1 mm pads can be soldered by hand with flux and
a fine tip. The 0.1" header is there for anyone who would rather not solder it.

**Carrier nets** are the Phase 1.5 wiring (`docs/09` §5) moved into copper:
- **SWCLK:** one controller pin (GPIO6), then 100 Ω at the controller, then a star to all four
  pad 1s.
- **SWDIO:** one controller pin per node (GPIO22, 23, 24, 25), each with 100 Ω at the controller.
- **GND:** pad 2 to ground.

On the controller's own socket, a fifth `Feather_SWD` footprint is optional. With pads 1 and 3 left
unconnected on the carrier, it is simply a place to plug in an external probe for debugging the
controller itself.

## 2. Power (decided 2026-11-16)

The tile has **three 5 V sources**. Any one of them runs the whole tile:

| Source | When to use it | Where it enters |
|---|---|---|
| **The host's USB cable** in the controller's USB-C | normal lab use: one cable carries data and power | the controller socket's `USB` pin (12-pin header pin 3) |
| **A bench supply** on a 0.1" header | measuring current, or running more than the host port allows | `Bench_5V_In` footprint |
| **A USB-C charger** through an Adafruit #5807 PD dummy breakout | running the tile with no computer attached | `Adafruit_5807_HUSB238_Breakout` footprint |

*Revised 2026-11-16 for hand assembly: every part is through-hole or an easy SMD package (SOT-23,
SMA, 0805, 1206). The schematic is `hardware/carrier/`.*

```
controller USB pin ──► SS14 Schottky (D2) ──────────────────────────────────┐
                                                                            ├─► VIN_OR ─┬─► polyfuse ─► controller socket BAT
bench header ─┐                                                             │           │
              ├─► SEL jumper ─► SS14 Schottky (D1) ─► NCP361 (OVLO 5.675 V, ┘           └─► TPS2553 ─► NODE_5V ─► fuse/0R ─► node BAT ×4
#5807 V+ ─────┘                                       ~0.75 A limit)                         (soft start, ILIM ~0.4 A,
                                                                                             EN ← 10k pull-up + controller PCS,
                                                                                             FAULT → red LED)
```

What each block does:

- **Two Schottky diodes (SS14, SMA) combine the sources.** Neither can push current back into the
  other: the host's USB port never sees the external supply, and the external supply never sees
  USB. D1 also blocks a reversed bench lead before it reaches anything else. Each diode drops
  ~0.3–0.4 V at the tile's 0.12 A, so `VIN_OR` sits near 4.6 V, which is ample for the Feathers'
  3.3 V regulators.
- **The external selector, `SEL`:** a 1×03 header with a shunt, `BENCH` – `EXT` – `PD`.
  Only one external source can be connected at a time, so a bench supply can never fight the
  breakout or back-feed a charger.
- **The over-voltage switch (onsemi NCP361SNT1G, TSOP-5) on the external path:**
  - **Over-voltage lockout at 5.675 V** (5.43–5.9 V). If the #5807 is ever re-jumpered, or a bench
    supply is set to 12 V, the tile stays off instead of seeing 9–20 V. The part survives up to
    20 V on its input.
  - **Current limit ~0.75 A** (0.55–0.95 A), and a `FLAG` output that lights a red `OVP` LED.
  - Its input is protected from a reversed lead by D1 in front of it.
- **`VIN_OR` powers the controller directly**, through its `BAT` pin, so the controller is up
  whenever any source is present. With the host cable plugged in, the controller's own USB input
  takes over and `BAT` sits idle.
- **The node switch (TI TPS2553D)** feeds the four node sockets' `BAT` pins:
  - **Soft start.** About 90 µF of node capacitance charges slowly, so plugging in USB doesn't upset
    the host port. USB allows a device only 10 µF at plug-in.
  - **Current limit**, resistor-set to about **0.4 A**: four times the nodes' measured 0.10 A, with
    room for NeoPixels at full brightness. Even at the limit, with the controller and an OLED, the
    total stays under a USB 2 port's 500 mA.
  - **Enable is active-high**, pulled up to the controller's 3.3 V through 10 kΩ, so the nodes come
    on by themselves. The controller can pull it low on **`PCS` (GPIO8)** to power-cycle all four
    nodes. That pin was the optional `RESET_ALL` line, which SWD reset made redundant in C3.
    Reflashing the controller releases the pin, the pull-up keeps the nodes powered, and the
    tile's state survives. Firmware should turn off that pad's internal pull-down (erratum E9).
  - **`FAULT`** (open-drain) drives a red LED on the carrier.
- **Per-node polyfuses** between `NODE_5V` and each `BAT` are optional, for fault isolation. Fit
  0 Ω links if they're not wanted.

Rules at every socket:
- **Cut `CHG`** on all five Feathers (§2.2).
- Node sockets: `BAT` ← `NODE_5V`; `EN` and `USB` are not connected.
- Controller socket: `USB` → Schottky D2; `BAT` ← `VIN_OR` through a fuse; `EN` is not
  connected; `3V` is used only as the pull-up reference for the switch's enable.
- **Do not carry `VIN_OR` or `NODE_5V` through the edge connectors.** Each tile has its own
  sources, and two tiles must never tie two hosts' USB together.

### 2.1 Budget and margins

- **Current, measured (C8, 2026-11-16):** the whole tile draws **0.12 A at 5 V (0.6 W)**: four
  nodes 0.10 A whether idle, replaying spikes, balancing the cart-pole or flooding the side
  channels, and the controller ~0.02 A. That is 24 % of a USB 2 port. The controller already asks
  the host for 500 mA (`bMaxPower` 250). Unpowered hubs give only 100 mA, so plug into a computer
  port or a powered hub.
- **Voltage.** USB gives 4.75–5.25 V at the port. After the cable, the Schottky diode, the switch
  and the fuse, at least ~4.2 V reaches each `BAT`. The Feather's RT9080 regulator needs only tens of
  millivolts of headroom at 25 mA, and its 5.5 V input limit sits above anything the eFuse will
  pass.
- **The controller board's own wiring.** On the Feather, the track from the USB-C connector to the
  `USB` pin is 0.3 mm wide on both outer layers, with no fuse in that path. That is comfortable at
  0.5 A.

### 2.2 Why 5 V into `BAT` works on the Feather RP2350

From Adafruit's schematic:
- **The battery jack (X1 pin 2) and the `BAT` header pin (12-pin header pin 1, at the USB end) are
  the same net.**
- **The `CHG` solder jumper (SJ1) is the only link between `BAT` and the MCP73831 charger.**
  Cutting it disconnects the charger completely, and Adafruit documents it for exactly this
  purpose. The jumper is on the back, labelled `CHG`, and its narrow gap may be hidden under
  solder mask. Check with a meter afterwards that there is no continuity across it. If it is left
  intact, the charger sees 5 V on its output. With USB plugged in, it could also try to charge the
  rail and back-power the other boards. **Put a "cut CHG" note on the carrier silkscreen at each
  socket.**
- **`BAT` reaches the regulator through a P-FET** (Q3, DMG3415U). Its gate is on USB VBUS:
  - With no USB, the gate is pulled low, so VGS ≈ −5 V (rated ±8 V), the FET is on, and 5 V
    reaches the regulator.
  - With USB plugged in, the FET turns off. USB then powers the board through its Schottky diode
    (D4). Neither source can drive current back into the other, so **plugging a USB cable into any
    carrier-powered Feather is safe.**
  - The `USB` header pin is wired directly to the USB-C VBUS. That's why node sockets leave it
    unconnected, and why the controller's goes through a Schottky diode.
- The Feather cannot go into its socket backwards (16-pin and 12-pin headers), so `BAT` can't be
  reversed.

### 2.3 `Bench_5V_In` / `Bench_5V_In_Header_1x02`

![Bench input footprint](preview/Bench_5V_In_Header_1x02.png)

A 0.1" 2-pin input: **1 GND, 2 +5V**, marked `−` and `+`. The silkscreen outline is sized for a
keyed **Molex KK 254** 2-pin header, which fits the same holes, so a bench lead can only go on one
way. The eFuse protects against reversed or over-voltage leads anyway. Set the bench supply to
5.0 V with a 1 A current limit.

### 2.4 `Adafruit_5807_HUSB238` / `Adafruit_5807_HUSB238_Breakout`

![#5807 footprint](preview/Adafruit_5807_HUSB238_Breakout.png)

The Adafruit #5807 breakout (HUSB238) mounts flat on the carrier. Positions come from Adafruit's
EagleCAD board file:
- **One 0.1" row of 6 pins:** `SDA`, `SCL`, `V+`, (gap), `GND`, `D−`, `D+`. Pads are numbered by
  row position 1–7, so position 4 is empty.
- **Two M2.5 standoff holes**, 15.24 mm apart, 18.4 mm from the pin row.
- **The board is 20.3 × 23.5 mm**, and its USB-C receptacle overhangs the far edge by about 1 mm.
  **Place the footprint at the carrier's edge** with the USB-C facing out.

Mounting options: solder the breakout's own male header into the carrier, or use a 7-position
female socket with position 4 pulled, plus standoffs of matching height.

On the carrier:
- **`V+` → the `PD` side of `SEL`.**
- **`GND` → ground.**
- **`SDA`, `SCL`, `D−` and `D+` are not connected.** Leaving I²C off means no firmware can ever ask
  the charger for 9–20 V. The eFuse's over-voltage lockout is the second line of defence.

Jumpers on the breakout:
- **Keep the factory `5V` voltage jumper.**
- **Optionally move the current request to 3 A:** cut the `1A` jumper and leave `2A` open. The
  default request is 1 A, which already covers the tile.

With any USB-C charger, the breakout passes 5 V. With a PD charger, it negotiates 5 V.

## 3. Fallback, not on the carrier: `Feather_5V` / `Feather_5V_JST-PH_Header_1x02`

![Power footprint](preview/Feather_5V_JST-PH_Header_1x02.png)

This footprint is kept for boards where a Feather is not socketed (a breadboard adapter, say). It
has a through-hole JST PH 2-pin vertical connector (B2B-PH-K-S) next to a 1×2 0.1" header. The
pins are 1 GND, 2 +5V, matching the Feather's battery jack (X1: 1 GND, 2 VBAT), so a
straight-through PH cable is correct.

**Check every cable with a meter before plugging it in.** A reversed cable shorts the 5 V rail
through the Feather's ground, so fuse the +5V. The same `CHG` cut applies.

## 4. Placement of the SWD footprint

These positions come from Adafruit's board file. Coordinates are from the USB-C end of a
50.8 × 22.9 mm Feather:

| Feather part | Position on the Feather | Put the carrier footprint |
|---|---|---|
| SWD JST SH | ~37 mm from the USB end, beside the **16-pin** header | just outside the socket on the 16-pin side, at about that distance from the USB end |

With this position, a 50–100 mm cable reaches without strain. Keep the USB-C end of each socket
clear, so a cable can still be plugged in for debugging.

**Power inputs:** put the #5807 breakout (USB-C facing out) and the bench header on the same
board edge, near the controller socket. Keep the power-path parts between them and the controller
socket, and the `SEL` jumper where it can be reached.

**Silkscreen:**
- each connector's node, e.g. `SWD (1,0)`;
- `SEL` positions `BENCH` and `PD`, and `+`/`−` at the bench input;
- a note to cut `CHG` at each socket.

## Parts

| Part | Per node | Notes |
|---|---|---|
| JST BM03B-SRSS-TB (SH 3-pin vertical, SMD) | 1 | or the 1×03 2.54 mm header |
| JST SH 3-pin cable, straight-through | 1 | e.g. the one from the Raspberry Pi Debug Probe kit |
| Polyfuse or 0 Ω between `NODE_5V` and `BAT` | 1 | optional fault isolation |

| Part | Per tile | Notes |
|---|---|---|
| SS14 Schottky (SMA) | 2 | combine USB and external power |
| onsemi NCP361SNT1G (TSOP-5) | 1 | external path: OVLO 5.675 V, ~0.75 A limit |
| TI TPS2553DBVR (SOT-23-6) | 1 | node bus: ILIM ~0.4 A (68 kΩ), EN active-high |
| 1×03 header + shunt | 1 | `SEL`: `BENCH` / `PD` |
| Keyed 2-pin 0.1" header (Molex KK 254) | 1 | bench input |
| Adafruit #5807 breakout | 1 | optional; standoffs M2.5 |
| Red LED + resistor | 1 | `FAULT` on the node switch |
| Fuse to the controller's `BAT` | 1 | polyfuse, ~0.5 A hold |

The full parts list is generated with the schematic (`hardware/carrier/bom.csv`). The TPS2553's
68 kΩ `ILIM` resistor is from the datasheet's curve (20 kΩ gives 1.3 A typical, and the limit falls
roughly as 1/R); confirm with the datasheet's equations before ordering.
