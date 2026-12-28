<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# Phase 2 tile carrier: assembly, reflow and bring-up

A checklist for building one carrier (`hardware/carrier/`, rev A from PCBWay) with the
top stencil and the lab reflow oven. Surface-mount parts are pasted, placed and reflowed
first. Through-hole parts are soldered by hand afterwards. Then the board is brought up
in stages, so a fault shows up before any Feather is at risk.

## 0. Before you start

- [ ] **Solder paste out of the fridge 4 hours ahead.** The Chip Quik SMD291AX10 is
  Sn63/Pb37 no-clean. Store it at 3–8 °C and don't freeze it. Cold paste prints badly.
- [ ] **Tools:**
  - tweezers, a magnifier or microscope, a squeegee or old gift card, Kapton tape;
  - isopropyl alcohol and wipes;
  - a multimeter, and a bench supply with a current limit;
  - **a thermocouple for the oven**, if it has one.
- [ ] **Sort the parts by value** into labelled cups or a tray before any paste goes on.
  0805 resistors carry no marking you can read easily.
- [ ] **Five Feather RP2350 (#6000)**, with the CHG jumper cut on all five (already done).
- [ ] **Firmware built:**
  - `picospinn_exp` for the nodes and `picospinn_ctrl` for the controller, both from the
    current `main`;
  - the node firmware reads the slot straps, and the controller has `!power`.
- [ ] **Not in the Mouser order:**
  - four 3-pin JST SH cables (carrier J4–J7 to each Feather's debug port);
  - M3 standoffs and screws;
  - optionally, the Adafruit #5807 for USB-C PD power.

## 1. Paste (top side only)

- [ ] Clean the board's top with isopropyl alcohol.
- [ ] **Frame the board.** Tape two spare boards (or 1.6 mm scrap) against two sides of the
  board on the bench, so the stencil lies flat and the board can't move.
- [ ] **Align the stencil** over the pads (251 openings, all on the top). Hold the light at
  a low angle to check it, then tape the stencil down along one edge as a hinge.
- [ ] **Print.** Put a bead of paste across the top of the stencil (it comes in a syringe,
  so squeeze it out). Hold the squeegee at about 45° and make one firm, even pass. Lift the
  stencil straight up.
- [ ] **Inspect:**
  - every pad has a crisp brick of paste;
  - no bridges between the fine pads (SOIC-14, TSOP-5, SOT-23-6, JST SH);
  - if a print is bad, wipe the board clean with alcohol and print again.
- [ ] **Clean the stencil right away**, before the paste dries in the openings.

## 2. Place

Work from the centre outward and from small parts to large. Press each part gently into
the paste; surface tension pulls it straight during reflow.

| Part | Ref | Qty | Watch |
|---|---|---|---|
| 33 Ω 0805 | R1–R8, R17–R24, R33–R40, R49–R56, R83–R86 | 36 | under each Feather socket |
| 4.7 kΩ 0805 | R9–R16, R25–R32, R41–R48, R57–R64, R81 | 33 | pull-downs, slot straps, CBUS |
| 100 Ω 0805 | R65–R78, R80 | 15 | controller strip |
| 100k / 10k / 68k / 1k / 2.2k | R79 / R82 / R88 / R89 / R87 R90 | 6 | **easy to mix up: place one value at a time** |
| 100 nF / 1 µF / 10 µF 0805 | C1 C5 / C2 C3 / C4 C6 | 6 | unmarked: keep the tape until placed |
| Polyfuse 1206 | F1–F5 | 5 | not polarized |
| SS14 Schottky (SMA) | D1 D2 | 2 | **cathode band** to the silkscreen bar |
| 74HC126 (SOIC-14) | U6 | 1 | **pin 1 dot** |
| NCP361 (TSOP-5) | U8 | 1 | **pin 1** to the silkscreen mark |
| TPS2553DBVT (SOT-23-6) | U9 | 1 | **pin 1** to the silkscreen mark |
| JST SH 3-pin vertical | J4–J7 | 4 | the mounting tabs take paste too |

The exact references for each value are in `hardware/carrier/bom.csv`, and KiCad's
**Interactive HTML BOM** plugin can highlight them on the board while you place.

Before the oven, check every polarized part again under the magnifier: D1, D2, U6, U8 and U9.

## 3. Reflow

Chip Quik's starting profile for SMD291AX10, read from the datasheet graph:

| Phase | Target |
|---|---|
| Ramp | room temperature to 150 °C at about 2.5 °C/s |
| Soak | 150 °C for about 90 s (until about 120 s on the clock) |
| Ramp to liquid | to 183 °C at about 150 s |
| Peak | about 235 °C at about 210 s; **60 s above 183 °C** |
| Cool | let it cool naturally; don't open the drawer until it is below about 150 °C |

- [ ] The board is 4 layers with two solid ground planes, so it soaks up heat. **Tape a
  thermocouple to a pad near the middle** and follow the board's temperature rather than the
  oven's setting. If the paste doesn't go fully shiny, lengthen the soak.
- [ ] **After cooling, inspect:**
  - every joint is shiny and wetted, with no tombstoned 0805 parts;
  - no solder balls, and no bridges on U6 and U9.
- [ ] **Fix bridges** with flux and a clean iron tip, or solder wick.
- [ ] No-clean flux can stay, but a wipe with alcohol makes inspection easier.

## 4. Hand-solder the through-hole parts

Go from the lowest parts to the tallest, so the board lies flat on the bench for each.

- [ ] **LEDs D3 (red OVP), D4 (red FAULT), D5 (green NODES ON).** The flat side and the short
  leg are the cathode; the square pad on the footprint is the cathode.
- [ ] **J1 (KK 2-pin bench input).** Match the friction-lock ramp to the silkscreen.
- [ ] **J2 (SEL, 3 pins) and J3 (APP, 7 pins).** Cut both from the 40-pin header strip. Fit
  the SEL shunt on **BENCH** (pins 1–2) for bring-up.
- [ ] **J8–J11, the 2×10 edge box headers.** **The notch must face the side the silkscreen
  shows on all four**, or 1:1 ribbons won't join tiles.
- [ ] **Five Feather sockets (Adafruit #2886: one 16-pin and one 12-pin each).** To keep the
  rows straight and 0.8" apart, plug a Feather into both strips, tack one pin at each end,
  check the strips sit flat, then solder the rest. Take the Feather out before soldering the
  next socket.
- [ ] **Optional U7, the #5807 PD breakout.**
- [ ] **Mount M3 standoffs** in the four corners.

## 5. Bring-up, in stages

Bench supply: **5.0 V, current limit 100 mA** to start. Power goes in at J1 with SEL on BENCH.
The probe points are the socket holes: the controller socket's BAT is `VIN_OR` after F1, and
each node socket's BAT is `NODE_5V` after its fuse.

**5.1 Bare board, no Feathers.** The full set of checks, with every probe point and the
expected reading, is in `docs/16-carrier-bring-up-tests.md`. The list below is the short form.
- [ ] **Unpowered, by ohmmeter:**
  - J1 to GND: not a short;
  - each socket's BAT to GND: not a short;
  - the controller socket's 3V to GND: not a short.
- [ ] **Power on.**
  - Expect a few mA at most.
  - The controller socket's BAT reads about 4.7 V (5 V minus the Schottky drop).
  - The nodes stay **off**, and NODES ON stays dark, because the switch's EN pull-up runs
    from the controller's 3V.
- [ ] **Over-voltage test.**
  - Raise the supply slowly to **6.2 V**. The controller socket's BAT drops to 0 V as the
    NCP361 opens.
  - Return to 5.0 V; it comes back.
  - (The OVP LED only lights when the controller's USB is also feeding `VIN_OR`.)

**5.2 Controller only.**
- [ ] Flash `picospinn_ctrl` onto the fifth Feather by USB if it isn't already, then plug it
  into its socket (U5).
- [ ] **On bench power:**
  - NODES ON lights;
  - every node socket's BAT reads about `VIN_OR`;
  - FAULT stays dark.
- [ ] **Connect USB to the controller.** On the console:
  - `!power` reports on, all four nodes silent (none fitted);
  - `!power off` turns NODES ON off, and the node socket BAT pins read 0 V;
  - `!power on` turns it back on.
- [ ] **Unplug the bench supply.** The controller's USB alone keeps the board up through D2.

**5.3 Nodes.**
- [ ] **Flash `picospinn_exp`** onto the four node Feathers (by USB now, or later through
  the carrier with `flash_all.py --swd`).
- [ ] **Fit the nodes with the power off.** Any Feather goes in any socket: the straps
  identify the slot.
- [ ] **Connect the four SWD cables** (J4–J7 to each Feather's debug port).
- [ ] **Power from the bench, current limit 300 mA.**
  - Expect about 0.12 A at 5 V, the Phase 1.5 figure.
  - **If FAULT lights**, the switch has hit its 0.4 A limit: power off and look for a
    bridge or a reversed part.
- [ ] **On the controller console:**
  - `!power cycle` lists all four nodes as answered;
  - each node's port (CDC 1–4) prints `slot (x,y) from controller | straps SX=x SY=y`, with
    (x,y) matching its socket. The controller tells each node its slot over that node's own
    side channel (`docs/17`, step 1d), so any Feather works in any socket. With controller
    firmware from before December 2026 the line says `from straps`, and the straps decide;
  - a node that says `note: straps say (a,b); the controller wins` has a strap that does not
    match its socket;
  - a node that prints `STRAP FAULT` has an open or unsoldered 4.7 kΩ strap.
  - **Nodes with PSRAM** (Feather #6130, or 8 MB PSRAM fitted): GPIO 8 is their PSRAM
    chip-select, the same pin as SY. The SY straps are **R16** (0,0) and **R32** (1,0), both to
    GND, and **R48** (0,1) and **R64** (1,1), both to 3V. **Leave R16 and R32 off:** a pull-down
    would hold the chip-select low while the bootrom reads flash on the shared QSPI lines.
    R48 and R64 only pull it to its idle level and may stay. Such a node prints
    `SY=off (PSRAM on GPIO 8)` and takes its slot from the controller. Without an answer from
    the controller it falls back to `firmware/boards/inventory.h`, so list its serial there,
    with the `psram` flag set: a listed board that finds no chip then says `PSRAM FAULT`, rather
    than read the chip's select pin as a strap.
- [ ] `!swd scan` finds all four RP2350s.
- [ ] **Then the Phase 1.5 checks** (`docs/08` §9.1):
  - `psload.py sidesweep` at 3 Mbaud;
  - the cart-pole run;
  - discovery: `!status` on the root shows a 2×2 torus.

**5.4 Record it.** Note the current draw, the sweep results and anything you reworked in
`docs/06-test-log.md`.
