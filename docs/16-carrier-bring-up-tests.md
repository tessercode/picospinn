<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# Phase 2 tile carrier: tests before power and before the Feathers

These tests are for an assembled carrier (`hardware/carrier/`, rev A) before any Feather goes
in. Stage A is done with the power off, using an ohmmeter. Stage B puts bench power on the bare
board and works the whole power path, including the node switch, without risking a Feather.
They expand `docs/11-carrier-assembly.md` §5.1. When both stages pass, carry on there at §5.2.

Every expected reading below comes from the pad-to-net map in `carrier.kicad_pcb`, the board as
it was fabricated. With no Feathers fitted, every resistor sits on its own branch, so a reading
between the two probe points is the part's own value. A different reading means a missing,
wrong-value or badly soldered part, or a bridge.

## 0. Before you start

- [ ] **Tools:**
  - a multimeter with resistance and diode ranges;
  - a bench supply with a current limit;
  - a **second current-limited source of 3.3 V** for §B4: a second channel, or the 3.3 V pin of a
    USB-serial adapter;
  - two short jumper wires with pin ends;
  - a magnifier;
  - optionally, a 47 Ω 1 W resistor and an 8.2 Ω 5 W resistor for §B5.
- [ ] **Probing the sockets.** Push a male header pin or a thin probe tip into the socket hole;
  most probe tips are too thick to reach the contact. Probe the IDC and pin headers on their pins.
- [ ] **Zero the leads.** Touch the probes together and note the reading (often 0.2–0.5 Ω).
  Subtract it from the 33 Ω readings.
- [ ] **Shunt on J2 at BENCH** (pins 1–2), as in `docs/11` §4.

### Probe-point names

- **`U1 A0`** means the socket hole for the Feather pin labelled A0, in socket U1. The square hole
  on each strip is pin 1. Count from it:
  - **16-pin strip (L1–L16):** RST, 3V, (L3), GND, A0, A1, A2, A3, D24, D25, SCK, MOSI, MISO, RX,
    TX, PCS;
  - **12-pin strip (S1–S12):** BAT, EN, USB, D13, D12, D11, D10, D9, D6, D5, SCL, SDA.
- **`J8-17`** means pin 17 of J8. On the 2×10 edge headers, pin 1 is circled on the assembly map,
  odd pins are signals and even pins are GND.
- **`U6-3`** means pin 3 of the 74HC126. Pin 1 is at the dot; count down that side, then up the
  other.
- **`J3-2`** means pin 2 of J3, the `APP` header. **Its silkscreen labels are in reverse order on
  rev A**, so the "3V3" label is beside pin 7. Count from the square pad, pin 1, at the top: 3V3,
  GND, A0, A1, A2, SCL, SDA.
- **GND** is any GND point. J1-1 or J3-2 are the easiest to reach.
- `hardware/carrier/assembly-map.pdf` shows where everything is.

**Tolerances.** The resistors are 1 %. Expect 32–34 Ω, 99–101 Ω, 4.65–4.75 kΩ, 9.9–10.1 kΩ and
99–101 kΩ. "Open" means the meter shows OL, or a reading that keeps climbing as a capacitor
charges.

## A. Power off: ohmmeter checks

### A1. Look before you measure

- [ ] **Polarized parts face the right way:**
  - D1, D2: the band on the cathode bar;
  - U6, U8, U9: pin 1 on the mark;
  - D3–D5: flat side on the square pad;
  - J8–J11: the notch as the silkscreen shows, on all four.
- [ ] **No bridges** on the fine-pitch parts: U6, U8, U9 and J4–J7.
- [ ] **PSRAM nodes only:** R16 and R32 are left off (`docs/11` §5.3).
- [ ] **Every socket pin soldered.** There are 140 joints across the five sockets, so check each
  one, and every pin of J1–J3 and J8–J11.

### A2. Power rails: no shorts

Each rail to GND. A short reads under about 10 Ω. A good rail reads open, or starts at a few
hundred ohms and climbs as its capacitors charge.

| Rail | Probe to GND | Expect |
|---|---|---|
| Bench input `EXT_BENCH` | J1-2 | open |
| After SEL, `EXT` | J2-2 | open |
| After D1, `EXT_D` | D1 cathode (band end) | open, climbing (C2) |
| `VIN_OR` (through F1) | U5 BAT | open, climbing (C3, C5, C6) |
| `NODE_5V` (through F2–F5) | U1 BAT, U2 BAT, U3 BAT, U4 BAT | open, climbing (C4) |
| Controller USB, `VUSB_CTRL` | U5 USB | open |
| Controller 3V3, `+3V3` | J3-1 | open, climbing (C1) |
| Each node's own 3V | U1 3V, U2 3V, U3 3V, U4 3V | open |

Between rails, both should read open:
- [ ] U5 BAT to U1 BAT (U9 is off);
- [ ] U5 BAT to J3-1.

D1 and D2 sit between the other rails, so those get a diode test in §A4 instead.

### A3. GND continuity (0 Ω)

- [ ] J1-1 to: J3-2, each socket's GND (U1–U5), and pin 2 of J4, J5, J6 and J7.
- [ ] J1-1 to **every even pin** of J8, J9, J10 and J11 (40 pins). A sweep with the probe is
  quickest.

### A4. Fuses, diodes and LEDs

| Check | Probe 1 | Probe 2 | Expect |
|---|---|---|---|
| F1 | across F1's own two pads | | under 2 Ω |
| F2 + F3 in series | U1 BAT | U2 BAT | under 3 Ω (0 Ω with 0 Ω links) |
| F2 + F4 | U1 BAT | U3 BAT | same |
| F2 + F5 | U1 BAT | U4 BAT | same |
| D1, diode range | red on J2-2 | black on D1 band | 0.15–0.35 V; reversed, open |
| D2, diode range | red on U5 USB | black on U5 BAT | 0.15–0.35 V; reversed, open |
| D3, D4, D5, diode range | red on the round pad | black on the square pad | 1.6–2.3 V, with a faint glow (some meters can't light the green one) |

The four parts that no socket reaches: measure across each part's own pads.

| Part | Expect |
|---|---|
| R87, OVP LED | 2.2 kΩ |
| R88, TPS2553 current limit (ILIM) | 68 kΩ |
| R89, FAULT LED | 1 kΩ |
| R90, NODES ON LED | 2.2 kΩ |

### A5. Node sockets

The four nodes are built alike, so one table covers them. Each row starts from the pin named on
the left, in that column's socket. The second probe point is given in each cell.

**Link outputs: 33 Ω to the next node or to the edge header.**

| From | U1 (0,0) | U2 (1,0) | U3 (0,1) | U4 (1,1) |
|---|---|---|---|---|
| A0 (N data) | U3 SCK | U4 SCK | J8-1 | J8-9 |
| A1 (N clock) | U3 MOSI | U4 MOSI | J8-3 | J8-11 |
| D24 (S data) | J9-5 | J9-13 | U1 A2 | U2 A2 |
| D25 (S clock) | J9-7 | J9-15 | U1 A3 | U2 A3 |
| D12 (E data) | U2 SCL | J10-1 | U4 SCL | J10-9 |
| D11 (E clock) | U2 SDA | J10-3 | U4 SDA | J10-11 |
| D6 (W data) | J11-5 | U1 D10 | J11-13 | U3 D10 |
| D5 (W clock) | J11-7 | U1 D9 | J11-15 | U3 D9 |

**Link inputs: pull-downs on N, S and E; none on W.**

| From | To | Expect, all four nodes |
|---|---|---|
| A2, A3 (N in) | GND | 4.7 kΩ |
| SCK, MOSI (S in) | GND | 4.7 kΩ |
| D10, D9 (E in) | GND | 4.7 kΩ |
| SCL, SDA (W in) | GND | **open**: W relies on the Feather's I²C pull-ups |

**Slot straps: 4.7 kΩ to GND for 0, or to that node's own 3V for 1. Open to the other.**

| From | U1 (0,0) | U2 (1,0) | U3 (0,1) | U4 (1,1) |
|---|---|---|---|---|
| MISO (SX) | GND | U2 3V | GND | U4 3V |
| PCS (SY) | GND (R16)* | GND (R32)* | U3 3V | U4 3V |

\* Open if R16 or R32 is left off for a PSRAM node.

**Side channels, SYNC and power.**

| From | U1 (0,0) | U2 (1,0) | U3 (0,1) | U4 (1,1) | Expect |
|---|---|---|---|---|---|
| RX | U5 TX | U5 D12 | U5 D9 | U5 D11 | 100 Ω |
| TX | U5 RX | U5 D5 | U5 D10 | U5 MISO | 100 Ω |
| D13 (SYNC) | U6-3 | U6-6 | U6-8 | U6-11 | 33 Ω |
| EN, USB | — | — | — | — | not connected on the carrier |

### A6. Controller socket (U5) and the shared lines

| From | To | Expect | What |
|---|---|---|---|
| U5 3V | J3-1 | 0 Ω | controller 3V3 to the APP header |
| U5 A0, A1, A2 | J3-3, J3-4, J3-5 | 0 Ω | APP analog |
| U5 SCL, SDA | J3-6, J3-7 | 0 Ω | APP I²C |
| U5 PCS | J3-1 | **10 kΩ** | **R82**, the `NODE_PWR_EN` pull-up |
| U5 PCS | GND | open | nothing else holds the node switch off |
| U5 D13 | J8-17 | 100 Ω | R78, SYNC out |
| J8-17 | GND | 100 kΩ | R79, SYNC_BUS pull-down |
| U5 A3 | J8-19 | 100 Ω | R80, CBUS |
| J8-19 | J3-1 | 4.7 kΩ | R81, CBUS pull-up |
| J8-17 | J9-17, J10-17, J11-17 | 0 Ω | SYNC_BUS reaches every edge |
| J8-19 | J9-19, J10-19, J11-19 | 0 Ω | CBUS reaches every edge |
| U5 D6 | J4-1 | 100 Ω | R73, shared SWCLK |
| J4-1 | J5-1, J6-1, J7-1 | 0 Ω | SWCLK to every SWD connector |
| U5 SCK | J4-3 | 100 Ω | R74, SWDIO (0,0) |
| U5 MOSI | J5-3 | 100 Ω | R75, SWDIO (1,0) |
| U5 D24 | J6-3 | 100 Ω | R76, SWDIO (0,1) |
| U5 D25 | J7-3 | 100 Ω | R77, SWDIO (1,1) |

Some of these nets touch U6, U9 or U8 as well. If a reading is a little off, swap the probes: a
meter's test voltage can forward-bias a chip's protection diodes.

### A7. Edge-header inputs (0 Ω)

The outgoing pins were checked in §A5. These are the incoming ones.

| Header | Pins | To |
|---|---|---|
| J8 (North) | 5, 7 / 13, 15 | U3 A2, A3 / U4 A2, A3 |
| J9 (South) | 1, 3 / 9, 11 | U1 SCK, MOSI / U2 SCK, MOSI |
| J10 (East) | 5, 7 / 13, 15 | U2 D10, D9 / U4 D10, D9 |
| J11 (West) | 1, 3 / 9, 11 | U1 SCL, SDA / U3 SCL, SDA |

## B. Bench power, no Feathers

**Check the bench cable first:** J1 pin 1 is GND and pin 2 is +5 V. With the supply on, put the
meter on the cable's plug before you connect it.

### B1. Bare board, 5 V

Set the supply to **5.0 V, current limit 20 mA**. The bare board draws well under 1 mA, so a
tight limit costs nothing and stops a missed short at a few tens of milliwatts.

- [ ] **Current:** under 1 mA. Many supplies show 0.000 A.
- [ ] **Voltages:**

| Point | Expect | What it shows |
|---|---|---|
| J2-2 (`EXT`) | 5.0 V | SEL shunt in place |
| D1 band (`EXT_D`) | 4.65–4.85 V | D1 conducts (Schottky drop at almost no current) |
| U5 BAT (`VIN_OR`) | same as D1 band | U8 passes the input; F1 is good |
| U5 USB | under 0.5 V | D2 blocks: bench power can't reach a host's USB through the controller |
| U1–U4 BAT (`NODE_5V`) | 0 V | the node switch is off |
| J3-1 (`+3V3`) | near 0 V | no controller, so no 3V3 |
| U5 PCS (`NODE_PWR_EN`) | near 0 V | follows `+3V3` through R82 |

- [ ] **LEDs:** all three dark. NODES ON (D5) stays off because R82 pulls the switch's enable up
  to the controller's 3V3, which isn't there yet. This is the intended behaviour (`docs/11` §5.1).

### B2. SEL jumper

- [ ] Move the shunt to **PD** (pins 2–3). With no #5807 fitted, U5 BAT falls to 0 V.
- [ ] Move it back to **BENCH**. U5 BAT returns to about 4.7 V.

### B3. Over-voltage cut-off (U8, NCP361)

- [ ] Raise the supply slowly from 5.0 V. Above the NCP361's trip point (5.675 V typical,
  5.43–5.9 V across parts), **U5 BAT drops to 0 V**. Note the voltage where it trips.
- [ ] Don't go above 6.5 V. The input is rated to 20 V (21 V absolute maximum), but nothing is
  learned there.
- [ ] Lower the supply to 5.0 V. U5 BAT comes back once the input is about 0.1 V below the trip
  point (hysteresis 50–125 mV), 4–15 ms later (the start-up delay).
- [ ] **OVP LED (D3), optional.** D3 only lights while `VIN_OR` is fed from the controller's USB
  side, so it needs a second 5 V source:
  1. Set the second channel to 5.0 V, 20 mA, and connect it with + to **U5 USB** and − to GND.
  2. U5 BAT reads about 4.7 V through D2.
  3. Raise the bench input on J1 past the trip point: **D3 lights**.
  4. Bring J1 back to 5.0 V: D3 goes dark.
  5. Turn off and disconnect the second channel.

  The NCP361's FLAG also goes low on overcurrent (0.55–0.95 A) and overheating, so in use D3
  also means the external path is overloaded, not only over-voltage.

### B4. Node switch and SYNC buffer (R82, U9, U6)

This stands in for the controller's 3V3, so the node power switch can be tested now.

- [ ] Set the second source to **3.3 V, current limit 20 mA**. Connect + to **J3-1**, − to
  **J3-2**. Bench stays at 5.0 V on J1.
- [ ] **Nodes on:**
  - **NODES ON (D5) lights**;
  - U1–U4 BAT all read about the same as U5 BAT (4.65–4.85 V);
  - U5 PCS reads 3.3 V;
  - FAULT (D4) stays dark;
  - bench current rises by about 1 mA (D5 and its 2.2 kΩ);
  - the 3.3 V source draws almost nothing.
- [ ] **SYNC buffer, low:** U1–U4 D13 read 0 V. SYNC_BUS is held low by R79 and U6 copies it.
- [ ] **SYNC buffer, high:** jumper **J8-17 to J3-1**. U1–U4 D13 all read 3.3 V.
- [ ] **Power-cycle, as the controller will do it:** with the SYNC jumper still in place, jumper
  **U5 PCS to U5 GND**.
  - **D5 goes dark** and U1–U4 BAT fall away. With nothing fitted to draw current, they may sit
    at 1–2 V for a while; that's C4 with no load, not a fault.
  - U1–U4 D13 drop from 3.3 V to near 0 V, because U6's outputs float when its enable is low.
  - The 3.3 V source's current rises by about 0.33 mA (R82 across 3.3 V).
- [ ] Remove the PCS jumper. D5 lights again and BAT returns to about 4.7 V. Remove the SYNC
  jumper.

### B5. Current limit and FAULT LED (optional)

This checks R88 (68 kΩ: 388 mA typical, 347–435 mA from the TPS2553's current-limit equations) and
D4. Keep the 3.3 V source on J3-1 so the switch is on.

- [ ] **Light load:** 47 Ω from **U1 BAT to U1 GND**, bench limit 300 mA. Expect:
  - about 100 mA;
  - U1 BAT stays above 4.5 V;
  - FAULT stays dark.
- [ ] **Over limit:** 8.2 Ω 5 W from **U1 BAT to U1 GND**, bench limit 1 A, **for a few seconds
  only**. Expect:
  - the bench reads about 0.35–0.45 A rather than the 0.57 A the resistor would draw;
  - U1 BAT sags to about 2.8–3.6 V (the limit current times 8.2 Ω);
  - **FAULT (D4) lights** after 3–11 ms (its overcurrent delay).

  The polyfuse (0.5 A hold) doesn't trip at this current. The TPS2553 holds the current at its
  limit rather than latching off, and dissipates about 0.6 W doing it; after a few seconds it may
  reach its 135 °C shutdown and start cycling on and off, so keep the test short. Remove the
  resistor and FAULT clears.

### B6. Before the Feathers go in

- [ ] Bench off. Disconnect the 3.3 V source and any load resistor.
- [ ] Remove every jumper wire. A forgotten 3.3 V source on J3-1 would fight the controller's own
  regulator.
- [ ] Shunt on BENCH.
- [ ] Record the trip voltage from §B3, the current from §B5 and anything you reworked in
  `docs/06-test-log.md`.
- [ ] Carry on with `docs/11` §5.2, the controller alone.
