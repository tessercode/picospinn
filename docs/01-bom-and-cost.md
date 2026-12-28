<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# PicoSpinn — BOM, Cost and Feasibility

Costed against the recommendations in `00-review-and-alternatives.md`, September 2026.
Configuration: 16 worker nodes + 1 orchestrator, RP2354B, per-node VREG, shared clock,
plain RGB telemetry, 6-layer PCB.

**Confidence:** component prices are verified LCSC/distributor figures at the quantity breaks
shown. **PCB fab and assembly figures are estimates extrapolated from published rate anchors,
not live quotes** — run real Gerbers through the quoter before committing.

---

## 1. Bill of materials

Prices are LCSC unless noted. "Qty 5" uses ~85–150 unit price breaks; "Qty 25" uses 300–500.

### Silicon and active parts

| Ref | Part | Qty/bd | Package | @qty 5 | @qty 25 | Notes |
|---|---|---|---|---|---|---|
| U1–U17 | **RP2354B** (`SC1512-A4`) | 17 | QFN-80 10×10 | $1.46 | $1.40 | A4 stepping. 2 MB in-package flash |
| U18 | 12 MHz CMOS osc, TAITIEN `OXETGLJANF-12MHZ` | 1 | 3.2×2.5 | $0.40 | $0.36 | 3.3 V, ±50 ppm, 15 mA |
| U19–U21 | `SN74LVC244APWR` — clock fanout | 3 | TSSOP-20 | $0.21 | $0.18 | 24 outputs for 17 XIN + SYNC |
| U22–U23 | `SN74LVC244APWR` — RUN drivers | 2 | TSSOP-20 | $0.21 | $0.18 | 16 RUN, OE tied low |
| U24 | `TLV62569DRLR` buck, 3.3 V / 2 A | 1 | SOT-563 | $0.10 | $0.07 | 2.5–5.5 V in |
| **Actives subtotal** | | | | **$26.37** | **$25.13** | |

### Per-node passives (×17)

| Part | Per node | Total | Package | @qty 25 ea | Total @25 |
|---|---|---|---|---|---|
| **Abracon `AOTA-B201610S3R3-101-T`** 3.3 µH | 1 | 17 | 0806 | $0.1685 | $2.86 |
| 4.7 µF X5R (C_IN, C_OUT, C_OUT2, C_FILT) | 4 | 68 | **0402** | $0.008 | $0.54 |
| 33 Ω (VREG_AVDD RC filter) | 1 | 17 | 0402 | $0.0012 | $0.02 |
| 100 nF decoupling | 6 | 102 | 0402 | $0.003 | $0.31 |
| RGB LED common anode `XL-1615RGBC-RF` | 1 | 17 | 1.6×1.5 | $0.0157 | $0.27 |
| LED series resistors | 3 | 51 | 0402 | $0.0012 | $0.06 |
| 22–33 Ω link clock series (4 ports) | 4 | 68 | 0402 | $0.0012 | $0.08 |
| 33 Ω XIN series | 1 | 17 | 0402 | $0.0012 | $0.02 |
| **Per-node subtotal** | | | | | **$4.16** |

> Link **data** lines get 0402 footprints left **unpopulated** — 68 footprints, $0 assembled.

### Board-level parts

| Part | Qty | @qty 25 ea | Total |
|---|---|---|---|
| USB-C receptacle, 16-pin | 1 | $0.15 | $0.15 |
| 5.1 kΩ CC pull-downs | 2 | $0.0012 | $0.00 |
| CC sense divider resistors | 4 | $0.0012 | $0.01 |
| 10 kΩ RUN-buffer input pull-downs | 16 | $0.0012 | $0.02 |
| Buck inductor 2.2 µH + I/O caps + 47 µF bulk | ~6 | — | $0.35 |
| TVS / polyfuse / reverse protection | 3 | — | $0.25 |
| SWD header (2×5, 1.27 mm) | 1 | $0.12 | $0.12 |
| Edge expansion headers (3× spare port) | 3 | $0.10 | $0.30 |
| Misc test points, buttons | — | — | $0.20 |
| **Board-level subtotal** | | | **$1.40** |

### Parts total

| | Qty 5 | Qty 25 |
|---|---|---|
| Actives | $26.37 | $25.13 |
| Per-node passives | $4.85 | $4.16 |
| Board-level | $1.65 | $1.40 |
| **Parts per board** | **$32.87** | **$30.69** |

**Component count per board: ~420 placements** (17 QFN-80, 6 SOIC/TSSOP-class, ~397 passives),
plus 68 unpopulated footprints.

---

## 2. PCB fabrication

Board estimate **130 × 105 mm = 136.5 cm²**, derived from:

| Element | Dimension |
|---|---|
| Node pitch (QFN-80 10 mm + VREG block + decoupling + LED) | 24 mm |
| 4×4 grid span | 4 × 24 = 96 mm |
| Orchestrator + USB-C + buck + clock tree strip | ~28 mm |
| Edge margins and expansion headers | ~10 mm |

The folded torus (no long wraps) is what keeps this from growing. Adopting shared 1.1 V DVDD in
v2 would delete 17 inductors and could pull the pitch toward 20 mm → ~115 × 95 mm.

**Estimated fab cost (JLCPCB, extrapolated from their published $70.60/m² 4-layer board charge):**

| | Qty 5 | Qty 25 |
|---|---|---|
| 4-layer | ~$20–40 | ~$60–110 |
| **6-layer (recommended)** | **~$90–140** | **~$220–330** |
| **6-layer per board** | **~$23** | **~$11** |

PCBWay quoted roughly 3× JLCPCB for comparable 4-layer/6-layer prototypes. The board is
**136.5 cm², under the 650 cm² threshold** that triggers JLCPCB's ~$57 large-PCB surcharge.

Stackup: `SIG / GND / SIG / SIG / GND+PWR / SIG`. Design rules 0.1 mm trace/space, 0.2 mm drill,
0.45 mm via pad (JLCPCB free tier). Specify a thin L1–L2 dielectric for 50 Ω at ~0.18 mm.

---

## 3. Assembly

Joint count per board:

| | Joints |
|---|---|
| 17 × QFN-80 (80 pins + thermal pad) | 1,377 |
| ~340 two-terminal passives × 2 | 680 |
| 17 RGB LEDs × 4 | 68 |
| Oscillator, 5 buffers, buck, USB-C, headers, board-level R | ~210 |
| **Total** | **~2,335** |

**JLCPCB Standard PCBA** (published rates: $25.56 setup, $8.21 stencil, $0.0016/joint,
$1.53/extended-part-type feeder, X-ray $1.64/pc at 1–10):

| | Qty 5 | Qty 25 |
|---|---|---|
| Joints | 11,675 × $0.0016 = $18.68 | 58,375 × $0.0016 = $93.40 |
| Setup + stencil | $33.77 | $33.77 |
| Extended-part feeders (~12 types) | $18.36 | $18.36 |
| X-ray | $8.20 | ~$12 |
| **Assembly total** | **~$79** | **~$158** |
| **Per board** | **~$15.80** | **~$6.30** |

---

## 4. Built cost

| | Qty 5 | Qty 25 |
|---|---|---|
| Parts | $32.87 | $30.69 |
| PCB (6-layer) | $23.00 | $11.00 |
| Assembly | $15.80 | $6.30 |
| **Per board** | **~$72** | **~$48** |
| **Order total** | **~$358** | **~$1,200** |

With a 4-layer board (if you accept the SI compromise): **~$56/board at qty 5, ~$41 at qty 25.**

### What this buys, in context

- A classroom set of **10 boards ≈ $600** — 160 independent cores in a torus mesh.
- 17 RP2354Bs are **~64 % of parts cost**. Everything else is rounding. Optimising passives is
  not where the money is; the chip count is the cost.
- Compare: SpiNN-5 boards are **no longer sold at all**, and SpiNNaker2 is rack-scale
  commercial hardware. The relevant comparison is not price but availability.

### Where the estimate is soft

| Risk | Impact | Mitigation |
|---|---|---|
| Fab/assembly are extrapolations, not quotes | ±40 % on ~35 % of cost | Quote real Gerbers early |
| 6- vs 4-layer decision | ~$15/bd at qty 5 | Decide after the 2×2 board |
| Board size (24 mm pitch assumption) | area scales cost linearly | Lay out one node block first, then measure |
| Extended-part feeder count | ~$18 flat | Consolidate to fewer distinct passive values |
| Design-review round trip on 0.4 mm pitch × 17 | schedule, not cost | Budget a few days |

---

## 5. The 2×2 validation board

Strongly recommended before committing to the 4×4 (see review §11).

| Item | Qty | Cost |
|---|---|---|
| RP2354B | 5 | $7.30 |
| Per-node passives | 5 sets | $1.43 |
| Oscillator + 1 buffer + buck + USB-C + headers | — | $1.20 |
| PCB, 4-layer, ~65 × 65 mm, qty 5 | — | ~$12 total |
| Assembly, ~660 joints × 5 | — | ~$50 total |
| **Total for 5 boards** | | **~$112 (~$22/board)** |

What it proves: link protocol at 25 and 50 Mbit/s over real traces; RUN-buffer reset and SWD
isolation; `DP_INSTID` multidrop; the replicated VREG layout block and inductor-orientation rule;
the shared clock tree; SYNC alignment; and optionally shared 1.1 V DVDD via `POWMAN.VREG.HIZ`.

A 2×2 torus is a legitimate torus — each node's east and west neighbour are the same node, which
is a useful degenerate case for testing routing and default-route logic.

**The node layout block developed here transfers to the 4×4 unchanged.** That is most of the
value: ~$112 and two weeks to de-risk a ~$356 order and the 17× replicated layout.

---

## 6. Sourcing notes

- **RP2354B order code is `SC1512-A4`** (13″ reel: `SC1512(13)-A4`). Searching distributors for
  "RP2354B" will not find it. In stock: DigiKey ~6,250, Mouser ~1,998, LCSC ~3,572.
- **The 3.3 µH inductor is not substitutable.** The datasheet requires polarity marking and
  Abracon made this part specifically for it. Generic 3.3 µH 2016 parts at $0.05–0.10 meet
  L/DCR/Isat but have no orientation marking; at 17 per board you will get some backwards.
- **C_IN / C_OUT / C_FILT must be 0402**, not 0603 — the datasheet's regulator layout figure is
  drawn with 0402 and a 0603 will not fit inside the critical loop with ESL ≤ 6 nH.
- **AP63203 is a 2 A part, not 3 A** (the 3 A Diodes part is AP62300). TLV62569 is also 2 A. Only
  TPS62933 among the commonly-named options is genuinely 3 A — and at ~2.2 W board power you do
  not need it. TPS62933's 3.8 V minimum input is also a liability under inrush sag.
- **Skip dedicated clock buffers.** Per-chip PLL lock phase is arbitrary, so buffer skew is
  irrelevant; a CDCLVC1310's part-to-part skew (2 ns) is worse than a 74LVC244's output-to-output
  skew, at 10× the price, and CDCLVC1108 was out of stock at TI.
- **Order A4 stepping.** A4 fixes erratum E9 (GPIO pull-down latching at ~2.1 V). Distributors
  ship A4; check date codes on grey-market parts.
