#!/usr/bin/env python3
# SPDX-License-Identifier: CERN-OHL-P-2.0
# Copyright 2026 Lucas S. Hindman
"""Generate the PicoSpinn KiCad library: carrier-side connectors for each socketed Feather.

  PicoSpinn.pretty/Feather_SWD_JST-SH_Header_1x03.kicad_mod
      JST SH 1.0 mm 3-pin vertical (BM03B-SRSS-TB) + 0.1" 1x03 header, pads in parallel.
      1 SWCLK, 2 GND, 3 SWDIO: the Feather's own debug connector and the Raspberry Pi
      3-pin debug connector order, so a straight-through JST SH cable is correct.
  PicoSpinn.pretty/Feather_5V_JST-PH_Header_1x02.kicad_mod
      JST PH 2.0 mm 2-pin vertical (B2B-PH-K-S) + 0.1" 1x02 header, pads in parallel.
      1 GND, 2 +5V: the Feather's battery jack order (X1.1 GND, X1.2 VBAT), so a
      straight-through JST PH cable is correct.
  PicoSpinn.pretty/Adafruit_5807_HUSB238_Breakout.kicad_mod
      Adafruit #5807 USB-C PD dummy breakout (HUSB238) mounted on the carrier: one 0.1" row
      of 6 pins (SDA, SCL, V+, gap, GND, D-, D+) and two M2.5 holes, positions taken from
      Adafruit's EagleCAD board file. Pads are numbered by row position 1..7 (4 is empty).
  PicoSpinn.pretty/Bench_5V_In_Header_1x02.kicad_mod
      0.1" 2-pin bench-supply input, 1 GND, 2 +5V (fits a keyed Molex KK 254 header).
  PicoSpinn.pretty/Feather_Socket_1x16_1x12.kicad_mod
      A Feather (RP2350 #6000 pin-out) in two female headers: pads L1..L16 (long header, from
      the USB end) and S1..S12 (short header, S1 = BAT opposite L5 = A0), rows 0.8" apart.
      Positions from Adafruit's Feather RP2350 board file.
  PicoSpinn.kicad_sym: symbols for all of the above, plus Feather_RP2350 (the socket, every pin
  by its silkscreen name) and TPS2553DBV (TI current-limited power switch, SOT-23-6).

Pad geometry for the JST parts is copied from the KiCad standard library footprints
JST_SH_BM03B-SRSS-TB_1x03-1MP_P1.00mm_Vertical and JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical.
Written in the KiCad 7 file format, which KiCad 7, 8 and 9 all open.
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
PRETTY = os.path.join(HERE, "PicoSpinn.pretty")
F = "(effects (font (size 1 1) (thickness 0.15)))"
FS = "(effects (font (size 0.8 0.8) (thickness 0.12)))"


def line(x1, y1, x2, y2, layer="F.SilkS", w=0.12):
    return (f'  (fp_line (start {x1:g} {y1:g}) (end {x2:g} {y2:g}) '
            f'(stroke (width {w:g}) (type solid)) (layer "{layer}"))')


def rect(x1, y1, x2, y2, layer, w):
    return [line(x1, y1, x2, y1, layer, w), line(x2, y1, x2, y2, layer, w),
            line(x2, y2, x1, y2, layer, w), line(x1, y2, x1, y1, layer, w)]


def text(s, x, y, layer="F.SilkS", eff=FS, kind="user"):
    return f'  (fp_text {kind} "{s}" (at {x:g} {y:g}) (layer "{layer}") {eff})'


def tht(num, x, y, shape, size, drill):
    return (f'  (pad "{num}" thru_hole {shape} (at {x:g} {y:g}) (size {size[0]:g} {size[1]:g}) '
            f'(drill {drill:g}) (layers "*.Cu" "*.Mask"))')


def header_row(n, y, x0, first_rect=True):
    """0.1" header, pins along +x from x0. Returns pads + silk outline + fab outline."""
    p = 2.54
    out = []
    for i in range(n):
        out.append(tht(i + 1, x0 + i * p, y, "rect" if i == 0 and first_rect else "oval",
                       (1.7, 1.7), 1.0))
    xl, xr = x0 - 1.27, x0 + (n - 1) * p + 1.27
    out += rect(xl, y - 1.27, xr, y + 1.27, "F.Fab", 0.1)
    # silk: outline with pin-1 notch mark on the left end
    out += [line(xl - 0.06, y - 1.33, xr + 0.06, y - 1.33), line(xr + 0.06, y - 1.33, xr + 0.06, y + 1.33),
            line(xr + 0.06, y + 1.33, xl - 0.06, y + 1.33), line(xl - 0.06, y + 1.33, xl - 0.06, y - 1.33),
            line(xl - 0.6, y - 1.33, xl - 0.6, y + 1.33)]
    return out


def footprint(name, descr, tags, ref_y, val_y, body, model=None, fab_ref_y=0.0):
    s = [f'(footprint "{name}" (version 20221018) (generator picospinn_gen)',
         '  (layer "F.Cu")',
         f'  (descr "{descr}")',
         f'  (tags "{tags}")',
         '  (attr through_hole)',
         text("REF**", 0, ref_y, "F.SilkS", F, "reference"),
         text(name, 0, val_y, "F.Fab", F, "value"),
         text("${REFERENCE}", 0, fab_ref_y, "F.Fab", FS)]
    s += body
    if model:
        s.append(f'  (model "{model}" (offset (xyz 0 0 0)) (scale (xyz 1 1 1)) (rotate (xyz 0 0 0)))')
    s.append(")")
    return "\n".join(s) + "\n"


def swd():
    b = []
    # --- JST SH BM03B-SRSS-TB, vertical, SMD; pads from the KiCad library footprint
    for i, x in enumerate((-1, 0, 1)):
        b.append(f'  (pad "{i+1}" smd roundrect (at {x} 1.325) (size 0.6 1.55) '
                 '(layers "F.Cu" "F.Paste" "F.Mask") (roundrect_rratio 0.25))')
    for x in (-2.3, 2.3):   # mechanical tabs, no net
        b.append(f'  (pad "" smd roundrect (at {x} -1.2) (size 1.2 1.8) '
                 '(layers "F.Cu" "F.Paste" "F.Mask") (roundrect_rratio 0.208333))')
    b += rect(-2.5, -1.9, 2.5, 1.0, "F.Fab", 0.1)
    b += [line(-2.61, -0.04, -2.61, 1.11), line(-2.61, 1.11, -1.56, 1.11), line(-1.56, 1.11, -1.56, 2.1),
          line(2.61, -0.04, 2.61, 1.11), line(2.61, 1.11, 1.56, 1.11), line(-1.44, -2.01, 1.44, -2.01)]
    # --- 0.1" 1x03 header below it, same left-to-right order
    hy = 5.2
    b += header_row(3, hy, -2.54)
    b += [text("CK", -2.54, hy + 2.2), text("G", 0, hy + 2.2), text("IO", 2.54, hy + 2.2)]
    b += rect(-4.34, -2.6, 4.34, hy + 3.1, "F.CrtYd", 0.05)
    return footprint(
        "Feather_SWD_JST-SH_Header_1x03",
        "Feather SWD on the carrier: JST SH BM03B-SRSS-TB vertical and 0.1in 1x03 header in parallel. "
        "1 SWCLK, 2 GND, 3 SWDIO (Feather debug connector / Raspberry Pi 3-pin debug order). "
        "Fit either or both.",
        "PicoSpinn Feather SWD JST SH 1x03 pin header",
        -3.6, hy + 4.2, b, fab_ref_y=-0.4,
        model="${KICAD7_3DMODEL_DIR}/Connector_JST.3dshapes/JST_SH_BM03B-SRSS-TB_1x03-1MP_P1.00mm_Vertical.wrl")


def pwr():
    b = []
    # --- JST PH B2B-PH-K-S, vertical THT, centred on x=0 (library footprint shifted by -1 mm)
    b.append(tht(1, -1, 0, "roundrect", (1.2, 1.75), 0.75).replace(
        '(layers "*.Cu" "*.Mask"))', '(layers "*.Cu" "*.Mask") (roundrect_rratio 0.208333))'))
    b.append(tht(2, 1, 0, "oval", (1.2, 1.75), 0.75))
    b += rect(-2.95, -1.7, 2.95, 2.8, "F.Fab", 0.1)
    b += rect(-3.06, -1.81, 3.06, 2.91, "F.SilkS", 0.12)
    b += [line(-3.36, -2.11, -2.11, -2.11), line(-3.36, -2.11, -3.36, -0.86)]   # pin-1 corner mark
    b += [text("-", -1, -2.6), text("+", 1, -2.6)]
    # --- 0.1" 1x02 header below it
    hy = 5.6
    b += header_row(2, hy, -1.27)
    b += [text("GND", -1.27, hy + 2.2), text("5V", 1.27, hy + 2.2)]
    b += rect(-3.45, -3.6, 3.45, hy + 3.1, "F.CrtYd", 0.05)
    return footprint(
        "Feather_5V_JST-PH_Header_1x02",
        "Feather 5 V feed on the carrier, to the Feather battery jack: JST PH B2B-PH-K-S vertical and "
        "0.1in 1x02 header in parallel. 1 GND, 2 +5V (Feather X1 order: 1 GND, 2 VBAT). "
        "Straight-through PH cable. Cut the Feather CHG jumper first.",
        "PicoSpinn Feather power JST PH 1x02 pin header",
        -4.4, hy + 4.2, b, fab_ref_y=1.6,
        model="${KICAD7_3DMODEL_DIR}/Connector_JST.3dshapes/JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical.wrl"
    ).replace('(offset (xyz 0 0 0))', '(offset (xyz -1 0 0))')


def husb238():
    """Adafruit #5807. Eagle board coords (y up): row at y=2.54, x = 2.54 .. 17.78 step 2.54,
    x=10.16 empty; holes (2.413, 20.955), (17.653, 20.955); board 20.32 x 23.495, USB-C at
    the top edge. Footprint origin = pad 1 (SDA); KiCad y = -(eagle_y - 2.54)."""
    names = {1: "SDA", 2: "SCL", 3: "V+", 5: "GND", 6: "D-", 7: "D+"}
    small = FS
    b = []
    for n in names:
        x = (n - 1) * 2.54
        b.append(tht(n, x, 0, "rect" if n == 3 else "oval", (1.7, 1.7), 1.0))
        b.append(text(names[n], x, -1.9, eff=small))
    for ex in (2.413, 17.653):   # M2.5 standoff holes, plated, no net
        b.append(f'  (pad "" thru_hole circle (at {ex - 2.54:g} -18.415) (size 4.5 4.5) (drill 2.7) '
                 '(layers "*.Cu" "*.Mask"))')
    x0, x1, y0, y1 = -2.54, 17.78, 2.54, -20.955
    b += rect(x0, y1, x1, y0, "F.Fab", 0.1)
    b += rect(x0 - 0.1, y1 - 0.1, x1 + 0.1, y0 + 0.1, "F.SilkS", 0.12)
    # USB-C receptacle: ~9 mm wide, protrudes ~1 mm past the top edge
    b += rect(7.62 - 4.5, y1 - 1.0, 7.62 + 4.5, y1 + 6.5, "F.Fab", 0.1)
    b += [text("USB-C", 7.62, y1 + 3.0, "F.Fab", FS),
          text("#5807 HUSB238", 7.62, -9.0, "F.SilkS", FS),
          text("5V jumper only, I2C NC", 7.62, -7.4, "F.SilkS", small)]
    b += rect(x0 - 0.5, y1 - 1.5, x1 + 0.5, y0 + 3.4, "F.CrtYd", 0.05)
    return footprint(
        "Adafruit_5807_HUSB238_Breakout",
        "Adafruit #5807 USB Type C Power Delivery Dummy Breakout (HUSB238), mounted flat on the carrier. "
        "Row: 1 SDA, 2 SCL, 3 V+, 4 (none), 5 GND, 6 D-, 7 D+. Two M2.5 holes. USB-C overhangs the top edge "
        "by about 1 mm: place at the board edge. Keep the 5 V jumper, leave SDA/SCL unconnected.",
        "PicoSpinn Adafruit 5807 HUSB238 USB-C PD breakout",
        y1 - 2.5, 4.6, b, fab_ref_y=-12.0)


def bench():
    b = [tht(1, 0, 0, "rect", (1.7, 1.7), 1.0), tht(2, 2.54, 0, "oval", (1.7, 1.7), 1.0)]
    b += rect(-1.27, -1.27, 3.81, 1.27, "F.Fab", 0.1)
    # keyed-housing outline (Molex KK 254 body, ramp side marked)
    b += rect(-1.3, -2.9, 3.84, 2.9, "F.SilkS", 0.12)
    b += [line(-1.3, 2.2, 3.84, 2.2)]
    b += [text("-", 0, -3.7), text("+", 2.54, -3.7), text("5V IN", 1.27, 3.8)]
    b += rect(-1.8, -4.4, 4.34, 4.6, "F.CrtYd", 0.05)
    return footprint(
        "Bench_5V_In_Header_1x02",
        "Bench-supply 5 V input, 0.1in 2-pin (fits a keyed Molex KK 254 header). 1 GND, 2 +5V.",
        "PicoSpinn bench supply 5V input header",
        -5.2, 5.4, b, fab_ref_y=0.0)


# Feather RP2350 #6000 header pins, from the USB end (Adafruit board file, 2026-11-16)
FEATHER_LONG = ["RST", "3V", "3V", "GND", "A0", "A1", "A2", "A3", "D24", "D25", "SCK", "MOSI", "MISO", "RX", "TX", "PCS"]
FEATHER_SHORT = ["BAT", "EN", "USB", "D13", "D12", "D11", "D10", "D9", "D6", "D5", "SCL", "SDA"]


def feather_socket():
    p = 2.54
    b = []
    for i, nm in enumerate(FEATHER_LONG):
        b.append(tht(f"L{i + 1}", i * p, 0, "rect" if i == 0 else "oval", (1.7, 1.7), 1.0))
    for j, nm in enumerate(FEATHER_SHORT):
        b.append(tht(f"S{j + 1}", (j + 4) * p, -20.32, "rect" if j == 0 else "oval", (1.7, 1.7), 1.0))
    # Feather outline (50.8 x 22.86 mm), USB-C at the left end
    x0, x1, y0, y1 = -6.35, 44.45, 1.27, -21.59
    b += rect(x0, y1, x1, y0, "F.Fab", 0.1)
    b += rect(-7.6, -14.0, -5.6, -7.2, "F.Fab", 0.1)                      # USB-C receptacle
    b += [text("USB", -4.2, -10.6, "F.Fab", FS)]
    # silkscreen: the two socket strips, and every pin's name between the rows
    b += rect(-1.33, -1.33, 15 * p + 1.33, 1.33, "F.SilkS", 0.12)
    b += rect(4 * p - 1.33, -20.32 - 1.33, 15 * p + 1.33, -20.32 + 1.33, "F.SilkS", 0.12)
    # pin names on the fab layer (parts sit under the Feather on the carrier, so not on silk)
    tiny = "(effects (font (size 0.8 0.8) (thickness 0.12)) (justify left))"
    for i, nm in enumerate(FEATHER_LONG):
        b.append(f'  (fp_text user "{nm}" (at {i * p:g} -2.0 90) (layer "F.Fab") {tiny})')
    for j, nm in enumerate(FEATHER_SHORT):
        b.append(f'  (fp_text user "{nm}" (at {(j + 4) * p:g} -18.3 90) (layer "F.Fab") {tiny.replace("justify left", "justify right")})')
    b.append(text("BAT", 4 * p - 3.3, -20.32, "F.SilkS", FS))
    # courtyard: the two socket strips only. The Feather itself sits ~8.5 mm up on the sockets, so
    # low parts (0805, SOIC) may go underneath it, between the rows (outline on F.Fab)
    b += rect(-1.6, -1.6, 15 * p + 1.6, 1.6, "F.CrtYd", 0.05)
    b += rect(4 * p - 1.6, -20.32 - 1.6, 15 * p + 1.6, -20.32 + 1.6, "F.CrtYd", 0.05)
    return footprint(
        "Feather_Socket_1x16_1x12",
        "Adafruit Feather in female headers: 1x16 (L1..L16 from the USB end) and 1x12 (S1 = BAT, opposite L5), "
        "rows 0.8in apart. Feather RP2350 #6000 pin-out. Outline on F.Fab.",
        "PicoSpinn Feather socket RP2350",
        2.9, -23.2, b, fab_ref_y=-10.0).replace('(fp_text reference "REF**" (at 0 ', '(fp_text reference "REF**" (at 19.05 ')


def sym_pin2(name, num, x, y, ang, kind="passive"):
    return (f'      (pin {kind} line (at {x:g} {y:g} {ang}) (length 2.54)\n'
            f'        (name "{name}" (effects (font (size 1.27 1.27))))\n'
            f'        (number "{num}" (effects (font (size 1.27 1.27)))))')


def symbol2(name, ref, fp, desc, left, right, half_w=7.62):
    """Pins on both sides: lists of (name, number[, type]); None leaves a gap."""
    n = max(len(left), len(right))
    top = 1.27 * n + 1.27
    bot = top - 2.54 * n - 1.27
    pins = []
    for side, lst in (("L", left), ("R", right)):
        for k, p in enumerate(lst):
            if p is None:
                continue
            nm, num = p[0], p[1]
            kind = p[2] if len(p) > 2 else "passive"
            y = top - 2.54 - 2.54 * k
            if side == "L":
                pins.append(sym_pin2(nm, num, -half_w - 2.54, y, 0, kind))
            else:
                pins.append(sym_pin2(nm, num, half_w + 2.54, y, 180, kind))
    return f'''  (symbol "{name}" (pin_names (offset 1.016)) (in_bom yes) (on_board yes)
    (property "Reference" "{ref}" (at 0 {top + 1.27:g} 0) (effects (font (size 1.27 1.27))))
    (property "Value" "{name}" (at 0 {bot - 1.27:g} 0) (effects (font (size 1.27 1.27))))
    (property "Footprint" "{fp}" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
    (property "Datasheet" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
    (property "ki_description" "{desc}" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
    (symbol "{name}_0_1"
      (rectangle (start {-half_w:g} {top:g}) (end {half_w:g} {bot:g}) (stroke (width 0.254) (type default)) (fill (type background))))
    (symbol "{name}_1_1"
{chr(10).join(pins)}))
'''

# A 3 mm through-hole LED. A copy of KiCad's Device:LED, kept here so the carrier does not depend
# on which KiCad version's Device library is installed (KiCad 8/9 changed that symbol).
LED_SYMBOL = r"""  (symbol "LED" (pin_numbers hide) (pin_names (offset 1.016) hide) (in_bom yes) (on_board yes)
    (property "Reference" "D" (at 0 2.54 0)
      (effects (font (size 1.27 1.27)))
    )
    (property "Value" "LED" (at 0 -2.54 0)
      (effects (font (size 1.27 1.27)))
    )
    (property "Footprint" "LED_THT:LED_D3.0mm" (at 0 0 0)
      (effects (font (size 1.27 1.27)) hide)
    )
    (property "Datasheet" "~" (at 0 0 0)
      (effects (font (size 1.27 1.27)) hide)
    )
    (property "ki_keywords" "LED diode" (at 0 0 0)
      (effects (font (size 1.27 1.27)) hide)
    )
    (property "ki_description" "Light emitting diode" (at 0 0 0)
      (effects (font (size 1.27 1.27)) hide)
    )
    (property "ki_fp_filters" "LED* LED_SMD:* LED_THT:*" (at 0 0 0)
      (effects (font (size 1.27 1.27)) hide)
    )
    (symbol "LED_0_1"
      (polyline
        (pts
          (xy -1.27 -1.27)
          (xy -1.27 1.27)
        )
        (stroke (width 0.254) (type default))
        (fill (type none))
      )
      (polyline
        (pts
          (xy -1.27 0)
          (xy 1.27 0)
        )
        (stroke (width 0) (type default))
        (fill (type none))
      )
      (polyline
        (pts
          (xy 1.27 -1.27)
          (xy 1.27 1.27)
          (xy -1.27 0)
          (xy 1.27 -1.27)
        )
        (stroke (width 0.254) (type default))
        (fill (type none))
      )
      (polyline
        (pts
          (xy -3.048 -0.762)
          (xy -4.572 -2.286)
          (xy -3.81 -2.286)
          (xy -4.572 -2.286)
          (xy -4.572 -1.524)
        )
        (stroke (width 0) (type default))
        (fill (type none))
      )
      (polyline
        (pts
          (xy -1.778 -0.762)
          (xy -3.302 -2.286)
          (xy -2.54 -2.286)
          (xy -3.302 -2.286)
          (xy -3.302 -1.524)
        )
        (stroke (width 0) (type default))
        (fill (type none))
      )
    )
    (symbol "LED_1_1"
      (pin passive line (at -3.81 0 0) (length 2.54)
        (name "K" (effects (font (size 1.27 1.27))))
        (number "1" (effects (font (size 1.27 1.27))))
      )
      (pin passive line (at 3.81 0 180) (length 2.54)
        (name "A" (effects (font (size 1.27 1.27))))
        (number "2" (effects (font (size 1.27 1.27))))
      )
    )
  )
"""


def sym_pin(name, num, y):
    return (f'      (pin passive line (at -5.08 {y:g} 0) (length 2.54)\n'
            f'        (name "{name}" (effects (font (size 1.27 1.27))))\n'
            f'        (number "{num}" (effects (font (size 1.27 1.27)))))')


def symbol(name, ref, fp, desc, pins):
    h = 1.27 + 1.27 * len(pins)
    ys = [h - 1.27 - 2.54 * i for i in range(len(pins))]
    top = ys[0] + 1.27 + 1.27
    bot = ys[-1] - 2.54
    norm = [p if isinstance(p, tuple) else (p, str(i + 1)) for i, p in enumerate(pins)]
    pin_txt = "\n".join(sym_pin(n, num, y) for (n, num), y in zip(norm, ys))
    return f'''  (symbol "{name}" (pin_names (offset 1.016)) (in_bom yes) (on_board yes)
    (property "Reference" "{ref}" (at 0 {top + 1.27:g} 0) (effects (font (size 1.27 1.27))))
    (property "Value" "{name}" (at 0 {bot - 1.27:g} 0) (effects (font (size 1.27 1.27))))
    (property "Footprint" "{fp}" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
    (property "Datasheet" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
    (property "ki_keywords" "PicoSpinn Feather carrier" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
    (property "ki_description" "{desc}" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
    (symbol "{name}_0_1"
      (rectangle (start -2.54 {top:g}) (end 7.62 {bot:g}) (stroke (width 0.254) (type default)) (fill (type background))))
    (symbol "{name}_1_1"
{pin_txt}))
'''


def main():
    os.makedirs(PRETTY, exist_ok=True)
    with open(os.path.join(PRETTY, "Feather_SWD_JST-SH_Header_1x03.kicad_mod"), "w") as f:
        f.write(swd())
    with open(os.path.join(PRETTY, "Feather_5V_JST-PH_Header_1x02.kicad_mod"), "w") as f:
        f.write(pwr())
    with open(os.path.join(PRETTY, "Feather_Socket_1x16_1x12.kicad_mod"), "w") as f:
        f.write(feather_socket())
    with open(os.path.join(PRETTY, "Adafruit_5807_HUSB238_Breakout.kicad_mod"), "w") as f:
        f.write(husb238())
    with open(os.path.join(PRETTY, "Bench_5V_In_Header_1x02.kicad_mod"), "w") as f:
        f.write(bench())
    lib = ["(kicad_symbol_lib (version 20220914) (generator picospinn_gen)",
           symbol("Feather_SWD", "J", "PicoSpinn:Feather_SWD_JST-SH_Header_1x03",
                  "SWD cable to one Feather: JST SH + 0.1in header. 1 SWCLK, 2 GND, 3 SWDIO",
                  ["SWCLK", "GND", "SWDIO"]),
           symbol("Feather_5V", "J", "PicoSpinn:Feather_5V_JST-PH_Header_1x02",
                  "5 V to one Feather battery jack: JST PH + 0.1in header. 1 GND, 2 +5V",
                  ["GND", "+5V"]),
           symbol("Adafruit_5807_HUSB238", "U", "PicoSpinn:Adafruit_5807_HUSB238_Breakout",
                  "Adafruit 5807 USB-C PD dummy breakout (HUSB238). Keep the 5V jumper; leave SDA/SCL NC",
                  [("SDA", "1"), ("SCL", "2"), ("V+", "3"), ("GND", "5"), ("D-", "6"), ("D+", "7")]),
           symbol("Bench_5V_In", "J", "PicoSpinn:Bench_5V_In_Header_1x02",
                  "Bench-supply 5 V input, 0.1in 2-pin. 1 GND, 2 +5V",
                  ["GND", "+5V"]),
           symbol2("Feather_RP2350", "U", "PicoSpinn:Feather_Socket_1x16_1x12",
                   "Adafruit Feather RP2350 (#6000) in a socket. L1..L16: long header from the USB end; S1..S12: short header",
                   [(nm, f"L{i + 1}") for i, nm in enumerate(FEATHER_LONG)],
                   [(nm, f"S{j + 1}") for j, nm in enumerate(FEATHER_SHORT)]),
           symbol2("TPS2553DBV", "U", "Package_TO_SOT_SMD:SOT-23-6",
                   "TI TPS2553 current-limited power switch, EN active high, SOT-23-6. ILIM resistor to GND sets the limit",
                   [("IN", "1", "power_in"), ("EN", "3", "input"), ("GND", "2", "power_in")],
                   [("OUT", "6", "power_out"), ("~{FAULT}", "4", "open_collector"), ("ILIM", "5", "passive")], half_w=7.62),
           LED_SYMBOL,
           ")"]
    with open(os.path.join(HERE, "PicoSpinn.kicad_sym"), "w") as f:
        f.write("\n".join(lib) + "\n")


if __name__ == "__main__":
    main()
