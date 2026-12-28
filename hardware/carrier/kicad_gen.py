# SPDX-License-Identifier: CERN-OHL-P-2.0
# Copyright 2026 Lucas S. Hindman
"""
Small helpers to write a KiCad 7 schematic from a netlist: every symbol pin gets a short wire and
a net label (or a no-connect flag), so the drawing is generated from the same table the checks
use. Library symbols are copied from the KiCad libraries (and PicoSpinn.kicad_sym) into the file.
"""
import os
import re
import uuid as _uuid

KICAD_SYM = os.environ.get("KICAD_SYMBOL_DIR", "/usr/share/kicad/symbols")
GRID = 1.27


def uid():
    return str(_uuid.uuid4())


def snap(v):
    return round(round(v / GRID) * GRID, 4)


# ------------------------------------------------------------------ s-expressions
def tokenize(t):
    i, n = 0, len(t)
    while i < n:
        c = t[i]
        if c in "()":
            yield c
            i += 1
        elif c.isspace():
            i += 1
        elif c == '"':
            j = i + 1
            buf = []
            while t[j] != '"':
                if t[j] == "\\":
                    j += 1
                buf.append(t[j])
                j += 1
            yield ("str", "".join(buf))
            i = j + 1
        else:
            j = i
            while j < n and not t[j].isspace() and t[j] not in "()":
                j += 1
            yield t[i:j]
            i = j


def parse(t):
    stack = [[]]
    for tok in tokenize(t):
        if tok == "(":
            stack.append([])
        elif tok == ")":
            x = stack.pop()
            stack[-1].append(x)
        else:
            stack[-1].append(tok[1] if isinstance(tok, tuple) else tok)
    return stack[0][0]


def raw_block(text, start):
    d = 0
    for j in range(start, len(text)):
        if text[j] == "(":
            d += 1
        elif text[j] == ")":
            d -= 1
            if d == 0:
                return text[start:j + 1]
    raise ValueError("unbalanced")


class LibSymbol:
    def __init__(self, lib_id, libfile):
        self.lib_id = lib_id
        name = lib_id.split(":", 1)[1]
        text = open(libfile).read()
        i = text.find(f'(symbol "{name}"')
        if i < 0:
            raise KeyError(lib_id)
        self.raw = raw_block(text, i)
        if "(extends " in self.raw[:400]:
            raise ValueError(f"{lib_id} extends another symbol: not supported")
        tree = parse(self.raw)
        self.props = {}
        self.pins = {}            # number -> (unit, x, y, angle, name, type)
        for item in tree[2:]:
            if isinstance(item, list) and item and item[0] == "property":
                at = next(x for x in item if isinstance(x, list) and x[0] == "at")
                self.props[item[1]] = (item[2], float(at[1]), float(at[2]), float(at[3]) if len(at) > 3 else 0.0)
            if isinstance(item, list) and item and item[0] == "symbol":
                m = re.match(r".*_(\d+)_(\d+)$", item[1])
                unit = int(m.group(1))
                for sub in item[2:]:
                    if isinstance(sub, list) and sub and sub[0] == "pin":
                        at = next(x for x in sub if isinstance(x, list) and x[0] == "at")
                        nm = next(x for x in sub if isinstance(x, list) and x[0] == "name")[1]
                        num = next(x for x in sub if isinstance(x, list) and x[0] == "number")[1]
                        self.pins[num] = (unit, float(at[1]), float(at[2]), int(float(at[3])), nm, sub[1])
        self.units = sorted({p[0] for p in self.pins.values()} - {0}) or [1]

    def embedded(self):
        name = self.lib_id.split(":", 1)[1]
        return self.raw.replace(f'(symbol "{name}"', f'(symbol "{self.lib_id}"', 1)

    def pins_of_unit(self, unit):
        return {n: p for n, p in self.pins.items() if p[0] in (0, unit)}


class Schematic:
    def __init__(self, project, title, paper="A1", libfiles=None):
        self.project, self.title, self.paper = project, title, paper
        self.root = uid()
        self.libs = {}
        self.libfiles = libfiles or {}
        self.items = []
        self.netmap = {}          # (ref, pin) -> net, for the checks
        self.refs = {}

    def lib(self, lib_id):
        if lib_id not in self.libs:
            libname = lib_id.split(":", 1)[0]
            f = self.libfiles.get(libname, os.path.join(KICAD_SYM, f"{libname}.kicad_sym"))
            self.libs[lib_id] = LibSymbol(lib_id, f)
        return self.libs[lib_id]

    def text(self, s, x, y, size=2.54):
        self.items.append(f'  (text "{s}" (at {snap(x)} {snap(y)} 0)\n    (effects (font (size {size} {size}) bold) (justify left bottom))\n    (uuid {uid()}))')

    def place(self, ref, lib_id, x, y, nets, value=None, footprint=None, unit=1, wire=2.54, extra_props=None):
        """nets: {pin number: net name or None (no-connect)}; every pin of the unit must be listed."""
        L = self.lib(lib_id)
        x, y = snap(x), snap(y)
        pins = L.pins_of_unit(unit)
        missing = set(pins) - set(nets)
        if missing:
            raise ValueError(f"{ref}: pins without a net or NC: {sorted(missing)}")
        props = []
        for key in ("Reference", "Value", "Footprint", "Datasheet"):
            v0, px, py, pa = L.props.get(key, ("", 0, 0, 0))
            v = {"Reference": ref, "Value": value if value is not None else v0,
                 "Footprint": footprint if footprint is not None else v0}.get(key, v0)
            hide = " hide" if key in ("Footprint", "Datasheet") else ""
            props.append(f'    (property "{key}" "{v}" (at {snap(x + px)} {snap(y - py)} {int(pa)})\n'
                         f'      (effects (font (size 1.27 1.27)){hide}))')
        for k, v in (extra_props or {}).items():
            props.append(f'    (property "{k}" "{v}" (at {x} {y} 0)\n      (effects (font (size 1.27 1.27)) hide))')
        pin_lines = "\n".join(f'    (pin "{n}" (uuid {uid()}))' for n in pins)
        self.items.append(
            f'  (symbol (lib_id "{lib_id}") (at {x} {y} 0) (unit {unit})\n'
            f'    (in_bom yes) (on_board yes) (dnp no)\n    (uuid {uid()})\n' + "\n".join(props) + "\n" + pin_lines + "\n"
            f'    (instances\n      (project "{self.project}"\n        (path "/{self.root}" (reference "{ref}") (unit {unit}))))\n  )')
        self.refs[ref] = (lib_id, value, footprint)
        for num, (_, px, py, ang, _nm, _t) in pins.items():
            ax, ay = snap(x + px), snap(y - py)
            net = nets[num]
            if net is None:
                self.items.append(f'  (no_connect (at {ax} {ay}) (uuid {uid()}))')
                continue
            self.netmap[(ref, num)] = net
            dx, dy = {0: (-1, 0), 180: (1, 0), 90: (0, 1), 270: (0, -1)}[ang]
            ex, ey = snap(ax + dx * wire), snap(ay + dy * wire)
            self.items.append(f'  (wire (pts (xy {ax} {ay}) (xy {ex} {ey}))\n    (stroke (width 0) (type default))\n    (uuid {uid()}))')
            la, just = {(-1, 0): (180, "right"), (1, 0): (0, "left"), (0, 1): (270, "right"), (0, -1): (90, "left")}[(dx, dy)]
            self.items.append(f'  (label "{net}" (at {ex} {ey} {la})\n    (effects (font (size 1.27 1.27)) (justify {just} bottom))\n    (uuid {uid()}))')

    def write(self, path):
        lib_syms = "\n".join("    " + L.embedded().replace("\n", "\n    ") for L in self.libs.values())
        out = [f'(kicad_sch (version 20230121) (generator eeschema)\n  (uuid {self.root})\n  (paper "{self.paper}")\n'
               f'  (title_block (title "{self.title}") (company "PicoSpinn") (comment 1 "Generated by hardware/carrier/gen_carrier.py - edit the script, not this file"))\n'
               f'  (lib_symbols\n{lib_syms}\n  )']
        out += self.items
        out.append('  (sheet_instances\n    (path "/" (page "1")))\n)')
        with open(path, "w") as f:
            f.write("\n".join(out) + "\n")
