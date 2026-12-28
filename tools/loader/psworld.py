#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""
psworld: a scripted world (experiment level 7; firmware/include/picospinn/wscript.h), compiled.

A world's rules, written as a short script, compiled to the bytecode one small interpreter runs on the tile
controller, in psim and on the large host's processors, so a scripted world gives the same run everywhere, as the built-in
kinds do. An experiment carries the compiled script in its "world" (psload puts it in WORLD and SCRIPT records):

  psworld.py compile maze.world [-p speed=0.03 ...] [-o maze.script.json]   the script, compiled ("script": {...})
  psworld.py into exp.json maze.world [-p ...] [-o out.json]                exp's "world" made scripted with it
  psworld.py show maze.world                                                 its code, one instruction a line

A script (tools/loader/README.md, "Scripted worlds"):

  world paddle
  state bx bh px bv              the world's state: up to 8 numbers, kept from step to step (a screen shows them)
  param speed = 0.003            a constant (-p name=value replaces it)
  begin:                         at the start of each episode
      if episode == 0:
          px = 0.5
      bx = 0.1 + hashmod(0xB1, 0.8)
      bh = 1
      bv = drift if coin(0xB2) else -drift
  step:                          every step of an episode
      row(bx, bh, px)
      px = clamp(px + (right - left) * speed, 0, 1)
      ...
      if bh <= 0:
          if abs(bx - px) <= half:
              end(well)
          end(badly)
      lean = clamp((bx - px) * 4, -1, 1)
  rate:                          each input neuron's firing probability (0 .. 1), from the state seen
      if channel == 0:
          return tuned(rate, bx)
      return 0

The programs are Python's syntax, a small part of it: assignments (to the state, to `lean` in step, or to names of
their own), if / elif / else, `return` (rate: its value; step: stop here), `pass`, and expressions of numbers,
names, + - * / (unary -), comparisons (chained too), and, or, not, `a if c else b`, and the calls:

  min(a, b)  max(a, b)  clamp(x, lo, hi)  abs(x)  floor(x)  sqrt(x)  sin(x)  cos(x)   (x: a part of a turn)
  hashmod(key, m)       a hashed draw 0 .. m (m excluded), of the world's seed, the episode and key (a whole number
  hashmod(key, m, e)    up to 0xFFFFFF); of episode e
  coin(key)             1 or 0, the same way
  tuned(r, v)           rate: r for a neuron tuned to v (neuron i of n to i / (n - 1) along 0 .. 1)
  count(k)              step: output k's spikes, at the step the world sees
  data(i)               the experiment's DATA word i
  row(a, ...)           step: the step's row (up to 7 numbers)
  end(well | badly | time)   step: the episode ends

and the names episode, wins, losses; how (begin); have, left, right, t (step: steps into the episode);
channel, i, n (rate); well, badly, time (1, 2, 3). Numbers are Q16.16: 1 is 65536, and * and / are fixed point
(a / 0 is 0). Every jump is forward, so a program runs at most its length.
"""
import argparse
import ast
import json
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import psload  # noqa: E402  (its checks of the code: the firmware's own)

ONE = 65536
MAX_STATE, MAX_LOCALS, MAX_STACK = 8, 16, 32
MAX_LEN = {"begin": 1024, "step": 1024, "rate": 256}

OPS = ["", "PUSH", "PUSHW", "LOADS", "STORES", "LOADL", "STOREL", "LOADB", "ADD", "SUB", "MUL", "DIV", "NEG", "ABS",
       "MIN", "MAX", "CLAMP", "LT", "LE", "GT", "GE", "EQ", "NE", "AND", "OR", "NOT", "SEL", "JZ", "JMP", "SIN", "COS",
       "SQRT", "FLOOR", "HASHMOD", "HASHMODN", "COIN", "TUNED", "COUNT", "DATA", "END", "ROW", "LEAN", "RET", "POP", "HALT"]
OP = {n: k for k, n in enumerate(OPS) if n}
BUILTINS = {"episode": 0, "how": 1, "have": 2, "left": 3, "right": 4, "wins": 5, "losses": 6, "t": 7,
            "channel": 8, "i": 9, "n": 10}
WHERE = {"how": {"begin"}, "have": {"step"}, "left": {"step"}, "right": {"step"}, "t": {"step"},
         "channel": {"rate"}, "i": {"rate"}, "n": {"rate"},
         # (rate reads the state the world showed and nothing of the world as it is now: wscript.h)
         "episode": {"begin", "step"}, "wins": {"begin", "step"}, "losses": {"begin", "step"}}
ENDS = {"well": 1, "badly": 2, "time": 3}
SHARED = ("outputs", "seed", "salt", "latency_in", "latency_out", "filter_shift", "episodes", "sides")   # any world's


class WorldError(ValueError):
    pass


def q16(x):
    """Same rounding as the firmware's PS_Q16() (and psload.q16), as a signed word."""
    v = int(x * 65536.0 + (0.5 if x >= 0 else -0.5))
    if not -(1 << 31) <= v < (1 << 31):
        raise WorldError(f"{x} does not fit Q16.16 (-32768 .. 32767.99998)")
    return v


def s32(v):
    v &= 0xFFFFFFFF
    return v - (1 << 32) if v & 0x80000000 else v


def mulq(a, b):
    return s32((a * b) >> 16)


def divq(a, b):
    if b == 0:
        return 0
    q = abs(a * ONE) // abs(b)                      # (C's division: towards 0)
    return s32(q if (a * ONE >= 0) == (b > 0) else -q)


FOLD = {ast.Add: lambda a, b: s32(a + b), ast.Sub: lambda a, b: s32(a - b), ast.Mult: mulq, ast.Div: divq}
BINOPS = {ast.Add: "ADD", ast.Sub: "SUB", ast.Mult: "MUL", ast.Div: "DIV"}
CMPS = {ast.Lt: "LT", ast.LtE: "LE", ast.Gt: "GT", ast.GtE: "GE", ast.Eq: "EQ", ast.NotEq: "NE"}
CMP_FOLD = {ast.Lt: lambda a, b: a < b, ast.LtE: lambda a, b: a <= b, ast.Gt: lambda a, b: a > b,
            ast.GtE: lambda a, b: a >= b, ast.Eq: lambda a, b: a == b, ast.NotEq: lambda a, b: a != b}


class Program:
    """One program's code, built as items (("op", word) a word; ("lit", word) the number after a PUSHW;
    ("jump", op, label); ("label", id)) and made words by finish(), which places the labels."""

    def __init__(self, which, state, params, locals_, nout=None):
        self.which, self.state, self.params, self.locals, self.nout = which, state, params, locals_, nout
        self.code, self.depth, self.most, self.labels = [], 0, 0, 0

    def err(self, node, msg):
        raise WorldError(f"{self.which}, line {getattr(node, 'lineno', '?')}: {msg}")

    def emit(self, op, arg=0, pops=0, pushes=0):
        if not -(1 << 23) <= arg < (1 << 24):
            raise WorldError(f"{self.which}: an argument out of range ({arg})")
        self.code.append(("op", OP[op] | ((arg & 0xFFFFFF) << 8)))
        self.depth += pushes - pops
        self.most = max(self.most, self.depth)

    def push(self, v):
        if -(1 << 23) <= v < (1 << 23):
            self.emit("PUSH", v, 0, 1)
        else:
            self.emit("PUSHW", 0, 0, 1)
            self.code.append(("lit", v & 0xFFFFFFFF))

    def label(self):
        self.labels += 1
        return self.labels

    def jump(self, op, label):
        self.code.append(("jump", op, label))
        if op == "JZ":
            self.depth -= 1

    def place(self, label):
        self.code.append(("label", label))

    # ---- expressions: a constant (folded), or code that leaves one number
    def const(self, e):
        """e's value if it is known now (numbers, params, arithmetic of them), else None."""
        if isinstance(e, ast.Constant) and isinstance(e.value, (int, float)) and not isinstance(e.value, bool):
            return q16(e.value)
        if isinstance(e, ast.Name) and e.id in self.params:
            return self.params[e.id]
        if isinstance(e, ast.Name) and e.id in ENDS:
            return ENDS[e.id] * ONE
        if isinstance(e, ast.UnaryOp) and isinstance(e.op, ast.USub):
            o = e.operand                                   # (-32768 is a number, though 32768 is not)
            if isinstance(o, ast.Constant) and isinstance(o.value, (int, float)) and not isinstance(o.value, bool):
                return q16(-o.value)
            v = self.const(e.operand)
            return None if v is None else s32(-v)
        if isinstance(e, ast.BinOp) and type(e.op) in FOLD:
            a, b = self.const(e.left), self.const(e.right)
            return None if a is None or b is None else FOLD[type(e.op)](a, b)
        return None

    def key(self, e):
        if not (isinstance(e, ast.Constant) and isinstance(e.value, int) and not isinstance(e.value, bool) and 0 <= e.value <= 0xFFFFFF):
            self.err(e, "a key is a whole number written out, 0 .. 0xFFFFFF (0xB1)")
        return e.value

    def expr(self, e):
        v = self.const(e)
        if v is not None:
            return self.push(v)
        if isinstance(e, ast.Name):
            if e.id in self.state:
                return self.emit("LOADS", self.state.index(e.id), 0, 1)
            if e.id in self.locals:
                return self.emit("LOADL", self.locals[e.id], 0, 1)
            if e.id in BUILTINS:
                if self.which not in WHERE.get(e.id, {"begin", "step", "rate"}):
                    self.err(e, f"{e.id} is not known in {self.which}")
                return self.emit("LOADB", BUILTINS[e.id], 0, 1)
            self.err(e, f"{e.id} is not a state number, a param, a name set before, or a builtin")
        if isinstance(e, ast.UnaryOp):
            self.expr(e.operand)
            if isinstance(e.op, ast.USub):
                return self.emit("NEG", 0, 1, 1)
            if isinstance(e.op, ast.Not):
                return self.emit("NOT", 0, 1, 1)
            if isinstance(e.op, ast.UAdd):
                return None
            self.err(e, "only -, + and not")
        if isinstance(e, ast.BinOp):
            if type(e.op) not in BINOPS:
                self.err(e, "only + - * / (fixed point)")
            self.expr(e.left); self.expr(e.right)
            return self.emit(BINOPS[type(e.op)], 0, 2, 1)
        if isinstance(e, ast.BoolOp):
            self.expr(e.values[0])
            for v in e.values[1:]:
                self.expr(v)
                self.emit("AND" if isinstance(e.op, ast.And) else "OR", 0, 2, 1)
            return None
        if isinstance(e, ast.Compare):
            left = e.left
            for k, (op, right) in enumerate(zip(e.ops, e.comparators)):
                if type(op) not in CMPS:
                    self.err(e, "only < <= > >= == !=")
                self.expr(left); self.expr(right)
                self.emit(CMPS[type(op)], 0, 2, 1)
                if k:
                    self.emit("AND", 0, 2, 1)
                left = right
            return None
        if isinstance(e, ast.IfExp):
            self.expr(e.test); self.expr(e.body); self.expr(e.orelse)
            return self.emit("SEL", 0, 3, 1)
        if isinstance(e, ast.Call):
            return self.call(e, value=True)
        self.err(e, f"not an expression a world takes: {ast.dump(e)[:60]}")

    def call(self, e, value):
        if not isinstance(e.func, ast.Name) or e.keywords:
            self.err(e, "a call is name(arguments)")
        f, args = e.func.id, e.args
        plain = {"min": ("MIN", 2), "max": ("MAX", 2), "clamp": ("CLAMP", 3), "abs": ("ABS", 1), "floor": ("FLOOR", 1),
                 "sqrt": ("SQRT", 1), "sin": ("SIN", 1), "cos": ("COS", 1), "data": ("DATA", 1)}
        if self.which == "rate" and (f in ("coin", "data") or (f == "hashmod" and len(args) == 2)):
            self.err(e, f"{f}(...) is not for rate (it reads the world as it is now; hashmod(key, m, episode) is)")
        if f in ("row", "end") and value:
            self.err(e, f"{f}(...) is a statement, not a number")
        if f in plain:
            op, k = plain[f]
            if len(args) != k:
                self.err(e, f"{f} takes {k} argument{'s' if k > 1 else ''}")
            for a in args:
                self.expr(a)
            return self.emit(op, 0, k, 1)
        if f == "hashmod":
            if len(args) not in (2, 3):
                self.err(e, "hashmod(key, m) or hashmod(key, m, episode)")
            key = self.key(args[0])
            if len(args) == 3:
                self.expr(args[2]); self.expr(args[1])
                return self.emit("HASHMODN", key, 2, 1)
            self.expr(args[1])
            return self.emit("HASHMOD", key, 1, 1)
        if f == "coin":
            if len(args) != 1:
                self.err(e, "coin(key)")
            return self.emit("COIN", self.key(args[0]), 0, 1)
        if f == "tuned":
            if self.which != "rate" or len(args) != 2:
                self.err(e, "tuned(rate, place) is for rate")
            self.expr(args[0]); self.expr(args[1])
            return self.emit("TUNED", 0, 2, 1)
        if f == "count":
            if self.which != "step" or len(args) != 1:
                self.err(e, "count(k) is for step")
            k = self.const(args[0])
            most = 4 if self.nout is None else self.nout
            if k is None or k % ONE or not 0 <= k // ONE < most:
                self.err(e, f"count(k): k is an output's number, 0 .. {most - 1}, written out")
            return self.emit("COUNT", k // ONE, 0, 1)
        if f == "row":
            if self.which != "step" or not 1 <= len(args) <= 7:
                self.err(e, "row(...) is for step, with 1 to 7 numbers")
            for a in args:
                self.expr(a)
            return self.emit("ROW", len(args), len(args), 0)
        if f == "end":
            if self.which != "step" or len(args) != 1 or not isinstance(args[0], ast.Name) or args[0].id not in ENDS:
                self.err(e, "end(well), end(badly) or end(time), in step")
            return self.emit("END", ENDS[args[0].id], 0, 0)
        self.err(e, f"{f}() is not a call a world takes")

    # ---- statements
    def block(self, body):
        for s in body:
            self.stmt(s)

    def stmt(self, s):
        if isinstance(s, ast.Pass):
            return
        if isinstance(s, ast.Expr) and isinstance(s.value, ast.Call):
            before = self.depth
            self.call(s.value, value=False)
            if self.depth > before:                         # (a number no one takes: dropped)
                self.emit("POP", 0, 1, 0)
            return None
        if isinstance(s, (ast.Assign, ast.AugAssign)):
            if isinstance(s, ast.Assign):
                if len(s.targets) != 1 or not isinstance(s.targets[0], ast.Name):
                    self.err(s, "one name = an expression")
                name, value = s.targets[0].id, s.value
            else:
                if not isinstance(s.target, ast.Name) or type(s.op) not in BINOPS:
                    self.err(s, "name += an expression (+ - * /)")
                name = s.target.id
                value = ast.BinOp(left=ast.Name(id=name, ctx=ast.Load()), op=s.op, right=s.value, lineno=s.lineno)
            if name in self.params or name in BUILTINS or name in ENDS:
                self.err(s, f"{name} cannot be set")
            if name == "lean":
                if self.which != "step":
                    self.err(s, "lean is for step")
                self.expr(value)
                return self.emit("LEAN", 0, 1, 0)
            self.expr(value)
            if name in self.state:
                if self.which == "rate":
                    self.err(s, "rate cannot change the state")
                return self.emit("STORES", self.state.index(name), 1, 0)
            if name not in self.locals:
                if len(self.locals) >= MAX_LOCALS:
                    self.err(s, f"more than {MAX_LOCALS} names of a program's own")
                self.locals[name] = len(self.locals)
            return self.emit("STOREL", self.locals[name], 1, 0)
        if isinstance(s, ast.If):
            self.expr(s.test)
            skip = self.label()
            self.jump("JZ", skip)
            self.block(s.body)
            if s.orelse:
                out = self.label()
                self.jump("JMP", out)
                self.place(skip)
                self.block(s.orelse)
                self.place(out)
            else:
                self.place(skip)
            return None
        if isinstance(s, ast.Return):
            if self.which == "rate":
                if s.value is None:
                    self.err(s, "rate returns a probability")
                self.expr(s.value)
                return self.emit("RET", 0, 1, 0)
            if s.value is not None:
                self.err(s, f"{self.which} returns nothing (step: end(...) ends the episode)")
            return self.emit("HALT")
        self.err(s, f"not a statement a world takes: {type(s).__name__}")

    def finish(self):
        """The code as words: each label placed, each jump to the very next word dropped (a JZ's condition
        still taken off: POP), until none is left."""
        code = list(self.code)
        while True:
            at, pos = {}, 0
            for item in code:
                if item[0] == "label":
                    at[item[1]] = pos
                else:
                    pos += 1
            pos, changed = 0, False
            for k, item in enumerate(code):
                if item[0] == "label":
                    continue
                if item[0] == "jump" and at[item[2]] == pos + 1:
                    code[k] = ("op", OP["POP"]) if item[1] == "JZ" else None
                    changed = True
                    break
                pos += 1
            if not changed:
                break
            code = [c for c in code if c is not None]
        words, pos = [], 0
        for item in code:
            if item[0] == "label":
                continue
            if item[0] == "jump":
                words.append(OP[item[1]] | ((at[item[2]] - pos - 1) << 8))
            else:
                words.append(item[1])
            pos += 1
        return words


SECTION = re.compile(r"^(begin|step|rate):\s*(#.*)?$")


def compile_script(text, overrides=None, nout=None):
    """A world script's text -> its compiled form: {"format", "name", "state", "nlocal", "stack", "begin", "step",
    "rate"} (the code as words; tools/loader/psload.py checks and encodes it). WorldError says what is wrong."""
    name, state, params, bodies = None, [], {}, {}
    lines, cur = text.splitlines(), None
    for n, raw in enumerate(lines, 1):
        line = raw.split("#", 1)[0].rstrip() if not raw.lstrip().startswith("#") else ""
        m = SECTION.match(raw.rstrip())
        if m:
            cur = m.group(1)
            if cur in bodies:
                raise WorldError(f"line {n}: {cur}: twice")
            bodies[cur] = []
            continue
        if cur and (raw.startswith((" ", "\t")) or not line):
            bodies[cur].append((n, raw if line.strip() else ""))     # (a comment-only line, at any indent: none)
            continue
        cur = None
        if not line:
            continue
        word, _, rest = line.strip().partition(" ")
        if word == "world":
            if name or not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", rest.strip()):
                raise WorldError(f"line {n}: world NAME, once")
            name = rest.strip()
        elif word == "state":
            for s in rest.split():
                if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", s) or s in state or s in BUILTINS or s in ENDS or s == "lean":
                    raise WorldError(f"line {n}: {s!r} cannot be a state number's name")
                state.append(s)
            if len(state) > MAX_STATE:
                raise WorldError(f"line {n}: a world keeps at most {MAX_STATE} numbers")
        elif word == "param":
            pn, eq, pv = rest.partition("=")
            pn = pn.strip()
            if not eq or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", pn) or pn in BUILTINS or pn in ENDS or pn in params:
                raise WorldError(f"line {n}: param NAME = NUMBER")
            try:
                params[pn] = float(pv.strip())
            except ValueError:
                raise WorldError(f"line {n}: param {pn}: {pv.strip()!r} is not a number") from None
        else:
            raise WorldError(f"line {n}: world, state, param, or a program (begin:, step:, rate:)")
    if not name:
        raise WorldError("a script begins with: world NAME")
    for k, v in (overrides or {}).items():
        if k not in params:
            raise WorldError(f"-p {k}: the script has no param {k}")
        params[k] = float(v)
    folded = {k: q16(v) for k, v in params.items()}
    clash = set(folded) & set(state)
    if clash:
        raise WorldError(f"{sorted(clash)}: both a param and a state number")
    out = {"format": 1, "name": name, "state": state, "params": {k: params[k] for k in sorted(params)}}
    nlocal = stack = 0
    for which in ("begin", "step", "rate"):
        src = "\n".join(raw for _, raw in bodies.get(which, []))
        first = bodies[which][0][0] if bodies.get(which) else 1
        try:
            tree = ast.parse(_dedent(src)) if src.strip() else ast.parse("pass")
        except SyntaxError as e:
            raise WorldError(f"{which}, line {first - 1 + (e.lineno or 1)}: {e.msg}") from None
        for node in ast.walk(tree):                         # (line numbers in the script's own)
            if hasattr(node, "lineno"):
                node.lineno += first - 1
        p = Program(which, state, folded, {}, nout)
        p.block(tree.body)
        code = p.finish()
        if len(code) > MAX_LEN[which]:
            raise WorldError(f"{which}: {len(code)} words, more than the {MAX_LEN[which]} it may have")
        if p.most > MAX_STACK:
            raise WorldError(f"{which}: an expression too deep: {p.most} numbers at once (at most {MAX_STACK})")
        prog = ("begin", "step", "rate").index(which)
        if not psload.script_program_ok(code, prog, len(state), MAX_LOCALS, MAX_STACK, 4 if nout is None else nout):
            waiting = _most_waiting(code)
            raise WorldError(f"{which}: more than 64 branches open at once ({waiting}): split it, or nest fewer ifs"
                             if waiting > 64 else f"{which}: the code is not code the world runs (a compiler fault)")
        out[which] = [w & 0xFFFFFFFF for w in code]
        nlocal, stack = max(nlocal, len(p.locals)), max(stack, p.most)
    out["nlocal"], out["stack"] = nlocal, stack
    return out


def _most_waiting(code):
    """The most jumps waiting for their target at once (the firmware allows 64)."""
    spans, k = [], 0
    while k < len(code):
        op, arg = code[k] & 0xFF, code[k] >> 8
        if op in (OP["JZ"], OP["JMP"]):
            spans.append((k, k + 1 + arg))
        k += 2 if op == OP["PUSHW"] else 1
    return max((sum(1 for a, b in spans if a <= k < b) for k in range(len(code))), default=0)


def _dedent(src):
    lines = [l for l in src.splitlines()]
    pads = [len(l) - len(l.lstrip()) for l in lines if l.strip()]
    cut = min(pads) if pads else 0
    return "\n".join(l[cut:] if l.strip() else "" for l in lines)


def show(compiled):
    """Its code, one instruction a line."""
    out = []
    for which in ("begin", "step", "rate"):
        out.append(f"{which}:")
        code, k = compiled[which], 0
        while k < len(code):
            w = code[k]
            op, arg = OPS[w & 0xFF] if (w & 0xFF) < len(OPS) else f"?{w & 0xFF}", w >> 8
            if op == "PUSHW":
                out.append(f"  {k:4} PUSHW {s32(code[k + 1])} ({s32(code[k + 1]) / ONE:g})")
                k += 2
                continue
            if op == "PUSH":
                arg = arg - (1 << 24) if arg & 0x800000 else arg
                out.append(f"  {k:4} PUSH {arg} ({arg / ONE:g})")
            else:
                out.append(f"  {k:4} {op} {arg}" if op not in ("ADD", "SUB", "MUL", "DIV", "NEG", "ABS", "MIN", "MAX", "CLAMP",
                                                                "LT", "LE", "GT", "GE", "EQ", "NE", "AND", "OR", "NOT", "SEL",
                                                                "SIN", "COS", "SQRT", "FLOOR", "TUNED", "DATA", "LEAN", "RET", "POP")
                           else f"  {k:4} {op}")
            k += 1
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description="a scripted world, compiled (experiment level 7)",
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for c in ("compile", "into", "show"):
        a = sub.add_parser(c)
        if c == "into":
            a.add_argument("experiment")
        a.add_argument("script")
        a.add_argument("-p", action="append", default=[], metavar="NAME=VALUE", help="a param's value")
        if c != "show":
            a.add_argument("-o", help="where to write it (else standard output)")
    args = ap.parse_args()
    try:
        over = {}
        for kv in args.p:
            k, eq, v = kv.partition("=")
            if not eq:
                raise WorldError(f"-p {kv}: NAME=VALUE")
            over[k.strip()] = float(v)
        nout = None
        if args.cmd == "into":
            with open(args.experiment) as f:
                exp = json.load(f)
            if isinstance(exp.get("world"), dict) and isinstance(exp["world"].get("outputs"), list):
                nout = len(exp["world"]["outputs"])
        with open(args.script) as f:
            compiled = compile_script(f.read(), over, nout)
    except (WorldError, OSError, ValueError) as e:
        sys.exit(f"psworld: {e}")
    if args.cmd == "show":
        print(show(compiled))
        return
    if args.cmd == "compile":
        out = compiled
    else:
        w = exp.get("world")
        if not isinstance(w, dict):
            sys.exit("psworld: the experiment has no \"world\" to script (give it one: its outputs, episodes ...)")
        keep = {k: v for k, v in w.items() if k in SHARED}     # (what every kind of world has; the old kind's own go)
        gone = sorted(set(w) - set(keep) - {"type", "script"})
        if gone:
            print(f"psworld: the old world's own settings are left out (the script has its own params): {', '.join(gone)}",
                  file=sys.stderr)
        exp["world"] = dict(keep, type="script", script=compiled)
        out = exp
    text = json.dumps(out, indent=1)
    if args.o:
        with open(args.o, "w") as f:
            f.write(text + "\n")
    else:
        print(text)


if __name__ == "__main__":
    main()
