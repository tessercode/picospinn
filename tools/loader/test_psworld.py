#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""Scripted worlds (experiment level 7): the compiler (psworld.py), psload's checks of its code, and, with a psim
(firmware/tests: test_psworld.py PSIM), the firmware: a scripted copy of the paddle gives the built-in paddle's run to
the spike, a folded constant is what the interpreter works out, and a blob whose script the firmware cannot run
safely is refused.

    python3 tools/loader/test_psworld.py [PSIM]
"""
import copy
import json
import os
import struct
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
import psload  # noqa: E402
import psworld  # noqa: E402

PSIM = sys.argv.pop(1) if len(sys.argv) > 1 and not sys.argv[1].startswith("-") else None
PADDLE = os.path.join(HERE, "examples", "worlds", "paddle.world")
EYE = os.path.join(ROOT, "notebook", "book3", "08-paddle", "paddle_eye.json")
OP = {n: k for k, n in enumerate(psworld.OPS) if n}


def load(path):
    with open(path) as f:
        return json.load(f)


def ins(op, arg=0):
    return OP[op] | (arg & 0xFFFFFF) << 8


def paddle_script(**over):
    with open(PADDLE) as f:
        return psworld.compile_script(f.read(), over)


def scripted(exp, sc):
    e = copy.deepcopy(exp)
    e["world"] = dict({k: v for k, v in e["world"].items() if k != "type"}, type="script", script=sc)
    return e


def encode(exp):
    exp = dict(exp, target=psload.LARGE) if "target" not in exp else exp     # (no tile warning: these run in psim)
    return psload.encode(exp)


class Compiler(unittest.TestCase):
    def test_the_paddle_compiles(self):
        sc = paddle_script()
        self.assertEqual((sc["format"], sc["name"], sc["state"]), (1, "paddle", ["bx", "bh", "px", "bv"]))
        self.assertTrue(sc["begin"] and sc["step"] and sc["rate"])
        self.assertLessEqual(sc["stack"], psworld.MAX_STACK)
        self.assertEqual(paddle_script(speed=0.004)["params"]["speed"], 0.004)

    def refused(self, text, why):
        with self.assertRaises(psworld.WorldError) as e:
            psworld.compile_script(text)
        self.assertIn(why, str(e.exception))

    def test_what_it_refuses(self):
        self.refused("state a\nstep:\n    a = 1\n", "world NAME")
        self.refused("world w\nstate s1 s2 s3 s4 s5 s6 s7 s8 s9\n", "at most 8")
        self.refused("world w\nstate i\n", "cannot be a state number's name")
        self.refused("world w\nstate a\nrate:\n    a = 1\n    return 0\n", "rate cannot change the state")
        self.refused("world w\nstep:\n    return 1\n", "returns nothing")
        self.refused("world w\nrate:\n    return\n", "rate returns a probability")
        self.refused("world w\nstep:\n    x = nope\n", "nope is not")
        self.refused("world w\nstep:\n    x = how\n", "how is not known in step")
        self.refused("world w\nbegin:\n    end(well)\n", "end(well)")
        self.refused("world w\nstep:\n    end(maybe)\n", "end(well)")
        self.refused("world w\nstep:\n    x = hashmod(k, 1)\n", "a key is a whole number")
        self.refused("world w\nstep:\n    x = count(5)\n", "count(k)")
        self.refused("world w\nstep:\n    while 1:\n        pass\n", "While")
        self.refused("world w\nstep:\n    x = 2 ** 3\n", "only + - * /")
        self.refused("world w\nparam p = 1\nstep:\n    p = 2\n", "p cannot be set")
        self.refused("world w\nparam p = 40000\n", "does not fit Q16.16")
        self.refused("world w\nstep:\n    row(" + ", ".join("1" * 8) + ")\n", "1 to 7 numbers")
        self.refused("world w\nstep:\n" + "".join(f"    x{k} = {k}\n" for k in range(17)), "more than 16")
        self.refused("world w\nstep:\n" + "    x = 1\n" * 600, "more than the 1024")
        with self.assertRaises(psworld.WorldError):
            psworld.compile_script("world w\nparam p = 1\n", {"q": 2})

    def ok(self, text, nout=2):
        sc = psworld.compile_script(text)
        for k, which in enumerate(("begin", "step", "rate")):
            self.assertTrue(psload.script_program_ok(sc[which], k, len(sc["state"]), sc["nlocal"], sc["stack"], nout), which)
        return sc

    def test_what_the_review_found(self):
        # a bare return last in a branch; a branch of nothing but pass
        self.ok("world w\nstate a\nstep:\n    a = a + 1\n    if a > 3:\n        return\n")
        self.ok("world w\nstate a\nbegin:\n    if episode > 1:\n        a = 1\n    else:\n        return\n")
        self.ok("world w\nstate a\nstep:\n    if a:\n        pass\n    else:\n        pass\n")
        # many guards: each return ends the program there, and leaves no jump waiting
        self.ok("world w\nstate a\nstep:\n" + "".join(f"    if a == {k}:\n        return\n" for k in range(70)))
        # a number no one takes, in a branch
        self.ok("world w\nstate a\nstep:\n    if a > 1:\n        abs(a)\n        count(0)\n    a = 1\n")
        # rate reads the state shown, not the world as it is now
        for bad in ("episode", "wins", "losses", "coin(7)", "hashmod(1, 0.5)", "data(0)"):
            with self.assertRaises(psworld.WorldError, msg=bad):
                psworld.compile_script(f"world w\nrate:\n    return {bad}\n")
        self.ok("world w\nstate e\nrate:\n    return hashmod(1, 0.5, e)\n")
        # count past the world's outputs: said by name
        with self.assertRaises(psworld.WorldError):
            psworld.compile_script("world w\nstep:\n    x = count(2)\n", nout=2)
        e = scripted(load(EYE), psworld.compile_script("world w\nstep:\n    x = count(2)\n"))
        with self.assertRaises(psload.ExperimentError) as c:
            encode(e)
        self.assertIn("count(2)", str(c.exception))

    def test_what_the_second_review_found(self):
        # comment-only lines, at any indent, inside a program
        self.ok("world w\nstate a\nstep:\n# a note\n    a = 1\n  # another\n    a = a + 1\n")
        # a number whose low byte is COUNT's is a number, not a count
        e = scripted(load(EYE), psworld.compile_script("world w\nstate a\nstep:\n    a = 200.000565\n"))
        encode(e)
        # the messages say what is wrong
        with self.assertRaises(psworld.WorldError) as c:
            psworld.compile_script("world w\nrate:\n    return data(0)\n")
        self.assertIn("not for rate", str(c.exception))
        deep = "a"
        for _ in range(40):
            deep = f"(a + {deep})"
        with self.assertRaises(psworld.WorldError) as c:
            psworld.compile_script(f"world w\nstate a\nstep:\n    a = {deep}\n")
        self.assertIn("too deep", str(c.exception))

    def test_into_keeps_only_what_every_world_has(self):
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, "x.json")
            r = subprocess.run([sys.executable, os.path.join(HERE, "psworld.py"), "into", EYE, PADDLE, "-o", out],
                               capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("left out", r.stderr)
            w = load(out)["world"]
        self.assertEqual(set(w) - {"type", "script"}, set(load(EYE)["world"]) & set(psworld.SHARED))
        self.assertNotIn("fall_steps", w)

    def test_if_elif_else_and_bare_returns_land_where_they_should(self):
        sc = psworld.compile_script("world w\nstate a\nstep:\n    if a > 1:\n        a = 1\n    elif a < 0:\n        return\n"
                                    "    else:\n        a = a + 1\n    row(a)\n")
        self.assertTrue(psload.script_program_ok(sc["step"], 1, 1, sc["nlocal"], sc["stack"], 0))


class Checks(unittest.TestCase):
    def test_psload_refuses_code_the_firmware_would(self):
        e = scripted(load(EYE), paddle_script())
        encode(e)
        for which, code in (("step", [ins("ADD")]), ("step", [ins("JMP", 3)]), ("rate", [ins("PUSH", 1), ins("STORES", 0)]),
                            ("step", [ins("LOADS", 4), ins("POP")]), ("step", [45]), ("rate", [ins("PUSH", 1), ins("POP")] * 129)):
            bad = copy.deepcopy(e)
            bad["world"]["script"][which] = code
            with self.assertRaises(psload.ExperimentError):
                encode(bad)

    def test_a_long_program_is_several_records(self):
        e = scripted(load(EYE), paddle_script())
        e["world"]["script"]["step"] = [ins("PUSHW"), 7, ins("POP")] * 200
        words = encode(e)
        recs, i = [], 5
        while i < len(words):
            recs.append((words[i] >> 24, (words[i] >> 16) & 0xFF))
            i += 1 + ((words[i] >> 16) & 0xFF)
        scripts = [n for t, n in recs if t == psload.REC_SCRIPT]
        self.assertEqual(scripts[:-1], [255] * (len(scripts) - 1))
        self.assertEqual(sum(scripts), len(e["world"]["script"]["begin"]) + 600 + len(e["world"]["script"]["rate"]))


@unittest.skipUnless(PSIM, "give a psim to run the firmware's own")
class Firmware(unittest.TestCase):
    def run_psim(self, words, steps, d):
        blob, csv, world = (os.path.join(d, n) for n in ("x.bin", "x.csv", "x.world"))
        with open(blob, "wb") as f:
            f.write(struct.pack(f"<{len(words)}I", *words))
        r = subprocess.run([PSIM, blob, str(steps), csv, "--world", world], capture_output=True, text=True)
        if r.returncode:
            return None, r.stderr
        with open(csv) as f, open(world) as g:
            return (f.read(), g.read()), r.stderr

    def test_the_scripted_paddle_is_the_paddle_to_the_spike(self):
        for path, steps in ((EYE, 60000),):
            exp = load(path)
            with tempfile.TemporaryDirectory() as d:
                (spikes_a, world_a), _ = self.run_psim(encode(exp), steps, d)
                (spikes_b, world_b), _ = self.run_psim(encode(scripted(exp, paddle_script())), steps, d)
            self.assertEqual(spikes_a, spikes_b)                    # every spike, the eye's too
            eps = lambda w: [l for l in w.splitlines() if l.startswith("255,")]
            self.assertTrue(len(eps(world_a)) > 50)
            self.assertEqual(eps(world_a), eps(world_b))           # every episode: when, how long, how it ended
            rows = lambda w: [l.split(",")[1:5] for l in w.splitlines()[1:] if not l.startswith("255,")]
            self.assertEqual(rows(world_a), rows(world_b))         # the ball and the paddle, step by step

    def test_a_folded_constant_is_what_the_interpreter_works_out(self):
        exprs = ["{a} / {b}", "{b} / {a}", "{a} * {b}", "{a} - {b} * 3", "{a} / 0", "sqrt({a})", "sqrt({b})", "sin({b})",
                 "cos({a})", "floor({b})", "floor(-{b})", "abs(-{a})", "min({a}, {b})", "max({a}, -{b})", "clamp({a}, -1, 0.5)",
                 "{a} / -{b}", "({a} + {b}) / ({a} - {b})", "{a} > {b}", "{a} <= {b} and {b} > 0", "not {a}",
                 "{a} if {b} < 0 else {b}", "32767 * 2 + {a} - {a}", "-32768 - 1", "0.0001 / 3 + {b} * 0"]
        exprs = exprs + [f"({e}) * 0.5 + {{a}}" for e in exprs]
        # (one row a step: an expression of the state, which the interpreter works out, beside the same of the
        # params, which the compiler folds)
        text = "world w\nstate a b k\nparam pa = 2.71828\nparam pb = -1.41421\nbegin:\n    a = pa\n    b = pb\n    k = 0\nstep:\n"
        for n, e in enumerate(exprs):
            text += (f"    {'if' if n == 0 else 'elif'} k == {n}:\n"
                     f"        row({e.format(a='a', b='b')}, {e.format(a='pa', b='pb')})\n")
        text += "    k = k + 1\n"
        sc = psworld.compile_script(text)
        # (its step spans three SCRIPT records, and its jumps cross from one into the next: the code is read across
        # their headers, a word at a time and by jumps)
        self.assertGreater(len(sc["step"]), 2 * 255)
        exp = load(EYE)
        e = scripted(exp, sc)
        e["world"]["episodes"] = {"pause": 0, "max_steps": 0}
        e["world"]["sides"] = {}
        with tempfile.TemporaryDirectory() as d:
            (_, world), err = self.run_psim(encode(e), len(exprs) + 2, d)
        rows = [l.split(",") for l in world.splitlines()[1:] if l.startswith("6,")]
        self.assertEqual(len(rows), len(exprs))
        for e_, r in zip(exprs, rows):
            self.assertEqual(r[2], r[3], f"{e_}: the interpreter {r[2]}, folded {r[3]}")

    def test_a_place_far_off_is_far_off(self):
        # tuned(r, v) of a v far from every neuron's place fires none (it overflowed once, and fired all)
        e = scripted(load(EYE), psworld.compile_script("world w\nrate:\n    return tuned(1, -32768)\n"))
        with tempfile.TemporaryDirectory() as d:
            (spikes, _), _ = self.run_psim(encode(e), 300, d)
        self.assertEqual([l for l in spikes.splitlines()[1:] if l.split(",")[3] == "129"], [])

    def test_the_firmware_refuses_scripts_it_cannot_run_safely(self):
        exp = scripted(load(EYE), paddle_script())
        good = encode(exp)
        with tempfile.TemporaryDirectory() as d:
            self.assertIsNotNone(self.run_psim(good, 10, d)[0])

            def changed(fn):
                w = list(good)
                fn(w)
                w[4] = psload.crc(w)
                return self.run_psim(w, 10, d)

            def first_script(w):
                i = 5
                while w[i] >> 24 != psload.REC_SCRIPT:
                    i += 1 + ((w[i] >> 16) & 0xFF)
                return i
            # a word of the code made an op it does not know, a state number past the world's, a backward jump
            for bad in (45, ins("LOADS", 7), ins("STORES", 9), ins("JMP", 0), ins("END", 9), ins("ROW", 0), 0):
                out, err = changed(lambda w: w.__setitem__(first_script(w) + 3, bad))
                self.assertIsNone(out, f"{bad:#x} taken")
            # the code's length said wrong in the WORLD record
            def longer(w):
                i = 5
                while w[i] >> 24 != psload.REC_WORLD:
                    i += 1 + ((w[i] >> 16) & 0xFF)
                nout = (w[i + 1] >> 8) & 0xFF
                w[i + 1 + 5 + nout + 2] += 1
            self.assertIsNone(changed(longer)[0])
            # a SCRIPT record where there is no scripted world
            plain = encode(load(EYE))
            w = plain[:5] + plain[5:] + [psload.REC_SCRIPT << 24 | 1 << 16, ins("POP")]
            w[1], w[3] = len(w), w[3] + (1 << 16)
            w[4] = psload.crc(w)
            self.assertIsNone(self.run_psim(w, 10, d)[0])


if __name__ == "__main__":
    unittest.main()
