#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""psretime's tests: python3 tools/loader/test_psretime.py"""
import copy
import math
import os
import re
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import psload  # noqa: E402
import psretime  # noqa: E402
from psload import ExperimentError  # noqa: E402


def base():
    return {"dims": [2, 1], "target": psload.LARGE,
            "populations": [{"name": "A", "at": [0, 0], "pop": 1, "n": 20},
                            {"name": "B", "at": [1, 0], "pop": 1, "n": 10, "lif": {"tau": 10, "refrac": 2},
                             "model": {"type": "alif", "tau_a": 200, "da": 0.05, "until": 3000}}],
            "projections": [{"from": "A", "to": "B", "conn": "all_to_all", "weight": 0.1, "delay": 1,
                             "plasticity": {"a_plus": 0.01, "a_minus": 0.01, "tau_plus": 20}},
                            {"from": "B", "to": "A", "conn": "fixed_prob", "p": 0.5, "weight": -0.2, "delay": 3, "delay_span": 4}],
            "stimuli": [{"pop": "A", "kind": "poisson", "rate_hz": 50, "weight": 0.5},
                        {"pop": "A", "kind": "poisson", "p": 0.05, "weight": 0.5},
                        {"pop": "B", "at": 100, "period": 250, "weight": 2.0},
                        {"pop": "B", "kind": "current", "at": 10, "until": 500, "weight": 0.01}],
            "learning": {"until": 4000}}


class Retime(unittest.TestCase):
    def test_finer_scales_every_step_field(self):
        out, r = psretime.retime(base(), 0.2)
        self.assertEqual(out["dt_ms"], 0.2)
        # the top LIF psload would fill in, written out at the new step: decay a step and refrac 5 -> 25
        self.assertAlmostEqual(out["lif"]["decay"], psload.DEFAULT_LIF["decay"] ** 0.2, 9)
        self.assertEqual(out["lif"]["refrac"], 25)
        b = out["populations"][1]
        self.assertEqual((b["lif"]["tau"], b["lif"]["refrac"]), (50, 10))
        self.assertEqual((b["model"]["tau_a"], b["model"]["until"], b["model"]["da"]), (1000, 15000, 0.05))
        # delays by latency: (1 + d) dt kept, 2 ms -> 10 steps: delay 9; 4 .. 8 ms -> delay 19, span 20
        self.assertEqual(out["projections"][0]["delay"], 9)
        self.assertEqual((out["projections"][1]["delay"], out["projections"][1]["delay_span"]), (19, 20))
        pl = out["projections"][0]["plasticity"]
        self.assertEqual((pl["tau_plus"], pl["tau_minus"], pl["a_plus"]), (100, 100, 0.01))   # (tau_minus: its default)
        self.assertEqual(out["learning"]["until"], 20000)
        st = out["stimuli"]
        self.assertEqual((st[0]["rate_hz"], st[0]["weight"]), (50, 0.5))                      # (Hz: psload's, with dt)
        self.assertAlmostEqual(1 - (1 - st[1]["p"]) ** 5, 0.05, 7)                            # (the same rate)
        self.assertEqual((st[2]["at"], st[2]["period"]), (500, 1250))
        self.assertEqual((st[3]["at"], st[3]["until"]), (50, 2500))
        # a current keeps its steady state w / (1 - d), d B's decay a step (tau 10 -> 50)
        self.assertAlmostEqual(st[3]["weight"] / (1 - math.exp(-1 / 50)), 0.01 / (1 - math.exp(-1 / 10)), 6)
        self.assertEqual(r.rounded, [])                                                       # (finer by 5: all exact)
        psretime.check(out)                                                                   # (psload takes it)

    def test_there_and_back(self):
        """Finer then back: what is exact comes back as it was (tau, refrac, delays, steps)."""
        e = base()
        back, _ = psretime.retime(psretime.retime(e, 0.5)[0], 1.0)
        self.assertNotIn("dt_ms", back)
        self.assertEqual(back["projections"], [dict(e["projections"][0], plasticity=dict(
            e["projections"][0]["plasticity"], tau_minus=20)), e["projections"][1]])          # (tau_minus: written out)
        self.assertEqual(back["populations"], e["populations"])
        self.assertEqual(back["lif"]["refrac"], 5)
        self.assertAlmostEqual(back["lif"]["decay"], psload.DEFAULT_LIF["decay"], 6)
        self.assertEqual(back["stimuli"][2], e["stimuli"][2])

    def test_coarser_rounds_and_says_so(self):
        e = dict(base(), dt_ms=0.2)
        e["projections"][0]["delay"] = 2               # 0.6 ms to land: at 1 ms, 1 step (delay 0)
        out, r = psretime.retime(e, 1.0)
        self.assertEqual(out["projections"][0]["delay"], 0)
        self.assertTrue(any("projection 0" in w for w, _, _ in r.rounded))
        self.assertTrue(any("refrac" in w for w, _, _ in r.rounded))     # (B's refrac 2 steps -> 0.4)

    def test_what_does_not_move(self):
        e = base()
        e["populations"][0]["model"] = {"type": "izhikevich", "preset": "RS"}
        with self.assertRaisesRegex(ExperimentError, "Izhikevich"):
            psretime.retime(e, 0.5)
        e = dict(base(), world={"type": "cartpole", "outputs": ["A", "B"]})
        with self.assertRaisesRegex(ExperimentError, "cart-pole"):
            psretime.retime(e, 0.5)
        far = base()
        far["projections"][1]["delay"] = 200                 # 205 .. 209 ms: 1,044 steps of delay at 0.2 ms
        with self.assertRaisesRegex(ExperimentError, "205 ms|209 ms"):
            psretime.retime(far, 0.2)
        tile = dict(base(), target="tile")             # (a tile steps once a real ms: psload refuses the result)
        out, _ = psretime.retime(tile, 0.5)
        with self.assertRaisesRegex(ExperimentError, re.escape(psload.LARGE_SAYS["dt_ms"])):
            psretime.check(out)

    def test_trials_and_probes(self):
        e = dict(base(), environment={"type": "trials", "a": "A", "b": "B", "period": 300, "window": 20},
                 probes=[{"pop": "A", "neuron": 0}], weight_probes=[{"projection": 0, "pre": 0, "post": 0}])
        out, _ = psretime.retime(e, 0.5)
        env = out["environment"]
        self.assertEqual((env["period"], env["offset"], env["window"], env["latency_out"]), (600, 100, 40, 4))
        self.assertEqual(out["weight_probes"][0]["every"], 20)
        self.assertNotIn("every", out["probes"][0])    # (a point probe records every step)
        psretime.check(out)

    def test_worlds_and_what_has_a_range(self):
        """A world's input latency stays in the firmware's 2..7 steps, its filter is an exponent; a refractory
        period past a byte is refused; rewiring's default interval and a current's window are written out."""
        e = dict(base(), world={"type": "arena", "outputs": ["A", "B"]})
        e["populations"][1]["at"] = [1, 0]
        out, r = psretime.retime(e, 0.2)
        wd = out["world"]
        self.assertEqual((wd["latency_in"], wd["latency_out"], wd["filter_shift"]), (7, 10, 5))
        self.assertAlmostEqual(wd["speed"], 0.002 / 5, 12)
        self.assertTrue(any("latency_in" in w for w, _, _ in r.rounded))
        self.assertTrue(any("filter_shift" in w and "ms" in str(a) for w, a, _ in r.rounded))
        psretime.check(out)
        pat = dict(base(), world={"type": "patterns", "pixels": 4, "pictures": [{"pixels": "1100", "label": 0}]})
        self.assertNotIn("filter_shift", psretime.retime(pat, 0.5)[0]["world"])
        long = base()
        long["lif"] = {"refrac": 60}
        with self.assertRaisesRegex(ExperimentError, "60 ms is 300 steps"):
            psretime.retime(long, 0.2)
        rw = base()
        rw["projections"][0]["plasticity"] = {"rewire": {"per_target": 4}}
        self.assertEqual(psretime.retime(rw, 0.2)[0]["projections"][0]["plasticity"]["rewire"]["every"], 500)
        short = dict(base(), dt_ms=0.2)
        short["stimuli"][3].update(at=10, until=12)
        out, r = psretime.retime(short, 1.0)
        self.assertEqual((out["stimuli"][3]["at"], out["stimuli"][3]["until"]), (2, 3))
        del short["stimuli"][3]["until"]
        with self.assertRaisesRegex(ExperimentError, '"until"'):
            psretime.retime(short, 1.0)

    def test_halves_round_up_and_a_current_without_a_leak(self):
        e = dict(base(), dt_ms=0.5)
        e["populations"][1]["lif"] = {"refrac": 5, "decay": 1.0}          # 2.5 ms -> 3 at 1 ms (not 2, to even)
        e["populations"][0]["lif"] = {"refrac": 7}                         # 3.5 ms -> 4
        out, _ = psretime.retime(e, 1.0)
        self.assertEqual((out["populations"][1]["lif"]["refrac"], out["populations"][0]["lif"]["refrac"]), (3, 4))
        self.assertAlmostEqual(out["stimuli"][3]["weight"], 0.02, 12)       # (no leak: the same charge a ms)
        arena = dict(base(), world={"type": "arena", "outputs": ["A", "B"], "speed": 0.002, "turn": 0.001})
        _, r = psretime.retime(arena, 0.2)
        self.assertTrue(any(w.startswith("world speed") for w, _, _ in r.rounded))

    def test_the_same_step_changes_nothing(self):
        e = base()
        out, r = psretime.retime(e, 1.0)
        self.assertEqual(out, e)
        self.assertEqual(r.rounded, [])

    def test_the_cli_writes_and_reports(self):
        import json
        import subprocess
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            src, dst = os.path.join(d, "a.json"), os.path.join(d, "b.json")
            e = dict(base(), dt_ms=0.5)
            e["populations"][1]["lif"]["refrac"] = 3
            with open(src, "w") as f:
                json.dump(e, f)
            p = subprocess.run([sys.executable, os.path.join(HERE, "psretime.py"), src, "--dt", "1", "-o", dst],
                               capture_output=True, text=True)
            self.assertEqual(p.returncode, 0, p.stderr)
            self.assertIn("rounded: B lif refrac: 3 steps (1.5 ms) -> 2 (2 ms)", p.stdout)
            with open(dst) as f:
                self.assertEqual(json.load(f)["populations"][1]["lif"]["refrac"], 2)


if __name__ == "__main__":
    unittest.main()
