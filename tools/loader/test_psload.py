#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""Tests for psload. With --c-dump PATH, also checks that the Python encoder
and the firmware's C writer produce the same blob for the synfire ring
(PATH is firmware/tests' test_experiment binary; ctest passes it)."""
import contextlib
import io
import json
import os
import re
import struct
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import psload  # noqa: E402

C_DUMP = None
PSIM = None


def example(name):
    with open(os.path.join(HERE, "examples", name)) as f:
        return json.load(f)


class Encode(unittest.TestCase):
    def test_examples_encode(self):
        for name in sorted(n for n in os.listdir(os.path.join(HERE, "examples")) if n.endswith(".json")):
            words = psload.encode(example(name))
            self.assertEqual(words[0], psload.MAGIC)
            self.assertEqual(words[1], len(words))
            self.assertEqual(words[4], psload.crc(words))
            self.assertIn(f"experiment {example(name).get('id', 0)}:", psload.summary(example(name), words))   # what `check` prints

    def test_one_node(self):
        """`solo`: everything on node (0,0) of a 1 x 1 tile, or a reason why not."""
        src = example("stdp_layer.json")
        del src["weight_probes"]                              # its random synapses are drawn again on the new node
        solo = psload.one_node(src)
        self.assertEqual(solo["dims"], [1, 1])
        self.assertEqual([(p["at"], p["pop"]) for p in solo["populations"]], [([0, 0], 1), ([0, 0], 2), ([0, 0], 3)])
        self.assertEqual(src["dims"], [2, 2])                 # the original is left alone
        with self.assertRaisesRegex(psload.ExperimentError, "no controller"):
            psload.one_node(example("conditioning.json"))
        ring = example("synfire_ring.json")                                    # four populations: one node takes nine
        self.assertEqual(len(psload.one_node(ring)["populations"]), 4)
        ring["populations"] += [{"name": f"x{k}", "at": [1, 1], "pop": 5 + k, "n": 4} for k in range(6)]
        with self.assertRaisesRegex(psload.ExperimentError, "populations"):
            psload.one_node(ring)                                               # ten: one more than a node takes

    def test_compare_voltages(self):
        """compare takes voltage files (six columns) as well as spike files."""
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            rows = ["step,x,y,pop,neuron,v_q16"] + [f"{t},0,0,1,0,{t * 7}" for t in range(20)]
            for name, text in (("a.csv", rows), ("b.csv", rows), ("c.csv", rows[:10] + ["9,0,0,1,0,1"] + rows[11:])):
                with open(os.path.join(d, name), "w") as f:
                    f.write("\n".join(text) + "\n")
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(psload.compare(os.path.join(d, "a.csv"), os.path.join(d, "b.csv")), 0)
                self.assertEqual(psload.compare(os.path.join(d, "c.csv"), os.path.join(d, "a.csv")), 1)
            self.assertIn("v_q16", out.getvalue())

    def test_compare_says_what_it_leaves_out(self):
        """A node that is silent at the end shortens the window, and compare says so; with the run's steps it does not."""
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            head = ["step,x,y,pop,neuron"]
            busy = [f"{t},0,0,1,0" for t in range(100)]
            quiet = [f"{t},1,0,1,0" for t in range(10, 40)]                 # (1,0) fires from step 10 to 39 only
            for name, text in (("hw.csv", head + busy + quiet), ("sim.csv", head + busy + quiet),
                               ("lost.csv", head + busy[:60] + quiet)):   # (0,0)'s rows after step 59 are missing
                with open(os.path.join(d, name), "w") as f:
                    f.write("\n".join(text) + "\n")
            hw, sim, lost = (os.path.join(d, n) for n in ("hw.csv", "sim.csv", "lost.csv"))
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(psload.compare(hw, sim), 0)
            self.assertIn("steps 10..39 ", out.getvalue())
            self.assertIn("not compared: 70 steps of the recording's 100 (0..99)", out.getvalue())
            self.assertIn("from (1,0)'s first row to (1,0)'s last row", out.getvalue())
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(psload.compare(hw, sim, steps=100), 0)     # the whole run, and nothing left out
            self.assertIn("steps 0..99 ", out.getvalue())
            self.assertNotIn("not compared", out.getvalue())
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(psload.compare(lost, sim), 0)              # the window hides the rows that are missing
                self.assertEqual(psload.compare(lost, sim, steps=100), 1)   # the run's steps show them
            apart = os.path.join(d, "apart.csv")                        # two nodes that never fire in the same step
            with open(apart, "w") as f:
                f.write("\n".join(head + [f"{t},0,0,1,0" for t in range(10)] + [f"{t},1,0,1,0" for t in range(50, 60)]) + "\n")
            with self.assertRaises(SystemExit) as e:
                psload.compare(apart, sim)
            self.assertIn("no step has a row from every node", str(e.exception))
            with self.assertRaises(SystemExit) as e:
                psload.compare(hw, sim, steps=0)
            self.assertIn("--steps", str(e.exception))
            with contextlib.redirect_stdout(io.StringIO()) as out:     # a simulation with rows missing: different too
                self.assertEqual(psload.compare(hw, lost, steps=100), 1)

    def test_crc_covers_header(self):
        words = psload.encode(example("synfire_ring.json"))
        for i in (1, 2, 3, 5, len(words) - 1):
            w = list(words)
            w[i] ^= 1
            self.assertNotEqual(psload.crc(w), words[4], i)

    def test_q16_rounding(self):
        self.assertEqual(psload.q16(0.1), 6554)
        self.assertEqual(psload.q16(1.0), 65536)
        self.assertEqual(psload.q16(-0.5), (-32768) & 0xFFFFFFFF)
        self.assertEqual(psload.q16(0.951229), 62340)

    def test_tau(self):
        e = example("synfire_ring.json")
        e["lif"] = {"tau": 20, "refrac": 5, "v_th": 1.0}
        words = psload.encode(e)
        self.assertEqual(words[5 + 5], psload.q16(0.951229))  # first POP record's decay

    def test_errors(self):
        bad = [
            lambda e: e["populations"][0].update(at=[2, 0]),
            lambda e: e["populations"][0].update(pop=16),
            lambda e: e["populations"][0].update(n=psload.POP_MAX + 1),
            lambda e: e["populations"][1].update(name=e["populations"][0]["name"]),
            lambda e: e["projections"][0].update(delay=256),
            lambda e: e["projections"][0].update(to="nope"),
            lambda e: e["projections"][0].update(conn="random"),
            lambda e: e["stimuli"][0].update(pop="nope"),
            lambda e: e.update(dims=[0, 2]),
            lambda e: e["populations"].extend(
                {"name": f"x{k}", "at": [0, 0], "pop": 5 + k, "n": 4} for k in range(psload.MAX_POPS_PER_NODE)),   # one pop too many on (0,0)
            lambda e: e["populations"].append({"name": "dup", "at": [1, 0], "pop": 1, "n": 4}),  # same pop id twice
        ]
        for k, mutate in enumerate(bad):
            e = example("synfire_ring.json")
            mutate(e)
            with self.assertRaises(psload.ExperimentError, msg=str(k)):
                psload.encode(e)

    def test_matches_firmware_writer(self):
        exe = C_DUMP or os.environ.get("PSLOAD_C_DUMP")
        if not exe:
            self.skipTest("needs the C test_experiment binary (--c-dump PATH)")
        out = subprocess.run([exe, "dump"], check=True, capture_output=True, text=True).stdout.split()
        c_words = [int(x, 16) for x in out]
        self.assertEqual(psload.encode(example("synfire_ring.json")), c_words)

    def test_learning_matches_firmware_writer(self):
        exe = C_DUMP or os.environ.get("PSLOAD_C_DUMP")
        if not exe:
            self.skipTest("needs the C test_experiment binary (--c-dump PATH)")
        out = subprocess.run([exe, "dump-learn"], check=True, capture_output=True, text=True).stdout.split()
        self.assertEqual(psload.encode(LEARN), [int(x, 16) for x in out])


# the experiment firmware/tests/test_experiment.c writes with the firmware's own writer (write_learn)
LEARN = {
    "id": 41, "dims": [2, 2], "lif": {"v_rest": 0, "v_reset": 0, "v_th": 1.0, "decay": 0.9, "refrac": 2},
    "populations": [{"name": "in", "at": [0, 0], "pop": 1, "n": 6}, {"name": "out", "at": [1, 0], "pop": 1, "n": 3}],
    "projections": [
        {"from": "in", "to": "out", "conn": "all_to_all", "weight": 0.5, "delay": 2,
         "plasticity": {"a_plus": 0.02, "a_minus": 0.021, "tau_plus": 20, "tau_minus": 30, "bounds": "soft", "pairing": "all",
                        "init": {"g": [0, 100, 32768, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59]}}},
        {"from": "out", "to": "in", "conn": "fixed_prob", "p": 0.5, "weight": 0.25, "delay": 1,
         "plasticity": {"init": {"uniform": [0.25, 0.75]}}},
    ],
    "learning": {"until": 1500},
    "stimuli": [{"pop": "in", "at": 3, "period": 7, "weight": 2.0}],
    "weight_probes": [{"projection": 0, "pre": 5, "post": 2, "every": 10}],
}


class Learning(unittest.TestCase):
    def test_what_is_refused_says_why(self):
        import copy
        for change, words in (
                (lambda e: e["projections"][0].update(conn="ramp", slope=0.01), "cannot learn"),
                (lambda e: e["projections"][1].update(delay_span=2), "cannot learn"),
                (lambda e: e["projections"][0]["plasticity"].update(normalize={"total": 4}), "does not know"),
                (lambda e: e["projections"][0]["plasticity"].update(normalise={"total": 7}), "at most 6"),
                (lambda e: e["projections"][0]["plasticity"].update(normalise={"total": 2, "every": 2}), "one neuron a step"),
                (lambda e: e["projections"][0]["plasticity"].update(normalise={"every": 20}), '"normalise" must be'),
                (lambda e: e["projections"][0]["plasticity"].update(a_plus=1.5), "a_plus must be 0..1"),
                (lambda e: e["projections"][0]["plasticity"].update(tau_minus=0), "more than 0 steps"),
                (lambda e: e["projections"][0]["plasticity"]["init"]["g"].pop(), "needs 18 whole numbers"),
                (lambda e: e["populations"][0].update(n=2000), "at most 1024 sources"),
                (lambda e: e.update(learning={"until": 2.5}), "whole number of steps"),
                (lambda e: e["weight_probes"][0].update(pre=6), "no synapse 6 -> 2"),
                (lambda e: e["weight_probes"][0].update(projection=2), "projection with"),
                (lambda e: e["weight_probes"][0].update(every=0), "1..65535"),
                (lambda e: e["projections"][0]["plasticity"].update(reward={"tau_e": 0}), "tau_e must be more than 0"),
                (lambda e: e["projections"][0]["plasticity"].update(reward=5), '"reward" must be'),
                (lambda e: e["stimuli"].append({"pop": "out", "kind": "reward"}), "a reward stimulus needs a projection into out"),
        ):
            e = copy.deepcopy(LEARN)
            change(e)
            with self.assertRaises(psload.ExperimentError) as caught:
                psload.encode(e)
            self.assertIn(words, str(caught.exception))

    def test_psim_reports_in_model_time_at_a_finer_step(self):
        """psim --dt-ms (psload sim passes the experiment's dt_ms): the report's seconds and Hz are of model time;
        at 1 ms it is as it always was."""
        if not PSIM:
            self.skipTest("needs psim (--psim PATH)")
        words = psload.encode(example("ei_balanced.json"))
        reports = {}
        for dt in (None, "0.2"):
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                psload.run_sim(words, 3000, None, PSIM, ["--dt-ms", dt] if dt else [])
            reports[dt] = out.getvalue().splitlines()
        self.assertIn("3000 steps (3.0 s at 1 kHz)", reports[None][0])
        self.assertIn("3000 steps (0.600 s at 5 kHz)", reports["0.2"][0])
        self.assertIn("1 Mbit/s", "\n".join(reports[None]))
        self.assertNotIn("1 Mbit/s", "\n".join(reports["0.2"]))      # (a tile's link: not a large host's run)
        for dt, secs in ((None, 3.0), ("0.2", 0.6)):             # (each population's Hz: its spikes over model seconds)
            for line in reports[dt]:
                if "neurons" in line:
                    n, hz, spikes = int(line.split(":")[1].split()[0]), float(line.split("Hz")[0].split()[-1]), int(line.split()[-1])
                    self.assertAlmostEqual(hz, spikes / (n * secs), delta=0.006, msg=line)
        self.assertEqual([l.split("spikes")[-1] for l in reports["0.2"] if "neurons" in l],
                         [l.split("spikes")[-1] for l in reports[None] if "neurons" in l])   # (a step is a step)

    def offset_exp(self, n_a, n_b, offset, across=False):
        """IN (external) drives A one to one; A reaches B one to one at an offset, two steps later."""
        proj = {"from": "A", "to": "B", "conn": "one_to_one", "weight": 1.5, "delay": 2}
        if offset is not None:
            proj["offset"] = offset
        return {"id": 5, "dims": [2, 2], "lif": {"v_rest": 0.0, "v_reset": 0.0, "v_th": 1.0, "decay": 0.0, "refrac": 0},
                "external_populations": [{"name": "IN", "at": [0, 0], "pop": 0, "n": n_a}],
                "populations": [{"name": "A", "at": [0, 0], "pop": 1, "n": n_a},
                                {"name": "B", "at": [1, 1] if across else [0, 0], "pop": 2, "n": n_b}],
                "projections": [{"from": "IN", "to": "A", "conn": "one_to_one", "weight": 1.5, "delay": 0}, proj]}

    def test_one_to_one_at_an_offset(self):
        """Source neuron i reaches target neuron i + offset, and nothing where the target has no such neuron; on the
        same node and across the torus. An offset of 0 is the blob it always was."""
        self.assertEqual(psload.encode(self.offset_exp(8, 8, 0)), psload.encode(self.offset_exp(8, 8, None)))
        words = psload.encode(self.offset_exp(8, 8, 3))
        self.assertEqual(words[-1] >> 16, 3)                                    # (the last record: the high half of a PROJ's word 3)
        self.assertEqual(psload.encode(self.offset_exp(8, 8, -3))[-1] >> 16, 0xFFFD)
        for bad, why in ((8, "no neuron of A (8) reaches one of B (8)"), (-8, "no neuron of A"), (2.0, "whole number"),
                         (True, "whole number"), ("3", "whole number")):
            with self.assertRaises(psload.ExperimentError) as e:
                psload.encode(self.offset_exp(8, 8, bad))
            self.assertIn(why, str(e.exception))
        e = self.offset_exp(8, 8, 3)
        e["projections"][1]["plasticity"] = {"rule": "stdp"}
        with self.assertRaises(psload.ExperimentError) as err:
            psload.encode(e)
        self.assertIn("does not learn", str(err.exception))
        e = self.offset_exp(8, 8, 3)
        e["projections"][1]["conn"] = "all_to_all"
        with self.assertRaises(psload.ExperimentError) as err:
            psload.encode(e)
        self.assertIn("one_to_one projections only", str(err.exception))
        self.assertIn("level 13", psload.offset_warning(self.offset_exp(8, 8, 3)))
        self.assertIsNone(psload.offset_warning(self.offset_exp(8, 8, 0)))
        if not PSIM:
            self.skipTest("needs psim (--psim PATH)")
        import subprocess
        for n_a, n_b, offset in ((8, 8, 3), (8, 8, -3), (8, 8, 7), (96, 96, 16), (8, 5, 2), (5, 12, 6), (12, 4, -9), (8, 8, 0)):
            for across in (False, True):
                with tempfile.TemporaryDirectory() as d:
                    exp = self.offset_exp(n_a, n_b, offset, across)
                    with open(d + "/e.bin", "wb") as f:
                        f.write(struct.pack(f"<{len(psload.encode(exp))}I", *psload.encode(exp)))
                    with open(d + "/in.csv", "w") as f:               # every neuron of A, each at a step of its own, twice
                        f.write("step,x,y,pop,neuron\n" + "".join(f"{10 + 5 * i + r * 1000},0,0,128,{i}\n" for r in range(2) for i in range(n_a)))
                    subprocess.run([PSIM, d + "/e.bin", "2000", d + "/s.csv", "--inject", d + "/in.csv"], check=True, capture_output=True)
                    with open(d + "/s.csv") as f:
                        rows = [tuple(int(v) for v in line.split(",")) for line in f.read().split()[1:]]
                a = sorted((s, n) for s, x, y, p, n in rows if p == 1)
                b = sorted((s, n) for s, x, y, p, n in rows if p == 2)
                self.assertEqual(len(a), 2 * n_a)
                self.assertEqual(b, sorted((s + 3, n + offset) for s, n in a if 0 <= n + offset < n_b), (n_a, n_b, offset, across))

    def test_psim_refuses_a_finer_step_with_the_cart_pole(self):
        """The cart-pole's physics steps 1 ms a step (firmware DT): psim --dt-ms refuses it, and leaves the files of an
        earlier run as they were; at 1 ms it runs."""
        if not PSIM:
            self.skipTest("needs psim (--psim PATH)")
        import subprocess
        import tempfile
        pole = os.path.join(HERE, "..", "..", "studio", "testdata", "booklets", "2026-11-21", "files", "notebook", "book3",
                            "09-pole", "pole_lean.json")
        with open(pole) as f:
            words = psload.encode(json.load(f))
        with tempfile.TemporaryDirectory() as d:
            with open(d + "/p.bin", "wb") as f:
                f.write(struct.pack(f"<{len(words)}I", *words))
            with open(d + "/s.csv", "w") as f:
                f.write("an earlier run\n")
            for extra in ([], ["--ctrl-env"]):
                r = subprocess.run([PSIM, d + "/p.bin", "200", d + "/s.csv", "--dt-ms", "0.5"] + extra,
                                   capture_output=True, text=True)
                self.assertEqual(r.returncode, 2, extra)
                self.assertIn("the cart-pole's physics steps 1 ms a step", r.stderr)
                with open(d + "/s.csv") as f:
                    self.assertEqual(f.read(), "an earlier run\n")
            # another environment (conditioning's trials) takes a finer step, as psload has it
            cw = psload.encode(example("conditioning.json"))
            with open(d + "/c.bin", "wb") as f:
                f.write(struct.pack(f"<{len(cw)}I", *cw))
            r = subprocess.run([PSIM, d + "/c.bin", "400", "-", "--dt-ms", "0.5"], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("400 steps (0.200 s at 2 kHz)", r.stdout)
            r = subprocess.run([PSIM, d + "/p.bin", "200", d + "/s.csv"], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("balanced after 200 steps (0.200 s)", r.stdout)

    def test_psload_sim_passes_the_experiments_step(self):
        if not PSIM:
            self.skipTest("needs psim (--psim PATH)")
        import tempfile
        e = dict(example("ei_balanced.json"), target=psload.LARGE, dt_ms=0.2)
        with tempfile.TemporaryDirectory() as d:
            with open(d + "/e.json", "w") as f:
                json.dump(e, f)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                psload.main(["sim", d + "/e.json", "--steps", "500", "--psim", PSIM, "-o", d + "/s.csv"])
        self.assertIn("500 steps (0.100 s at 5 kHz)", out.getvalue())

    def test_learning_ends_and_weights_stay(self):
        if not PSIM:
            self.skipTest("needs psim (--psim PATH)")
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            with contextlib.redirect_stdout(io.StringIO()):
                psload.run_sim(psload.encode(example("stdp_layer.json")), 2000, d + "/s.csv", PSIM, ["--wcsv", d + "/w.csv", "--weights", d + "/f.csv"])
            rows = [line.strip().split(",") for line in open(d + "/w.csv")][1:]
            track = {}
            for step, x, y, pop, proj, pre, post, g in rows:
                track.setdefault((proj, pre, post), []).append((int(step), int(g)))
            self.assertEqual(len(track), 3)
            for samples in track.values():
                before = {g for step, g in samples if step < 1500}
                after = {g for step, g in samples if step >= 1500}
                self.assertGreater(len(before), 5)          # it moved while it was learning
                self.assertEqual(len(after), 1)             # and not once after "until"
            final = [line.strip().split(",") for line in open(d + "/f.csv")][1:]
            self.assertEqual(sum(1 for r in final if r[0] == "0"), 64)
            self.assertTrue(all(0 <= int(r[6]) <= 32768 for r in final))
            for (proj, pre, post), samples in track.items():      # the last sample is the final weight
                self.assertIn([proj, pre, post, str(samples[-1][1])], [[r[0], r[4], r[5], r[6]] for r in final])


class NewKinds(unittest.TestCase):
    def test_fixed_prob_and_poisson_fields(self):
        e = example("ei_balanced.json")
        words = psload.encode(e)
        # first PROJ record: conn 2 in the target word, p in the source word's top byte, span in the delay word
        i = 5
        while words[i] >> 24 != 2:
            i += 1 + ((words[i] >> 16) & 0xFF)
        self.assertEqual(words[i + 1] >> 24, 2)
        self.assertEqual(words[i + 2] >> 24, round(0.1 * 256))
        self.assertEqual(words[i + 4], 2 | 8 << 8)
        # a Poisson stimulus: kind 1, probability per step x 65536
        i = 5
        while words[i] >> 24 != 3:
            i += 1 + ((words[i] >> 16) & 0xFF)
        self.assertEqual(words[i + 1] >> 24, 1)
        self.assertEqual(words[i + 3], round(0.2 * 65536))

    def test_bad_new_kinds(self):
        for mutate in (lambda e: e["projections"][0].update(p=0),
                       lambda e: e["projections"][0].update(p=1.0),
                       lambda e: e["projections"][0].update(delay_span=254),
                       lambda e: e["stimuli"][0].update(kind="burst"),
                       lambda e: e["stimuli"][0].update(rate_hz=0)):
            e = example("ei_balanced.json")
            mutate(e)
            with self.assertRaises(psload.ExperimentError):
                psload.encode(e)

    def test_firmware_runs_python_blob(self):
        exe = PSIM or os.environ.get("PSLOAD_PSIM")
        if not exe:
            self.skipTest("needs psim (--psim PATH)")
        import struct
        import tempfile
        words = psload.encode(example("ei_balanced.json"))
        with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as f:
            f.write(struct.pack(f"<{len(words)}I", *words))
        out = subprocess.run([exe, f.name, "2000"], check=True, capture_output=True, text=True).stdout
        self.assertIn("late 0 unmatched 0", out)
        rates = [float(x) for x in __import__("re").findall(r"([\d.]+) Hz", out)]
        self.assertEqual(len(rates), 8)
        self.assertTrue(all(2 < r < 80 for r in rates), rates)


    def test_notebook_coincidence_in_psim(self):
        """Book 1 spread 1: C fires at exactly the steps the page shows, and the probe file is
        what the page plots."""
        exe = PSIM or os.environ.get("PSLOAD_PSIM")
        if not exe:
            self.skipTest("needs psim (--psim PATH)")
        import csv
        import tempfile
        folder = os.path.join(HERE, "..", "..", "notebook", "book1", "02-coincidence")
        with open(os.path.join(folder, "coincidence.json")) as f:
            words = psload.encode(json.load(f))
        with tempfile.TemporaryDirectory() as d:
            sp, vp = os.path.join(d, "s.csv"), os.path.join(d, "v.csv")
            psload.run_sim(words, 600, sp, exe, ["--vcsv", vp])
            fired = [int(r["step"]) for r in csv.DictReader(open(sp)) if r["pop"] == "3"]
            self.assertEqual(fired, [52, 157, 455])
            with open(os.path.join(folder, "volts.csv")) as f:
                self.assertEqual(open(vp).read(), f.read())

    def test_notebook_figures_match_facts(self):
        """Every book-1 experiment still gives the numbers its page quotes (figs/facts.json)."""
        exe = PSIM or os.environ.get("PSLOAD_PSIM")
        if not exe:
            self.skipTest("needs psim (--psim PATH)")
        import csv
        import tempfile
        book = os.path.join(HERE, "..", "..", "notebook", "book1")
        if not os.path.isdir(os.path.join(book, "figs")):    # (a copy of the source without the books' own files)
            for rel in ("02-coincidence/coincidence.json", "07-flip-flop/flip_flop.json", "11-izhikevich/rs_fs.json",
                        "14-rebound/rebound.json"):
                psload.encode(json.load(open(os.path.join(book, rel))))
            self.skipTest("needs the notebook's own files (notebook/book1/figs), which this copy of the source does not have")
        facts = json.load(open(os.path.join(book, "figs", "facts.json")))
        checks = {"02-coincidence/coincidence.json": ("02", "C", 600), "07-flip-flop/flip_flop.json": None,
                  "11-izhikevich/rs_fs.json": ("11", "RS", 600), "14-rebound/rebound.json": ("14", "TC", 500)}
        for rel, chk in checks.items():
            e = json.load(open(os.path.join(book, rel)))
            words = psload.encode(e)
            if chk is None:
                continue
            key, pop_name, steps = chk
            p = next(q for q in e["populations"] if q["name"] == pop_name)
            with tempfile.TemporaryDirectory() as d:
                sp = os.path.join(d, "s.csv")
                psload.run_sim(words, steps, sp, exe)
                got = [int(r["step"]) for r in csv.DictReader(open(sp))
                       if (int(r["x"]), int(r["y"]), int(r["pop"])) == (p["at"][0], p["at"][1], p["pop"])]
            want = facts[key][pop_name]
            if isinstance(want, dict):
                self.assertEqual(len(got), want["count"], rel)
            else:
                self.assertEqual(got, want, rel)

    def test_large_population_encoding(self):
        """n past 255: low byte in word 0, high byte above refrac in word 5; probe neuron past 255."""
        e = {"dims": [2, 2], "populations": [{"name": "A", "at": [0, 0], "pop": 1, "n": 3000}],
             "probes": [{"pop": "A", "neuron": 2999}]}
        words = psload.encode(e)
        pop = words[5:12]
        self.assertEqual(pop[1] >> 24, 3000 & 0xFF)
        self.assertEqual(pop[6], 5 | (3000 >> 8) << 8)          # default refrac 5
        probe = words[-1]
        self.assertEqual((probe >> 24) | ((probe >> 20) & 0xF) << 8, 2999)
        self.assertEqual((probe >> 16) & 0xF, 1)

    def test_neuron_memory_limit(self):
        ok = {"dims": [2, 2], "populations": [{"name": f"P{k}", "at": [0, 0], "pop": k, "n": 2000} for k in range(3)]}
        psload.encode(ok)                                       # 3 x 2000 x 25 B = 147 KiB: fits
        big = {"dims": [2, 2], "populations": [{"name": "A", "at": [0, 0], "pop": 1, "n": 200},
                                               {"name": "B", "at": [0, 0], "pop": 2, "n": 200}],
               "projections": [{"from": "A", "to": "B", "conn": "one_to_one", "weight": 1, "delay": 200}]}
        with self.assertRaises(psload.ExperimentError):         # B: 200 x 256 slots = 202 KiB
            psload.encode(big)
        big["projections"][0]["delay"] = 20                     # 200 x 32 slots: fits
        psload.encode(big)

    def test_large_population_in_psim(self):
        """1000 neurons kicked, one_to_one onward: every neuron number arrives, past 255 too."""
        exe = PSIM or os.environ.get("PSLOAD_PSIM")
        if not exe:
            self.skipTest("needs psim (--psim PATH)")
        import tempfile
        e = {"dims": [2, 2], "lif": {"tau": 20, "refrac": 2},
             "populations": [{"name": "A", "at": [0, 0], "pop": 1, "n": 1000},
                             {"name": "B", "at": [1, 0], "pop": 2, "n": 1000}],
             "projections": [{"from": "A", "to": "B", "conn": "one_to_one", "weight": 1.5, "delay": 3}],
             "stimuli": [{"pop": "A", "at": 10, "weight": 2.0}],
             "probes": [{"pop": "B", "neuron": 999}]}
        with tempfile.TemporaryDirectory() as d:
            out, vout = os.path.join(d, "s.csv"), os.path.join(d, "v.csv")
            psload.run_sim(psload.encode(e), 40, out, exe, ["--vcsv", vout])
            rows = [l.split(",") for l in open(out).read().split()[1:]]
            a = sorted(int(r[4]) for r in rows if r[3] == "1")
            b = sorted(int(r[4]) for r in rows if r[3] == "2")
            self.assertEqual(a, list(range(1000)))
            self.assertEqual(b, list(range(1000)))
            self.assertEqual({r[0] for r in rows if r[3] == "1"}, {"10"})
            self.assertEqual({r[0] for r in rows if r[3] == "2"}, {"14"})    # 10 + 1 + 3
            v = [l.split(",") for l in open(vout).read().split()[1:]]
            self.assertTrue(v and all(r[4] == "999" for r in v))

    def test_spike_record_parsing(self):
        import io
        f = io.StringIO()
        info = {"x": 1, "y": 0}
        self.assertEqual(psload.write_spikes(f, info, "@r 52 3 0000000000000005", None), 2)
        self.assertEqual(psload.write_spikes(f, info, "@r 53 3 8000000000000001 192", 50), 2)
        self.assertEqual(f.getvalue().split(), ["52,1,0,3,0", "52,1,0,3,2", "3,1,0,3,192", "3,1,0,3,255"])
        # the sparse form: 3 hex digits a neuron
        g = io.StringIO()
        self.assertEqual(psload.write_spikes(g, info, "@s 1234567 1 0c00fffff", 1234560), 3)
        self.assertEqual(g.getvalue().split(), ["7,1,0,1,192", "7,1,0,1,255", "7,1,0,1,4095"])
        for bad in ["@s 52 3 00a0", "@s 52 3 ", "@s 52 3 00g"]:
            self.assertEqual(psload.write_spikes(g, info, bad, None), 0)
        psload.garbled.clear()
        # lines damaged in transit (joined, cut off) are skipped and counted, not fatal
        psload.garbled.clear()
        for bad in ["@r 470614@r 470615 1 0000000000000001", "@r 52 3 00000000", "@r 52 3 zz00000000000005"]:
            self.assertEqual(psload.write_spikes(f, info, bad, None), 0)
        self.assertEqual(psload.write_volts(f, info, "@v 12 1.0:0001@v 13", None), 0)
        self.assertEqual(psload.garbled, {(1, 0): 4})
        psload.garbled.clear()

    def test_probe_encoding(self):
        e = {"dims": [2, 2], "populations": [{"name": "C", "at": [1, 0], "pop": 3, "n": 4}],
             "probes": [{"pop": "C", "neuron": 2}]}
        words = psload.encode(e)
        self.assertEqual(words[-2:], [(psload.REC_PROBE << 24) | (1 << 16), 1 | 3 << 16 | 2 << 24])
        for bad in ([{"pop": "C", "neuron": 4}], [{"pop": "X"}], [{"pop": "C"}] * 5):
            with self.assertRaises(psload.ExperimentError):
                psload.encode(dict(e, probes=bad))

    def test_cartpole_balances_in_psim(self):
        """External populations, ramp projections and the cart-pole environment, end to end."""
        exe = PSIM or os.environ.get("PSLOAD_PSIM")
        if not exe:
            self.skipTest("needs psim (--psim PATH)")
        import struct
        import tempfile
        cp = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cartpole")
        for scheme in ("gauss", "signed"):
            with open(os.path.join(cp, f"cartpole_{scheme}.json")) as fh:
                words = psload.encode(json.load(fh))
            with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as f:
                f.write(struct.pack(f"<{len(words)}I", *words))
            out = subprocess.run([exe, f.name, "10000"], check=True, capture_output=True, text=True).stdout
            self.assertIn("cartpole: balanced after 10000 steps", out, scheme)
            self.assertIn("late 0 unmatched 0", out)

    def test_external_population_errors(self):
        base = {"dims": [2, 2], "populations": [{"name": "a", "at": [0, 0], "pop": 1, "n": 4}],
                "external_populations": [{"name": "e", "at": [1, 0], "pop": 1, "n": 4}],
                "projections": [{"from": "e", "to": "a", "conn": "ramp", "weight": 0.1, "slope": 0.01}]}
        words = psload.encode(base)
        proj = [i for i in range(5, len(words)) if words[i] >> 24 == psload.REC_PROJ][0]
        self.assertEqual((words[proj + 2] >> 16) & 0xFF, 1 | psload.EXT_FLAG)
        self.assertEqual(words[proj + 4] >> 16, round(0.01 * 65536))
        for mutate in (lambda e: e["projections"][0].update(to="e"),
                       lambda e: e["projections"][0].update(slope=0.6),
                       lambda e: e["projections"][0].update(conn="all_to_all"),
                       lambda e: e.update(stimuli=[{"pop": "e", "weight": 1.0}]),
                       lambda e: e.update(environment={"type": "cartpole", "left": "e", "right": "a"})):
            e = json.loads(json.dumps(base))
            mutate(e)
            with self.assertRaises(psload.ExperimentError):
                psload.encode(e)


class Seeds(unittest.TestCase):
    """A projection's or stimulus's own "seed" (a 5th record word): its draws (fixed-probability wiring, random initial
    weights, a Poisson stimulus) are the same wherever the network is placed and under any experiment id; without
    one, they come from both, as ever."""

    @staticmethod
    def net(off, eid, seed):
        (ox, oy) = off
        e = {"id": eid, "dims": [3, 3], "target": psload.LARGE,
             "populations": [{"name": "S", "at": [ox, oy], "pop": 1, "n": 32},
                             {"name": "T", "at": [(ox + 1) % 3, oy], "pop": 1, "n": 16}],
             "projections": [{"from": "S", "to": "T", "conn": "fixed_prob", "p": 0.3, "weight": 0.6, "delay": 1,
                              "plasticity": {"a_plus": 0.01, "a_minus": 0.005, "init": {"uniform": [0.1, 0.9]}}}],
             "stimuli": [{"pop": "S", "kind": "poisson", "rate_hz": 150, "weight": 1.5}]}
        if seed is not None:
            e["seed"] = seed
        return e

    def run_net(self, off, eid, seed):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            with contextlib.redirect_stdout(io.StringIO()):
                psload.run_sim(psload.encode(self.net(off, eid, seed)), 400, d + "/s.csv", PSIM, ["--weights", d + "/f.csv"])
            ox, oy = off
            with open(d + "/s.csv") as f:
                spikes = sorted((int(st), (int(x) - ox) % 3, (int(y) - oy) % 3, int(p), int(n))
                                for st, x, y, p, n in (line.strip().split(",") for line in list(f)[1:]))
            with open(d + "/f.csv") as f:
                weights = sorted(tuple(r.strip().split(",")[4:]) for r in list(f)[1:])
        return spikes, weights

    def test_the_same_draws_anywhere(self):
        if not PSIM:
            self.skipTest("needs psim (--psim PATH)")
        a = self.run_net((0, 0), 5, 42)
        b = self.run_net((1, 2), 99, 42)
        self.assertTrue(a[0] and a[1])
        self.assertEqual(a, b)                                    # (seeded: placed and numbered otherwise, the same)
        c = self.run_net((0, 0), 5, None)
        d = self.run_net((1, 2), 99, None)
        self.assertNotEqual(c[0], d[0])                           # (unseeded: as ever, from the id and the place)
        self.assertNotEqual(self.run_net((0, 0), 5, 43)[0], a[0])   # (another seed draws otherwise)

    def test_records_and_stable_keys(self):
        e = self.net((0, 0), 1, None)
        words = psload.encode(e)
        self.assertNotIn(0x5 << 16 | psload.REC_PROJ << 24, words)    # (unseeded: 4-word records, as ever)
        seeded = psload.encode(dict(e, seed=7))
        self.assertIn(psload.REC_PROJ << 24 | 5 << 16, seeded)
        self.assertIn(psload.REC_STIM << 24 | 5 << 16, seeded)
        # an experiment's seed keyed by names: a projection added before another leaves the other's seed as it was
        s1 = psload.seeded(dict(e, seed=7))["projections"][0]["seed"]
        e2 = dict(e, seed=7, projections=[{"from": "T", "to": "S", "conn": "all_to_all", "weight": 0.1, "delay": 1}]
                  + e["projections"])
        self.assertEqual(psload.seeded(e2)["projections"][1]["seed"], s1)
        # a projection's own seed wins; out of range refused
        own = dict(e, seed=7, projections=[dict(e["projections"][0], seed=123)])
        self.assertEqual(psload.seeded(own)["projections"][0]["seed"], 123)
        with self.assertRaises(psload.ExperimentError):
            psload.encode(dict(e, seed=-1))
        with self.assertRaises(psload.ExperimentError):
            psload.encode(dict(e, projections=[dict(e["projections"][0], seed=1.5)]))


class FakeRoot:
    """Answers like firmware/src/target/exp_main.c's command() on the root."""
    def __init__(self, nodes=4, lose_first_pass=False):
        self.port, self.out, self.blob, self.session, self.n = "fake", [], [], 0, nodes
        self.state, self.polls, self.lose = "none", 0, lose_first_pass

    def send(self, line):
        t = line.split()
        if t[0] == "!load":
            self.expect, self.blob = int(t[2], 0), []
            self.out.append("@ready")
        elif t[0] == "!w":
            assert int(t[1], 16) == len(self.blob)
            self.blob += [int(v, 16) for v in t[2:]]
            self.out.append(f"@ack {len(self.blob):x}")
        elif t[0] == "!commit":
            assert len(self.blob) == self.expect and psload.crc(self.blob) == self.blob[4]
            self.session = self.session % 15 + 1
            self.state, self.polls = "loading", 0
            self.out.append(f"@session {self.session}")
        elif t[0] == "!start":
            self.state, self.polls = "starting", 0
            self.S = 5000 + int(t[1])
            self.out.append(f"@start {self.session} {self.S}")
        elif t[0] == "!status":
            self.polls += 1
            done = self.polls > (3 if self.lose else 1)
            st = {"loading": "loaded" if done else "empty", "starting": "running" if done else "loaded"}.get(self.state, "none")
            self.out.append(f"@status session {self.session} dist {'done' if done else 'sending'} pass 0 step 5000 "
                            f"run {int(self.state == 'starting')} S 0 nodes {self.n}")
            for i in range(self.n):
                self.out.append(f"@node {i % 2} {i // 2} {st} {self.session} 0 12")
            self.out.append("@end")

    def lines(self, timeout=None):
        while self.out:
            yield self.out.pop(0)

    def ask(self, line, expect, timeout=None):
        return psload.Node.ask(self, line, expect, timeout)


class Protocol(unittest.TestCase):
    def test_load_and_start(self):
        root = FakeRoot(lose_first_pass=True)
        words = psload.encode(example("counter_rings.json"))
        s = psload.do_load(root, words)
        self.assertEqual(s, 1)
        self.assertEqual(root.blob, words)
        s, S = psload.do_start(root, 1000)
        self.assertEqual((s, S), (1, 6000))


class Targets(unittest.TestCase):
    def test_tile_psram_is_the_tile_with_psram_and_the_same_blob(self):
        self.assertEqual(list(psload.TARGETS), ["tile", "tile_psram", *psload.LARGE_NAMES])     # as they nest (but for VPROBE)
        for also in psload.LARGE_ALSO:                                  # another name for the large target is the same target
            self.assertIs(psload.TARGETS[also], psload.TARGETS[psload.LARGE])
        lim = dict(psload.TARGETS["tile_psram"])
        self.assertTrue(lim.pop("PSRAM"))
        # PS_EXP_MAX_WORDS, PS_EXP_NEURON_BYTES, PS_EXP_MAX_PLAST_SYN
        self.assertEqual((lim.pop("MAX_WORDS"), lim.pop("NEURON_BYTES"), lim.pop("PLAST_MAX_SYN")), (65536, 225280, 16384))
        self.assertTrue(lim.pop("VPROBE"))                                                          # whole populations (docs/19)
        self.assertEqual(lim, {k: v for k, v in psload.TARGETS["tile"].items() if k not in ("PSRAM", "MAX_WORDS", "NEURON_BYTES", "PLAST_MAX_SYN", "VPROBE")})
        exp = example("counter_rings.json")
        self.assertEqual(psload.encode(dict(exp, target="tile_psram")), psload.encode(exp))
        # 3000 neurons with a delay of 6: 214 KiB of neuron memory, more than the tile's 172 KiB
        ring = dict(exp, populations=[{"name": "a", "at": [0, 0], "pop": 1, "n": 3000}, {"name": "s", "at": [1, 0], "pop": 1, "n": 4}],
                    projections=[{"from": "s", "to": "a", "conn": "all_to_all", "weight": 0.5, "delay": 6}], stimuli=[], probes=[])
        ring.pop("target", None)
        with self.assertRaises(psload.ExperimentError):
            psload.encode(ring)
        psload.encode(dict(ring, target="tile_psram"))

    def test_the_load_wait_covers_the_roots_worst_case(self):
        self.assertEqual(psload.load_wait(4096), 10.0)                       # the tile's blobs: as before
        self.assertGreaterEqual(psload.load_wait(65536), 6 * (65536 * 40e-6 + 1.0))   # six passes: 21.7 s

    def test_tile_psram_takes_more_synapses_that_learn(self):
        def learner(src, tgt, target=None, **pl):
            e = {"dims": [2, 2], "populations": [{"name": "a", "at": [0, 0], "pop": 1, "n": src}, {"name": "b", "at": [1, 0], "pop": 1, "n": tgt}],
                 "projections": [{"from": "a", "to": "b", "conn": "all_to_all", "weight": 0.1, "delay": 1, "plasticity": pl}]}
            if target:
                e["target"] = target
            return e
        target = "tile_psram"
        psload.encode(learner(128, 128, target))                                           # 16,384 a node
        psload.encode(learner(128, 64, target, reward={"tau_e": 100}))                     # 8,192 that wait: twice
        for too_many in (learner(129, 128, target), learner(129, 64, target, reward={"tau_e": 100}),
                         learner(65, 64, target, normalise={"total": 4, "every": 64})):  # a whole column at once: 4,096
            with self.assertRaises(psload.ExperimentError):
                psload.encode(too_many)
        psload.encode(learner(64, 64, target, normalise={"total": 4, "every": 64}))
        psload.encode(learner(64, 64))
        with self.assertRaisesRegex(psload.ExperimentError, r"node \(1, 0\) has 4160 synapses that learn.*\(max 4096\)"):
            psload.encode(learner(65, 64))                                                 # the tile: 4,096 a node
        # rewiring keeps only the synapses it holds (docs/20): per_target x targets, of up to 1,024 x 256 possible
        psload.encode(learner(65, 64, "tile_psram", rewire={"per_target": 8, "every": 64}))
        psload.encode(learner(1024, 256, "tile_psram", rewire={"per_target": 64, "every": 256}))        # 16,384 held
        with self.assertRaisesRegex(psload.ExperimentError, r"rewires holds at most 16384 synapses.*65 x 256 = 16640"):
            psload.encode(learner(1024, 256, "tile_psram", rewire={"per_target": 65, "every": 256}))
        with self.assertRaisesRegex(psload.ExperimentError, r"node \(1, 0\) has 16896 synapses that learn"):  # a reward: twice
            psload.encode(learner(1024, 256, "tile_psram", rewire={"per_target": 33, "every": 256}, reward={"tau_e": 100}))
        with self.assertRaisesRegex(psload.ExperimentError, r"node \(1, 0\) has 4160 synapses that learn"):   # the tile's 4,096
            psload.encode(learner(1024, 64, rewire={"per_target": 65, "every": 64}))
        with self.assertRaises(psload.ExperimentError):                                            # sources and targets still
            psload.encode(learner(1025, 16, "tile_psram", rewire={"per_target": 4, "every": 64}))

    def test_rewiring_weights_given_past_65536(self):
        """A rewiring projection's starting weights given in full go past 65536: a WEIGHTS record carries the bits
        of `first` above 16 in its word 0's top byte, and psim reads them back (its final weights are what was given,
        nothing having learnt)."""
        S, T = 300, 256
        g = [psload.PLAST_ABSENT] * (S * T)
        for j in range(T):
            for i in range(j % 7, S, 37):
                g[i * T + j] = 1000 + i + j
        e = {"dims": [2, 2], "target": psload.LARGE, "populations": [{"name": "a", "at": [0, 0], "pop": 1, "n": S},
             {"name": "b", "at": [1, 0], "pop": 1, "n": T}],
             "projections": [{"from": "a", "to": "b", "conn": "all_to_all", "weight": 0.1, "delay": 1,
                              "plasticity": {"a_plus": 0, "a_minus": 0, "init": {"g": g}, "rewire": {"per_target": 9}}}]}
        w = psload.encode(e)
        firsts, tgts, i = [], set(), 5
        for _ in range(w[3] >> 16):
            if w[i] >> 24 == psload.REC_WEIGHTS:
                tgts.add(w[i + 1] & 0xFFFFFF)
                firsts.append((w[i + 1] >> 24) << 16 | (w[i + 2] & 0xFFFF))
            i += 1 + ((w[i] >> 16) & 0xFF)
        self.assertEqual(firsts, list(range(0, S * T, 506)))
        self.assertTrue(any(f >= 65536 for f in firsts))
        self.assertEqual(tgts, {1 | 1 << 16})                               # node (1, 0), population 1, in every one
        exe = PSIM or os.environ.get("PSLOAD_PSIM")
        if not exe:
            self.skipTest("needs psim (--psim PATH)")
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            out, wout = os.path.join(d, "s.csv"), os.path.join(d, "w.csv")
            psload.run_sim(w, 5, out, exe, ["--weights", wout])
            got = {(int(r[4]), int(r[5])): int(r[6]) for r in (l.split(",") for l in open(wout).read().split()[1:])}
            self.assertEqual(got, {(s // T, s % T): v for s, v in enumerate(g) if v != psload.PLAST_ABSENT})   # (those held)

    def test_a_whole_population_probe_is_for_the_tile_with_psram(self):
        exp = dict(example("counter_rings.json"), target="tile_psram")
        plain = psload.encode(exp)
        pop = exp["populations"][0]["name"]
        whole = dict(exp, probes=list(exp.get("probes", [])) + [{"pop": pop, "neurons": "all", "every": 4}])
        w = psload.encode(whole)
        self.assertEqual(len(w), len(plain) + 3)                         # one VPROBE record, at the end
        self.assertEqual(w[-3] >> 24, psload.REC_VPROBE)
        self.assertEqual(w[-1], 4)
        self.assertEqual(w[5:-3], plain[5:])                            # nothing else changes but the header
        for target, why in (("tile", "only for a tile with PSRAM"), (psload.LARGE, re.escape(psload.LARGE_SAYS["vprobe"].lstrip("; ")))):
            with self.assertRaisesRegex(psload.ExperimentError, why):
                psload.encode(dict(whole, target=target))
        with self.assertRaisesRegex(psload.ExperimentError, "more than one probe of the whole population"):
            psload.encode(dict(whole, probes=whole["probes"] + [{"pop": pop, "neurons": "all"}]))
        self.assertEqual(list(psload.TARGETS), ["tile", "tile_psram", *psload.LARGE_NAMES])     # (a composer of networks ranks targets by this order)
        self.assertEqual([t["VPROBE"] for t in psload.TARGETS.values()], [False, True] + [False] * len(psload.LARGE_NAMES))

    def test_a_whole_projection_weight_probe_is_for_the_tile_with_psram(self):
        exp = dict(example("stdp_layer.json"), target="tile_psram")       # projection 0: 16 x 4, all-to-all
        plain = psload.encode(exp)
        snap = {"projection": 0, "synapses": "all", "every": 100, "per_step": 16}
        whole = dict(exp, weight_probes=list(exp["weight_probes"]) + [snap])
        w = psload.encode(whole)
        self.assertEqual(len(w), len(plain) + 4)                         # one WSNAP record, at the end
        self.assertEqual(w[-4], psload.REC_WSNAP << 24 | 3 << 16)
        self.assertEqual(w[-2:], [0 | 100 << 16, 16])                    # projection 0 among those that learn; per_step
        self.assertEqual(w[5:-4], plain[5:])                            # nothing else changes but the header
        self.assertEqual(psload.encode(dict(exp, weight_probes=[{"projection": 1, "synapses": "all"}]))[-2:],
                         [1 | 1000 << 16, 1024])                         # the defaults
        for target, why in (("tile", "only for a tile with PSRAM"), (psload.LARGE, re.escape(psload.LARGE_SAYS["wsnap"].lstrip("; ")))):
            with self.assertRaisesRegex(psload.ExperimentError, why):
                psload.encode(dict(whole, target=target))
        for bad, why in (({"every": 3}, r"takes 4 steps for its 64 synapses \(16 a step\), more than \"every\" \(3\)"),
                         ({"per_step": 0}, '"per_step" must be 1 to 2048'), ({"per_step": 2049}, '"per_step" must be 1 to 2048'),
                         ({"every": 70000}, '"every" must be 1 to 65535'),
                         ({"synapses": "some"}, '"synapses": "all"'), ({"pre": 1}, 'no "pre" or "post"')):
            with self.assertRaisesRegex(psload.ExperimentError, why):
                psload.encode(dict(whole, weight_probes=[dict(snap, **bad)]))
        with self.assertRaisesRegex(psload.ExperimentError, "more than one weight probe of the whole projection"):
            psload.encode(dict(whole, weight_probes=[snap, dict(snap, every=200)]))
        self.assertEqual(list(psload.TARGETS), ["tile", "tile_psram", *psload.LARGE_NAMES])     # (a composer of networks ranks targets by this order)

    def test_streaming_stops_when_a_node_refuses_it(self):
        class Node:                                   # a node whose experiment records whole populations
            def __init__(self): self.sent = []
            def send(self, line): self.sent.append(line)
            def lines(self, _t):
                return ["@err rec: this experiment records whole populations, which only a recording into PSRAM can hold (!rec 2)"] \
                    if self.sent == ["!rec 1"] else []
        nodes = [({"x": 1, "y": 0, "root": False}, Node())]
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(SystemExit) as e:
                psload.record(nodes, 5, os.path.join(d, "out.csv"))
        self.assertIn("node 1,0: rec: this experiment records whole populations", str(e.exception.code))
        self.assertEqual(nodes[0][1].sent, ["!rec 1", "!rec 0"])

    def test_a_node_short_of_psram_refuses_it_in_words(self):
        exp = dict(example("counter_rings.json"), target="tile_psram")
        full = [{"x": x, "y": y, "psram": 8 << 20} for y in (0, 1) for x in (0, 1)]
        self.assertIsNone(psload.psram_refusal(exp, full))
        self.assertIsNone(psload.psram_refusal(dict(exp, target="tile"), [dict(i, psram=0) for i in full]))
        short = [dict(i, psram=0) if (i["x"], i["y"]) == (1, 0) else i for i in full]
        self.assertEqual(psload.psram_refusal(exp, short),
                         'This experiment is for a tile with PSRAM ("target": "tile_psram"): node (1,0) has none.')
        old = [dict(i, psram=None) if (i["x"], i["y"]) == (1, 1) else i for i in full]
        self.assertIn("node (1,1)'s firmware does not say", psload.psram_refusal(exp, old))

    def test_with_port_every_node_of_a_larger_torus_is_looked_at(self):
        class Closed:
            def close(self):
                pass
        asked = []

        def find_nodes(only=None):
            asked.append(only)
            infos = [{"x": 0, "y": 0, "psram": 8 << 20}] if only else [{"x": 0, "y": 0, "psram": 8 << 20}, {"x": 1, "y": 0, "psram": 0}]
            return [(i, Closed()) for i in infos]
        real = psload.find_nodes
        psload.find_nodes = find_nodes
        try:
            exp = dict(example("counter_rings.json"), target="tile_psram")      # a 2 x 2 torus
            with self.assertRaises(SystemExit) as e:
                psload.check_psram(exp, "/dev/ttyACM1")
            self.assertIn("node (1,0) has none", str(e.exception))
            self.assertEqual(asked, [None])                  # every node, not only the given port
            psload.check_psram(dict(exp, dims=[1, 1]), "/dev/ttyACM1")      # a tile of one: that port is all of it
            self.assertEqual(asked, [None, "/dev/ttyACM1"])
            psload.check_psram(dict(exp, target="tile"), "/dev/ttyACM1")    # nothing to check
            self.assertEqual(len(asked), 2)
        finally:
            psload.find_nodes = real

    def test_with_a_controller_only_its_ports_are_asked(self):
        # another device's console (a board on the NIB link, say) is sent nothing
        import types

        class P:
            def __init__(self, device, vid, pid):
                self.device, self.vid, self.pid = device, vid, pid
        ctrl = [P(f"/dev/ttyACM{k}", 0x2E8A, psload.CTRL_PID) for k in range(6)]        # the sixth is the chat port
        others = [P("/dev/ttyACM6", 0x2E8A, 0x000A), P("/dev/ttyACM7", 0x1234, 0x5678), P("/dev/ttyS0", None, None)]
        plugged = []
        lp = types.ModuleType("serial.tools.list_ports")
        lp.comports = lambda: list(plugged)
        tools = types.ModuleType("serial.tools")
        tools.list_ports = lp
        fake = types.ModuleType("serial")
        fake.tools = tools
        names = ("serial", "serial.tools", "serial.tools.list_ports")
        saved = {n: sys.modules.get(n) for n in names}
        sys.modules.update(zip(names, (fake, tools, lp)))
        try:
            plugged[:] = others + ctrl
            self.assertEqual(psload.candidate_ports(), [f"/dev/ttyACM{k}" for k in range(5)])
            plugged[:] = others                             # no controller: nodes on their own cables
            self.assertEqual(psload.candidate_ports(), ["/dev/ttyACM6", "/dev/ttyACM7"])
            self.assertEqual(psload.other_ports(), ["/dev/ttyACM6", "/dev/ttyACM7"])
            # a controller whose ports' numbers pass 9: in the order of the numbers, the chat port still left out
            plugged[:] = [P(f"/dev/ttyACM{k}", 0x2E8A, psload.CTRL_PID) for k in (13, 12, 11, 10, 9, 8)] + others
            self.assertEqual(psload.candidate_ports(), [f"/dev/ttyACM{k}" for k in range(8, 13)])
            self.assertEqual(psload.other_ports(), ["/dev/ttyACM6", "/dev/ttyACM7"])
        finally:
            for n, m in saved.items():
                if m is None:
                    del sys.modules[n]
                else:
                    sys.modules[n] = m



def records_of(words, kind):
    """The bodies of a blob's records of one kind."""
    out, k = [], psload.HDR
    while k < len(words):
        typ, n = words[k] >> 24, (words[k] >> 16) & 0xFF
        if typ == kind:
            out.append(words[k + 1:k + 1 + n])
        k += 1 + n
    return out


class DtMs(unittest.TestCase):
    """"dt_ms", the model time of a step: rates in Hz become a chance a step of rate x dt / 1000; what runs at
    1 ms only (Izhikevich, the cart-pole) is refused elsewhere; a bad value is refused."""

    @staticmethod
    def exp(dt=None, model=None):
        e = {"dims": [1, 1], "populations": [{"name": "a", "at": [0, 0], "n": 4}],
             "stimuli": [{"pop": "a", "kind": "poisson", "rate_hz": 25, "weight": 0.3}]}
        if model:
            e["populations"][0]["model"] = model
        if dt is not None:
            e["dt_ms"] = dt
        e["target"] = psload.LARGE
        return e

    @staticmethod
    def stim_p16(words):
        return records_of(words, psload.REC_STIM)[0][2]

    def test_rates_follow_the_step(self):
        self.assertEqual(psload.encode(self.exp()), psload.encode(self.exp(1.0)))
        self.assertEqual(self.stim_p16(psload.encode(self.exp())), round(25 / 1000 * 65536))
        self.assertEqual(self.stim_p16(psload.encode(self.exp(0.5))), round(25 * 0.5 / 1000 * 65536))
        self.assertEqual(self.stim_p16(psload.encode(self.exp(0.2))), round(25 * 0.2 / 1000 * 65536))
        home = {"type": "homeostatic", "target_hz": 8, "up": 0.02}
        one, fifth = psload.encode(self.exp(1.0, home)), psload.encode(self.exp(0.2, home))
        m1, m5 = (records_of(w, psload.REC_MODEL)[0] for w in (one, fifth))
        self.assertEqual(m1[1], psload.q24(0.02 * 8 / 1000))
        self.assertEqual(m5[1], psload.q24(0.02 * 8 * 0.2 / 1000))

    def test_what_runs_at_1_ms_only_is_refused_elsewhere(self):
        izh = {"type": "izhikevich", "preset": "RS"}
        psload.encode(self.exp(1.0, izh))
        with self.assertRaisesRegex(psload.ExperimentError, "Izhikevich.*dt_ms"):
            psload.encode(self.exp(0.5, izh))
        with open(os.path.join(HERE, "..", "cartpole", "cartpole_gauss.json")) as f:
            cart = json.load(f)
        psload.encode(cart)
        cart["dt_ms"], cart["target"] = 0.2, psload.LARGE
        with self.assertRaisesRegex(psload.ExperimentError, "cart-pole.*dt_ms"):
            psload.encode(cart)

    def test_a_tile_steps_once_a_real_ms(self):
        for target in ("tile", "tile_psram", None):
            e = self.exp(0.5)
            if target:
                e["target"] = target
            else:
                del e["target"]
            with self.assertRaisesRegex(psload.ExperimentError, "a tile steps once a real ms"):
                psload.encode(e)
            e["dt_ms"] = 1
            psload.encode(e)

    def test_a_bad_value_is_refused(self):
        for bad in (0, -1, 1001, "0.5", True, [1]):
            with self.assertRaisesRegex(psload.ExperimentError, "dt_ms"):
                psload.encode(self.exp(bad))
        e = self.exp(); e["dt_ms"] = None                       # (null is not "none given")
        with self.assertRaisesRegex(psload.ExperimentError, "dt_ms"):
            psload.encode(e)


class ProjectionsIn(unittest.TestCase):
    """Projections into one node: the tile takes 32 (its 32-bit candidate mask), the large target 64 (the large
    profile's 64-bit one); one more is refused."""

    @staticmethod
    def fan_in(n, target=None):
        e = {"dims": [2, 1], "populations": [{"name": "s", "at": [1, 0], "n": 8}, {"name": "t", "at": [0, 0], "n": 8}],
             "projections": [{"from": "s", "to": "t", "conn": "one_to_one", "weight": 0.1, "delay": d}
                             for d in range(n)]}
        if target:
            e["target"] = target
        return e

    def test_old_node_warning(self):
        """More than a node took before experiment level 8 (3 populations, 16 projections in, 4 that learn) goes to a
        tile with a warning that older firmware refuses it; up to that, and in the large profile, nothing is said."""
        def said(e):
            err = io.StringIO()
            with contextlib.redirect_stderr(err):
                psload.encode(e)
            return err.getvalue()
        self.assertNotIn("level 8", said(self.fan_in(16)))
        self.assertIn("node (0, 0) holds more than 3 populations, 16 incoming projections or 4 projections that learn: "
                      "that needs tile firmware at experiment level 8", said(self.fan_in(17)))
        self.assertNotIn("level 8", said(self.fan_in(17, psload.LARGE)))
        e = self.fan_in(1)
        e["populations"] += [{"name": f"x{k}", "at": [1, 0], "pop": 2 + k, "n": 4} for k in range(3)]
        self.assertIn("node (1, 0) holds more", said(e))

    def test_limits(self):
        for target, most in ((None, 32), ("tile", 32), (psload.LARGE, 64)):
            psload.encode(self.fan_in(most, target))
            with self.assertRaisesRegex(psload.ExperimentError, rf"{most + 1} incoming projections \(max {most}\)"):
                psload.encode(self.fan_in(most + 1, target))


class LargeLearningAndUntil(unittest.TestCase):
    """The large profile's projections that learn (784 -> 1600 fits), a projection's own "until", and an
    adaptive model's "until" (MODEL_UNTIL)."""

    def layer(self, src, tgt, target=None, model=None, **pl):
        e = {"dims": [2, 1], "populations": [{"name": "in", "at": [0, 0], "pop": 1, "n": src},
                                             {"name": "exc", "at": [1, 0], "pop": 1, "n": tgt}],
             "projections": [{"from": "in", "to": "exc", "conn": "all_to_all", "weight": 0.1, "delay": 1, "plasticity": pl}]}
        if model:
            e["populations"][1]["model"] = model
        if target:
            e["target"] = target
        return e

    def test_the_large_profile_takes_a_diehl_and_cook_layer(self):
        psload.encode(self.layer(784, 400, psload.LARGE, normalise={"total": 78, "every": 400}))
        psload.encode(self.layer(784, 1600, psload.LARGE))
        psload.encode(self.layer(784, 1600, psload.LARGE, reward={"tau_e": 100}))       # 2 x 1,254,400 a node
        for too_many in (self.layer(784, 4097, psload.LARGE), self.layer(4097, 16, psload.LARGE),
                         self.layer(784, 400, "tile_psram"), self.layer(784, 400)):
            with self.assertRaises(psload.ExperimentError):
                psload.encode(too_many)
        with self.assertRaisesRegex(psload.ExperimentError, r"normalise every must be .* 400"):
            psload.encode(self.layer(784, 400, psload.LARGE, normalise={"total": 78, "every": 399}))

    def test_the_tiles_limits_stay(self):
        for t in ("tile", "tile_psram"):
            lim = psload.TARGETS[t]
            self.assertEqual((lim["PROJ_SRC"], lim["PROJ_TGT"], lim["PROJ_SYN"], lim["PROJ_EAGER_SYN"]), (1024, 256, 16384, 4096))

    def test_a_projections_own_until(self):
        e = self.layer(8, 8, until=300)
        self.assertEqual(records_of(psload.encode(e), psload.REC_PLAST)[0][4], 300)
        e["learning"] = {"until": 900}
        self.assertEqual(records_of(psload.encode(e), psload.REC_PLAST)[0][4], 300)      # its own wins
        del e["projections"][0]["plasticity"]["until"]
        self.assertEqual(records_of(psload.encode(e), psload.REC_PLAST)[0][4], 900)
        for bad in (-1, 1.5, True, "300", psload.NEVER + 1):
            with self.assertRaisesRegex(psload.ExperimentError, r'plasticity "until"'):
                psload.encode(self.layer(8, 8, until=bad))

    def test_an_adaptive_models_until(self):
        alif = {"type": "alif", "tau_a": 100, "da": 0.05}
        homeo = {"type": "homeostatic", "target_hz": 5}
        for m, code in ((alif, 2), (homeo, 3)):
            plain = records_of(psload.encode(self.layer(8, 8, model=m)), psload.REC_MODEL)[0]
            frozen = records_of(psload.encode(self.layer(8, 8, model=dict(m, until=5000))), psload.REC_MODEL)[0]
            self.assertEqual(plain[0] >> 24, code)
            self.assertEqual(frozen[0] >> 24, code | psload.MODEL_UNTIL)
            self.assertEqual(frozen[5], 5000)                                         # p4, a step
            self.assertEqual(frozen[1:5] + frozen[6:], plain[1:5] + plain[6:])        # the rest as before
        for m in ({"type": "izhikevich", "preset": "RS", "until": 10}, dict(alif, until=-1), dict(alif, until=2.5),
                  dict(homeo, until=psload.NEVER + 1)):
            with self.assertRaisesRegex(psload.ExperimentError, r'"until"'):
                psload.encode(self.layer(8, 8, model=m))

    def test_u0_starts_each_neuron_at_its_threshold(self):
        """An adaptive model's "u0" (a trained copy's thresholds) -> THETA records after its MODEL, 253 a record,
        ALIF in Q16.16 and homeostatic in Q8.24; one of the wrong size, or for a model that does not adapt, refused."""
        u0 = [0.001 * k for k in range(300)]
        for kind, m, enc in (("alif", {"type": "alif", "decay_a": 1.0, "da": 0.0025}, psload.q16),
                             ("homeostatic", {"type": "homeostatic", "target_hz": 5}, psload.q24)):
            recs = records_of(psload.encode(self.layer(8, 300, psload.LARGE, model=dict(m, u0=u0))), psload.REC_THETA)
            self.assertEqual([(r[1] & 0xFFFF, r[1] >> 16) for r in recs], [(0, 253), (253, 47)], kind)
            self.assertEqual([v for r in recs for v in r[2:]], [enc(v) for v in u0], kind)
            plain = psload.encode(self.layer(8, 300, psload.LARGE, model=m))
            self.assertEqual(records_of(plain, psload.REC_THETA), [])                  # (none without "u0")
        for bad in ({"type": "alif", "decay_a": 1.0, "da": 0.0025, "u0": [0.1] * 299},
                    {"type": "alif", "decay_a": 1.0, "da": 0.0025, "u0": "0.1"},
                    {"type": "izhikevich", "preset": "RS", "u0": [0.0] * 300},
                    {"type": "alif", "decay_a": 1.0, "da": 0.0025, "u0": [float("inf")] + [0.0] * 299},
                    {"type": "homeostatic", "target_hz": 5, "max": 0.2, "u0": [0.25] * 300}):
            with self.assertRaisesRegex(psload.ExperimentError, '"u0"'):
                psload.encode(self.layer(8, 300, psload.LARGE, model=bad))

    def test_an_alif_decay_the_core_cannot_keep_is_warned(self):
        """u = (u * decay_a) >> 16 in Q16: a tau_a past about 131,072 never decays, and a decay_a a few units short
        of 1.0 drains a spike's rise at a unit a step; a decay the core keeps, or 1.0 said outright, is quiet."""
        def warned(m):
            err = io.StringIO()
            with contextlib.redirect_stderr(err):
                blob = psload.encode(self.layer(8, 8, model=m))
            return err.getvalue(), blob
        never, blob = warned({"type": "alif", "tau_a": 10000000, "da": 0.0025})
        self.assertIn("rounds to a decay of exactly 1.0", never)
        self.assertIn('"decay_a": 1.0', never)
        said, same = warned({"type": "alif", "decay_a": 1.0, "da": 0.0025})
        self.assertEqual(said, "")                                                # (on purpose: no warning)
        self.assertEqual(same, blob)                                              # (and the same blob)
        fast, _ = warned({"type": "alif", "tau_a": 100000, "da": 0.005})
        self.assertIn("drains in about 328 steps", fast)
        self.assertIn("drains in about 2,425 steps", warned({"type": "alif", "tau_a": 10000, "da": 0.037})[0])
        for m in ({"type": "alif", "tau_a": -100, "da": 0.05}, {"type": "alif", "decay_a": 1.5, "da": 0.05}):
            self.assertIn("grows by itself", warned(m)[0], m)
        self.assertIn("never relaxes", warned({"type": "alif", "tau_a": 10000000, "da": -0.05})[0])
        for m in ({"type": "alif", "tau_a": 100, "da": 0.05}, {"type": "alif", "tau_a": 20000, "da": 0.3},
                  {"type": "alif", "tau_a": 1, "da": 0.05}, {"type": "alif", "tau_a": 2, "da": 0.05},
                  {"type": "alif", "decay_a": 0.5, "da": 0.05}, {"type": "alif", "tau_a": 60000, "da": -0.005}):
            self.assertEqual(warned(m)[0], "", m)

    def test_a_projection_that_resets(self):
        """docs/23: "reset": true in place of a weight. The projection is a fixed one of PS_RESET_WEIGHT, its target's
        POP record says it takes resets (bit 16 of its last word) and no other population's does; without one the
        blob is as before."""
        def exp(**j):
            return {"id": 5, "dims": [2, 2], "lif": {"tau": 20, "refrac": 2},
                    "populations": [{"name": "a", "at": [0, 0], "pop": 1, "n": 300}, {"name": "b", "at": [1, 0], "pop": 1, "n": 4},
                                    {"name": "c", "at": [1, 0], "pop": 2, "n": 4}],
                    "projections": [{"from": "a", "to": "b", "weight": 0.5}, dict({"from": "b", "to": "a"}, **j)]}
        def records(blob, kind):
            out, i = [], 5
            while i < len(blob):
                n = blob[i] >> 16 & 0xFF
                if blob[i] >> 24 == kind:
                    out.append(blob[i + 1:i + 1 + n])
                i += 1 + n
            return out
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            blob = psload.encode(exp(reset=True, conn="one_to_one", delay=3))
        self.assertIn("b -> a resets: that needs tile firmware at experiment level 10", err.getvalue())
        pops, projs = records(blob, psload.REC_POP), records(blob, psload.REC_PROJ)
        self.assertEqual([p[5] >> 16 for p in pops], [1, 0, 0])
        self.assertEqual(pops[0][5] & 0xFFFF, 2 | (300 >> 8) << 8)                 # (refrac and n's high byte as before)
        self.assertEqual(projs[1][2], 0xC0000000)
        self.assertEqual(projs[1][3] & 0xFF, 3)
        plain = psload.encode(exp(weight=-16384.0, conn="one_to_one", delay=3))    # the same weight, said as a weight
        self.assertEqual(records(plain, psload.REC_PROJ), projs)
        self.assertEqual([p[5] >> 16 for p in records(plain, psload.REC_POP)], [0, 0, 0])
        quiet = io.StringIO()
        with contextlib.redirect_stderr(quiet):
            psload.encode(dict(exp(reset=True), target=psload.LARGE))
            self.assertEqual(psload.encode(exp(weight=0.1, reset=False)), psload.encode(exp(weight=0.1)))
        self.assertEqual(quiet.getvalue(), "")
        for bad, why in ((dict(reset=True, weight=0.1), 'has no "weight"'), (dict(reset=True, plasticity={}), 'has no "weight"'),
                         (dict(reset=True, conn="ramp"), "is no ramp"), (dict(reset=1, weight=0.1), '"reset" is true or false'),
                         (dict(reset="yes"), '"reset" is true or false')):
            with self.assertRaisesRegex(psload.ExperimentError, why, msg=bad):
                psload.encode(exp(**bad))
        e = exp(reset=True); e["populations"][0]["model"] = {"type": "izhikevich", "preset": "RS"}
        with self.assertRaisesRegex(psload.ExperimentError, "Izhikevich population takes no resets"):
            psload.encode(e)
        for model in ({"type": "alif", "tau_a": 200, "da": 0.1}, {"type": "homeostatic", "target_hz": 10}):
            e = exp(reset=True); e["populations"][0]["model"] = model
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(records(psload.encode(e), psload.REC_POP)[0][5] >> 16, 1)

    def test_unseeded_draws_of_one_place_are_warned(self):
        """Without a seed, two projections A -> B that draw share the default seed (the id and the two places, not p
        or the weight): fixed_prob synapses nest, random starting weights and rewiring repeat; two Poisson stimuli on
        one population nest their spikes. Warned once for each later one; a seed of the experiment's or of their own,
        another pair, or a record that draws nothing is quiet. Nothing in the blob changes."""
        pops = [{"name": "A", "at": [0, 0], "pop": 0, "n": 40}, {"name": "B", "at": [1, 0], "pop": 0, "n": 40},
                {"name": "C", "at": [1, 0], "pop": 1, "n": 40}]
        def fp(a, b, p, w, **k):
            return dict({"from": a, "to": b, "conn": "fixed_prob", "p": p, "weight": w, "delay": 1}, **k)
        def uni(**k):
            return dict({"from": "A", "to": "B", "weight": 0.1, "plasticity": {"init": {"uniform": [0.1, 0.3]}}}, **k)
        def pois(rate, **k):
            return dict({"pop": "A", "kind": "poisson", "rate_hz": rate, "weight": 1.0}, **k)
        def warned(projs, stims=(), **e):
            err = io.StringIO()
            with contextlib.redirect_stderr(err):
                blob = psload.encode(dict({"id": 3, "dims": [2, 1], "populations": pops, "projections": projs,
                                           "stimuli": list(stims)}, **e))
            return err.getvalue(), blob
        both = [fp("A", "B", 0.1, 0.17), fp("A", "B", 0.2, -0.2125)]
        said, blob = warned(both)
        self.assertEqual(said, 'warning: projections A -> B share a draw (no "seed"): fixed_prob synapses nest, random '
                               'starting weights and rewiring repeat; give the experiment a "seed" '
                               '(docs/13-learning.md, Seeds)\n')
        self.assertNotIn(psload.REC_PROJ << 24 | 5 << 16, blob)              # (a warning only: 4-word records, as ever)
        self.assertEqual(warned(both + [fp("A", "B", 0.3, 0.1)])[0].count("warning:"), 2)
        self.assertIn("A -> B share a draw", warned([uni(), uni(weight=0.2)])[0])                  # (starting weights)
        self.assertEqual(warned([], [pois(20), pois(40, at=100)])[0],
                         'warning: poisson stimuli on A share a draw (no "seed"): the lower rate\'s spikes are all among '
                         'the higher\'s; give the experiment a "seed" (docs/13-learning.md, Seeds)\n')
        for quiet, stims, e in ((both, (), {"seed": 7}), ([both[0], dict(both[1], seed=9)], (), {}),
                                ([fp("A", "B", 0.1, 0.17), fp("A", "C", 0.2, -0.2)], (), {}),
                                ([fp("A", "B", 0.1, 0.17), fp("B", "A", 0.2, -0.2)], (), {}),
                                ([fp("A", "B", 0.1, 0.17), {"from": "A", "to": "B", "conn": "all_to_all", "weight": -0.1}], (), {}),
                                ([uni(), {"from": "A", "to": "B", "weight": -0.1}], (), {}),
                                ([], [pois(20), pois(40, seed=5)], {}), ([], [pois(20), pois(40)], {"seed": 2}),
                                ([], [pois(20), dict(pois(40), pop="B")], {}),
                                ([], [pois(20), {"pop": "A", "at": 5, "period": 10}], {})):
            self.assertNotIn("share a draw", warned(quiet, stims, **e)[0], (quiet, stims, e))   # (seeded: only the level warning)

    def test_a_seeded_world_draws_alike_under_any_id(self):
        """An experiment's "seed" gives its world (or environment) a "salt", hash3(S, SEED_WORLD, 0): a SALT record,
        what its encoder and trials mix with in place of the experiment's id (level 6). Without a seed, no record and
        the blob as ever; a "salt" of its own wins; a bad one is refused."""
        root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
        def load(path):
            with open(os.path.join(root, path)) as f:
                return json.load(f)
        def enc(path, **e):
            err = io.StringIO()
            with contextlib.redirect_stderr(err):
                exp = dict(load(path), **e)
                return psload.encode(exp), err.getvalue()
        def salts(words):
            i, out = psload.HDR, []
            while i < len(words):
                if words[i] >> 24 == psload.REC_SALT:
                    out.append(words[i + 1:i + 1 + (words[i] >> 16 & 0xFF)])
                i += 1 + (words[i] >> 16 & 0xFF)
            return out
        want = [[psload.hash3(7, psload.SEED_WORLD, 0)]]
        for path in ("tools/cartpole/cartpole_gauss.json", "notebook/book3/08-paddle/paddle.json",
                     "notebook/book2/11-bandit/bandit.json"):
            plain, said = enc(path)
            self.assertEqual(salts(plain), [], path)                                        # (unseeded: as ever)
            self.assertNotIn("level 6", said)
            a, said = enc(path, seed=7, id=1)
            b, _ = enc(path, seed=7, id=999)
            self.assertEqual(salts(a), want, path)
            self.assertEqual(a[5:], b[5:], path)                                             # (only the id and CRC differ)
            if load(path).get("target", "tile") in ("tile", "tile_psram"):
                self.assertIn("level 6 or later", said, path)
        e = load("tools/cartpole/cartpole_gauss.json")
        self.assertEqual(salts(psload.encode(dict(e, seed=7, environment=dict(e["environment"], salt=5)))), [[5]])
        self.assertEqual(salts(psload.encode(dict(e, environment=dict(e["environment"], salt=5)))), [[5]])
        for bad in (-1, 2 ** 32, 1.5, "5", True):
            with self.assertRaisesRegex(psload.ExperimentError, '"salt"'):
                psload.encode(dict(e, environment=dict(e["environment"], salt=bad)))
        self.assertEqual(psload.seeded(dict(e, seed=7, environment={}))["environment"], {})   # (an empty one is none)

if __name__ == "__main__":
    if "--psim" in sys.argv:
        i = sys.argv.index("--psim")
        PSIM = sys.argv[i + 1]  # noqa: F811
        del sys.argv[i:i + 2]
    if "--c-dump" in sys.argv:
        i = sys.argv.index("--c-dump")
        C_DUMP = sys.argv[i + 1]  # noqa: F811 (module global read by the test)
        del sys.argv[i:i + 2]
    unittest.main()
