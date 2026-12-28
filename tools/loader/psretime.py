#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""psretime: move an experiment written for one step (its "dt_ms", 1 ms without one) to another.

    psretime.py IN.json --dt 0.5 -o OUT.json

Every field that counts steps is scaled by k = old dt / new dt, every per-step quantity converted, and delays
moved by latency, as the large host's step-length model lists them. Fields in Hz, weights a spike and
voltages stay as they are (psload turns Hz into a step's probability with the new "dt_ms"). What psload fills in
when a file leaves it out (the LIF's refrac and decay, a learning window, an interval) is written out at the new
step, so nothing keeps a 1 ms default by accident. The result is checked by psload (encode) before it is written.

It lists every value that had to round (a refractory period, a delay, a world's filter) with its old and new time
in ms. It refuses what has no other step (an Izhikevich population, the cart-pole: their firmware steps 1 ms).

A model tuned to its grid is better rebuilt than retimed: delays chosen against the step (PD's 0.5-1.0 ms at
0.5 ms), or noise whose weight was set for a variance a step (a Poisson input keeps its rate and weight here, so
its mean a ms is kept, and its variance a ms too: a noise meant per step is not). A generator with a --dt (pd.py)
gives the model itself at the new step. Live input rows (a step column) and the large host's sources (their own
"dt_ms", tools/data) are not in the experiment: move them with it.
"""
import argparse
import copy
import io
import json
import math
import os
import sys
from contextlib import redirect_stderr

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import psload  # noqa: E402
from psload import ExperimentError  # noqa: E402


def rnd(x):
    """Halves up, the same way every time (Python's round() takes halves to even)."""
    return int(math.floor(x + 0.5))


class Retimer:
    def __init__(self, old, new):
        self.old, self.new = float(old), float(new)
        self.k = self.old / self.new
        self.rounded = []                    # (where, old steps, new steps): what did not scale exactly

    def ms(self, steps, dt):
        return round(steps * dt, 6)

    def steps(self, where, v, lo=0):
        """A count of steps at the new step (k times as many), rounded; listed when that is not exact."""
        exact = float(v) * self.k
        n = max(lo, rnd(exact))
        if abs(n - exact) > 1e-9:
            self.rounded.append((where, v, n))
        return n

    def time_const(self, v):
        """A time constant in steps (tau): exact, a float is fine (psload computes the decay from it)."""
        t = float(v) * self.k
        return int(t) if t == int(t) else round(t, 6)

    def per_step_decay(self, d):
        """A decay a step (exp(-1/tau)) at the new step: d ** (1/k)."""
        return round(float(d) ** (1.0 / self.k), 9)

    def delay(self, where, d, span):
        """A delay and span by latency: a spike at t lands at t + 1 + d .. t + 1 + d + span, [(1 + d) dt,
        (1 + d + span) dt] in ms, which is what carries over."""
        nd = max(0, rnd((1 + d) * self.k) - 1)
        nspan = max(0, rnd((1 + d + span) * self.k) - 1 - nd)
        if abs((1 + nd) - (1 + d) * self.k) > 1e-9 or abs((1 + nd + nspan) - (1 + d + span) * self.k) > 1e-9:
            self.rounded.append((where, f"delay {d} span {span}", f"delay {nd} span {nspan}"))
        return nd, nspan


def retime(exp, dt):
    """The experiment at step dt (ms): a new dict, and the Retimer (what rounded). ExperimentError if it cannot be."""
    old = psload.dt_ms_of(exp)
    new = float(dt)
    if not 0 < new <= 1000:
        raise ExperimentError(f"--dt {dt}: a step in ms, over 0")
    r = Retimer(old, new)
    e = copy.deepcopy(exp)
    if new == 1.0:
        e.pop("dt_ms", None)
    else:
        e["dt_ms"] = new
    if r.k == 1.0:
        return e, r

    def lif(where, d, top=False):
        """A LIF dict's step fields; the top one gets psload's defaults written out (the populations inherit it)."""
        d = dict(d or {})
        if top:
            for key, v in psload.DEFAULT_LIF.items():
                if key in ("decay", "refrac") and key not in d and not (key == "decay" and "tau" in d):
                    d[key] = v
        if "tau" in d:
            d["tau"] = r.time_const(d["tau"])
        if "decay" in d:
            d["decay"] = r.per_step_decay(d["decay"])
        if "refrac" in d:
            d["refrac"] = r.steps(f"{where} refrac", d["refrac"])
            if d["refrac"] > 255:              # (the blob keeps it in a byte: psload would wrap it)
                raise ExperimentError(f"{where}: a refractory period of {float(d['refrac']) * new:g} ms is {d['refrac']} "
                                      f"steps at {new:g} ms: at most 255 ({255 * new:g} ms)")
        return d

    old_lif = {p["name"]: psload.lif_params(p.get("lif"), exp.get("lif")) for p in exp.get("populations", [])}
    e["lif"] = lif("lif", exp.get("lif"), top=True)
    for p in e.get("populations", []):
        name = p.get("name")
        if "lif" in p:
            p["lif"] = lif(f"{name} lif", p["lif"])
        m = p.get("model")
        if isinstance(m, dict):
            if m.get("type") == "izhikevich":
                raise ExperimentError(f"{name}: an Izhikevich neuron's step is 1 ms in the firmware: it does not move to "
                                      f"{new:g} ms")
            if "tau_a" in m:
                m["tau_a"] = r.time_const(m["tau_a"])
            if "decay_a" in m:
                m["decay_a"] = r.per_step_decay(m["decay_a"])
            if "until" in m:
                m["until"] = r.steps(f"{name} model until", m["until"])
    new_lif = {p["name"]: psload.lif_params(p.get("lif"), e.get("lif")) for p in e.get("populations", [])}

    for i, j in enumerate(e.get("projections", [])):
        where = f"projection {i} ({j.get('from')} -> {j.get('to')})"
        d, span = int(j.get("delay", 1)), int(j.get("delay_span", 0))
        nd, ns = r.delay(where, d, span)
        if nd + ns > psload.DELAY_MAX:
            raise ExperimentError(f"{where}: its latest arrival, {(1 + d + span) * r.old:g} ms, is {nd + ns} steps of delay at "
                                  f"{new:g} ms: at most {psload.DELAY_MAX} ({(psload.DELAY_MAX + 1) * new:g} ms)")
        j["delay"] = nd
        if "delay_span" in j or ns:
            j["delay_span"] = ns
        pl = j.get("plasticity")
        if isinstance(pl, dict):
            for key in ("tau_plus", "tau_minus"):
                pl[key] = r.time_const(pl.get(key, 20))
            if isinstance(pl.get("reward"), dict):
                pl["reward"]["tau_e"] = r.time_const(pl["reward"].get("tau_e", 200))
            if isinstance(pl.get("normalise"), dict):
                pl["normalise"]["every"] = r.steps(f"{where} normalise every", pl["normalise"].get("every", 100), 1)
            if isinstance(pl.get("rewire"), dict):            # (psload's default: every target its turn, at least 100)
                tn = next((p["n"] for p in e.get("populations", []) if p.get("name") == j.get("to")), 0)
                pl["rewire"]["every"] = r.steps(f"{where} rewire every", pl["rewire"].get("every", max(100, tn)), 1)
            if "until" in pl:
                pl["until"] = r.steps(f"{where} plasticity until", pl["until"])
    if isinstance(e.get("learning"), dict) and "until" in e["learning"]:
        e["learning"]["until"] = r.steps("learning until", e["learning"]["until"])

    for i, st in enumerate(e.get("stimuli", [])):
        kind, where = st.get("kind", "pulse"), f"stimulus {i} ({st.get('pop')})"
        if "at" in st:
            st["at"] = r.steps(f"{where} at", st["at"])
        if kind in ("pulse", "reward") and st.get("period"):
            st["period"] = r.steps(f"{where} period", st["period"], 1)
        elif kind == "poisson" and "p" in st and "rate_hz" not in st:
            st["p"] = round(1.0 - (1.0 - float(st["p"])) ** (1.0 / r.k), 9)      # (the same rate)
        elif kind == "current":
            if "until" not in st:
                raise ExperimentError(f'{where}: a current stimulus needs "until" (the step it ends)')
            st["until"] = r.steps(f"{where} until", st["until"])
            if st["until"] <= st.get("at", 0):               # (at least a step long, as it was)
                r.rounded.append((f"{where} until (at least a step after at)", st["until"], st.get("at", 0) + 1))
                st["until"] = st.get("at", 0) + 1
            # the same steady state v = w / (1 - d), d the target's decay a step; without a leak (d 1), the same
            # charge a ms (w / k)
            d0, d1 = float(old_lif[st["pop"]]["decay"]), float(new_lif[st["pop"]]["decay"])
            if d0 >= 1.0 or d1 >= 1.0:
                st["weight"] = round(float(st["weight"]) / r.k, 9)
            else:
                st["weight"] = round(float(st["weight"]) * (1.0 - d1) / (1.0 - d0), 9)

    for pr in e.get("probes", []):
        if "neurons" in pr:
            pr["every"] = r.steps(f"probe of {pr.get('pop')} every", pr.get("every", 1), 1)
    for wp in e.get("weight_probes", []):
        default = 1000 if "synapses" in wp else 10
        wp["every"] = r.steps(f"weight probe of projection {wp.get('projection')} every", wp.get("every", default), 1)

    env = e.get("environment")
    if isinstance(env, dict):
        if env.get("type") == "trials":
            for key, default in (("period", 200), ("offset", 50), ("window", 20), ("latency_out", 2)):
                env[key] = r.steps(f"trials {key}", env.get(key, default), 1 if key in ("period", "window") else 0)
        elif new != 1.0:
            raise ExperimentError(psload.CARTPOLE_DT.format(dt=new))
    wd = e.get("world")
    if isinstance(wd, dict):
        if wd.get("type") == "cartpole" and new != 1.0:
            raise ExperimentError(psload.CARTPOLE_DT.format(dt=new))
        ep, sides = wd.setdefault("episodes", {}), wd.get("sides")
        for key in ("pause", "max_steps"):
            if ep.get(key):
                ep[key] = r.steps(f"world episodes {key}", ep[key], 1)
        if isinstance(sides, dict) and sides.get("every"):
            sides["every"] = r.steps("world sides every", sides["every"], 1)
        wd["latency_out"] = r.steps("world latency_out", wd.get("latency_out", 2))
        # latency_in is the firmware's input pipeline, 2..7 steps: kept within it (listed when it could not scale)
        lin = wd.get("latency_in", 2)
        exact = float(lin) * r.k
        got = min(7, max(2, rnd(exact)))
        if abs(got - exact) > 1e-9:
            r.rounded.append(("world latency_in (2..7 steps: the firmware's)", lin, got))
        wd["latency_in"] = got
        for key, default in (("fall_steps", 1000), ("show", 100), ("gap", 50), ("teach_until", 0)):
            if key in wd or (key == "fall_steps" and wd.get("type") == "paddle") or \
                    (key in ("show", "gap") and wd.get("type") == "patterns"):
                wd[key] = r.steps(f"world {key}", wd.get(key, default), 1 if key in ("fall_steps", "show") else 0)
        for key, default in (("speed", 0.002), ("turn", 0.001), ("drift", 0.0)):
            if key in wd or (key == "speed" and wd.get("type") in ("arena", "paddle")) or \
                    (key == "turn" and wd.get("type") == "arena"):
                was = float(wd.get(key, default))
                wd[key] = round(was / r.k, 9)
                q0, q1 = round(was * 65536), round(wd[key] * 65536)    # (kept in Q16 a step: a small one loses
                if q0 and abs(q1 * r.k - q0) > 0.005 * abs(q0):            # some once divided)
                    r.rounded.append((f"world {key} (a step, in 1/65536)", f"{q0} ({q0 / 65536 / r.old:g} a ms)",
                                      f"{q1} ({q1 / 65536 / new:g} a ms)"))
        if wd.get("type") in ("arena", "paddle", "cartpole"):     # (a filter over 2^shift steps; patterns has none)
            shift = int(wd.get("filter_shift", 3))
            exact = shift + math.log2(r.k)
            ns = min(15, max(0, rnd(exact)))
            if abs(ns - exact) > 1e-9:
                r.rounded.append(("world filter_shift (a filter over 2^shift steps)",
                                  f"{shift} ({2 ** shift * r.old:g} ms)", f"{ns} ({2 ** ns * new:g} ms)"))
            wd["filter_shift"] = ns
    return e, r


def check(exp):
    """psload's own check of the result (its blob encodes): (its warnings, as printed)."""
    buf = io.StringIO()
    with redirect_stderr(buf):
        psload.encode(exp)
    return buf.getvalue().strip()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("json")
    ap.add_argument("--dt", type=float, required=True, help="the new step, ms (1, 0.5, 0.2 ...)")
    ap.add_argument("-o", "--out", required=True)
    a = ap.parse_args(argv)
    try:
        exp = psload.load_json(a.json)
        out, r = retime(exp, a.dt)
        warn = check(out)
    except (ExperimentError, KeyError, ValueError, TypeError, OSError, ZeroDivisionError) as e:
        sys.exit(f"psretime: {e}")
    with open(a.out, "w") as f:
        json.dump(out, f, indent=1)
        f.write("\n")
    print(f"{a.json}: {r.old:g} ms -> {r.new:g} ms ({r.k:g} times the steps) -> {a.out}")
    for where, was, now in r.rounded:
        if isinstance(was, (int, float)) and isinstance(now, (int, float)):
            print(f"  rounded: {where}: {was} steps ({r.ms(was, r.old):g} ms) -> {now} ({r.ms(now, r.new):g} ms)")
        else:
            print(f"  rounded: {where}: {was} at {r.old:g} ms -> {now} at {r.new:g} ms")
    if warn:
        print(warn)
    if any(st.get("kind") == "poisson" for st in out.get("stimuli", [])):
        print("  note: Poisson inputs keep their rate and weight (the same mean and variance a ms); a noise whose weight "
              "was set for a step is better rebuilt by its generator")


if __name__ == "__main__":
    main()
