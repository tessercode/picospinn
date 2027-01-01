#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""
psload: PicoSpinn experiments as data (M7).

An experiment is a JSON file: populations placed on nodes, projections between
them, and stimuli. psload turns it into the binary blob the firmware reads
(firmware/include/picospinn/experiment.h), sends it to the root node over USB,
starts it, and records spikes from every node.

  psload.py check   exp.json                    validate and show what each node gets
  psload.py encode  exp.json -o exp.bin         write the blob
  psload.py ports                               list USB serial ports and which node each is
  psload.py load    exp.json [--start [DELAY]]  send to the root (found automatically, or --port)
  psload.py start   [DELAY] | stop | status
  psload.py record  --seconds 10 -o spikes.csv  stream spikes from every node to CSV
  psload.py run     exp.json --seconds 10 -o spikes.csv   load + start + record
  psload.py sim     exp.json --steps 10000 -o sim.csv      run it on the host (psim), exactly as the nodes do
  psload.py compare spikes.csv sim.csv                     hardware vs simulation, spike for spike
  psload.py send dmapri 1                                  send one command to every node (! added)
  psload.py ctrl [sync on|off]                           tile controller status / commands (docs/08)
  psload.py linksweep [--divs 50,25,10] [--seconds 20]     link error test at a series of bit rates

JSON format (see examples/):
  {
    "id": 1,                       experiment number (shown in reports)
    "dims": [2, 2],                torus size; must match the nodes
    "lif": {...},                  default neuron parameters (optional)
    "populations": [
      {"name": "a", "at": [0, 0], "pop": 1, "n": 32, "lif": {...}}   pop: key field 0..15, n <= 4096
    ],
    "projections": [
      {"from": "a", "to": "b", "conn": "all_to_all" | "one_to_one", "weight": 0.1, "delay": 125},
      {"from": "a", "to": "b", "conn": "fixed_prob", "p": 0.1, "weight": 0.1, "delay": 2, "delay_span": 3},
      {"from": "a", "to": "b", "conn": "one_to_one", "offset": 16, ...}   neuron i of a reaches neuron i + 16 of b,
                                    and nothing where b has no such neuron; may be below 0 (experiment level 13);
                                    "offset": 0 says that sizes that differ are meant
      {"from": "a", "to": "b", "conn": "one_to_one", "reset": true}   in place of a weight: a spike empties the
                                    neurons it reaches (v = v_reset) and they do not fire (docs/23)
      ... "seed": 7                 its own seed (wiring, random initial weights, rewiring): the same draws
                                    wherever it is placed and under any experiment id (else from both)
    ],
    "seed": 42,                    the experiment's: every projection and stimulus without one gets one, from 42
                                   and its names (from, to and which of that pair it is; pop, kind and which):
                                   the experiment draws the same wherever it is placed (a large host's tori);
                                   its world or environment gets a "salt" (its draws mixed with that, not the id)
    "stimuli": [
      {"pop": "a", "at": 0, "period": 0, "weight": 2.0},   pulse: steps after start; period 0 = once
      {"pop": "a", "kind": "poisson", "rate_hz": 200, "weight": 0.25}   independent per neuron, every step
    ],
    "external_populations": [      spike sources outside the tile, attached at a node (docs/08 §6)
      {"name": "theta", "at": [0, 0], "pop": 1, "n": 16, "channel": 0}
    ],
    "environment": {"type": "cartpole", "scheme": "gauss" | "signed", "left": "L", "right": "R",
                    "rate_hz": 200, "force_max": 10, "latency_in": 2, "latency_out": 2,
                    "filter_shift": 3, "seed": 1}      (and "salt": N, mixed with its draws in place of the id)
    "world": {"type": "script", ..., "script": {...}}  a world whose rules come with it, compiled by psworld.py
                                   (experiment level 7; README.md, Scripted worlds)
    "world": {"type": "live", "outputs": ["A", ...]}   a real world: its external populations' spikes come from the
                                   NIB by their "channel", its 1 to 16 outputs' spikes go to it (an output's
                                   channel is its place in the list; experiment level 12; docs/25-nib-protocol.md)
  }
  conn "ramp": all-to-all with source neuron i's weight = weight + i * slope ("slope", |slope| < 0.5).
  lif: v_rest, v_reset, v_th (floats), and decay or tau (steps; decay = exp(-1/tau)), refrac (steps).
Weights and voltages are Q16.16 fixed point on the nodes. An "alif" model's threshold offset decays by
decay_a (exp(-1/tau_a)) in Q16 and the core rounds down, so check warns of a tau_a that never decays (above
about 131,072 steps; "decay_a": 1.0 says that on purpose) or decays far faster than asked (alif_decay_warning).
An adaptive model ("alif", "homeostatic") may say "u0": one number a neuron, its starting threshold offset in the
model's units, as the model's threshold is (a large host's read-out of its thresholds gives these; psim_thresholds gives the
raw words: divide by 65,536 for ALIF, 2^24 for homeostatic): a THETA record, so a copy starts where the original
ended.

Needs pyserial for the node commands (pip install pyserial); check/encode do not.
"""
import argparse
import json
import math
import os
import re
import struct
import sys
import time
import zlib

MAGIC = 0x31585350
HDR = 5
MAX_WORDS = 4096
REC_POP, REC_PROJ, REC_STIM, REC_EXTPOP, REC_ENV, REC_PROBE, REC_MODEL = 1, 2, 3, 4, 5, 6, 7
POP_RESETS = 1 << 16                   # in a POP record's last word: the population takes resets (lif.h, docs/23)
RESET_WEIGHT = 0xC0000000              # -16384.0: the weight of a projection that resets (PS_RESET_WEIGHT)
RESET_AT = -8192.0                     # a step's input at or below this resets a neuron of such a population (PS_RESET_AT)
REC_PLAST, REC_WEIGHTS, REC_WPROBE = 8, 9, 10          # synapses that learn (picospinn/plast.h)
REC_WORLD, REC_DATA = 11, 12                           # a world with episodes; words for it to read (picospinn/world.h)
REC_VPROBE = 13                                        # every neuron's voltage of a population (docs/19, stage 2)
REC_WSNAP = 14                                         # every weight of a projection that learns (docs/19, stage 4)
REC_THETA = 15                                         # an adaptive population's starting threshold offsets ("u0")
REC_SALT = 16                                          # what a world's draws mix with in place of the experiment's id
REC_SCRIPT = 17                                        # a scripted world's code (level 7; picospinn/wscript.h)
THETA_PER_RECORD = 253                                 # (a record's body is at most 255 words: 2, then the offsets)
WSNAP_MAX_PER_STEP = 2048                              # its synapses a step at most: a node copies 0.25-0.45 us a weight
WORLD_TYPES = {"cartpole": 1, "arena": 3, "paddle": 4, "patterns": 5, "script": 6, "live": 7}
PLAST_G1, PLAST_ABSENT = 32768, 65535                  # g = 1.0; no synapse here
PLAST_MAX_SRC, PLAST_MAX_TGT, PLAST_MAX_SYN = 1024, 256, 16384   # one projection that learns, on the tile (PS_PLAST_MAX_SYN;
                                   # the large profile takes more: TARGETS' PROJ_*)
PLAST_EAGER_MAX_SYN = 4096         # ... with normalise: a whole column at once (PS_PLAST_EAGER_MAX_SYN). Rewiring keeps only
                                   # the synapses held (docs/20): at most PLAST_MAX_SYN of them, of up to 1024 x 256 possible
PLAST_NODE_SYN = 4096              # a node's, counting twice those that wait for a reward, without PSRAM (PS_EXP_SRAM_PLAST_SYN)
MAX_PLAST_PER_NODE, MAX_WPROBES_PER_NODE = 8, 8
NEVER = 0xFFFFFFFF
MODEL_UNTIL = 0x10                 # a MODEL record's model byte: its adaptation stops at the step in p4 (PS_MODEL_UNTIL)
# Izhikevich (2003) parameter sets: a, b, c, d
IZH_PRESETS = {
    "RS": (0.02, 0.2, -65, 8),     # regular spiking
    "IB": (0.02, 0.2, -55, 4),     # intrinsically bursting
    "CH": (0.02, 0.2, -50, 2),     # chattering
    "FS": (0.1, 0.2, -65, 2),      # fast spiking
    "LTS": (0.02, 0.25, -65, 2),   # low-threshold spiking
    "RZ": (0.1, 0.26, -65, 2),     # resonator
    "TC": (0.02, 0.25, -65, 0.05), # thalamo-cortical
}


CARTPOLE_DT = 'the cart-pole\'s physics steps 1 ms a step (firmware DT): it cannot run at "dt_ms": {dt:g}'


def dt_ms_of(exp):
    """The model time one step stands for, in ms: the experiment's "dt_ms" (1 when it has none). Every field
    counted in steps stays in steps; only the rates given in Hz are turned into a chance a step with it. A tile
    steps once a real ms, so only the large profile's target (LARGE, whose tori step at their networks' dt_ms) takes another."""
    v = exp.get("dt_ms", 1.0)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not 0 < v <= 1000:
        raise ExperimentError(f'"dt_ms" (the model time of a step, in ms) must be a number over 0 and at most 1000, not {v!r}')
    if v != 1.0 and exp.get("target", "tile") not in LARGE_NAMES:
        raise ExperimentError(f'"dt_ms" {v:g}: a tile steps once a real ms; {LARGE_SAYS["dt_ms"]}')
    return float(v)


def model_record(name, at, pid, m, dt=1.0):
    """A population's "model" -> MODEL record, or None for plain LIF. Its "until" (the step from which an
    adaptive threshold stays as it is: a test after training) is checked after the rest, as Studio does."""
    rec = model_record_of(name, at, pid, m, dt)
    if not m or "until" not in m:
        return rec
    until = m["until"]
    if rec is None or (rec[1] >> 24) not in (2, 3):
        raise ExperimentError(f'{name}: "until" is for an adaptive model ("alif" or "homeostatic")')
    if not isinstance(until, int) or isinstance(until, bool) or not 0 <= until <= NEVER:
        raise ExperimentError(f'{name}: model "until" must be a whole number of steps')
    rec[1] |= MODEL_UNTIL << 24
    rec[6] = until                     # p4: a step, not Q16.16
    return rec


def alif_decay_warning(name, decay_a, da, tau_a=None):
    """Why an "alif" model's threshold will not relax as its tau_a (or decay_a) asks, or None. The core keeps the
    threshold offset u in Q16.16 and decays it with u = (u * decay_a) >> 16, rounding down. A tau_a above about
    131,072 steps rounds decay_a to 1.0: the threshold never relaxes, only climbs (say "decay_a": 1.0 for that on
    purpose: no warning). A decay above 1.0 (decay_a over 1, or a tau_a below 0) makes it grow by itself. A
    decay_a a few units short of 1.0 takes one unit (1/65,536) a step while u * (1 - decay_a) is under a unit,
    so a single spike's rise (da) drains in about da * 65,536 steps: warned when that is under a quarter of the
    time constant. And a time constant Q16 makes more than 25 % off is noted."""
    d, rise = q16(decay_a), q16(da)         # (q16: the two's-complement word, so a negative one is 2**31 or more)
    if d >= 1 << 31:
        return None                         # (a negative decay: not one this checks)
    if d > 65536:
        return (f"{name}: alif decay_a {d / 65536:g} is above 1.0 (in Q16){f' (tau_a {float(tau_a):g})' if tau_a is not None else ''}: "
                "its threshold offset grows by itself every step, without spikes")
    if d == 65536:
        if tau_a is None:
            return None                     # (decay_a 1.0, given: on purpose)
        return (f"{name}: alif tau_a {float(tau_a):,.0f} rounds to a decay of exactly 1.0 in Q16, so its threshold "
                'never relaxes, only climbs (any tau_a above about 131,072 steps does; say "decay_a": 1.0 if '
                "that is what you mean)")
    if d == 0:
        return None                         # (no memory at all: the offset is gone the step after a spike)
    k = 65536 - d                           # (a step takes off u * k / 65536, rounded up)
    tau_q = -1.0 / math.log(d / 65536.0)    # the time constant the core's decay has
    tau = float(tau_a) if tau_a is not None else tau_q
    asked = f"tau_a {tau:,.0f}" if tau_a is not None else f"decay_a {decay_a:g} (tau about {tau:,.0f})"
    if 0 < rise < 1 << 31 and rise * k < 65536 and 4 * rise < tau:
        return (f"{name}: alif {asked} takes at least 1/65,536 off the threshold every step (the core rounds "
                f"down), so one spike's rise (da {da:g}) drains in about {rise:,} steps: its threshold relaxes "
                "far faster than asked")
    if tau_a is not None and abs(tau_q - tau) > 0.25 * tau:
        return f"{name}: alif {asked} is about {tau_q:,.0f} steps in Q16 (decay_a {d}/65536)"
    return None


def theta_records(name, at, pid, n, m):
    """An adaptive model's "u0" (each neuron's starting threshold offset, as a trained network's thresholds were
    when it was copied: a large host's thresholds read-out) -> THETA records, 253 neurons a record; [] without one. ALIF
    offsets are Q16.16, homeostatic Q8.24, as the model keeps them."""
    u0 = (m or {}).get("u0")
    if u0 is None:
        return []
    kind = m.get("type")
    if kind not in ("alif", "homeostatic"):
        raise ExperimentError(f'{name}: "u0" is for an adaptive model ("alif" or "homeostatic")')
    if not isinstance(u0, list) or len(u0) != n or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                                                          for v in u0):
        raise ExperimentError(f'{name}: model "u0" is a list of {n} numbers, one a neuron')
    if kind == "homeostatic":                           # (the model keeps its offset within [min, max])
        lo, hi = float(m.get("min", -0.5)), float(m.get("max", 2.0))
        if any(not lo <= v <= hi for v in u0):
            raise ExperimentError(f'{name}: model "u0" must lie within its min and max ({lo:g} .. {hi:g})')
    try:
        words = [q16(v) if kind == "alif" else q24(v) for v in u0]
    except (ValueError, OverflowError) as e:            # (NaN; an infinity)
        raise ExperimentError(f'{name}: model "u0": {e}')
    x, y = at
    out = []
    for first in range(0, n, THETA_PER_RECORD):
        part = words[first:first + THETA_PER_RECORD]
        out.append([(REC_THETA << 24) | ((2 + len(part)) << 16), x | y << 8 | pid << 16, first | len(part) << 16] + part)
    return out


def model_record_of(name, at, pid, m, dt=1.0):
    if not m:
        return None
    kind = m.get("type")
    x, y = at
    if kind == "izhikevich" and dt != 1.0:
        raise ExperimentError(f"{name}: an Izhikevich neuron's step is 1 ms in the firmware (two 0.5 ms halves): "
                              f'it cannot run at "dt_ms": {dt:g}')
    if kind == "izhikevich":
        a, b, c, d = IZH_PRESETS[m["preset"]] if "preset" in m else (m["a"], m["b"], m["c"], m["d"])
        a, b, c, d = (float(m.get(k, v)) for k, v in zip("abcd", (a, b, c, d)))
        params, code = [a, b, c, d, 0, 0], 1
    elif kind == "alif":
        if "tau_a" in m:
            decay_a = math.exp(-1.0 / float(m["tau_a"]))
        else:
            decay_a = float(m["decay_a"])
        params, code = [decay_a, float(m["da"]), 0, 0, 0, 0], 2
        why = alif_decay_warning(name, decay_a, float(m["da"]), m.get("tau_a"))
        if why:
            print(f"warning: {why}", file=sys.stderr)
    elif kind == "homeostatic":
        up, target = float(m.get("up", 0.02)), float(m["target_hz"])
        lo, hi = float(m.get("min", -0.5)), float(m.get("max", 2.0))
        if not (target > 0 and up > 0 and lo <= 0 <= hi) or q24(up * target * dt / 1000.0) == 0:
            raise ExperimentError(f'{name}: a homeostatic model needs "target_hz" and "up" above 0 (not too small), and "min" <= 0 <= "max"')
        return [(REC_MODEL << 24) | (7 << 16), x | y << 8 | pid << 16 | 3 << 24,
                q24(up * target * dt / 1000.0), q24(up), q24(lo), q24(hi), 0, 0]
    else:
        raise ExperimentError(f'{name}: model type must be "izhikevich", "alif" or "homeostatic"')
    return [(REC_MODEL << 24) | (7 << 16), x | y << 8 | pid << 16 | code << 24] + [q16(v) for v in params]
MAX_PROBES_PER_NODE = 4
CONN = {"one_to_one": 0, "all_to_all": 1, "fixed_prob": 2, "ramp": 3}
EXT_FLAG = 0x80
ENV_TYPES = {"cartpole": 1, "trials": 2}
CP_SCHEMES = {"gauss": 0, "signed": 1}
POP_MAX, POP_ID_MAX, DELAY_MAX, MAX_POPS_PER_NODE, MAX_PROJ_PER_NODE, MAX_STIM_PER_NODE = 4096, 15, 255, 9, 32, 8
EXT_BIG = "an external population of more than 255 neurons needs a live world, or none (a world that makes its spikes numbers a population's neurons in 8 bits)"
EXT_POP_MAX = 4096                 # external populations: as a population (over 255: a live world or none, level 12)
NEURON_BYTES = 176128              # PS_EXP_SRAM_NEURON_BYTES: each node's memory for its populations (no PSRAM)
DELAY_SLOTS = 256                  # PS_DELAY_SLOTS
PROBE_NEURON_MAX = 4095            # a PROBE record keeps the neuron in 12 bits

# What an experiment may ask for, by the machine it is for ("target" in the JSON, default "tile").
# "tile" is the RP2350 node (the constants above). "tile_psram" is the same node with the 8 MB PSRAM
# fitted (docs/17): blobs of up to 65536 words, 220 KiB of neurons and 16384 synapses that learn a
# node (the rest is the tile's),
# and a tile with a node short of PSRAM refuses it.
# LARGE ("large") is firmware/include/picospinn/profile.h's large profile, which a large host and a
# psim built with PS_PROFILE_LARGE=1 run. Each is a superset of the one before, so an experiment runs
# the same on all the targets it fits.
#
# A host that runs the large profile may know that target by a name of its own as well, and say so in
# what the checks report: psload_host.py beside this file, where there is one, gives LARGE_ALSO (more
# names for the same target) and LARGE_SAYS (its wording). "large" is the target's name everywhere.
LARGE = "large"
LARGE_ALSO = ()
LARGE_SAYS = {"dt_ms": f'another step is for "target": "{LARGE}"',
              "vprobe": "; the large profile does not record whole populations",
              "wsnap": "; the large profile does not record whole projections"}
_host = os.path.join(os.path.dirname(os.path.abspath(__file__)), "psload_host.py")
if os.path.exists(_host):
    import importlib.util as _ilu
    _spec = _ilu.spec_from_file_location("psload_host", _host)
    _mod = _ilu.module_from_spec(_spec)
    _spec.loader.exec_module(_mod)
    LARGE_ALSO = tuple(getattr(_mod, "LARGE_ALSO", ()))
    LARGE_SAYS = dict(LARGE_SAYS, **getattr(_mod, "LARGE_SAYS", {}))
LARGE_NAMES = (LARGE,) + LARGE_ALSO
TARGETS = {
    "tile": {"MAX_WORDS": MAX_WORDS, "POP_MAX": POP_MAX, "MAX_POPS_PER_NODE": MAX_POPS_PER_NODE,
             "MAX_PROJ_PER_NODE": MAX_PROJ_PER_NODE, "MAX_STIM_PER_NODE": MAX_STIM_PER_NODE,
             "NEURON_BYTES": NEURON_BYTES, "MAX_PROBES_PER_NODE": MAX_PROBES_PER_NODE,
             "MAX_NODES": 64 * 64, "PLAST_MAX_SYN": PLAST_NODE_SYN, "PSRAM": False, "VPROBE": False,   # the format's 64 x 64, as before targets: psim refuses what it cannot run
             "PROJ_SRC": PLAST_MAX_SRC, "PROJ_TGT": PLAST_MAX_TGT, "PROJ_SYN": PLAST_MAX_SYN, "PROJ_EAGER_SYN": PLAST_EAGER_MAX_SYN},
    LARGE: {"MAX_WORDS": 1 << 20, "POP_MAX": 32768, "MAX_POPS_PER_NODE": 16, "MAX_PROJ_PER_NODE": 64,
            "MAX_STIM_PER_NODE": 64, "NEURON_BYTES": 32 << 20, "MAX_PROBES_PER_NODE": 64, "MAX_NODES": 256,
            "PLAST_MAX_SYN": 1 << 23, "PSRAM": False, "VPROBE": False,
            # one projection that learns (profile.h: PS_PLAST_MAX_SRC, _TGT, _SYN, _EAGER_MAX_SYN): 784 -> 1600 fits
            "PROJ_SRC": 4096, "PROJ_TGT": 4096, "PROJ_SYN": 1 << 22, "PROJ_EAGER_SYN": 1 << 22},
}
# PS_EXP_MAX_WORDS, PS_EXP_NEURON_BYTES and PS_EXP_MAX_PLAST_SYN: a node with PSRAM keeps its blob
# buffers there (docs/17, 1c), and the weights that learn (1b)
TARGETS["tile_psram"] = dict(TARGETS["tile"], PSRAM=True, MAX_WORDS=65536, NEURON_BYTES=225280, PLAST_MAX_SYN=16384,
                             VPROBE=True)        # whole populations' voltages and whole projections' weights, recorded in
                                                 # PSRAM (docs/19); not the large profile
# In the order they nest: a file for one target fits the later ones, but for a whole population's voltages
# (VPROBE) or a whole projection's weights (WSNAP), which only "tile_psram" takes. A file is valid for a
# target by that target's own checks.
TARGETS = {k: TARGETS[LARGE if k in LARGE_ALSO else k] for k in ("tile", "tile_psram") + LARGE_NAMES}


def check_psram(exp, port):
    """Exit with psram_refusal's reason if the tile cannot run exp; call before opening the nodes. With
    --port it still looks at every node it can find when the torus is larger than one node: the blob
    goes to all of them, and the one port reaches only the root."""
    if not limits(exp)["PSRAM"]:
        return
    found = find_nodes(port if tuple(exp["dims"]) == (1, 1) else None)
    for _, b in found:
        b.close()
    if (why := psram_refusal(exp, [i for i, _ in found])):
        sys.exit(why)


def psram_refusal(exp, infos):
    """Why this tile cannot run an experiment whose target needs PSRAM, or None. infos: Node.info()s."""
    if not limits(exp)["PSRAM"]:
        return None
    for i in sorted(infos, key=lambda i: (i["y"], i["x"])):
        if i.get("psram") is None:
            return (f'This experiment is for a tile with PSRAM ("target": "{exp["target"]}"), and node ({i["x"]},{i["y"]})\'s '
                    "firmware does not say whether it has any. Give the nodes new firmware.")
        if not i["psram"]:
            return f'This experiment is for a tile with PSRAM ("target": "{exp["target"]}"): node ({i["x"]},{i["y"]}) has none.'
    return None


def limits(exp):
    """The limits of the experiment's target (see TARGETS)."""
    target = exp.get("target", "tile")
    if target not in TARGETS:
        raise ExperimentError(f'"target" must be one of {list(TARGETS)}')
    return TARGETS[target]


def ring_slots(max_delay):
    """ps_pop_slots_for(): the delay ring a population gets for its longest delay in."""
    s = 4
    while s < max_delay + 4 and s < DELAY_SLOTS:
        s <<= 1
    return s


def pop_bytes(n, slots):
    """PS_POP_BYTES(n, slots)."""
    return 4 * (slots * n + 2 * n) + ((n + 3) & ~3)
DEFAULT_LIF = {"v_rest": 0.0, "v_reset": 0.0, "v_th": 1.0, "decay": 0.951229, "refrac": 5}


def q16(x):
    """Same rounding as the firmware's PS_Q16()."""
    v = int(x * 65536.0 + (0.5 if x >= 0 else -0.5))
    if not -(1 << 31) <= v < (1 << 31):
        raise ValueError(f"{x} does not fit Q16.16")
    return v & 0xFFFFFFFF


def q24(x):
    """Q8.24, rounded like q16(): the homeostatic model's slow threshold."""
    v = int(x * 16777216.0 + (0.5 if x >= 0 else -0.5))
    if not -(1 << 31) <= v < (1 << 31):
        raise ValueError(f"{x} does not fit Q8.24")
    return v & 0xFFFFFFFF


def crc(words):
    """CRC-32 of the blob as little-endian bytes, word 4 taken as zero."""
    w = list(words)
    w[4] = 0
    return zlib.crc32(struct.pack(f"<{len(w)}I", *w)) & 0xFFFFFFFF


class ExperimentError(Exception):
    pass


def lif_params(d, default):
    p = dict(DEFAULT_LIF)
    p.update(default or {})
    p.update(d or {})
    if "tau" in (d or {}) or ("tau" in (default or {}) and "decay" not in (d or {})):
        p["decay"] = math.exp(-1.0 / float(p["tau"]))
    return p


def hash32(h):
    """ps_hash32: the murmur3 finaliser."""
    h &= 0xFFFFFFFF
    h ^= h >> 16; h = h * 0x85EBCA6B & 0xFFFFFFFF
    h ^= h >> 13; h = h * 0xC2B2AE35 & 0xFFFFFFFF
    return h ^ h >> 16


def hash3(a, b, c):
    return hash32(a ^ hash32(b ^ hash32(c + 0x9E3779B9)))


def fnv1a(text):
    """FNV-1a, 32 bits, of text's UTF-8 bytes: a stable key's number (a projection's names, a stimulus's)."""
    h = 0x811C9DC5
    for byte in text.encode("utf-8"):
        h = ((h ^ byte) * 0x01000193) & 0xFFFFFFFF
    return h


SEED_PROJ, SEED_STIM, SEED_WORLD = 0x5EED0001, 0x5EED0002, 0x5EED0003


def seed_of(v, where):
    """An explicit seed: a whole number 0 .. 2^32 - 1."""
    if not whole(v) or not 0 <= v <= 0xFFFFFFFF:
        raise ExperimentError(f'{where}: "seed" is a whole number, 0 to 4294967295: {v!r}')
    return v


def draws(rec, stimulus=False):
    """Whether a projection (or a stimulus) draws anything at random: fixed-probability wiring, random initial
    weights ({"uniform": ...}), rewiring's start; a Poisson stimulus. Only these get a seed from their experiment's."""
    if stimulus:
        return rec.get("kind", "pulse") == "poisson"
    pl = rec.get("plasticity")
    pl = pl if isinstance(pl, dict) else {}
    return (rec.get("conn") == "fixed_prob" or isinstance(pl.get("rewire"), dict)
            or (isinstance(pl.get("init"), dict) and "uniform" in pl["init"]))


def nested_warning(src, tgt=None):
    """Two records that draw, neither with a seed of its own, whose default seeds are one: the default is the
    experiment's id and the record's place (a projection's two populations and its conn, not p or the weight; a
    stimulus's population and kind, not its rate). A fixed_prob synapse is there where hash3(seed, pre, post) is under
    p, so the lower p's synapses are all among the higher's (an excitatory and an inhibitory projection cancel where
    they meet); random starting weights and rewiring's start repeat. A Poisson spike is there where a hash of the seed,
    the step and the neuron is under the rate, so the lower rate's spikes are all among the higher's. An experiment's
    "seed" gives each its own. tgt None: a Poisson stimulus on src."""
    if tgt is None:
        return (f'poisson stimuli on {src} share a draw (no "seed"): the lower rate\'s spikes are all among the '
                f'higher\'s; give the experiment a "seed" (docs/13-learning.md, Seeds)')
    return (f'projections {src} -> {tgt} share a draw (no "seed"): fixed_prob synapses nest, random starting weights '
            f'and rewiring repeat; give the experiment a "seed" (docs/13-learning.md, Seeds)')


def seeded(exp):
    """exp with each projection's and stimulus's own "seed" filled in from its experiment's "seed" (S), where it has
    none and draws something (draws(): the others need none, and keep their 4-word records): hash3(S, SEED_PROJ, fnv1a("from\0to\0k")) for the k-th projection of that pair of populations (from 0), and
    hash3(S, SEED_STIM, fnv1a("pop\0kind\0k")) for the k-th stimulus of that kind on that population. Keyed by names,
    not positions, so adding a projection redraws no other. A "world" or an "environment" without its own "salt" gets
    hash3(S, SEED_WORLD, 0): what its draws (an encoder's spikes, the trials) mix with in place of the experiment's id. A copy (exp is not changed); exp itself if it has no
    "seed". A composer of several networks into one experiment (a large host's) calls it on each network before
    renaming its populations, so each keeps its own draws."""
    if exp.get("seed") is None:
        return exp
    s = seed_of(exp["seed"], "the experiment")
    out = dict(exp)
    seen = {}
    projs = []
    for j in exp.get("projections", []):
        key = (str(j.get("from")), str(j.get("to")))
        k = seen.get(("p",) + key, 0)
        seen[("p",) + key] = k + 1
        projs.append(j if j.get("seed") is not None or not draws(j) else
                     dict(j, seed=hash3(s, SEED_PROJ, fnv1a(f"{key[0]}\0{key[1]}\0{k}"))))
    if "projections" in exp:
        out["projections"] = projs
    stims = []
    for st in exp.get("stimuli", []):
        key = (str(st.get("pop")), str(st.get("kind", "pulse")))
        k = seen.get(("s",) + key, 0)
        seen[("s",) + key] = k + 1
        stims.append(st if st.get("seed") is not None or not draws(st, True) else
                     dict(st, seed=hash3(s, SEED_STIM, fnv1a(f"{key[0]}\0{key[1]}\0{k}"))))
    if "stimuli" in exp:
        out["stimuli"] = stims
    for k in ("world", "environment"):
        if isinstance(exp.get(k), dict) and exp[k] and exp[k].get("salt") is None:     # (an empty one is none)
            out[k] = dict(exp[k], salt=hash3(s, SEED_WORLD, 0))
    return out


def whole(v):
    """A whole number as JSON writes one: not 2.0, not true, not "2"."""
    return isinstance(v, int) and not isinstance(v, bool)


def waits_for_reward(j):
    """A projection whose "plasticity" has "reward": its synapses keep an eligibility too."""
    return isinstance(j.get("plasticity"), dict) and "reward" in j["plasticity"]


def plast_nsyn(src_n, tgt_n, dense):
    return src_n * tgt_n if dense else min(src_n, tgt_n)


def plast_held(j, src_n, tgt_n):
    """The synapses a projection that learns keeps, as the limits count them: a rewiring one only those it
    may hold (per_target a target, docs/20), any other every possible one."""
    rw = j["plasticity"].get("rewire") if isinstance(j.get("plasticity"), dict) else None
    if isinstance(rw, dict) and whole(rw.get("per_target")):
        return tgt_n * min(int(rw["per_target"]), src_n)
    return plast_nsyn(src_n, tgt_n, CONN.get(j.get("conn", "all_to_all")) != 0)


def plast_rw_bytes(src_n, tgt_n, slots, cap, reward=False):
    """ps_plast_rw_bytes: rewiring's store. The ring, the two traces, how many each target holds, a bit for
    each pair; then a word for each slot (its source and g), two with reward (e and te as well)."""
    return 4 * (slots * ((src_n + 31) // 32) + (src_n + tgt_n + 1) // 2 + (tgt_n + 1) // 2 + src_n * ((tgt_n + 31) // 32)
                + tgt_n * cap * (2 if reward else 1))


def plast_bytes(src_n, tgt_n, slots, dense, reward=False, norm=False):
    """ps_plast_block_bytes: the ring of sources due, then a weight per synapse and the two traces;
    and with reward an eligibility (a word) per synapse. Without a fixed total, an all-to-all or
    fixed-probability projection brings its rows up to date when needed: a word per source and a
    history of which targets fired, as long as there are sources (a power of two); and with
    reward, room for 16 rewards still to be applied and 512 powers of the eligibility's decay."""
    nsyn = plast_nsyn(src_n, tgt_n, dense)
    if dense and not norm:
        hist = 4
        while hist < src_n:
            hist *= 2
        return 4 * (slots * ((src_n + 31) // 32) + (src_n + tgt_n + 1) // 2 + src_n + hist * ((tgt_n + 31) // 32)
                    + (32 + 256 + nsyn if reward else 0) + (nsyn + 1) // 2)
    return 4 * (slots * ((src_n + 31) // 32) + (nsyn + src_n + tgt_n + 1) // 2 + (nsyn if reward else 0))


def rewire_starts(seed, src_n, post, k):
    """The sources whose synapse onto target `post` a rewiring projection has at the start: the k with the
    smallest hash3(rw_seed, i, post), lowest i first in a tie (ps_plast_rewire_init)."""
    rw_seed = hash32(seed ^ 0x72657769)
    return set(sorted(range(src_n), key=lambda i: (hash3(rw_seed, i, post), i))[:k])


def plast_records(exp, j, s, t, conn, span, b0, b1, seed=None):
    """A projection's "plasticity" -> its PLAST record and any WEIGHTS records. b0, b1: the PROJ
    record's first two words (they seed which fixed-probability synapses exist)."""
    pl = j["plasticity"]
    who = f"{j['from']} -> {j['to']}"
    if not isinstance(pl, dict):
        raise ExperimentError(f"{who}: \"plasticity\" must be an object")
    extra = set(pl) - {"rule", "a_plus", "a_minus", "tau_plus", "tau_minus", "bounds", "pairing", "init", "reward", "normalise", "rewire",
                       "until", "w_min"}
    if extra:
        raise ExperimentError(f"{who}: plasticity does not know {sorted(extra)}")
    if pl.get("rule", "stdp") != "stdp":
        raise ExperimentError(f'{who}: plasticity rule must be "stdp"')
    if conn == 3 or span:
        raise ExperimentError(f"{who}: a ramp projection, or one with delay_span, cannot learn")
    dense = conn != 0
    nsyn = plast_nsyn(s["n"], t["n"], dense)
    lim = limits(exp)
    max_src, max_tgt, max_syn, max_eager = lim["PROJ_SRC"], lim["PROJ_TGT"], lim["PROJ_SYN"], lim["PROJ_EAGER_SYN"]
    if s["n"] > max_src or t["n"] > max_tgt:
        raise ExperimentError(f"{who}: a projection that learns takes at most {max_src} sources and {max_tgt} targets "
                              f"(this one: {s['n']}, {t['n']})")
    if nsyn > max_syn and "rewire" not in pl:        # (rewiring: its limit is on the synapses held, below)
        raise ExperimentError(f"{who}: a projection that learns takes at most {max_syn} synapses (this one: {nsyn})")
    if nsyn > max_eager and "normalise" in pl:
        raise ExperimentError(f"{who}: a projection that learns with normalise works on a whole column at once, "
                              f"and takes at most {max_eager} synapses (this one: {nsyn})")
    amp = []
    for key in ("a_plus", "a_minus"):
        v = float(pl.get(key, 0.01))
        if not 0 <= v <= 1:
            raise ExperimentError(f"{who}: {key} must be 0..1 (a fraction of the projection's weight)")
        amp.append(int(v * 32768.0 + 0.5))
    dec = []
    for key in ("tau_plus", "tau_minus"):
        tau = float(pl.get(key, 20))
        if not tau > 0:
            raise ExperimentError(f"{who}: {key} must be more than 0 steps")
        dec.append(min(65535, int(math.exp(-1.0 / tau) * 65536.0 + 0.5)))
    bounds, pairing = pl.get("bounds", "hard"), pl.get("pairing", "nearest")
    if bounds not in ("hard", "soft") or pairing not in ("nearest", "all"):
        raise ExperimentError(f'{who}: bounds must be "hard" or "soft", pairing "nearest" or "all"')
    flags = (1 if bounds == "soft" else 0) | (2 if pairing == "all" else 0)
    d_e = 0
    if "reward" in pl:                 # the changes wait in an eligibility, which fades with tau_e, for a reward
        rw = pl["reward"]
        if not isinstance(rw, dict) or set(rw) - {"tau_e"}:
            raise ExperimentError(f'{who}: "reward" must be {{"tau_e": STEPS}}')
        tau_e = float(rw.get("tau_e", 200))
        if not tau_e > 0:
            raise ExperimentError(f"{who}: tau_e must be more than 0 steps")
        d_e = min(65535, int(math.exp(-1.0 / tau_e) * 65536.0 + 0.5))
        flags |= 4
    norm_total = norm_every = 0
    if "normalise" in pl:              # each target neuron's inputs are scaled to add up to a total, one neuron a step
        nm = pl["normalise"]
        if not isinstance(nm, dict) or set(nm) - {"total", "every"} or "total" not in nm:
            raise ExperimentError(f'{who}: "normalise" must be {{"total": SUM, "every": STEPS}}')
        if not dense:
            raise ExperimentError(f"{who}: a one_to_one projection has one input per neuron: nothing to normalise")
        total = nm["total"]
        if isinstance(total, bool) or not isinstance(total, (int, float)) or not 0 < total <= s["n"]:
            raise ExperimentError(f"{who}: normalise total must be more than 0 and at most {s['n']} (every input at the full weight)")
        norm_total = max(1, int(total * 32768.0 + 0.5))
        norm_every = nm.get("every", 100)
        if not whole(norm_every) or not t["n"] <= norm_every <= 65535:
            raise ExperimentError(f"{who}: normalise every must be a whole number of steps, {t['n']} (one neuron a step) to 65535")
    rw = None
    if "rewire" in pl:                 # synapses taken away and made as the run goes, at most per_target a target neuron
        r = pl["rewire"]
        known = {"per_target", "every", "prune_below", "start", "choose"}
        if not isinstance(r, dict) or set(r) - known or "per_target" not in r:
            raise ExperimentError(f'{who}: "rewire" must be {{"per_target": K, "every": STEPS, "prune_below": G, "start": G, '
                                  f'"choose": "random" | "active"}}')
        if conn != 1 or "normalise" in pl:
            raise ExperimentError(f"{who}: a projection that rewires must be all_to_all, without normalise")
        k, every = r["per_target"], r.get("every", max(100, t["n"]))      # (by default every target gets its turn)
        if not whole(k) or not 1 <= k <= s["n"]:
            raise ExperimentError(f"{who}: rewire per_target must be a whole number, 1 to the sources ({s['n']})")
        if k * t["n"] > max_syn:
            raise ExperimentError(f"{who}: a projection that rewires holds at most {max_syn} synapses, per_target x targets "
                                  f"(this one: {k} x {t['n']} = {k * t['n']})")
        if not whole(every) or not t["n"] <= every <= 65535:
            raise ExperimentError(f"{who}: rewire every must be a whole number of steps, {t['n']} (one neuron a step) to 65535")
        prune, start = r.get("prune_below", 0.05), r.get("start", 0.1)
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in (prune, start)) \
                or not (0 <= prune <= 1 and 0 <= start <= 1) or start < prune:
            raise ExperimentError(f"{who}: rewire prune_below and start must be 0..1, start at least prune_below "
                                  f"(else a new synapse goes at once)")
        choose = r.get("choose", "random")
        choose = {"random": 0, "active": 1}.get(choose) if isinstance(choose, str) else None
        if choose is None:
            raise ExperimentError(f'{who}: rewire choose must be "random" or "active"')
        rw = [k | every << 16, int(prune * 32768.0 + 0.5) | int(start * 32768.0 + 0.5) << 16, choose]
        flags |= 8
    init, lo, hi, given = pl.get("init", 0.5), 0, 0, None

    def g15(v):
        v = float(v)
        if not 0 <= v <= 1:
            raise ExperimentError(f"{who}: a starting weight must be 0..1 (a fraction of the projection's weight)")
        return int(v * 32768.0 + 0.5)

    if isinstance(init, dict) and set(init) == {"uniform"} and isinstance(init["uniform"], list) and len(init["uniform"]) == 2:
        lo, hi = g15(init["uniform"][0]), g15(init["uniform"][1])
        if lo > hi:
            raise ExperimentError(f"{who}: uniform starting weights need [low, high]")
    elif isinstance(init, dict) and set(init) == {"g"} and isinstance(init["g"], list):
        given = init["g"]
        if len(given) != nsyn or any(not whole(v) or not (0 <= v <= PLAST_G1 or v == PLAST_ABSENT) for v in given):
            raise ExperimentError(f"{who}: \"g\" needs {nsyn} whole numbers 0..{PLAST_G1} (or {PLAST_ABSENT} where there is no synapse)")
        if rw:                         # rewiring: these say which synapses there are, at most per_target a target
            for post in range(t["n"]):
                have = sum(1 for pre in range(s["n"]) if given[pre * t["n"] + post] != PLAST_ABSENT)
                if have > rw[0] & 0xFFFF:
                    raise ExperimentError(f"{who}: \"g\" gives target {post} {have} synapses; it rewires with at most {rw[0] & 0xFFFF}")
    elif isinstance(init, (int, float)) and not isinstance(init, bool):
        lo = hi = g15(init)
    else:
        raise ExperimentError(f'{who}: init must be a number, {{"uniform": [low, high]}} or {{"g": [...]}}')
    until = exp.get("learning", {}).get("until", NEVER) if isinstance(exp.get("learning", {}), dict) else None
    if not isinstance(until, int) or isinstance(until, bool) or not 0 <= until <= NEVER:
        raise ExperimentError('"learning": {"until": STEP} must be a whole number of steps')
    if "until" in pl:                  # this projection's own: it learns while the step is below it (in place of "learning")
        until = pl["until"]
        if not isinstance(until, int) or isinstance(until, bool) or not 0 <= until <= NEVER:
            raise ExperimentError(f'{who}: plasticity "until" must be a whole number of steps')
    rng = []
    if "w_min" in pl:                  # a range (docs/22): a synapse delivers w_min at g = 0 and the projection's weight at g = 1
        lo_w = pl["w_min"]
        if isinstance(lo_w, bool) or not isinstance(lo_w, (int, float)):
            raise ExperimentError(f'{who}: plasticity "w_min" must be a number (the weight of a synapse at its lowest)')
        try:
            lo_q, hi_q = (v - (1 << 32) if v >> 31 else v for v in (q16(float(lo_w)), q16(float(j["weight"]))))
        except (ValueError, OverflowError) as e:
            raise ExperimentError(f"{who}: w_min: {e}")
        if lo_q:                       # (a w_min of 0 is as none: the same blob, for any firmware)
            if not 0 < hi_q - lo_q < 1 << 31:
                raise ExperimentError(f'{who}: plasticity "w_min" must be below the projection\'s weight, and no more than '
                                      f"32767 below it (weight {j['weight']}, w_min {lo_w})")
            rng = [lo_q & 0xFFFFFFFF]
            flags |= 16
    tgt = b0 & 0xFFFFFF
    recs = [[(REC_PLAST << 24) | ((8 + len(rw or []) + len(rng)) << 16), tgt | flags << 24, amp[0] | amp[1] << 16, dec[0] | dec[1] << 16,
             lo | hi << 16, until, d_e, norm_total, norm_every] + (rw or []) + rng]
    for first in range(0, nsyn if given else 0, 506):          # a record's body is at most 255 words
        part = given[first:first + 506]
        packed = [part[k] | (part[k + 1] << 16 if k + 1 < len(part) else 0) for k in range(0, len(part), 2)]
        # (first's bits above 16 in word 0's top byte: a rewiring projection may have up to 262144)
        recs.append([(REC_WEIGHTS << 24) | ((2 + len(packed)) << 16), tgt | (first >> 16) << 24, (first & 0xFFFF) | len(part) << 16]
                    + packed)
    if seed is None:                            # (as the firmware: its own seed, else the experiment's id and its place)
        seed = hash3(int(exp.get("id", 0)) & 0xFFFFFFFF, b0, b1 & 0xFFFFFF)
    return recs, {"src_n": s["n"], "tgt_n": t["n"], "dense": dense, "nsyn": nsyn, "at": t["at"], "pop": t["pop"],
                  "seed": seed, "threshold": (b1 >> 24) << 24 if conn == 2 else None, "who": who, "reward": bool(flags & 4),
                  "rewire_k": rw[0] & 0xFFFF if rw else None, "given": given if rw else None}


def world_records(wd, pops, dt=1.0):
    """A "world" -> its WORLD record, and DATA records for its pictures (firmware/include/picospinn/world.h,
    src/core/worlds.c). Like an "environment", with episodes, a reward for each side, and more kinds:

      "world": {"type": "arena", "outputs": ["LEFT", "RIGHT"], "seed": 1, "latency_in": 2, "latency_out": 2,
                "episodes": {"pause": 0, "reward": 1.0, "punish": -1.0, "max_steps": 0},
                "sides": {"every": 20, "gain": 1.0}, ...the kind's own}
    """
    kind = WORLD_TYPES.get(wd.get("type"))
    if kind is None:
        raise ExperimentError(f'world type must be one of {list(WORLD_TYPES)}')
    if wd["type"] == "cartpole" and dt != 1.0:
        raise ExperimentError(CARTPOLE_DT.format(dt=dt))
    outs = []
    for name in wd.get("outputs", []):
        q = pops.get(name)
        if q is None or q.get("ext"):
            raise ExperimentError(f'a world\'s outputs must name tile populations ({name!r} does not)')
        outs.append(q["at"][0] | q["at"][1] << 8 | q["pop"] << 16)
    want = 0 if wd["type"] == "patterns" else 2
    if wd["type"] == "script":                          # (a scripted world: as many as it reads, up to four)
        if len(outs) > 4:
            raise ExperimentError("a script world takes at most 4 outputs")
    elif wd["type"] == "live":                          # (a real world, docs/25: one to sixteen, its output channels)
        if not 1 <= len(outs) <= 16:
            raise ExperimentError("a live world takes 1 to 16 outputs")
    elif len(outs) != want:
        raise ExperimentError(f'a {wd["type"]} world takes {want} outputs')

    def whole(o, key, default, lo, hi):
        v = int(o.get(key, default))
        if not lo <= v <= hi:
            raise ExperimentError(f'"{key}" must be {lo}..{hi}')
        return v

    def sixteenths(o, key, scale=16, lo=-128, hi=127):          # a signed number kept in steps of 1/scale
        v = round(float(o.get(key, 0)) * scale)
        if not lo <= v <= hi:
            raise ExperimentError(f'"{key}" must be {lo / scale}..{hi / scale}')
        return v

    def rate(key, default):                                     # a firing probability per step, x 65536, in 16 bits
        v = round(float(wd.get(key, default)) * dt / 1000.0 * 65536)
        if v < 0:
            raise ExperimentError(f'"{key}" must not be negative')
        return min(65535, v)

    ep, sides = wd.get("episodes", {}), wd.get("sides", {})
    pause, cap = whole(ep, "pause", 0, 0, 65535), whole(ep, "max_steps", 0, 0, 0xFFFFFFFF)
    good, bad = sixteenths(ep, "reward"), sixteenths(ep, "punish")
    lat_in, lat_out = whole(wd, "latency_in", 2, 2, 7), whole(wd, "latency_out", 2, 0, 255)
    if wd["type"] == "live" and not 2 <= lat_out <= 3:          # (what the controller keeps the outputs' spikes for)
        raise ExperimentError("a live world's latency_out is 2 or 3")
    side_every, side_gain = whole(sides, "every", 0, 0, 65535), sixteenths(sides, "gain", 256, -32768, 32767)
    if side_every and (len(outs) < 2 or outs[0] & 0xFFFF == outs[1] & 0xFFFF):
        raise ExperimentError('"sides" rewards two outputs separately: they must be on different nodes')
    shift = whole(wd, "filter_shift", 3, 0, 15)
    data, code = [], []
    if wd["type"] == "script":                          # its code, compiled (tools/loader/psworld.py), checked
        p, code = script_words(wd.get("script"), len(outs), shift)
    elif wd["type"] == "cartpole":
        sch = CP_SCHEMES.get(wd.get("scheme", "signed"))
        if sch is None:
            raise ExperimentError(f"scheme must be one of {list(CP_SCHEMES)}")
        # "follow": how much of the pole's speed, the cart's place and its speed the sides' reward follows,
        # beside the pole's lean (each as a share of its range)
        follow = wd.get("follow", [0, 0, 0])
        if not isinstance(follow, list) or len(follow) != 3:
            raise ExperimentError('"follow" is three numbers')
        f = [sixteenths({"follow": v}, "follow") for v in follow]
        p = [sch | shift << 8, rate("rate_hz", 200), q16(float(wd.get("force_max", 10.0))), f[0] & 0xFF | (f[1] & 0xFF) << 8 | (f[2] & 0xFF) << 16]
    elif wd["type"] == "arena":
        eye = round(float(wd.get("eye_deg", 45)) / 360 * 256)
        turn = round(float(wd.get("turn", 0.001)) * 65536)
        if not (0 <= eye <= 127 and -(1 << 31) <= turn < 1 << 31):
            raise ExperimentError('"eye_deg" must be 0..178 and "turn" a small part of a turn')
        p = [rate("rate_hz", 200), q16(float(wd.get("speed", 0.002))), turn & 0xFFFFFFFF, q16(float(wd.get("reach", 0.1))),
             q16(float(wd.get("falloff", 1.0))), shift | eye << 8 | (1 if wd.get("poison") else 0) << 24]
        # "shun": how much turning from the poison counts in the sides' reward; "shun_range": from how far off
        if "shun" in wd or "shun_range" in wd:
            p += [q16(float(wd.get("shun", 0.0))), q16(float(wd.get("shun_range", 0.5)))]
    elif wd["type"] == "paddle":
        p = [rate("rate_hz", 200), whole(wd, "fall_steps", 1000, 1, 0xFFFFFFFF), q16(float(wd.get("speed", 0.002))),
             q16(float(wd.get("half_width", 0.1))), q16(float(wd.get("drift", 0.0))), shift]
    elif wd["type"] == "live":
        p = []                                                 # its inputs and outputs are the NIB's
    else:
        pics = wd.get("pictures", [])
        if not isinstance(pics, list) or not 1 <= len(pics) <= 65535:
            raise ExperimentError("a patterns world needs pictures (up to 65535)")
        pixels, labels = whole(wd, "pixels", 0, 1, 255), whole(wd, "labels", 0, 0, 255)
        for k, pic in enumerate(pics):
            bits = pic["pixels"]
            if isinstance(bits, list):
                bits = "".join(bits)
            if not isinstance(bits, str) or len(bits) != pixels or set(bits) - set("01.#"):
                raise ExperimentError(f'picture {k}: "pixels" must be {pixels} characters, 1 or # for lit and 0 or . for dark')
            lit = [c in "1#" for c in bits]
            data += [sum(1 << b for b in range(32) if i + b < pixels and lit[i + b]) for i in range(0, pixels, 32)] + [whole(pic, "label", 0, 0, 255)]
        show, gap = whole(wd, "show", 100, 1, 65535), whole(wd, "gap", 50, 0, 65535)
        p = [pixels | labels << 8 | len(pics) << 16, show | gap << 16, rate("rate_hz", 100) | rate("teach_hz", 200) << 16,
             whole(wd, "teach_until", 0, 0, 0xFFFFFFFF), whole(wd, "train", len(pics), 0, 65535)]
    body = [kind | len(outs) << 8 | lat_in << 16 | lat_out << 24, whole(wd, "seed", 1, 0, 0xFFFFFFFF),
            pause | (good & 0xFF) << 16 | (bad & 0xFF) << 24, cap, side_every | (side_gain & 0xFFFF) << 16] + outs + p
    recs = [[(REC_WORLD << 24) | (len(body) << 16)] + body]
    for first in range(0, len(data), 255):              # a record's body is at most 255 words
        part = data[first:first + 255]
        recs.append([(REC_DATA << 24) | (len(part) << 16)] + part)
    for first in range(0, len(code), 255):              # (a script's code: SCRIPT records, one after another)
        part = code[first:first + 255]
        recs.append([(REC_SCRIPT << 24) | (len(part) << 16)] + part)
    return recs


# ---- a scripted world (level 7; firmware/include/picospinn/wscript.h, src/core/wscript.c)
WS_OPS = 45                                             # PS_WS_OPS: the ops are 1 .. 44
WS_POPS = [0, 0, 0, 0, 1, 0, 1, 0, 2, 2, 2, 2, 1, 1, 2, 2, 3, 2, 2, 2, 2, 2, 2, 2, 2, 1, 3, 1, 0, 1, 1, 1, 1, 1, 2, 0, 2,
           0, 1, 0, 0, 1, 1, 1, 0]
WS_PUSHES = [0, 1, 1, 1, 0, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1,
             1, 1, 0, 0, 0, 0, 0, 0]
WS_PUSHW, WS_LOADS, WS_STORES, WS_LOADL, WS_STOREL, WS_LOADB = 2, 3, 4, 5, 6, 7
WS_JZ, WS_JMP, WS_TUNED, WS_COUNT, WS_END, WS_ROW, WS_LEAN, WS_RET = 27, 28, 36, 37, 39, 40, 41, 42
WS_HASHMOD, WS_COIN, WS_DATA, WS_HALT = 33, 35, 38, 44
WS_LIMITS = {"begin": 1024, "step": 1024, "rate": 256}
WS_BUILTIN_WHERE = {0: (0, 1), 1: (0,), 2: (1,), 3: (1,), 4: (1,), 5: (0, 1), 6: (0, 1), 7: (1,), 8: (2,),
                    9: (2,), 10: (2,)}


def script_ops(code):
    """A program's instructions, in order (the word after a PUSHW is its number, not one)."""
    k = 0
    while k < len(code):
        yield code[k]
        k += 2 if code[k] & 0xFF == WS_PUSHW else 1


WS_RATE_WARN = 2800                                     # a rate program's cost a step, all input neurons together (below)
WS_RATE_CALL = 5                                        # the cost of a neuron's call, before its program
WS_RATE_DEAR = {29: 4, 30: 4, 11: 4, 31: 11, 36: 3}     # SIN, COS; DIV, SQRT, TUNED: what they cost (every other op 1)
# (measured on the tile's controller by its world timer, 2026-12-18: a plain op 0.265 us, a neuron's call 1.19 us
# (4.5 ops), sin 0.96, cos 0.93, a division 0.94, tuned 0.85, a square root 2.9 (11 ops); it keeps up while the
# inputs' rates take up to about 860 us of its 1 ms step, and fell behind at 960: 2,800 is about 740 us. Scored so,
# every run that fell behind warns (256 neurons of 8 plain words, 3,328; 16 of the 241-word stress program, 5,088;
# 64 of 10 divisions, of 10 square roots or of 10 tuned), and none of those that kept up comfortably (the paddle;
# 256 of 2 and of 4 plain words, 1,792 and 2,304; 8 of the stress program, 2,544))


def script_rate_warning(wd, pops):
    """A scripted world's rate program runs for every input neuron at every step, on the tile controller: a
    warning when, at its longest, that costs more than WS_RATE_WARN a step (each op 1, the dear ones more, and
    WS_RATE_CALL a neuron), or None."""
    sc = wd.get("script") if isinstance(wd, dict) and wd.get("type") == "script" else None
    rate = sc.get("rate") if isinstance(sc, dict) else None
    inputs = sum(q["n"] for q in pops.values() if q.get("ext"))
    if not isinstance(rate, list):
        return None
    each = WS_RATE_CALL + sum(WS_RATE_DEAR.get(w & 0xFF, 1) for w in script_ops(rate))
    if each * inputs <= WS_RATE_WARN:
        return None
    return (f"a script world's rate program costs about {each * inputs:,} a step on the tile controller ({inputs} input "
            f"neurons, {each} each: an op 1, tuned 3, sin, cos or a division 4, a square root 11, a call 5), more than "
            f"{WS_RATE_WARN:,}; check that it keeps up (its world's time in the run's report, no late steps), or "
            f"shorten it")


def script_program_ok(code, which, nstate, nlocal, stack, nout):
    """wscript.c check_program: whether a program (which: 0 begin, 1 step, 2 rate) is one the interpreter runs
    safely. The same rules as the firmware's, so psload refuses what the tile would."""
    wait, depth, live, pc, n = [], 0, True, 0, len(code)
    while pc <= n:
        reached = live
        for at, d in [x for x in wait if x[0] == pc]:
            if reached and d != depth:
                return False
            depth, reached = d, True
            wait.remove((at, d))
        if pc == n:
            break
        if not reached:
            depth = 0
        ins = code[pc]
        op, arg = ins & 0xFF, ins >> 8
        if op == 0 or op >= WS_OPS:
            return False
        pops = arg if op == WS_ROW else WS_POPS[op]
        if (op == WS_PUSHW and pc + 1 >= n) or (op == WS_LOADS and arg >= nstate) or \
                (op == WS_STORES and (arg >= nstate or which == 2)) or (op in (WS_LOADL, WS_STOREL) and arg >= nlocal) or \
                (op == WS_LOADB and which not in WS_BUILTIN_WHERE.get(arg, ())) or (op == WS_TUNED and which != 2) or \
                (op in (WS_HASHMOD, WS_COIN, WS_DATA) and which == 2) or \
                (op == WS_COUNT and (which != 1 or arg >= nout)) or (op == WS_END and (which != 1 or not 1 <= arg <= 3)) or \
                (op == WS_ROW and (which != 1 or not 1 <= arg <= 7)) or (op == WS_LEAN and which != 1) or \
                (op == WS_RET and which != 2) or (op in (WS_JZ, WS_JMP) and (arg == 0 or pc + 1 + arg > n)):
            return False
        if depth < pops:
            return False
        depth = depth - pops + WS_PUSHES[op]
        if depth > stack:
            return False
        if op in (WS_JZ, WS_JMP):
            if len(wait) >= 64:
                return False
            wait.append((pc + 1 + arg, depth))
        live = op not in (WS_JMP, WS_END, WS_RET, WS_HALT)
        pc += 2 if op == WS_PUSHW else 1
        if pc > n:
            return False
    return not wait


def script_words(sc, nout, shift):
    """A "script" world's compiled script (psworld.py) -> (its WORLD record's kind words, its code)."""
    if not isinstance(sc, dict) or not whole(sc.get("format")) or sc["format"] != 1:
        raise ExperimentError('a script world needs its "script", compiled by tools/loader/psworld.py (format 1)')
    progs = []
    for which in ("begin", "step", "rate"):
        code = sc.get(which, [])
        if not isinstance(code, list) or not all(whole(v) and 0 <= v <= 0xFFFFFFFF for v in code):
            raise ExperimentError(f'a script\'s "{which}" is its code: a list of words')
        if len(code) > WS_LIMITS[which]:
            raise ExperimentError(f'a script\'s "{which}" is at most {WS_LIMITS[which]} words')
        progs.append(code)
    state, nlocal, stack = sc.get("state", []), sc.get("nlocal", 0), sc.get("stack", 0)
    if not isinstance(state, list) or len(state) > 8 or not whole(nlocal) or not 0 <= nlocal <= 16 or \
            not whole(stack) or not 0 <= stack <= 32:
        raise ExperimentError('a script keeps at most 8 state numbers, 16 of a program\'s own, a stack of 32')
    for k, code in enumerate(progs):
        reads = [w >> 8 for w in script_ops(code) if w & 0xFF == WS_COUNT]   # (said plainly: the compiler cannot know it)
        if k == 1 and reads and max(reads) >= nout:
            raise ExperimentError(f"the script reads count({max(reads)}), but the world has {nout} output"
                                  f"{'' if nout == 1 else 's'} (count(0) .. count({nout - 1}))")
        if not script_program_ok(code, k, len(state), nlocal, stack, nout):
            raise ExperimentError(f'the script\'s "{("begin", "step", "rate")[k]}" is not code the world runs: '
                                  "compile it again with tools/loader/psworld.py")
    p = [len(state) | nlocal << 8 | stack << 16 | shift << 24, len(progs[0]) | len(progs[1]) << 16, len(progs[2])]
    return p, progs[0] + progs[1] + progs[2]


def trials_record(env, pops):
    """An "environment" of type "trials" -> its ENV record (firmware/include/picospinn/trials.h)."""
    out = []
    for side in ("a", "b"):
        q = pops.get(env.get(side, env.get("a")))
        if q is None or q.get("ext"):
            raise ExperimentError(f'a trials environment\'s "{side}" must name a tile population')
        out.append(q["at"][0] | q["at"][1] << 8 | q["pop"] << 16)
    period, offset, window = env.get("period", 200), env.get("offset", 50), env.get("window", 20)
    lat_out = env.get("latency_out", 2)
    if not all(whole(v) for v in (period, offset, window, lat_out)) or not (1 <= window <= 255 and 0 <= lat_out <= 255 and 0 <= offset <= 65535
                                                                             and window + lat_out + 4 < period <= 65535):
        raise ExperimentError("a trials environment needs whole numbers: window 1..255, latency_out 0..255, offset 0..65535, "
                              "and a period (up to 65535) longer than window + latency_out + 4")
    prob = []
    for key in ("p_a", "p_b"):
        p = float(env.get(key, 1.0))
        if not 0 <= p <= 1:
            raise ExperimentError(f'a trials environment\'s "{key}" must be 0..1')
        prob.append(int(p * 255.0 + 0.5))
    value = []
    for key, default in (("reward", 1.0), ("miss", 0.0)):
        v = float(env.get(key, default))
        if not -8 <= v <= 7.9375:
            raise ExperimentError(f'a trials environment\'s "{key}" must be -8..7.9375 (in steps of 1/16)')
        value.append(int(v * 16.0 + (0.5 if v >= 0 else -0.5)) & 0xFF)
    return [(REC_ENV << 24) | (7 << 16), 2 << 24, lat_out << 16 | window << 24, out[0], out[1], period | offset << 16,
            prob[0] | prob[1] << 8 | value[0] << 16 | value[1] << 24, int(env.get("seed", 1)) & 0xFFFFFFFF]


def encode(exp):
    """JSON dict -> list of 32-bit words (the blob)."""
    exp = seeded(exp)                           # (an experiment's "seed": each projection's and stimulus's own)
    try:
        w, h = exp["dims"]
    except (KeyError, ValueError, TypeError):
        raise ExperimentError('"dims": [w, h] is required')
    if isinstance(w, bool) or isinstance(h, bool) or not (1 <= w <= 64 and 1 <= h <= 64):
        raise ExperimentError("dims must be 1..64")
    lim = limits(exp)
    dt = dt_ms_of(exp)
    if w * h > lim["MAX_NODES"]:
        raise ExperimentError(f'a {w}x{h} torus has {w * h} nodes; target "{exp.get("target", "tile")}" runs at most {lim["MAX_NODES"]}')
    pops, recs = {}, []
    plastic, plastic_at = {}, []       # the projections that learn, in order; and each projection's place among them
    for p in exp.get("populations", []):
        name = p.get("name")
        if not name or name in pops:
            raise ExperimentError(f"population needs a unique name: {p}")
        x, y = p["at"]
        pid, n = int(p.get("pop", 0)), int(p["n"])
        if not (0 <= x < w and 0 <= y < h):
            raise ExperimentError(f"{name}: at {p['at']} is outside the {w}x{h} torus")
        if not 0 <= pid <= POP_ID_MAX:
            raise ExperimentError(f"{name}: pop must be 0..{POP_ID_MAX}")
        if not 1 <= n <= lim["POP_MAX"]:
            raise ExperimentError(f"{name}: n must be 1..{lim['POP_MAX']}")
        if any(q["at"] == (x, y) and q["pop"] == pid for q in pops.values()):
            raise ExperimentError(f"{name}: node {x},{y} already has a population {pid}")
        if not isinstance(p.get("record", True), bool):      # (the hosts' business, docs/19: no spikes of it are recorded)
            raise ExperimentError(f'{name}: "record" is true or false')
        lif = lif_params(p.get("lif"), exp.get("lif"))
        pops[name] = {"at": (x, y), "pop": pid, "n": n, "rec": len(recs)}
        recs.append([(REC_POP << 24) | (6 << 16), x | y << 8 | pid << 16 | (n & 0xFF) << 24,
                     q16(lif["v_rest"]), q16(lif["v_reset"]), q16(lif["v_th"]), q16(lif["decay"]),
                     (int(lif["refrac"]) & 0xFF) | (n >> 8 & 0xFF) << 8])
        try:
            mr = model_record(name, (x, y), pid, p.get("model"), dt)
        except KeyError as e:
            raise ExperimentError(f"{name}: model needs {e} (or a known preset: {list(IZH_PRESETS)})")
        pops[name]["izh"] = bool(mr) and mr[1] >> 24 == 1
        if mr:
            recs.append(mr)
            recs += theta_records(name, (x, y), pid, n, p.get("model"))
    for p in exp.get("external_populations", []):
        name = p.get("name")
        if not name or name in pops:
            raise ExperimentError(f"external population needs a unique name: {p}")
        x, y = p["at"]
        pid, n = int(p.get("pop", 0)), int(p["n"])
        if not (0 <= x < w and 0 <= y < h) or not 0 <= pid <= POP_ID_MAX or not 1 <= n <= EXT_POP_MAX:
            raise ExperimentError(f"{name}: bad at, pop or n")
        if any(q.get("ext") and q["at"] == (x, y) and q["pop"] == pid for q in pops.values()):
            raise ExperimentError(f"{name}: node {x},{y} already has an external population {pid}")
        wkind = exp["world"].get("type") if isinstance(exp.get("world"), dict) else None
        if n > 255 and (exp.get("environment") or (exp.get("world") and wkind != "live")):
            raise ExperimentError(f"{name}: " + EXT_BIG)
        pops[name] = {"at": (x, y), "pop": pid, "n": n, "ext": True}
        recs.append([(REC_EXTPOP << 24) | (2 << 16), x | y << 8 | pid << 16 | (n & 0xFF) << 24,
                     (int(p.get("channel", 0)) & 0xFF) | (int(p.get("kind", 1)) & 0xFF) << 8 | (n >> 8) << 16])
    any_seed = False
    drawn = set()                               # (unseeded draws: the default seeds' places so far)
    for j in exp.get("projections", []):
        try:
            s, t = pops[j["from"]], pops[j["to"]]
        except KeyError as e:
            raise ExperimentError(f"projection names an unknown population {e}")
        jseed = seed_of(j["seed"], f'projection {j["from"]} -> {j["to"]}') if j.get("seed") is not None else None
        if t.get("ext"):
            raise ExperimentError(f"projection targets external population {j['to']}")
        conn = CONN.get(j.get("conn", "all_to_all"))
        if conn is None:
            raise ExperimentError(f"conn must be one of {list(CONN)}")
        delay = int(j.get("delay", 1))
        span = int(j.get("delay_span", 0))
        if not 0 <= delay <= DELAY_MAX or not 0 <= span or delay + span > DELAY_MAX:
            raise ExperimentError(f"delay + delay_span must be 0..{DELAY_MAX}")
        p256 = 0
        if conn == 2:
            p = float(j.get("p", -1))
            p256 = round(p * 256)
            if not 0 < p < 1 or not 1 <= p256 <= 255:
                raise ExperimentError(f"fixed_prob needs 0 < p < 1 (resolution 1/256): {j}")
        elif span:
            raise ExperimentError("delay_span applies to fixed_prob projections only")
        offset = 0
        if "offset" in j:               # a one_to_one at an offset: source neuron i reaches target neuron i + offset
            offset = j["offset"]
            who = f'{j["from"]} -> {j["to"]}'
            if conn != 0:
                raise ExperimentError(f'{who}: "offset" applies to one_to_one projections only')
            if isinstance(offset, bool) or not isinstance(offset, int):
                raise ExperimentError(f'{who}: "offset" must be a whole number (source neuron i reaches target neuron i + offset)')
            if offset and "plasticity" in j:
                raise ExperimentError(f'{who}: a one_to_one at an offset does not learn')
            if offset >= t["n"] or -offset >= s["n"]:
                raise ExperimentError(f'{who}: with "offset" {offset} no neuron of {j["from"]} ({s["n"]}) reaches one of {j["to"]} ({t["n"]})')
        if conn == 0 and s["n"] != t["n"] and "offset" not in j:        # (an "offset", 0 too, says the sizes are meant)
            print(f"warning: one_to_one {j['from']} ({s['n']}) -> {j['to']} ({t['n']}): sizes differ", file=sys.stderr)
        slope = offset                  # (a one_to_one's offset is where a ramp's slope is: the high half of word 3)
        if conn == 3:
            slope = int(float(j.get("slope", 0.0)) * 65536.0 + (0.5 if float(j.get("slope", 0.0)) >= 0 else -0.5))
            if not -32768 <= slope <= 32767:
                raise ExperimentError(f"ramp slope must be within +-0.5: {j}")
        elif "slope" in j:
            raise ExperimentError("slope applies to ramp projections only")
        (tx, ty), (sx, sy) = t["at"], s["at"]
        spid = s["pop"] | (EXT_FLAG if s.get("ext") else 0)
        b0, b1 = tx | ty << 8 | t["pop"] << 16 | conn << 24, sx | sy << 8 | spid << 16 | p256 << 24
        if not isinstance(j.get("reset", False), bool):
            raise ExperimentError(f'{j["from"]} -> {j["to"]}: "reset" is true or false')
        if j.get("reset"):             # a projection that resets (docs/23): no weight of its own; its target takes resets
            if "weight" in j or "plasticity" in j or conn == 3:
                raise ExperimentError(f'{j["from"]} -> {j["to"]}: a projection that resets has no "weight", no "plasticity" '
                                      f"and is no ramp: it empties the neurons it reaches")
            if t.get("izh"):
                raise ExperimentError(f'{j["from"]} -> {j["to"]}: an Izhikevich population takes no resets')
            weight = RESET_WEIGHT
            recs[t["rec"]][6] |= POP_RESETS
        else:
            weight = q16(float(j["weight"]))
        recs.append([(REC_PROJ << 24) | ((4 if jseed is None else 5) << 16), b0, b1, weight,
                     delay | span << 8 | (slope & 0xFFFF) << 16] + ([] if jseed is None else [jseed]))
        any_seed |= jseed is not None
        if jseed is None and draws(j):          # (the default seed leaves out p and the weight: one draw for the pair)
            if (b0, b1 & 0xFFFFFF) in drawn:
                print(f"warning: {nested_warning(j['from'], j['to'])}", file=sys.stderr)
            drawn.add((b0, b1 & 0xFFFFFF))
        if "plasticity" in j:
            more, info = plast_records(exp, j, s, t, conn, span, b0, b1, jseed)
            recs += more
            plastic[len(plastic_at)] = info
        plastic_at.append(len(plastic) - 1 if "plasticity" in j else None)
    for st in exp.get("stimuli", []):
        try:
            p = pops[st["pop"]]
        except KeyError as e:
            raise ExperimentError(f"stimulus names an unknown population {e}")
        if p.get("ext"):
            raise ExperimentError(f"stimulus targets external population {st['pop']}")
        x, y = p["at"]
        kind = st.get("kind", "pulse")
        if kind == "pulse":
            recs.append([(REC_STIM << 24) | (4 << 16), x | y << 8 | p["pop"] << 16,
                         int(st.get("at", 0)), int(st.get("period", 0)), q16(float(st.get("weight", 2.0)))])
        elif kind == "poisson":
            prob = float(st["rate_hz"]) * dt / 1000.0 if "rate_hz" in st else float(st["p"])
            p16 = round(prob * 65536)
            if not 0 < p16 <= 65535:
                raise ExperimentError(f"poisson stimulus needs 0 < probability per step < 1: {st}")
            recs.append([(REC_STIM << 24) | (4 << 16), x | y << 8 | p["pop"] << 16 | 1 << 24,
                         int(st.get("at", 0)), p16, q16(float(st["weight"]))])
        elif kind == "current":
            frm, until = int(st.get("at", 0)), int(st["until"])
            if until <= frm:
                raise ExperimentError(f"current stimulus needs until > at: {st}")
            recs.append([(REC_STIM << 24) | (4 << 16), x | y << 8 | p["pop"] << 16 | 2 << 24,
                         frm, until, q16(float(st["weight"]))])
        elif kind == "reward":
            if not any(pl["reward"] and pl["at"] == p["at"] and pl["pop"] == p["pop"] for pl in plastic.values()):
                raise ExperimentError(f'a reward stimulus needs a projection into {st["pop"]} whose plasticity has "reward": {st}')
            recs.append([(REC_STIM << 24) | (4 << 16), x | y << 8 | p["pop"] << 16 | 3 << 24,
                         int(st.get("at", 0)), int(st.get("period", 0)), q16(float(st.get("weight", 1.0)))])
        else:
            raise ExperimentError(f'stimulus kind must be "pulse", "poisson", "current" or "reward": {st}')
        if st.get("seed") is None and kind == "poisson":     # (the default seed leaves out the rate)
            if ("stim", recs[-1][1]) in drawn:
                print(f"warning: {nested_warning(st['pop'])}", file=sys.stderr)
            drawn.add(("stim", recs[-1][1]))
        if st.get("seed") is not None:          # (its own seed: a 5th word)
            recs[-1][0] = (REC_STIM << 24) | (5 << 16)
            recs[-1].append(seed_of(st["seed"], f'stimulus on {st["pop"]}'))
            any_seed = True
    nprobe = {}
    whole_pops = []
    for pr in exp.get("probes", []):
        q = pops.get(pr.get("pop"))
        if q is None or q.get("ext"):
            raise ExperimentError(f"probe must name a tile population: {pr}")
        if "neurons" in pr:                       # every neuron of the population (VPROBE; docs/19)
            if pr["neurons"] != "all" or "neuron" in pr:
                raise ExperimentError(f'a probe of a whole population says "neurons": "all", and no "neuron": {pr}')
            every = pr.get("every", 1)
            if not whole(every) or not 1 <= every <= 65535:
                raise ExperimentError(f'a probe of a whole population records every "every" steps, 1 to 65535: {pr}')
            if not lim["VPROBE"]:
                target = exp.get("target", "tile")
                raise ExperimentError(
                    f'{pr["pop"]}: a probe of a whole population is recorded in the nodes\' PSRAM, so only for a tile with PSRAM '
                    f'("target": "tile_psram")' + (LARGE_SAYS["vprobe"] if target in LARGE_NAMES else ""))
            if pr["pop"] in whole_pops:
                raise ExperimentError(f'{pr["pop"]} has more than one probe of the whole population')
            whole_pops.append(pr["pop"])
            continue
        nrn = int(pr.get("neuron", 0))
        if not 0 <= nrn < min(q["n"], PROBE_NEURON_MAX + 1):
            raise ExperimentError(f"probe neuron must be 0..{min(q['n'], PROBE_NEURON_MAX + 1) - 1}: {pr}")
        nprobe[q["at"]] = nprobe.get(q["at"], 0) + 1
        if nprobe[q["at"]] > lim["MAX_PROBES_PER_NODE"]:
            raise ExperimentError(f"node {q['at']} has more than {lim['MAX_PROBES_PER_NODE']} voltage probes")
        x, y = q["at"]
        recs.append([(REC_PROBE << 24) | (1 << 16), x | y << 8 | q["pop"] << 16 | (nrn >> 8 & 0xF) << 20 | (nrn & 0xFF) << 24])
    for pr in exp.get("probes", []):              # after every point probe, so that a file without them encodes as before
        if "neurons" in pr:
            q = pops[pr["pop"]]
            x, y = q["at"]
            recs.append([(REC_VPROBE << 24) | (2 << 16), x | y << 8 | q["pop"] << 16, int(pr.get("every", 1))])
    nwprobe = {}
    snaps = []
    for wp in exp.get("weight_probes", []):
        k = wp.get("projection") if isinstance(wp, dict) else None
        if not whole(k) or not 0 <= k < len(plastic_at) or plastic_at[k] is None:
            raise ExperimentError(f'weight probe: "projection" must be the number (from 0) of a projection with "plasticity": {wp}')
        pl = plastic[k]
        if "synapses" in wp:                      # every weight of the projection (WSNAP; docs/19)
            if wp["synapses"] != "all" or "pre" in wp or "post" in wp:
                raise ExperimentError(f'a weight probe of a whole projection says "synapses": "all", and no "pre" or "post": {wp}')
            every, per_step = wp.get("every", 1000), wp.get("per_step", 1024)
            if not (whole(every) and 1 <= every <= 65535):
                raise ExperimentError(f'a weight probe of a whole projection: "every" must be 1 to 65535: {wp}')
            if not (whole(per_step) and 1 <= per_step <= WSNAP_MAX_PER_STEP):   # (a node copies a piece between two steps)
                raise ExperimentError(f'a weight probe of a whole projection: "per_step" must be 1 to {WSNAP_MAX_PER_STEP}, '
                                      f'which a node copies in about half its 1 ms step: {wp}')
            pieces = -(-pl["nsyn"] // per_step)
            if pieces > every:
                raise ExperimentError(f'a weight probe of a whole projection takes {pieces} steps for its {pl["nsyn"]} synapses '
                                      f'({per_step} a step), more than "every" ({every}): {wp}')
            if not lim["VPROBE"]:
                target = exp.get("target", "tile")
                raise ExperimentError(
                    f'projection {k}: a weight probe of a whole projection is recorded in the nodes\' PSRAM, so only for a tile '
                    f'with PSRAM ("target": "tile_psram")' + (LARGE_SAYS["wsnap"] if target in LARGE_NAMES else ""))
            if k in [s[0] for s in snaps]:
                raise ExperimentError(f'projection {k} has more than one weight probe of the whole projection')
            snaps.append((k, every, per_step))
            continue
        pre, post, every = wp.get("pre", 0), wp.get("post", 0), wp.get("every", 10)
        if not (whole(pre) and whole(post) and whole(every)):
            raise ExperimentError(f'weight probe: "pre", "post" and "every" must be whole numbers: {wp}')
        there = 0 <= pre < pl["src_n"] and 0 <= post < pl["tgt_n"] and (pl["dense"] or pre == post)
        if there and pl["threshold"] is not None:
            there = hash3(pl["seed"], pre, post) < pl["threshold"]
        if there and pl["rewire_k"] is not None:      # (a synapse there at the start; rewiring may take it away later)
            there = (pl["given"][pre * pl["tgt_n"] + post] != PLAST_ABSENT if pl["given"] is not None
                     else pre in rewire_starts(pl["seed"], pl["src_n"], post, pl["rewire_k"]))
        if not there:
            raise ExperimentError(f"weight probe: {pl['who']} has no synapse {pre} -> {post}")
        if not 1 <= every <= 65535:
            raise ExperimentError(f'weight probe: "every" must be 1..65535 steps: {wp}')
        nwprobe[pl["at"]] = nwprobe.get(pl["at"], 0) + 1
        if nwprobe[pl["at"]] > MAX_WPROBES_PER_NODE:
            raise ExperimentError(f"node {pl['at']} has more than {MAX_WPROBES_PER_NODE} weight probes")
        x, y = pl["at"]
        recs.append([(REC_WPROBE << 24) | (3 << 16), x | y << 8 | pl["pop"] << 16, pre | post << 16, plastic_at[k] | every << 16])
    for k, every, per_step in snaps:              # after every single weight probe, so that a file without them encodes as before
        pl = plastic[k]
        x, y = pl["at"]
        recs.append([(REC_WSNAP << 24) | (3 << 16), x | y << 8 | pl["pop"] << 16, plastic_at[k] | every << 16, per_step])
    if exp.get("world"):
        if exp.get("environment"):
            raise ExperimentError('an experiment has a "world" or an "environment", not both')
        recs += world_records(exp["world"], pops, dt)
    env = exp.get("environment")
    if env and env.get("type") == "trials":
        recs.append(trials_record(env, pops))
        env = None
    if env:
        et = ENV_TYPES.get(env.get("type"))
        sch = CP_SCHEMES.get(env.get("scheme", "gauss"))
        if et is None or sch is None:
            raise ExperimentError(f"environment type must be one of {list(ENV_TYPES)}, scheme one of {list(CP_SCHEMES)}")
        if dt != 1.0:
            raise ExperimentError(CARTPOLE_DT.format(dt=dt))
        out = []
        for side in ("left", "right"):
            q = pops.get(env.get(side))
            if q is None or q.get("ext"):
                raise ExperimentError(f'environment "{side}" must name a tile population')
            out.append(q["at"][0] | q["at"][1] << 8 | q["pop"] << 16)
        rate = round(float(env.get("rate_hz", 200)) * dt / 1000.0 * 65536)
        recs.append([(REC_ENV << 24) | (7 << 16), et << 24,
                     sch | int(env.get("latency_in", 2)) << 8 | int(env.get("latency_out", 2)) << 16
                     | int(env.get("filter_shift", 3)) << 24,
                     out[0], out[1], rate, q16(float(env.get("force_max", 10.0))), int(env.get("seed", 1)) & 0xFFFFFFFF])
    world = exp.get("world") or exp.get("environment")
    salt = world.get("salt") if isinstance(world, dict) else None
    if salt is not None:                        # (its draws mixed with this, not the id: level 6)
        if not whole(salt) or not 0 <= salt <= 0xFFFFFFFF:
            raise ExperimentError(f'a world\'s "salt" is a whole number, 0 to 4294967295: {salt!r}')
        recs.append([(REC_SALT << 24) | (1 << 16), salt])
    body = [v for r in recs for v in r]
    if isinstance(exp.get("world"), dict) and exp["world"].get("type") == "live" and \
            exp.get("target", "tile") in ("tile", "tile_psram"):
        print("warning: a live world needs tile firmware at experiment level 12 or later (docs/25-nib-protocol.md): older firmware sends its outputs as counts, or refuses the experiment", file=sys.stderr)
    if any(int(p.get("n", 0)) > 255 for p in exp.get("external_populations", [])) and \
            exp.get("target", "tile") in ("tile", "tile_psram"):
        print("warning: an external population of more than 255 neurons needs tile firmware at experiment level 12 or later (docs/25-nib-protocol.md); older firmware takes it for a smaller one", file=sys.stderr)
    if isinstance(exp.get("world"), dict) and exp["world"].get("type") == "script" and \
            exp.get("target", "tile") in ("tile", "tile_psram"):
        print("warning: a script world needs tile firmware at experiment level 7 or later (tools/loader/README.md, "
              "Scripted worlds); older firmware refuses the experiment", file=sys.stderr)
        why = script_rate_warning(exp["world"], pops)
        if why:
            print(f"warning: {why}", file=sys.stderr)
    if (any_seed or salt is not None) and exp.get("target", "tile") in ("tile", "tile_psram"):
        print(f"warning: seeded records{'' if salt is None else ' (a world salt)'} need tile firmware at experiment level "
              f"{5 if salt is None else 6} or later (docs/13-learning.md, Seeds); older firmware refuses the experiment",
              file=sys.stderr)
    words = [MAGIC, HDR + len(body), int(exp.get("id", 0)) & 0xFFFFFFFF, w | h << 8 | len(recs) << 16, 0] + body
    if len(words) > lim["MAX_WORDS"]:
        raise ExperimentError(f"blob is {len(words)} words; the nodes hold {lim['MAX_WORDS']}")
    words[4] = crc(words)
    per_node_limits(exp, pops, lim)
    for why in (old_node_warning(exp, pops), range_warning(exp), reset_warning(exp), offset_warning(exp), reset_weight_warning(exp)):
        if why:
            print(f"warning: {why}", file=sys.stderr)
    return words


def node_memory(exp, pops):
    """{node: [(name, n, slots, bytes), ...]}: what each population costs in its node's memory."""
    out = {}
    for name, p in pops.items():
        if p.get("ext"):
            continue
        ins = [int(j.get("delay", 1)) + int(j.get("delay_span", 0)) for j in exp.get("projections", []) if j["to"] == name]
        slots = ring_slots(max(ins, default=0))
        out.setdefault(p["at"], []).append((name, p["n"], slots, pop_bytes(p["n"], slots)))
    for j in exp.get("projections", []):                       # a projection that learns keeps its weights there too
        if "plasticity" not in j:
            continue
        s, t = pops[j["from"]], pops[j["to"]]
        slots = next(sl for name, _, sl, _ in out[t["at"]] if name == j["to"])
        dense = CONN.get(j.get("conn", "all_to_all")) != 0
        eager = "normalise" in j["plasticity"] or "rewire" in j["plasticity"]       # (a column at a time: no lazy rows)
        if "rewire" in j["plasticity"]:                    # (only the synapses it holds)
            held = plast_held(j, s["n"], t["n"])
            out[t["at"]].append((f"{j['from']} -> {j['to']} weights", held, slots,
                                 plast_rw_bytes(s["n"], t["n"], slots, held // t["n"], waits_for_reward(j))))
            continue
        out[t["at"]].append((f"{j['from']} -> {j['to']} weights", plast_nsyn(s["n"], t["n"], dense), slots,
                             plast_bytes(s["n"], t["n"], slots, dense, waits_for_reward(j), eager)))
    return out


OLD_NODE = (3, 16, 4)                # a node's populations, incoming projections and projections that learn before level 8


def old_node_warning(exp, pops):
    """The first node (row by row) holding more than a node took before experiment level 8, or None: older tile
    firmware refuses the experiment. Studio's layout::old_node_warning, word for word."""
    if exp.get("target", "tile") not in ("tile", "tile_psram"):
        return None
    w = max((p["at"][0] + 1 for p in pops.values()), default=0)
    h = max((p["at"][1] + 1 for p in pops.values()), default=0)
    for y in range(h):
        for x in range(w):
            npop = sum(1 for p in pops.values() if not p.get("ext") and tuple(p["at"]) == (x, y))
            into = [j for j in exp.get("projections", []) if tuple(pops[j["to"]]["at"]) == (x, y)]
            nlearn = sum(1 for j in into if "plasticity" in j)
            if npop > OLD_NODE[0] or len(into) > OLD_NODE[1] or nlearn > OLD_NODE[2]:
                return (f"node ({x}, {y}) holds more than {OLD_NODE[0]} populations, {OLD_NODE[1]} incoming projections or "
                        f"{OLD_NODE[2]} projections that learn: that needs tile firmware at experiment level 8 or later; "
                        f"older firmware refuses the experiment")
    return None


def range_warning(exp):
    """The first projection whose plasticity has a "w_min" (experiment level 9), or None: older tile firmware
    refuses the experiment. Studio's layout::range_warning, word for word."""
    if exp.get("target", "tile") not in ("tile", "tile_psram"):
        return None
    for j in exp.get("projections", []):
        lo_w = j["plasticity"].get("w_min", 0) if isinstance(j.get("plasticity"), dict) else 0
        if isinstance(lo_w, (int, float)) and abs(lo_w) * 65536.0 >= 0.5:      # (one that rounds to 0 is as none)
            return (f"{j['from']} -> {j['to']} learns with a \"w_min\": that needs tile firmware at experiment level 9 "
                    f"or later; older firmware refuses the experiment")
    return None


def reset_warning(exp):
    """The first projection that resets (experiment level 10), or None: older tile firmware refuses the
    experiment. Studio's layout::reset_warning, word for word."""
    if exp.get("target", "tile") not in ("tile", "tile_psram"):
        return None
    for j in exp.get("projections", []):
        if j.get("reset") is True:
            return (f"{j['from']} -> {j['to']} resets: that needs tile firmware at experiment level 10 or later; "
                    f"older firmware refuses the experiment")
    return None


def offset_warning(exp):
    """The first one_to_one projection at an offset (experiment level 13), or None: older tile firmware refuses
    the experiment. Studio's layout::offset_warning, word for word."""
    if exp.get("target", "tile") not in ("tile", "tile_psram"):
        return None
    for j in exp.get("projections", []):
        if j.get("offset"):
            return (f"{j['from']} -> {j['to']} is at an offset: that needs tile firmware at experiment level 13 or later; "
                    f"older firmware refuses the experiment")
    return None


def reset_weight_warning(exp):
    """The first projection with a weight (or a "w_min") of RESET_AT or below, as the firmware rounds it, into a
    population that takes resets, or None: there one spike of it empties a neuron as a reset does, where into any
    other population it is a large negative input. Studio's layout::reset_weight_warning, word for word."""
    takes = {j.get("to") for j in exp.get("projections", []) if j.get("reset") is True}
    for j in exp.get("projections", []):
        if j.get("reset") is True or j.get("to") not in takes:
            continue
        pl = j.get("plasticity")
        for v in (j.get("weight"), pl.get("w_min") if isinstance(pl, dict) else None):
            if isinstance(v, (int, float)) and not isinstance(v, bool) and v * 65536.0 <= RESET_AT * 65536.0 + 0.5:
                return (f"{j['from']} -> {j['to']}: a weight of -8192 or below into a population that takes resets "
                        f"empties its neurons as a reset does (docs/23-reset-projection.md)")
    return None


def per_node_limits(exp, pops, lim=None):
    lim = lim or limits(exp)
    for at, items in node_memory(exp, pops).items():
        used = sum(b for *_, b in items)
        if used > lim["NEURON_BYTES"]:
            costs = ", ".join(f"{name} {n} x {slots} slots = {b // 1024} KiB" for name, n, slots, b in items)
            raise ExperimentError(f"node {at} needs {used // 1024} KiB of neuron memory (it has {lim['NEURON_BYTES'] // 1024}): "
                                  f"{costs}. Shorter delays into a population shrink its ring; or move one elsewhere")
    count = {}
    for p in pops.values():
        if not p.get("ext"):
            count.setdefault(p["at"], [0, 0, 0])[0] += 1
    for j in exp.get("projections", []):
        count.setdefault(pops[j["to"]]["at"], [0, 0, 0])[1] += 1
    for st in exp.get("stimuli", []):
        count.setdefault(pops[st["pop"]]["at"], [0, 0, 0])[2] += 1
    learn = {}
    for j in exp.get("projections", []):
        if "plasticity" in j:
            s, t = pops[j["from"]], pops[j["to"]]
            c = learn.setdefault(t["at"], [0, 0])
            c[0] += 1
            c[1] += plast_held(j, s["n"], t["n"]) * (2 if waits_for_reward(j) else 1)
    for at, (nl, nsyn) in learn.items():
        if nl > MAX_PLAST_PER_NODE:
            raise ExperimentError(f"node {at} has {nl} projections that learn (max {MAX_PLAST_PER_NODE})")
        if nsyn > lim["PLAST_MAX_SYN"]:
            raise ExperimentError(f"node {at} has {nsyn} synapses that learn, counting twice those that wait for a reward "
                                  f"(max {lim['PLAST_MAX_SYN']})")
    for at, (np_, nj, ns) in count.items():
        if np_ > lim["MAX_POPS_PER_NODE"]:
            raise ExperimentError(f"node {at} has {np_} populations (max {lim['MAX_POPS_PER_NODE']})")
        if nj > lim["MAX_PROJ_PER_NODE"]:
            raise ExperimentError(f"node {at} has {nj} incoming projections (max {lim['MAX_PROJ_PER_NODE']})")
        if ns > lim["MAX_STIM_PER_NODE"]:
            raise ExperimentError(f"node {at} has {ns} stimuli (max {lim['MAX_STIM_PER_NODE']})")


def summary(exp, words):
    w, h = exp["dims"]
    lines = [f"experiment {exp.get('id', 0)}: {w}x{h}, {len(words)} words ({4 * len(words)} bytes), crc {words[4]:08x}"]
    pops = {p["name"]: p for p in exp.get("populations", [])}
    sizes = {n: {"at": tuple(p["at"]), "n": int(p["n"])} for n, p in pops.items()}
    sizes.update({p["name"]: {"at": tuple(p["at"]), "n": int(p["n"]), "ext": True} for p in exp.get("external_populations", [])})
    mem = node_memory(exp, sizes)
    for y in range(h):
        for x in range(w):
            here = [p for p in pops.values() if tuple(p["at"]) == (x, y)]
            if not here:
                lines.append(f"  node ({x},{y}): idle")
                continue
            desc = []
            for p in here:
                ins = [j["from"] for j in exp.get("projections", []) if j["to"] == p["name"]]
                stim = sum(1 for s in exp.get("stimuli", []) if s["pop"] == p["name"])
                desc.append(f"{p['name']} (pop {p.get('pop', 0)}, {p['n']} neurons, in from {', '.join(ins) or 'none'}"
                            + (f", {stim} stimulus" if stim else "") + ")")
            used = sum(b for *_, b in mem.get((x, y), []))
            size = f"{used} B" if used < 1024 else f"{used / 1024:.1f} KiB"
            lines.append(f"  node ({x},{y}): " + "; ".join(desc) + f"  [neuron memory {size} of {limits(exp)['NEURON_BYTES'] // 1024} KiB]")
    return "\n".join(lines)


def one_node(exp):
    """The experiment for a tile of one node (firmware picospinn_exp_solo): every population on
    node (0,0) of a 1 x 1 torus, numbered 1, 2, 3 in the file's order. What needs the tile
    controller (an environment, external populations) cannot run there, and a node's own
    limits still hold (9 populations, 32 projections in, 8 stimuli): encode() checks those.
    Random connections (fixed_prob) without a seed are drawn again, since their draw depends on where the
    target is; a weight probe on one of them may then name a synapse that is no longer there. A seeded one
    ("seed", its own or its experiment's) draws the same."""
    import copy
    if exp.get("environment") or exp.get("external_populations"):
        raise ExperimentError("a tile of one node has no controller: no environment and no external populations")
    out = copy.deepcopy(exp)
    out["dims"] = [1, 1]
    for k, p in enumerate(out.get("populations", [])):
        p["at"], p["pop"] = [0, 0], k + 1
    encode(out)
    return out


def load_json(path):
    with open(path) as f:
        return json.load(f)


# ------------------------------------------------------------------ nodes
def need_serial():
    try:
        import serial  # noqa: F401
        import serial.tools.list_ports  # noqa: F401
    except ImportError:
        sys.exit("pyserial is needed for node commands: pip install pyserial")


class Node:
    def __init__(self, port, timeout=2.0):
        import serial
        self.port = port
        self.s = serial.Serial(port, 115200, timeout=0.1)
        self.timeout = timeout
        self.buf = b""

    def close(self):
        self.s.close()

    def send(self, line):
        self.s.write((line + "\n").encode())

    def lines(self, timeout=None):
        """Yield '@' lines until timeout (other output is the human report)."""
        end = time.time() + (self.timeout if timeout is None else timeout)
        while time.time() < end:
            chunk = self.s.read(self.s.in_waiting or 1)      # everything waiting, without blocking for more
            if chunk:
                self.buf += chunk
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                text = raw.decode(errors="replace").strip()
                if text.startswith("@"):
                    yield text

    def ask(self, line, expect, timeout=None):
        """Send a command, return the first response line starting with one of `expect` or @err."""
        self.send(line)
        for r in self.lines(timeout):
            if r.startswith("@err"):
                raise RuntimeError(f"{self.port}: {line.split()[0]}: {r[5:]}")
            if any(r.startswith(e) for e in expect):
                return r
        raise TimeoutError(f"{self.port}: no response to {line.split()[0]}")

    def info(self):
        r = self.ask("!info", ["@info"]).split()
        # "psram BYTES" from firmware of December 2026 on (docs/17); None before
        psram = int(r[r.index("psram") + 1]) if "psram" in r[:-1] else None
        return {"x": int(r[1]), "y": int(r[2]), "root": r[3] == "root", "serial": r[4], "port": self.port, "psram": psram}


CTRL_PID = 0x4C50          # the tile controller (firmware/src/controller): its ports 1-4 reach the nodes


def candidate_ports():
    """Serial ports that may be nodes. With a tile controller attached, its ports alone: the nodes are
    reached through it, and no other device on the computer is sent a command (a board on the tile's
    NIB link has a console of its own, and may act on what it is sent). With none, every port that may
    be a node on its own USB cable."""
    return controller_ports() or other_ports()


def port_order(device):
    """Ports in the order of their numbers: ttyACM9 before ttyACM10."""
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", device)]


def other_ports():
    """Every port that may be a node on its own USB cable, the tile controller's left out."""
    import serial.tools.list_ports
    return sorted((p.device for p in serial.tools.list_ports.comports()
                   if not (p.vid == 0x2E8A and p.pid == CTRL_PID)
                   and (p.vid == 0x2E8A or "usbmodem" in p.device or "ttyACM" in p.device)), key=port_order)


def controller_ports():
    """The controller's console and its four node ports, in that order. A sixth, the chat port
    (plain words, for people), comes after them and is left out. One controller: with two attached,
    these are the ports of the one that comes first."""
    import serial.tools.list_ports
    return sorted((p.device for p in serial.tools.list_ports.comports() if p.vid == 0x2E8A and p.pid == CTRL_PID),
                  key=port_order)[:5]


def find_nodes(only=None):
    """Every node that answers, as (info, Node). only: look at this port alone (--port: a tile of one
    node on its own USB cable, with another tile attached to the same computer)."""
    nodes, seen = [], set()
    cp = controller_ports()
    for dev in ([only] if only else candidate_ports()):
        b = None
        try:
            b = Node(dev, timeout=1.5)
            info = b.info()
        except Exception as e:  # not a PicoSpinn node, or busy
            if "tile controller" in str(e):
                print(f"  {dev}: tile controller", file=sys.stderr)
            else:
                print(f"  {dev}: {e}", file=sys.stderr)
            if b is not None:
                b.close()
            continue
        if info["serial"] in seen:            # the same node on a second port
            b.close()
            continue
        seen.add(info["serial"])
        info["via_controller"] = dev in cp
        nodes.append((info, b))
    return nodes


def open_root(args):
    if args.port:
        b = Node(args.port)
        if not b.info()["root"]:
            sys.exit(f"{args.port} is not the root node")
        return b
    root = None
    for info, b in find_nodes():
        if info["root"] and root is None:
            root = b
        else:
            b.close()
    if root is None:
        if controller_ports():
            sys.exit("no root node found through the tile controller (are the nodes powered and running picospinn_exp? "
                     "A node on its own USB cable is named with --port)")
        sys.exit("no root node found (is the (0,0) node plugged in and running picospinn_exp?)")
    return root


def status(root):
    root.send("!status")
    head, nodes = None, []
    for r in root.lines(3):
        if r.startswith("@status"):
            t = r.split()
            head = dict(zip(t[1::2], t[2::2]))
            nodes = []
        elif r.startswith("@node") and head is not None:
            t = r.split()
            nodes.append({"x": int(t[1]), "y": int(t[2]), "state": t[3], "session": int(t[4]),
                          "value": int(t[5]), "age_ms": int(t[6])})
        elif r.startswith("@end") and head is not None:
            return head, nodes
    raise TimeoutError("no status from the root")


def print_status(head, nodes):
    print(f"session {head['session']} | distribution {head['dist']} (pass {head['pass']}) | root step {head['step']} | "
          f"{'running from ' + head['S'] if head['run'] == '1' else 'stopped'}")
    for n in nodes:
        age = f"{n['age_ms'] / 1000:.1f} s ago" if n["state"] != "none" else ""
        print(f"  ({n['x']},{n['y']}) {n['state']:8s} session {n['session']:2d} value {n['value']:7d}  {age}")


def wait_nodes(root, want, session, timeout):
    end = time.time() + timeout
    while time.time() < end:
        head, nodes = status(root)
        if head["dist"] == "failed":
            print_status(head, nodes)
            raise RuntimeError("distribution failed: some nodes never reported the blob")
        if nodes and all(n["session"] == session and n["state"] in want for n in nodes):
            return head, nodes
        time.sleep(0.3)
    print_status(head, nodes)
    raise TimeoutError(f"not every node reached {'/'.join(want)}")


def load_wait(nwords):
    """Seconds the nodes may take to have a blob of nwords words, after !commit: 10, or the root's worst
    case if longer (a tile_psram blob is up to 16 times the tile's). It floods the blob up to MAX_PASSES
    (6) times, a word every LOAD_GAP_US (40 us), then waits up to PASS_TIMEOUT_MS (1 s) for the nodes
    each time (firmware/src/target/exp_main.c); and two seconds more. As session.rs's load_wait_ms."""
    return max(10.0, 6 * (nwords * 40e-6 + 1.0) + 2.0)


def do_load(root, words):
    root.ask(f"!load {words[2]} {len(words)}", ["@ready"])
    for i in range(0, len(words), 8):
        chunk = " ".join(f"{v:x}" for v in words[i:i + 8])
        r = root.ask(f"!w {i:x} {chunk}", ["@ack"])
        if int(r.split()[1], 16) != min(i + 8, len(words)):
            raise RuntimeError(f"unexpected {r}")
    session = int(root.ask("!commit", ["@session"]).split()[1])
    t0 = time.time()
    head, _ = wait_nodes(root, ("loaded",), session, load_wait(len(words)))
    passes = int(head.get("pass", 0)) + 1
    print(f"loaded on every node as session {session} in {time.time() - t0:.2f} s"
          + (f" ({passes} passes: words were lost on the way and sent again)" if passes > 1 else ""))
    return session


def do_start(root, delay, session=None):
    r = root.ask(f"!start {delay}", ["@start"]).split()
    session, S = int(r[1]), int(r[2])
    wait_nodes(root, ("running",), session, 5 + delay / 1000)
    print(f"session {session} running on every node from global step {S}")
    return session, S


# A whole record line, nothing more: when output outruns the link from a node to the host, the
# end of one line and the start of the next can be lost, leaving joined or cut-off lines.
SPIKE_LINE = re.compile(r"@r (\d+) (\d+) ([0-9a-f]{16})(?: (\d+))?")
SPARSE_LINE = re.compile(r"@s (\d+) (\d+) ((?:[0-9a-f]{3})+)")
VOLT_LINE = re.compile(r"@v \d+( \d+\.\d+:[0-9a-f]{8})+")
garbled = {}                # (x, y) -> damaged record lines skipped


def write_spikes(f, info, line, start_step):
    """'@s <step> <pop> <ids>': each neuron as 3 hex digits, run together; or
    '@r <step> <pop> <mask hex> [<base>]': bit i is neuron base + i (firmware/include/picospinn/
    recfmt.h). Returns rows written; a damaged line is skipped and counted in garbled."""
    t = SPARSE_LINE.fullmatch(line)
    if t:
        g = int(t[1]) - (start_step or 0)
        ids = t[3]
        for k in range(0, len(ids), 3):
            f.write(f"{g},{info['x']},{info['y']},{t[2]},{int(ids[k:k + 3], 16)}\n")
        return len(ids) // 3
    t = SPIKE_LINE.fullmatch(line)
    if not t:
        garbled[(info["x"], info["y"])] = garbled.get((info["x"], info["y"]), 0) + 1
        return 0
    g, pop, m = int(t[1]), t[2], int(t[3], 16)
    base = int(t[4]) if t[4] else 0
    if start_step is not None:
        g -= start_step
    rows = 0
    while m:
        i = (m & -m).bit_length() - 1
        f.write(f"{g},{info['x']},{info['y']},{pop},{base + i}\n")
        rows += 1
        m &= m - 1
    return rows


def write_volts(vf, info, line, start_step):
    """'@v <step> <pop>.<neuron>:<v hex> ...' -> rows step,x,y,pop,neuron,v_q16 (damaged lines skipped)."""
    if not VOLT_LINE.fullmatch(line):
        garbled[(info["x"], info["y"])] = garbled.get((info["x"], info["y"]), 0) + 1
        return 0
    t = line.split()
    g = int(t[1]) - (start_step or 0)
    n = 0
    for item in t[2:]:
        pn, v = item.split(":")
        pop, nrn = pn.split(".")
        v = int(v, 16)
        if v >= 1 << 31:
            v -= 1 << 32
        vf.write(f"{g},{info['x']},{info['y']},{int(pop)},{int(nrn)},{v}\n")
        n += 1
    return n


WEIGHT_LINE = re.compile(r"@w \d+( \d+\.\d+\.\d+\.\d+:[0-9a-f]{4})+")


def write_wprobes(wf, info, line, start_step):
    """'@w <step> <pop>.<proj>.<pre>.<post>:<g hex> ...' -> rows step,x,y,pop,proj,pre,post,g."""
    if not WEIGHT_LINE.fullmatch(line):
        garbled[(info["x"], info["y"])] = garbled.get((info["x"], info["y"]), 0) + 1
        return 0
    t = line.split()
    g = int(t[1]) - (start_step or 0)
    for item in t[2:]:
        who, v = item.split(":")
        pop, proj, pre, post = (int(k) for k in who.split("."))
        wf.write(f"{g},{info['x']},{info['y']},{pop},{proj},{pre},{post},{int(v, 16)}\n")
    return len(t) - 2


def read_weights(nodes, out):
    """Ask every node for its weights that learn ("!weights", only once the run is stopped) and
    write them as psim --weights does: proj,x,y,pop,pre,post,g. Each projection's CRC is checked."""
    import zlib
    rows = []
    for info, b in nodes:
        b.send("!weights")
        cur, got = None, {}
        for r in b.lines(5.0):
            t = r.split()
            if r.startswith("@err"):
                raise RuntimeError(f"({info['x']},{info['y']}): {r[5:]}")
            if t[0] == "@Winfo":
                cur = {"proj": int(t[1]), "pop": int(t[3]), "tgt": int(t[7]), "dense": t[9] == "1", "n": int(t[11])}
                got = {}
            elif t[0] == "@W" and cur and int(t[1]) == cur["proj"]:
                for k, v in enumerate(t[3:]):
                    got[int(t[2]) + k] = int(v, 16)
            elif t[0] == "@Wend" and cur:
                g = [got.get(k) for k in range(cur["n"])]
                if None in g or zlib.crc32(struct.pack(f"<{len(g)}H", *g)) & 0xFFFFFFFF != int(t[3], 16):
                    raise RuntimeError(f"({info['x']},{info['y']}): the weights of projection {cur['proj']} arrived damaged")
                for k, v in enumerate(g):
                    if v != PLAST_ABSENT:
                        pre, post = (k // cur["tgt"], k % cur["tgt"]) if cur["dense"] else (k, k)
                        rows.append((cur["proj"], info["x"], info["y"], cur["pop"], pre, post, v))
                cur = None
            elif t[0] == "@weights":
                break
        else:
            raise TimeoutError(f"({info['x']},{info['y']}): no answer to !weights (firmware without learning?)")
    with open(out, "w") as f:
        f.write("proj,x,y,pop,pre,post,g\n")
        for r in sorted(rows):
            f.write(",".join(str(v) for v in r) + "\n")
    return len(rows)


def compare_weights(hw_path, sim_path):
    """Weight probes (over the steps both files cover) or final weights: must be the same rows."""
    def rows(path):
        with open(path) as f:
            head = next(f).strip()
            return head, {tuple(int(v) for v in line.strip().split(",")) for line in f if line.strip()}
    (head, hw), (head2, sim) = rows(hw_path), rows(sim_path)
    if head != head2:
        sys.exit("the two files are not the same kind")
    if not hw:
        sys.exit(f"{hw_path}: no weights")
    what = "weights"
    if head.startswith("step,"):
        probes = {r[1:7] for r in hw}
        lo = max(min(r[0] for r in hw if r[1:7] == p) for p in probes)
        hi = min(min(max(r[0] for r in hw if r[1:7] == p) for p in probes), max((r[0] for r in sim), default=-1))
        hw, sim = {r for r in hw if lo <= r[0] <= hi}, {r for r in sim if lo <= r[0] <= hi}
        what = f"weight samples over steps {lo}..{hi}"
    only_hw, only_sim = sorted(hw - sim), sorted(sim - hw)
    print(f"{what}: hardware {len(hw)}, simulation {len(sim)}, identical {len(hw & sim)}")
    if not only_hw and not only_sim:
        print("IDENTICAL: every weight the same in both")
        return 0
    print(f"different: {len(only_hw)} only on hardware, {len(only_sim)} only in simulation")
    for r in (only_hw[:5] + only_sim[:5]):
        print("  " + ",".join(str(v) for v in r) + (" hardware only" if r in hw else " simulation only"))
    return 1


def record(nodes, seconds, out, start_step=None, vout=None, quiet=False, wout=None):
    """Stream @s/@r lines from every node; write CSV rows: step,x,y,pop,neuron. With vout,
    also the probed membrane voltages (@v lines): step,x,y,pop,neuron,v_q16. quiet: the nodes
    keep their load statistics but send no spikes ("!rec 1 q"), for timing runs."""
    for _, b in nodes:
        b.send("!rec 1 q" if quiet else "!rec 1")
    rows, vrows, end = 0, 0, time.time() + seconds
    vf = open(vout, "w") if vout else None
    if vf:
        vf.write("step,x,y,pop,neuron,v_q16\n")
    wf = open(wout, "w") if wout else None
    if wf:
        wf.write("step,x,y,pop,proj,pre,post,g\n")
    with open(out, "w") as f:
        f.write("step,x,y,pop,neuron\n")
        while time.time() < end:
            for info, b in nodes:
                for r in b.lines(0.02):
                    if r.startswith("@err rec"):           # (a node whose experiment records whole populations or projections: !rec 2 only)
                        for _, c in nodes:
                            c.send("!rec 0")
                        sys.exit(f"node {info['x']},{info['y']}: {r[5:]}; run this experiment with pspinn run")
                    if r.startswith("@v ") and vf:
                        vrows += write_volts(vf, info, r, start_step)
                        continue
                    if r.startswith("@w ") and wf:
                        write_wprobes(wf, info, r, start_step)
                        continue
                    if r.startswith("@s ") or r.startswith("@r "):
                        rows += write_spikes(f, info, r, start_step)
    trouble, load = [], []
    for info, b in nodes:
        b.send("!rec 0")
        with open(out, "a") as f:                 # what the node still had queued
            for r in b.lines(1.0):
                if r.startswith("@v ") and vf:
                    vrows += write_volts(vf, info, r, start_step)
                elif r.startswith("@w ") and wf:
                    write_wprobes(wf, info, r, start_step)
                elif r.startswith("@s ") or r.startswith("@r "):
                    rows += write_spikes(f, info, r, start_step)
                elif r.startswith("@rec 0"):
                    t = r.split()
                    kv = dict(zip(t[2::2], t[3::2]))
                    if int(kv.get("drops", 0)) or int(kv.get("late", 0)):
                        trouble.append(f"({info['x']},{info['y']}) recording drops {kv.get('drops')}, late spikes {kv.get('late')}")
                    if "busy_max" in kv:
                        load.append((info, kv))
                    for r2 in b.lines(0.5):                  # neural and router-core lines follow
                        if r2.startswith("@cache"):
                            t2 = r2.split()
                            kv["cache_hits"], kv["cache_misses"] = int(t2[2]), int(t2[4])
                            continue
                        if r2.startswith("@neural"):
                            t2 = r2.split()
                            kv.update(dict(zip(t2[1::2], t2[2::2])))
                            continue
                        if r2.startswith("@links"):
                            t2 = r2.split()
                            kv["loop_avg"], kv["loop_max"] = t2[2], t2[4]
                            kv["ports"] = [(t2[i], int(t2[i + 1]), int(t2[i + 2]), int(t2[i + 3])) for i in range(5, len(t2) - 4, 5)]
                            kv["errs"] = [(t2[i], t2[i + 4]) for i in range(5, len(t2) - 4, 5)]
                            break
                    break
    for info, kv in sorted(load, key=lambda a: (a[0]["y"], a[0]["x"])):
        print(f"  ({info['x']},{info['y']}) neural core: busy avg {kv['busy_avg']} us, max {kv['busy_max']} us per 1 ms step"
              f" | overruns {kv['overruns']} (most steps behind {kv['lag_max']}) over {kv['steps']} steps")
        if "intake_avg" in kv:
            print(f"        neural core per step: intake {kv['intake_avg']} us ({int(kv['spikes_per_step_x10']) / 10:.1f} spikes,"
                  f" {int(kv['intake_ns_per_spike']) / 1000:.2f} us each) + stimulus {kv['stim_avg']} us + LIF {kv['lif_avg']} us")
        if "cache_hits" in kv:
            tot = kv["cache_hits"] + kv["cache_misses"]
            print(f"        route cache: {kv['cache_hits']} hits, {kv['cache_misses']} misses"
                  + (f" ({100 * kv['cache_hits'] / tot:.1f} % hits)" if tot else ""))
        if "ports" in kv:
            print(f"        router core: loop avg {kv['loop_avg']} us, max {kv['loop_max']} us | TX packets/s "
                  + "  ".join(f"{p} {tx}" for p, tx, _, _ in kv["ports"])
                  + " | line idle while packets waited (router late / no credit): "
                  + "  ".join(f"{p} {il}/{ic}" for p, _, il, ic in kv["ports"]))
            bad = [(p, e) for p, e in kv.get("errs", []) if e != "0/0/0/0"]
            if bad:
                print("        LINK ERRORS during the run (framing/parity/credit overflow/rx-FIFO stalls): "
                      + "  ".join(f"{p} {e}" for p, e in bad))
    # A node that overran ran behind real time; spikes between nodes are then decoded against the
    # wrong step (their 2-bit send phase only spans 4 steps), so only spikes within a node are exact.
    behind = [(info, kv) for info, kv in load if int(kv.get("overruns", 0)) > 0]
    crossing = any(int(kv.get("spikes_per_step_x10", 0)) > 0 for _, kv in load)
    early = sum(int(kv.get("early", 0)) for _, kv in load)
    if behind and (crossing or early):
        worst = max(int(kv["lag_max"]) for _, kv in behind)
        trouble.append(f"{len(behind)} node(s) could not keep up with the 1 ms step (up to {worst} steps behind)"
                       f"{f', {early} spikes stamped ahead of their receiver' if early else ''}: spikes between "
                       "nodes may not land at their exact steps, so this run need not match psim. Use fewer "
                       "neurons per node, or Izhikevich neurons on fewer nodes")
    for (x, y), k in sorted(garbled.items(), key=lambda a: (a[0][1], a[0][0])):
        trouble.append(f"({x},{y}) {k} damaged record lines skipped: output was lost on the way to the host "
                       "(more spikes than the link to the controller carries); the file is incomplete")
    garbled.clear()
    for t in trouble:
        print("warning:", t)
    print(f"{rows} spikes recorded to {out}" + (" (steps relative to the start)" if start_step is not None else ""))
    if vf:
        vf.close()
    if wf:
        wf.close()
        print(f"{vrows} probe samples recorded to {vout}")


# ------------------------------------------------------------------ host simulation
def find_psim(given):
    import os
    import shutil
    here = os.path.dirname(os.path.abspath(__file__))
    for c in [given, os.environ.get("PSIM"), os.path.join(here, "..", "..", "build-tests", "psim"), shutil.which("psim")]:
        if c and os.path.isfile(c) and os.access(c, os.X_OK):
            return c
    sys.exit("psim not found: build the host tests (cmake -S firmware/tests -B build-tests && "
             "cmake --build build-tests --target psim) or pass --psim PATH")


def run_sim(words, steps, out, psim, extra=()):
    import subprocess
    import tempfile
    with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as f:
        f.write(struct.pack(f"<{len(words)}I", *words))
        blob = f.name
    r = subprocess.run([find_psim(psim), blob, str(steps), out or "-"] + list(extra), capture_output=True, text=True)
    sys.stdout.write(r.stdout)
    if r.returncode:
        sys.exit(r.stderr.strip())


def read_spikes(path):
    rows = set()
    with open(path) as f:
        next(f)
        for line in f:
            t = line.strip().split(",")
            if len(t) in (5, 6) and int(t[3]) < 128:  # external populations (pop | 128) are inputs, not compared
                rows.add(tuple(int(v) for v in t))       # 6 columns: a voltage-probe file (v_q16 last)
    return rows


def compare(hw_path, sim_path, steps=None):
    """Spike-for-spike comparison over the steps both files cover. With steps (a run known to be recorded from
    its step 0 for that many steps, and simulated for as many): those steps. Without: each node's recording starts and stops at a slightly
    different moment and the file does not say when, so the window is the steps in which every node in the
    hardware file has a row. A node that is silent at an end of the run shortens that window; what is left out
    is said."""
    if steps is not None and steps < 1:
        sys.exit("--steps: the run's number of steps, 1 or more")
    hw, sim = read_spikes(hw_path), read_spikes(sim_path)
    if not hw:
        sys.exit(f"{hw_path}: no spikes")
    nodes = {(r[1], r[2]) for r in hw}                  # rows have 5 columns (spikes) or 6 (voltages)
    first = {b: min(r[0] for r in hw if (r[1], r[2]) == b) for b in nodes}
    last = {b: max(r[0] for r in hw if (r[1], r[2]) == b) for b in nodes}
    sim_hi = max((s for s, *_ in sim), default=-1)
    note = ""
    if steps is not None:                               # (a simulation of fewer steps shows as rows it does not have)
        lo, hi = 0, steps - 1
    else:
        lo, hi = max(first.values()), min(min(last.values()), sim_hi)
        a, b = min(first.values()), min(max(last.values()), sim_hi)
        if hi >= lo and (lo - a) + (b - hi) > 0:
            by_lo = next(n for n in sorted(nodes) if first[n] == lo)
            by_hi = next((n for n in sorted(nodes) if last[n] == hi), None)
            end = f"({by_hi[0]},{by_hi[1]})'s last row" if by_hi else "the simulation's end"
            note = (f"  not compared: {(lo - a) + (b - hi)} steps of the recording's {b - a + 1} ({a}..{b}), outside the steps every node "
                    f"has a row in (from ({by_lo[0]},{by_lo[1]})'s first row to {end})")
    if hi < lo and steps is None and sim_hi >= max(first.values()):
        late, early = max(first, key=first.get), min(last, key=last.get)
        sys.exit(f"no step has a row from every node: ({late[0]},{late[1]})'s first is at step {first[late]} and "
                 f"({early[0]},{early[1]})'s last at {last[early]}. If the run was recorded whole from its step 0, compare with --steps N")
    if hi < lo:
        sys.exit("the files do not overlap in time (simulate at least as many steps as were recorded)")
    hw_w = {r for r in hw if lo <= r[0] <= hi}
    sim_w = {r for r in sim if lo <= r[0] <= hi}
    both = hw_w & sim_w
    only_hw, only_sim = sorted(hw_w - sim_w), sorted(sim_w - hw_w)
    print(f"steps {lo}..{hi} ({hi - lo + 1} steps, {len(nodes)} nodes): hardware {len(hw_w)} spikes, "
          f"simulation {len(sim_w)}, identical {len(both)}")
    if note:
        print(note)
    if not only_hw and not only_sim:
        print("IDENTICAL: every spike on every node, at the same step, in both")
        return 0
    first = min((only_hw[:1] + only_sim[:1]))
    print(f"different: {len(only_hw)} only on hardware, {len(only_sim)} only in simulation; first difference at step {first[0]}")
    for r in sorted(only_hw[:5] + only_sim[:5])[:10]:
        value = f" v_q16 {r[5]}" if len(r) > 5 else ""
        print(f"  step {r[0]} ({r[1]},{r[2]}) pop {r[3]} neuron {r[4]}{value}: {'hardware only' if r in hw_w else 'simulation only'}")
    return 1


# ------------------------------------------------------------------ closed loop (docs/08 §7)
def send_inject_to_controller(ctrl, path):
    """Upload a spike file (step,x,y,pop,neuron with pop | 128 for external populations) to the
    tile controller for replay (C5). Rows of internal populations are ignored."""
    import zlib
    words = []
    for line in open(path):
        t = line.strip().split(",")
        if len(t) != 5 or not t[0].isdigit():
            continue
        step, x, y, pop, n = (int(v) for v in t)
        if pop < 128:
            continue
        if not (0 <= x < 2 and 0 <= y < 2 and (pop & 0x7F) <= 15 and n < 64 and step < (1 << 20)):
            sys.exit(f"{path}: cannot replay row {line.strip()} (2x2, pop <= 15, neuron < 64, step < 2^20)")
        words.append(step << 12 | (x + 2 * y) << 10 | (pop & 0x7F) << 6 | n)
    words.sort(key=lambda w: w >> 12)
    raw = struct.pack(f"<{len(words)}I", *words)
    ctrl.ask(f"!inj begin {len(words)} {zlib.crc32(raw) & 0xFFFFFFFF:08x}", ["@inj ready"])
    for i in range(0, len(words), 64):
        ctrl.send("!inj d " + "".join(f"{w:08x}" for w in words[i:i + 64]))
    print("controller:", ctrl.ask("!inj end", ["@inj ok"], timeout=5)[1:])
    return len(words)


def encode_has_env(exp):
    return bool(exp.get("environment"))


def open_controller():
    cp = controller_ports()
    if not cp:
        sys.exit("no tile controller found")
    return Node(cp[0])


def send_blob_to_controller(ctrl, words):
    import struct
    import zlib
    raw = struct.pack(f"<{len(words)}I", *words)
    ctrl.ask(f"!exp begin {len(words)} {zlib.crc32(raw) & 0xFFFFFFFF:08x}", ["@exp ready"])
    for off in range(0, len(raw), 200):
        ctrl.send(f"!exp d {off:x} {raw[off:off + 200].hex()}")
    r = ctrl.ask("!exp end", ["@exp ok"], timeout=5)
    print(f"controller: {r[1:]}")


def cartpole(args, words, nodes):
    """Load a cart-pole experiment on the tile and its environment on the controller, run it,
    and compare the trajectory with psim's, step by step and bit for bit."""
    root = next((b for i, b in nodes if i["root"]), None)
    if root is None:
        sys.exit("no root node found")
    ctrl = open_controller()
    send_blob_to_controller(ctrl, words)
    do_load(root, words)
    r = root.ask(f"!start {args.delay}", ["@start"]).split()
    session, S = int(r[1]), int(r[2])
    print(ctrl.ask(f"!env start {S} {args.steps}", ["@env armed"]))
    wait_nodes(root, ("running",), session, 5 + args.delay / 1000)
    print(f"session {session} running from global step {S}; the pole is up ...")
    rows, end, t_end = [], None, time.time() + args.delay / 1000 + args.steps / 1000 + 10
    while time.time() < t_end and end is None:
        for line in ctrl.lines(1.0):
            if line.startswith("@cp end"):
                end = line
                break
            if line.startswith("@cp "):
                t = line.split()
                if len(t) == 7 and t[1].isdigit():
                    rows.append([int(v) for v in t[1:7]])
                else:
                    print(line[1:])                   # e.g. "cp missing output counts: ..."
    if end is None:
        print(ctrl.ask("!env stop", ["@cp end"]))
        sys.exit("no end of run from the controller")
    out = args.out or "cartpole_hw.csv"
    with open(out, "w") as f:
        f.write("step,x,x_dot,theta,theta_dot,force\n")
        for r in rows:
            f.write(",".join(str(v) for v in r) + "\n")
    q = 16777216.0
    last = rows[-1] if rows else None
    print(f"{end[1:]}")
    if last:
        print(f"hardware: {len(rows)} steps ({len(rows) / 1000:.3f} s), last x {last[1] / q:.3f} m, theta {last[3] / q * 57.29578:.2f} deg"
              f" -> {out}")
    # the same run in psim
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        raw = os.path.join(d, "traj.csv")
        run_sim(words, args.steps, None, args.psim, ["--traj-raw", raw])
        sim = [[int(v) for v in l.strip().split(",")] for l in open(raw).readlines()[1:]]
    n = min(len(sim), len(rows))
    diff = next((i for i in range(n) if sim[i] != rows[i]), None)
    if diff is None and len(sim) == len(rows):
        print(f"IDENTICAL: the hardware trajectory matches psim at every one of {n} steps")
        return 0
    if diff is None:
        print(f"same for {n} steps, but hardware ran {len(rows)} and psim {len(sim)}")
    else:
        print(f"different from step {diff}: hardware {rows[diff]}, psim {sim[diff]}")
    return 1


# ------------------------------------------------------------------ link sweep
def ask_all(nodes, line, expect, timeout=3.0):
    out = {}
    for info, b in nodes:
        try:
            out[(info["x"], info["y"])] = b.ask(line, [expect], timeout)
        except Exception as e:  # a node that does not answer is reported, not fatal
            out[(info["x"], info["y"])] = f"(no answer: {e})"
    return out


def wait_links_up(nodes, timeout=5.0):
    end = time.time() + timeout
    while time.time() < end:
        st = ask_all(nodes, "!links", "@links", 1.0)
        if all(r.count(" UP") == 4 for r in st.values()):
            return True, st
        time.sleep(0.25)
    return False, st


def parse_lt(line):
    """'@lt div D bitrate R ms M | N UP tx .. rx .. lost .. bad .. dup .. fr .. par .. ovf .. stall ..' -> dict"""
    head, *ports = line.split(" | ")
    h = head.split()
    res = {"div": int(h[2]), "bitrate": int(h[4]), "ms": int(h[6]), "ports": {}}
    for p in ports:
        t = p.split()
        kv = dict(zip(t[2::2], (int(v) for v in t[3::2])))
        kv["up"] = t[1] == "UP"
        res["ports"][t[0]] = kv
    return res


def parse_link_line(r):
    """'@link up (0,0) baud 6000000 secs 10.00 ... lost 0[ NO_RESULT]' -> dict"""
    t = r.split()
    d = {"dir": t[1], "node": t[2], "no_result": t[-1] == "NO_RESULT"}
    kv = t[3:-1] if d["no_result"] else t[3:]
    for k, v in zip(kv[0::2], kv[1::2]):
        d[k] = float(v) if "." in v else int(v)
    return d


def sidesweep(args):
    """C8: every side channel at a series of bit rates; throughput and errors both ways."""
    cp = controller_ports()
    if not cp:
        sys.exit("no tile controller found")
    b = Node(cp[0])
    rates = [int(float(r)) for r in args.rates.split(",")]
    rows, failed_at = [], None
    try:
        for rate in rates:
            print(f"{rate / 1e6:.3f} Mbaud: switching every side channel ...", flush=True)
            b.send(f"!link baud {rate}")
            ok = True
            for r in b.lines(5.0):
                if r.startswith("@err") or "FAILED" in r:
                    print("  " + r)
                    ok = False
                if r.startswith("@err") or r == "@link baud done":
                    break
            if not ok:
                failed_at = rate
                print("  this rate does not work on every channel: the sweep stops here")
                break
            b.send(f"!link test {args.seconds} {args.size} {args.mask} {args.dir}")
            res = []
            for r in b.lines(args.seconds + 8):
                if r.startswith("@err"):
                    sys.exit(r)
                if r.startswith("@link up ") or r.startswith("@link down "):
                    res.append(parse_link_line(r))
                if r == "@link test done":
                    break
            print(f"  {'node':6} {'node->ctrl Mbit/s':>17} {'line %':>6} {'errors':>6}   {'ctrl->node Mbit/s':>17} {'line %':>6} {'errors':>6}")
            for node in sorted({d["node"] for d in res}):
                up = next((d for d in res if d["node"] == node and d["dir"] == "up"), None)
                dn = next((d for d in res if d["node"] == node and d["dir"] == "down"), None)
                eu = up["gaps"] + up["pattern"] + up["bad"] + up["lost"] if up else -1
                ed = dn["gaps"] + dn["pattern"] + dn["bad"] + dn["overruns"] if dn else -1
                nr = " (no result from the node)" if (up and up["no_result"]) else ""
                print(f"  {node:6} {up['mbps'] if up else 0:17.3f} {up['util'] if up else 0:6.1f} {eu:6d}   "
                      f"{dn['mbps'] if dn else 0:17.3f} {dn['util'] if dn else 0:6.1f} {ed:6d}{nr}")
                rows.append({"rate": rate, "node": node,
                             **{f"up_{k}": v for k, v in (up or {}).items() if k not in ("dir", "node")},
                             **{f"down_{k}": v for k, v in (dn or {}).items() if k not in ("dir", "node")}})
    finally:
        if not args.keep:
            b.send("!link baud 3000000")
            for r in b.lines(5.0):
                if r == "@link baud done" or r.startswith("@err"):
                    break
            print("side channels back at 3 Mbaud")
        b.close()
    if rows:
        keys = sorted({k for row in rows for k in row}, key=lambda k: (k not in ("rate", "node"), k))
        with open(args.out, "w") as f:
            f.write(",".join(keys) + "\n")
            for row in rows:
                f.write(",".join(str(row.get(k, "")) for k in keys) + "\n")
        print(f"{len(rows)} rows -> {args.out}")
    if failed_at:
        print(f"highest working rate: {max([r for r in rates if r < failed_at], default=0) / 1e6:.3f} Mbaud")
    return 0


def linksweep(args):
    need_serial()
    nodes = find_nodes()
    if len(nodes) < 1:
        sys.exit("no nodes found")
    root = next((b for i, b in nodes if i["root"]), None)
    if root is not None:
        try:
            root.ask("!stop", ["@stop"])              # no experiment traffic during the test
        except Exception:
            pass
    divs = [int(d) for d in args.divs.split(",")]
    rows = []
    print(f"{len(nodes)} nodes; {args.seconds:g} s per rate; errors are counted where packets are received")
    print("  rate        node  port  packets/s  lost  bad  dup  framing  parity  overflow  stalls")
    for d in divs:
        ask_all(nodes, f"!linkdiv {d}", "@linkdiv", 5.0)
        up, st = wait_links_up(nodes)
        rate = 50.0 / d
        if not up:
            down = {k: v for k, v in st.items() if v.count(" UP") != 4}
            print(f"  {rate:6.2f} Mbit/s: links did not all come up: {down}")
        ask_all(nodes, "!linktest 1", "@linktest")
        time.sleep(args.seconds)
        res = ask_all(nodes, "!linktest 0", "@lt", 5.0)
        worst = 0
        for (x, y), line in sorted(res.items(), key=lambda kv: (kv[0][1], kv[0][0])):
            if not line.startswith("@lt"):
                print(f"  {rate:6.2f} Mbit/s  ({x},{y})  {line}")
                continue
            r = parse_lt(line)
            for port, kv in r["ports"].items():
                errs = kv["lost"] + kv["bad"] + kv["dup"] + kv["fr"] + kv["par"] + kv["ovf"]
                worst = max(worst, errs)
                pps = kv["rx"] * 1000 / max(r["ms"], 1)
                flag = "" if kv["up"] else "  (link down)"
                print(f"  {rate:6.2f} Mbit/s  ({x},{y})  {port}   {pps:9.0f}  {kv['lost']:4d} {kv['bad']:4d} {kv['dup']:4d} "
                      f"{kv['fr']:8d} {kv['par']:7d} {kv['ovf']:9d} {kv['stall']:7d}{flag}")
                rows.append([rate, x, y, port, round(pps), kv["rx"], kv["lost"], kv["bad"], kv["dup"],
                             kv["fr"], kv["par"], kv["ovf"], kv["stall"], int(kv["up"])])
        print(f"  {rate:6.2f} Mbit/s: {'clean' if worst == 0 else 'ERRORS'}")
    if not args.keep:
        ask_all(nodes, "!linkdiv 10", "@linkdiv", 5.0)
        wait_links_up(nodes)
        print("links back at 5 Mbit/s (the default)")
    with open(args.out, "w") as f:
        f.write("mbit,x,y,port,rx_per_s,rx,lost,bad,dup,framing,parity,overflow,stalls,up\n")
        for r in rows:
            f.write(",".join(str(v) for v in r) + "\n")
    print(f"table written to {args.out}")
    return 0


# ------------------------------------------------------------------ main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="root node's serial port (default: find it)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("check"); c.add_argument("json")
    c = sub.add_parser("solo", help="rewrite an experiment for a tile of one node"); c.add_argument("json"); c.add_argument("-o", "--out", required=True)
    c = sub.add_parser("encode"); c.add_argument("json"); c.add_argument("-o", "--out", required=True)
    c.add_argument("--hex", action="store_true", help="one hex word per line instead of binary")
    sub.add_parser("ports")
    c = sub.add_parser("load"); c.add_argument("json"); c.add_argument("--start", nargs="?", const=1000, type=int)
    c = sub.add_parser("start"); c.add_argument("delay", nargs="?", default=1000, type=int)
    sub.add_parser("stop")
    sub.add_parser("status")
    c = sub.add_parser("record"); c.add_argument("--seconds", type=float, default=10); c.add_argument("-o", "--out", default="spikes.csv")
    c.add_argument("--norec", action="store_true", help="timing only: load statistics, no spikes sent (the file stays empty)")
    c.add_argument("--vcsv", help="also write the probed membrane voltages (step,x,y,pop,neuron,v_q16)")
    c = sub.add_parser("run"); c.add_argument("json"); c.add_argument("--seconds", type=float, default=10)
    c.add_argument("--norec", action="store_true", help="timing only: load statistics, no spikes sent (the file stays empty)")
    c.add_argument("--vcsv", help="also write the probed membrane voltages (step,x,y,pop,neuron,v_q16)")
    c.add_argument("--wcsv", help="also write the weight probes' samples (step,x,y,pop,proj,pre,post,g)")
    c.add_argument("--weights", help="stop at the end and write every weight that learns (proj,x,y,pop,pre,post,g)")
    c.add_argument("--inject", help="replay this spike file into the external populations, through the tile controller")
    c.add_argument("-o", "--out", default="spikes.csv"); c.add_argument("--delay", type=int, default=1000)
    c = sub.add_parser("sim"); c.add_argument("json"); c.add_argument("--steps", type=int, default=10000)
    c.add_argument("-o", "--out"); c.add_argument("--psim")
    c.add_argument("--inject", help="spike file (step,x,y,pop,neuron; pop | 128 = external) for external populations")
    c.add_argument("--traj", help="cart-pole: write the state every step to this CSV")
    c.add_argument("--vcsv", help="write the probed membrane voltages (step,x,y,pop,neuron,v_q16)")
    c.add_argument("--wcsv", help="write the weight probes' samples (step,x,y,pop,proj,pre,post,g)")
    c.add_argument("--weights", help="write every learning synapse's weight at the end (proj,x,y,pop,pre,post,g)")
    c = sub.add_parser("cartpole", help="closed loop: cart-pole on the tile controller, compared with psim")
    c.add_argument("json"); c.add_argument("--steps", type=int, default=20000)
    c.add_argument("--delay", type=int, default=1500, help="ms from start command to the first step")
    c.add_argument("-o", "--out"); c.add_argument("--psim")
    c = sub.add_parser("ctrl", help="tile controller: status (default), or a command such as: sync on")
    c.add_argument("words", nargs="*")
    c = sub.add_parser("compare"); c.add_argument("hardware"); c.add_argument("simulation")
    c.add_argument("--steps", type=int, help="the run was recorded whole from its step 0 for this many steps: compare them all "
                   "(default: the steps in which every node has a row, which a node that is silent at an end shortens). For spike and voltage files, not weights")
    c = sub.add_parser("linksweep", help="measure every link at a series of bit rates")
    c.add_argument("--divs", default="50,25,20,16,12,10,8,6,5",
                   help="link clock dividers (bit rate = 50 MHz / div), slowest first")
    c.add_argument("--seconds", type=float, default=20, help="soak time per rate")
    c.add_argument("--keep", action="store_true", help="leave the links at the last rate (default: back to 5 Mbit/s, the firmware default)")
    c.add_argument("-o", "--out", default="linksweep.csv")
    c = sub.add_parser("sidesweep", help="C8: every side channel at a series of bit rates, throughput and errors both ways")
    c.add_argument("--rates", default="3000000,4500000,6000000,7500000,9375000", help="bit rates, slowest first")
    c.add_argument("--seconds", type=float, default=10, help="test time per rate")
    c.add_argument("--size", type=int, default=200, help="payload bytes per test frame (5..250)")
    c.add_argument("--mask", default="15", help="nodes to test: bit 0 (0,0), 1 (1,0), 2 (0,1), 3 (1,1)")
    c.add_argument("--dir", default="both", choices=["both", "up", "down"], help="up: node -> controller")
    c.add_argument("--keep", action="store_true", help="leave the side channels at the last rate (default: back to 3 Mbaud)")
    c.add_argument("-o", "--out", default="sidesweep.csv")
    c = sub.add_parser("send"); c.add_argument("words", nargs="+", help="a command for every node, e.g. dmapri 1 (the ! is added)")
    args = ap.parse_args(argv)

    if args.cmd == "compare":
        with open(args.hardware) as f:
            head = f.readline()
        if head.startswith("step,x,y,pop,proj") or head.startswith("proj,"):
            if args.steps is not None:
                sys.exit("--steps is for spike and voltage files: weight files are compared over the steps both have")
            return compare_weights(args.hardware, args.simulation)
        return compare(args.hardware, args.simulation, args.steps)

    if args.cmd == "solo":
        try:
            solo = one_node(load_json(args.json))
        except ExperimentError as e:
            sys.exit(f"{args.json}: {e}")
        with open(args.out, "w") as f:
            json.dump(solo, f, indent=1)
            f.write("\n")
        print(f"{args.out}: {len(solo.get('populations', []))} population(s) on node (0,0) of a 1 x 1 tile")
        return 0

    if args.cmd in ("check", "encode", "sim"):
        exp = load_json(args.json)
        try:
            words = encode(exp)
        except ExperimentError as e:
            sys.exit(f"{args.json}: {e}")
        if args.cmd == "check":
            print(summary(exp, words))
        elif args.cmd == "sim":
            extra = ((["--inject", args.inject] if args.inject else []) + (["--traj", args.traj] if args.traj else [])
                     + (["--vcsv", args.vcsv] if args.vcsv else [])
                     + (["--wcsv", args.wcsv] if args.wcsv else []) + (["--weights", args.weights] if args.weights else []))
            if dt_ms_of(exp) != 1.0:            # (its report's seconds and Hz in model time)
                extra += ["--dt-ms", repr(dt_ms_of(exp))]
            run_sim(words, args.steps, args.out, args.psim, extra)
        elif args.hex:
            with open(args.out, "w") as f:
                f.writelines(f"{v:08x}\n" for v in words)
        else:
            with open(args.out, "wb") as f:
                f.write(struct.pack(f"<{len(words)}I", *words))
        return 0

    need_serial()
    if args.cmd == "ports":
        for info, b in find_nodes():
            psram = info.get("psram")
            print(f"{info['port']}: ({info['x']},{info['y']}) {'ROOT ' if info['root'] else ''}{info['serial']}"
                  + ("" if psram is None else f"  PSRAM {psram >> 20} MB" if psram else "  no PSRAM")
                  + ("  via the tile controller" if info.get("via_controller") else ""))
            b.close()
        if controller_ports() and other_ports():
            print("not asked, with a tile controller attached (--port names one): " + " ".join(other_ports()))
        return 0
    if args.cmd == "linksweep":
        return linksweep(args)
    if args.cmd == "sidesweep":
        return sidesweep(args)
    if args.cmd == "ctrl":
        cp = controller_ports()
        if not cp:
            sys.exit("no tile controller found")
        b = Node(cp[0])
        b.send(" ".join(["!" + args.words[0].lstrip("!")] + args.words[1:]) if args.words else "!ctrl")
        for r in b.lines(1.0):
            print(r)
        b.close()
        return 0
    if args.cmd == "send":
        line = " ".join(args.words)
        if not line.startswith("!"):
            line = "!" + line                      # zsh/bash treat ! in double quotes as history
        for info, b in find_nodes():
            b.send(line)
            reply = next(iter(b.lines(1.0)), "(no reply)")
            print(f"({info['x']},{info['y']}) {reply}")
            b.close()
        return 0
    if args.cmd == "record":
        nodes = find_nodes(args.port)
        record(nodes, args.seconds, args.out, vout=args.vcsv, quiet=args.norec)
        return 0

    if args.cmd in ("load", "run", "cartpole"):
        exp = load_json(args.json)
        try:
            words = encode(exp)
        except ExperimentError as e:
            sys.exit(f"{args.json}: {e}")
        print(summary(exp, words))
    if args.cmd in ("run", "cartpole") and (any("neurons" in pr for pr in exp.get("probes", [])) or
                                            any(isinstance(wp, dict) and "synapses" in wp for wp in exp.get("weight_probes", []))):
        sys.exit(f"{args.json}: this experiment records whole populations or projections, which the nodes keep in their PSRAM; "
                 f"psload records only what the nodes stream: run it with pspinn run")
    if args.cmd == "cartpole":
        if not encode_has_env(exp):
            sys.exit(f"{args.json}: no cart-pole environment in this experiment")
        check_psram(exp, None)
        nodes = find_nodes()
        for i, b in nodes:                           # only the root is needed; leave the rest closed
            if not i["root"]:
                b.close()
        return cartpole(args, words, [(i, b) for i, b in nodes if i["root"]])
    if args.cmd == "run":
        check_psram(exp, args.port)
        nodes = find_nodes(args.port)
        root = next((b for i, b in nodes if i["root"]), None)
        if root is None:
            sys.exit("no root node found")
        ctrl = None
        if args.inject:                               # open-loop replay through the tile controller (C5)
            ctrl = open_controller()
            send_inject_to_controller(ctrl, args.inject)
        do_load(root, words)
        if ctrl:
            r = root.ask(f"!start {args.delay}", ["@start"]).split()
            session, S = int(r[1]), int(r[2])
            print(ctrl.ask(f"!inj start {S}", ["@inj armed"])[1:])
            wait_nodes(root, ("running",), session, 5 + args.delay / 1000)
            print(f"session {session} running on every node from global step {S}")
        else:
            _, S = do_start(root, args.delay)
        record(nodes, args.seconds, args.out, start_step=S, vout=args.vcsv, quiet=args.norec, wout=args.wcsv)
        if args.weights:                              # every weight as the run left it: the run must be over
            root.ask("!stop", ["@stop"])
            time.sleep(0.5)
            print(f"{read_weights(nodes, args.weights)} weights that learn -> {args.weights}")
        return 0

    if args.cmd == "load":
        check_psram(exp, args.port)                  # every node must say it has PSRAM
    root = open_root(args)
    if args.cmd == "load":
        do_load(root, words)
        if args.start is not None:
            do_start(root, args.start)
    elif args.cmd == "start":
        do_start(root, args.delay)
    elif args.cmd == "stop":
        print(root.ask("!stop", ["@stop"]))
    elif args.cmd == "status":
        print_status(*status(root))
    return 0


if __name__ == "__main__":
    sys.exit(main())
