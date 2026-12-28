#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""Write Book 3's experiment files (notebook/book3/NN-topic/*.json) from the scripts that build them.

    python3 tools/worlds/make.py          writes them
    python3 tools/worlds/make.py --check  says if a file is not what its script gives today

Studio's library, the golden tests and the check of the book's quoted numbers read the
files; the scripts (basics.py, bug.py, paddle.py, pole.py, digits.py) are where each experiment
is described and can be tried with other numbers.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BOOK = os.path.normpath(os.path.join(HERE, "..", "..", "notebook", "book3"))
sys.path.insert(0, HERE)
import basics  # noqa: E402
import bug  # noqa: E402
import digits  # noqa: E402
import paddle  # noqa: E402
import pole  # noqa: E402

# what the paddle game is played with in the book: a ball fast enough that a paddle that knows nothing misses
# most; and, told only where things are, a slower one
PADDLE = dict(fall=600, a_plus=0.0005, drift=0.0003, gain=0.3)
# the same fast ball seen by an eye that moves with the paddle; and, to show what the eye is for, by two maps
# of the strip (where the ball is, where the paddle is), from which this network cannot learn to catch it
FAST = dict(fall=600, drift=0.0003, a_plus=0.002, gain=1.0)
EYE = dict(eye=16, wmax=0.6, noise=0, **FAST)
PLACES = dict(places=True, n=8, **FAST)


def reflex():
    """Topic 3 is the cart and pole as tools/cartpole/make_cartpole.py wired them, by hand."""
    e = json.load(open(os.path.join(HERE, "..", "cartpole", "cartpole_signed.json")))
    e.pop("_comment", None)
    return {"id": 606, "_about": "A cart on a track with a pole hinged on top, and a network wired by hand to keep the pole up. Eight "
                                 "populations say how far the pole leans and how fast it is falling, where the cart is and how fast it "
                                 "moves, one for each direction of each. Each pushes the cart the way that mends what it reports.",
            **{k: v for k, v in e.items() if k != "id"}}


def files():
    """topic/name -> (experiment, the step learning stops at or 0, steps to run it for)."""
    return {
        "01-encodings/encodings": (basics.encodings(), 0, 9000),
        "02-action/action": (basics.action(), 0, 7000),
        "03-reflex/reflex": (reflex(), 0, 60000),
        "04-bug/bug": (bug.wired(1), 0, 60000),
        "05-bug-learns/bug_learns": (bug.learner(1, a_plus=0.005), 55000, 60000),
        "05-bug-learns/bug_shy": (bug.shy(1, a_plus=0.005), 230000, 240000),
        "06-gait/walk": (basics.gait("walk"), 0, 4000),
        "06-gait/trot": (basics.gait("trot"), 0, 4000),
        "06-gait/bound": (basics.gait("bound"), 0, 4000),
        "07-digits/digits": (digits.reader(1)[0], 0, 110000),
        "07-digits/digits_moved": (digits.reader(1, wander=1)[0], 0, 110000),
        "07-digits/digits_two": (digits.reader(1, wander=1, per=2, shows=800)[0], 0, 190000),
        "08-paddle/paddle": (paddle.game(1, **PADDLE), 115000, 120000),
        "08-paddle/paddle_eye": (paddle.game(1, **EYE), 145000, 150000),
        "08-paddle/paddle_places": (paddle.game(1, **PLACES), 145000, 150000),
        "09-pole/pole_lean": (pole.pole(1, cap=60000), 170000, 180000),
        "09-pole/pole_learns": (pole.pole(1, follow=(1, 0.5, 0.5), cap=60000), 170000, 180000),
    }


def text(e, until):
    if until:
        e["learning"] = {"until": until}
    for p in e.get("world", {}).get("pictures", []):     # (where it lies is the script's business)
        p.pop("where", None)
    # one picture, population or projection to a line: the files are read by people too
    out = json.dumps(e, indent=1)
    for key in ("pictures", "populations", "external_populations", "projections", "stimuli"):
        if isinstance(e.get(key) or e.get("world", {}).get(key), list):
            items = e.get(key) or e["world"][key]
            block = json.dumps(items, indent=1)
            block = "\n".join(("  " if key == "pictures" else " ") + line for line in block.split("\n"))
            out = out.replace(block.lstrip(), "[\n" + ",\n".join("  " + json.dumps(i) for i in items) + "\n ]")
    return out + "\n"


if __name__ == "__main__":
    wrong = 0
    for name, (e, until, steps) in files().items():
        path = os.path.join(BOOK, name + ".json")
        t = text(e, until)
        assert json.loads(t) == json.loads(json.dumps(e)), name
        if "--check" in sys.argv:
            if not os.path.exists(path) or open(path).read() != t:
                print(f"notebook/book3/{name}.json is not what its script gives: run tools/worlds/make.py")
                wrong += 1
        else:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            open(path, "w").write(t)
            print(f"{name}.json  {len(t) // 1024 + 1} KB, {steps} steps")
    sys.exit(1 if wrong else 0)
