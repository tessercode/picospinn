# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""Golden outputs: every example experiment, encoded and run in psim, must give exactly the
bytes recorded in studio/testdata/golden/.

    python3 psim_golden.py PSIM            check (ctest runs this)
    python3 psim_golden.py PSIM --update   record again, after a deliberate change

Two things are held fixed:
  blobs/NAME.bin   what psload.encode() writes for each experiment. The Rust encoder in
                   studio/crates/ps-core is tested against the same files.
  psim.json        SHA-256 of psim's stdout and of every file it writes (spikes, voltages,
                   cart-pole trajectories, weights that learn), for each experiment and option set.
"""
import glob
import hashlib
import json
import os
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
GOLD = os.path.join(ROOT, "studio", "testdata", "golden")
sys.path.insert(0, os.path.join(ROOT, "tools", "loader"))
import psload  # noqa: E402

CORPUS = ("tools/loader/examples/**/*.json", "tools/cartpole/*.json", "notebook/book1/[0-9]*/*.json", "notebook/book2/[0-9]*/*.json",
          "notebook/book3/[0-9]*/*.json")
INJECT = {"tools/loader/examples/replay.json": "tools/loader/examples/replay_spikes.csv",
          "tools/loader/examples/jingle_bells.json": "tools/loader/examples/jingle_bells_score.csv",
          "notebook/book2/08-receptive-fields/fields.json": "notebook/book2/08-receptive-fields/pixels.csv"}


def corpus():
    """Every experiment file, as a path relative to the repository, sorted."""
    out = []
    for pat in CORPUS:
        out += glob.glob(os.path.join(ROOT, pat), recursive=True)
    return sorted(os.path.relpath(p, ROOT).replace(os.sep, "/") for p in out)


def name_of(rel):
    return rel[:-len(".json")].replace("/", "__")


def sha(data):
    return hashlib.sha256(data).hexdigest()


def run(psim, blob, steps, d, extra, outputs):
    """Run psim; return {"stdout": sha, output name: sha, ...}."""
    args = [psim, blob, str(steps)]
    paths = {}
    for o in outputs:
        paths[o] = os.path.join(d, o + ".csv")
    args.append(paths["spikes"])
    for o, flag in (("volts", "--vcsv"), ("traj", "--traj"), ("traj_raw", "--traj-raw"), ("wprobes", "--wcsv"), ("weights", "--weights"), ("trials", "--trials"), ("world", "--world")):
        if o in paths:
            args += [flag, paths[o]]
    r = subprocess.run(args + extra, capture_output=True)
    if r.returncode:
        raise RuntimeError(f"psim failed ({r.returncode}): {r.stderr.decode(errors='replace').strip()}")
    res = {"stdout": sha(r.stdout)}
    for o, p in paths.items():
        with open(p, "rb") as f:
            res[o] = sha(f.read())
    return res


def world_cases(psim, rel, blob_path, d, exp):
    """An experiment with a world: what the world says of itself and how its episodes end are outputs too,
    and the controller's own code must give the same spikes and the same weights as the built-in loop."""
    steps = 12000
    learns = any("plasticity" in j for j in exp.get("projections", []))
    outs = ["spikes", "volts", "world"] + (["traj_raw"] if exp["world"]["type"] == "cartpole" else []) + (["weights"] if learns else [])
    res = {"steps": steps, "run": run(psim, blob_path, steps, d, [], outs)}
    res["ctrl_env"] = run(psim, blob_path, steps, d, ["--ctrl-env"], outs)
    # (the controller's account of the world stops a step or two short of the built-in loop's)
    differ = [k for k in ("spikes", "volts", "weights") if k in outs and res["ctrl_env"][k] != res["run"][k]]
    if differ:
        raise RuntimeError(f"{rel}: the controller's code and the built-in world differ in {differ}")
    return res


def cases(psim, rel, blob_path, d):
    """The option sets run for one experiment: name -> hashes."""
    with open(os.path.join(ROOT, rel)) as f:
        exp = json.load(f)
    if exp.get("world"):
        return world_cases(psim, rel, blob_path, d, exp)
    kind = (exp.get("environment") or {}).get("type")
    env = kind == "cartpole"
    trials = kind == "trials"                   # cues, choices and rewards: how each trial ended is an output too
    steps = 5000 if env or trials else 2000
    extra = ["--inject", os.path.join(ROOT, INJECT[rel])] if rel in INJECT else []
    learns = any("plasticity" in j for j in exp.get("projections", []))     # then also the weight probes and the final weights
    outs = ["spikes", "volts"] + (["traj", "traj_raw"] if env else []) + (["wprobes", "weights"] if learns else []) + (["trials"] if trials else [])
    res = {"steps": steps, "run": run(psim, blob_path, steps, d, extra, outs)}
    if learns:                                  # the weights in a second pool, as on a node with PSRAM: nothing may change
        pool = run(psim, blob_path, steps, d, extra + ["--syn-pool"], outs)
        differ = [k for k in pool if k != "stdout" and pool[k] != res["run"][k]]
        if differ:
            raise RuntimeError(f"{rel}: with the weights in a second pool, {differ} differ")
    if env:
        res["ctrl_env"] = run(psim, blob_path, steps, d, ["--ctrl-env"], ["spikes", "volts", "traj_raw"])
    if trials:                                  # the controller's own code runs the trials: the same, to the last weight
        res["ctrl_env"] = run(psim, blob_path, steps, d, ["--ctrl-env"], ["spikes", "volts", "wprobes", "weights", "trials"])
        same = [k for k in res["ctrl_env"] if k != "stdout" and res["ctrl_env"][k] != res["run"][k]]
        if same:
            raise RuntimeError(f"{rel}: the controller's code and the built-in trials differ in {same}")
    return res


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    psim, update = sys.argv[1], "--update" in sys.argv[2:]
    index_path = os.path.join(GOLD, "psim.json")
    blob_dir = os.path.join(GOLD, "blobs")
    if update:
        os.makedirs(blob_dir, exist_ok=True)
        gold = {}
    else:
        with open(index_path) as f:
            gold = json.load(f)
    fails = 0
    files = corpus()
    with tempfile.TemporaryDirectory() as d:
        for rel in files:
            with open(os.path.join(ROOT, rel)) as f:
                words = psload.encode(json.load(f))
            data = struct.pack(f"<{len(words)}I", *words)
            blob_path = os.path.join(blob_dir, name_of(rel) + ".bin")
            if update:
                with open(blob_path, "wb") as f:
                    f.write(data)
            else:
                try:
                    with open(blob_path, "rb") as f:
                        same = f.read() == data
                except FileNotFoundError:
                    same = False
                if not same:
                    print(f"FAIL {rel}: psload.encode() no longer gives the golden blob")
                    fails += 1
                    continue
            tmp = os.path.join(d, "b.bin")
            with open(tmp, "wb") as f:
                f.write(data)
            got = cases(psim, rel, tmp, d)
            if update:
                gold[rel] = got
            elif gold.get(rel) != got:
                want = gold.get(rel) or {}
                diff = [f"{c}.{k}" for c in ("run", "ctrl_env") for k in (got.get(c) or {})
                        if (want.get(c) or {}).get(k) != got[c][k]]
                print(f"FAIL {rel}: differs in {', '.join(diff) or 'the list of cases'}")
                fails += 1
    if update:
        for stale in set(os.listdir(blob_dir)) - {name_of(r) + ".bin" for r in files}:
            os.remove(os.path.join(blob_dir, stale))
        with open(index_path, "w") as f:
            json.dump(gold, f, indent=1, sort_keys=True)
            f.write("\n")
        print(f"recorded {len(files)} experiments in {os.path.relpath(GOLD, ROOT)}")
        return 0
    missing = set(gold) - set(files)
    for rel in sorted(missing):
        print(f"FAIL {rel}: in the golden index but no longer in the repository")
    fails += len(missing)
    print(f"{len(files) - fails if fails <= len(files) else 0} of {len(files)} experiments match" if fails
          else f"ok: {len(files)} experiments, blobs and psim output identical")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
