<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# Cart-pole on the tile — host tools

The reference closed-loop application for Phase 1.5 (`docs/08-tile-controller.md` §7). The cart and
pole are simulated in fixed point (`firmware/src/core/cartpole.c`). In `psim` the same code runs in
the loop with the spiking network, and on the hardware the tile controller will run it.

| File | What it does |
|---|---|
| `make_cartpole.py` | writes an experiment: 4 external input populations (one per state variable, one per node) → push-left on (0,0) and push-right on (1,0) |
| `search.py sweep` | robustness: how many random gain sets balance, for each encoding |
| `search.py tune --scheme S` | evolution strategy on the 4 gains + bias weight; validates on 10 new seeds × 60 s; writes `cartpole_S.json` |
| `cartpole_gauss.json`, `cartpole_signed.json` | tuned experiments, one per encoding |

Run one, with the trajectory:

```
python3 ../loader/psload.py sim cartpole_signed.json --steps 60000 --traj traj.csv -o spikes.csv
```

The last line of the output says whether the pole stayed up. `traj.csv` has x, ẋ, θ, θ̇ and the force
for every 1 ms step. In `spikes.csv`, external (input) populations show as `pop | 128`.

Needs the host build: `cmake -S firmware/tests -B build-tests && cmake --build build-tests`.
