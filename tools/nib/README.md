<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# NIB tools (docs/24)

Until there is a NIB board, the host stands in for it.

- `fake.py`: runs a live-world experiment on the tile and sends it a scripted event list over
  USB (`!nib ev`), then replays the controller's log in psim and compares spike for spike (I2).
  `--sim` does the same in psim alone.
- `livelog.py`: reads the controller's `@ev` / `@out` / `@outn` lines and writes a psim `--inject` file.
- `example_live.json`, `example_events.csv`: the smallest live world (two channels, two outputs)
  and a schedule for it (a sweep on channel 0 every 50 steps, a beat on channel 1 every 500).

```
python3 tools/nib/fake.py tools/nib/example_live.json tools/nib/example_events.csv --sim
python3 tools/nib/fake.py tools/nib/example_live.json tools/nib/example_events.csv   # on the tile
```

On the tile, events arrive a few steps after they are due, with USB's jitter; the report gives
the spread. The replay must still be identical, because the log has the steps they went in at.
`firmware/tests/test_ctrl_live.py` (ctest `ctrl_live`) checks the same chain in psim (I1).
