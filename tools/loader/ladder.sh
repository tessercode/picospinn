#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
# Load ladder: the balanced E/I network at six activity levels (examples/load/ei_L1..6.json:
# same synapses, weaker inhibition and stronger drive each step). For each level: load, run
# and record 10 s on the nodes, compare spike for spike with the host simulation, and print
# each node's neural-core load. Simulation files ei_L<k>_sim.csv are made with psim if missing.
#   ./ladder.sh            all levels
#   ./ladder.sh 3 4        just L3 and L4
cd "$(dirname "$0")"
levels=${*:-1 2 3 4 5 6 7 8 9}
for k in $levels; do
    echo "===== L$k: $(python3 -c "import json;e=json.load(open('examples/load/ei_L$k.json'));print(e['_comment'].split('Generated')[0])")"
    [ -f ei_L${k}_sim.csv ] || python3 psload.py sim examples/load/ei_L$k.json --steps 15000 -o ei_L${k}_sim.csv | grep -E "network|busiest"
    python3 psload.py run examples/load/ei_L$k.json --seconds 10 -o ei_L${k}_hw.csv | grep -v "^  node\|^experiment"
    python3 psload.py compare ei_L${k}_hw.csv ei_L${k}_sim.csv
done
