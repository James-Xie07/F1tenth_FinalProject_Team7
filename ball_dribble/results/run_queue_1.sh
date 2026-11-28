#!/bin/bash
# Full-suite runs, one after another (3 workers each) so solve times are measured under the same load.
cd "$(dirname "$0")/.."
SUITE="--levels 0 1 2 3 4 5 --seeds 0-9 --families all --family-seeds 0-4 --jobs 3 --traces --quiet"
python3 -m ball_dribble.benchmark --controller improved $SUITE --out results/r2_improved_e10 > results/r2_improved_e10.log 2>&1
python3 -m ball_dribble.benchmark --controller baseline $SUITE --out results/baseline_v2 > results/baseline_v2.log 2>&1
python3 -m ball_dribble.benchmark --controller improved --set avoid_dp_order=2 $SUITE --out results/r3_improved_dp2 > results/r3_improved_dp2.log 2>&1
