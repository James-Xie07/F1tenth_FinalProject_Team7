#!/bin/bash
# E23: IMPROVED vs IMPROVED + safety_speed_aware + recover_reverse on a 24-scenario static dev set (measured plant, 19 deg camera)
cd "$(dirname "$0")/.."
S=""
for L in 1 2 3 4; do for s in 0 1 2; do S="$S levine2nd_level${L}_s$s"; done; done
for F in separation approach_angle between near_ball narrow near_target; do for s in 0 1; do S="$S levine2nd_${F}_s$s"; done; done
python3 -m ball_dribble.benchmark --controller improved --scenarios $S --out results/e23_dev_base --jobs 4 --quiet > results/e23_dev_base.log 2>&1
python3 -m ball_dribble.benchmark --controller improved --set safety_speed_aware=true --set recover_reverse=true --scenarios $S --out results/e23_dev_cand --jobs 4 --quiet > results/e23_dev_cand.log 2>&1
python3 -m ball_dribble.benchmark --controller improved --set recover_reverse=true --scenarios $S --out results/e23_dev_rec --jobs 4 --quiet > results/e23_dev_rec.log 2>&1
