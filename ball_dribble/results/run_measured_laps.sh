#!/bin/bash
# E21: closed-lap set (FAST, dribble only) with the real-car measured values (ball roll 0.187 true / 0.15 controller,
# e_wall 0.563, tangential 0.598, wheelbase 0.33, scoop apex 0.52).  Same cells as run_fast_laps.sh (E16b).
cd "$(dirname "$0")/.."
L="levineclosed_lap0x0_s0 levineclosed_lap5x2_s0 levineclosed_lap5x2_s1 levineclosed_lap5x2_s2"
python3 -m ball_dribble.benchmark --controller fast --legacy --scenarios levineclosed_lap5x2_s0 --out results/lapm_legacy_check \
  --jobs 1 --quiet > results/lapm_legacy_check.log 2>&1 &
for V in 1.0 1.5 2.0; do
  CS="--set max_speed=$V --set mpc_max_speed=$V --set chase_speed=$(python3 -c "print(max(1.6,$V))")"
  python3 -m ball_dribble.benchmark --controller fast $CS --scenarios $L --out results/lapm_ideal_v$V --traces --jobs 4 --quiet > results/lapm_ideal_v$V.log 2>&1
  python3 -m ball_dribble.benchmark --controller fast $CS --set avoid_margin=0.02 --set mpc_obs_margin=0.01 --perception lidar \
    --scenarios $L --out results/lapm_lidar_v$V --traces --jobs 4 --quiet > results/lapm_lidar_v$V.log 2>&1
done
wait
