#!/bin/bash
# Closed-loop laps with the FAST preset (E16), dribble only, 1.0 / 1.5 / 2.0 m/s: ideal perception, and LiDAR perception
# with the reduced planner / MPC margins (the LiDAR circles are already inflated).
cd "$(dirname "$0")/.."
L="levineclosed_lap0x0_s0 levineclosed_lap5x2_s0 levineclosed_lap5x2_s1 levineclosed_lap5x2_s2"
for V in 1.0 1.5 2.0; do
  CS="--set max_speed=$V --set mpc_max_speed=$V --set chase_speed=$(python3 -c "print(max(1.6,$V))")"
  python3 -m ball_dribble.benchmark --controller fast $CS --scenarios $L --out results/lapf_ideal_v$V --traces --jobs 4 --quiet > results/lapf_ideal_v$V.log 2>&1
  python3 -m ball_dribble.benchmark --controller fast $CS --set avoid_margin=0.02 --set mpc_obs_margin=0.01 --perception lidar \
    --scenarios $L --out results/lapf_lidar_v$V --traces --jobs 4 --quiet > results/lapf_lidar_v$V.log 2>&1
done
