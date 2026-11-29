#!/bin/bash
# E25: kicking on the empty closed loop, 5 m/s cap, measured plant: dribble vs kick_mode + kick_commit (+-0.1 rad)
cd "$(dirname "$0")/.."
C="--set max_speed=5.0 --set mpc_max_speed=5.0 --set chase_speed=5.0 --set mpc_max_accel=3.0 --set mpc_max_brake=3.0 --set speed_up=2.0 --set chase_brake=2.0 --set kick_plan_ahead=40 --set profile_brake_scale=0.7 --set recover_reverse=true"
K="--set kick_mode=true --set kick_commit=true --set kick_heading_tol=0.1"
for H in 0.75 0.9; do
  python3 -m ball_dribble.benchmark --controller fast $C --set hold_margin=$H --scenarios levineclosed_lap0x0_s0 --out results/e25_drib_h$H --traces --jobs 1 --quiet > results/e25_drib_h$H.log 2>&1 &
  python3 -m ball_dribble.benchmark --controller fast $C $K --set hold_margin=$H --scenarios levineclosed_lap0x0_s0 --out results/e25_kick_h$H --traces --jobs 1 --quiet > results/e25_kick_h$H.log 2>&1 &
done
wait
