#!/bin/bash
# Hybrid dribble/kick vs dribble-only on closed-loop laps, FAST preset, 1.5 and 2 m/s, simulated ball rolling
# deceleration 0.35 (current placeholder) and 0.20 (a freer-rolling ball).
cd "$(dirname "$0")/.."
L="levineclosed_lap0x0_s0 levineclosed_lap5x2_s0 levineclosed_lap5x2_s1 levineclosed_lap5x2_s2"
for V in 1.5 2.0; do
  for R in 0.35 0.2; do
    for K in false true; do
      python3 -m ball_dribble.benchmark --controller fast --set max_speed=$V --set mpc_max_speed=$V --set chase_speed=$V \
        --set ball_roll_decel=$R --sim-roll-decel $R --set kick_mode=$K --scenarios $L --out results/lapk_k${K}_r${R}_v$V \
        --traces --jobs 4 --quiet > results/lapk_k${K}_r${R}_v$V.log 2>&1
    done
  done
done
