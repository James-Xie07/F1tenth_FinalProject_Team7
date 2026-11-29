#!/bin/bash
cd "$(dirname "$0")/.."
L="levineclosed_lap5x2_s0 levineclosed_lap5x2_s1 levineclosed_lap5x2_s2 levineclosed_lap0x0_s0"
for V in 1.5 2.0; do
CS="--set max_speed=$V --set mpc_max_speed=$V --set chase_speed=$(python3 -c "print(max(1.6,$V))") --set profile_brake_scale=0.7 --set hold_margin=0.9 --obs-range 8"
python3 -m ball_dribble.benchmark --controller fast $CS --set profile_turn_scale=0.7 --scenarios $L --out results/e24_turn07_v$V --traces --jobs 4 --quiet > results/e24_turn07_v$V.log 2>&1
done
