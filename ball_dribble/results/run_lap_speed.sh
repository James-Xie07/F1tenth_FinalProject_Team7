#!/bin/bash
# E24: lap time vs speed cap with the measured plant (FAST, dribble only, ideal perception), closed 4-lap set.
cd "$(dirname "$0")/.."
L="levineclosed_lap0x0_s0 levineclosed_lap5x2_s0 levineclosed_lap5x2_s1 levineclosed_lap5x2_s2"
for V in 1.5 2.0 3.0 5.0; do
  CS="--set max_speed=$V --set mpc_max_speed=$V --set chase_speed=$(python3 -c "print(max(1.6,$V))") --set profile_brake_scale=0.7"
  if [ "$V" = "3.0" ] || [ "$V" = "5.0" ]; then CS="$CS --set mpc_max_accel=3.0 --set mpc_max_brake=3.0 --set speed_up=2.0 --set chase_brake=2.0"; fi
  python3 -m ball_dribble.benchmark --controller fast $CS --scenarios $L --out results/lapv_v$V --traces --jobs 4 --quiet > results/lapv_v$V.log 2>&1
done
CS="--set max_speed=2.0 --set mpc_max_speed=2.0 --set chase_speed=2.0 --set profile_brake_scale=0.7 --set recover_reverse=true"
python3 -m ball_dribble.benchmark --controller fast $CS --scenarios $L --out results/lapv_v2.0_rec --traces --jobs 4 --quiet > results/lapv_v2.0_rec.log 2>&1
