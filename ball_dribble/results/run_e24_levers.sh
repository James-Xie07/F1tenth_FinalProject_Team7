#!/bin/bash
# E24: levers for obstacle laps with the measured plant at 1.5 m/s: obstacle range 8 m, hold_margin 0.9
cd "$(dirname "$0")/.."
L="levineclosed_lap5x2_s0 levineclosed_lap5x2_s1 levineclosed_lap5x2_s2 levineclosed_lap0x0_s0"
CS="--set max_speed=1.5 --set mpc_max_speed=1.5 --set chase_speed=1.6 --set profile_brake_scale=0.7"
python3 -m ball_dribble.benchmark --controller fast $CS --obs-range 8 --scenarios $L --out results/e24_r8 --traces --jobs 4 --quiet > results/e24_r8.log 2>&1
python3 -m ball_dribble.benchmark --controller fast $CS --set hold_margin=0.9 --scenarios $L --out results/e24_h09 --traces --jobs 4 --quiet > results/e24_h09.log 2>&1
python3 -m ball_dribble.benchmark --controller fast $CS --obs-range 8 --set hold_margin=0.9 --scenarios $L --out results/e24_r8_h09 --traces --jobs 4 --quiet > results/e24_r8_h09.log 2>&1
