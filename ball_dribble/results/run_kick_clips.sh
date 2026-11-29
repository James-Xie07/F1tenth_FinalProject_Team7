#!/bin/bash
# Kick clips with the measured plant: finish releases (levels 0/1, 2 m/s) and corner kicks on the empty loop (5 m/s cap).
cd "$(dirname "$0")/.."
S=""; for L in 0 1; do for s in 0 1 2 3 4; do S="$S levine2nd_level${L}_s$s"; done; done
F="--set max_speed=2.0 --set mpc_max_speed=2.0 --set chase_speed=2.0 --set hold_margin=0.9 --set recover_reverse=true --set track_walls=true"
K="--set kick_mode=true --set kick_commit=true --set kick_heading_tol=0.1 --set kick_pos_tol=0.25"
python3 -m ball_dribble.benchmark --controller fast $F --scenarios $S --out results/kick_clips_drib --traces --jobs 4 --quiet --t-max 60 > results/kick_clips_drib.log 2>&1
python3 -m ball_dribble.benchmark --controller fast $F $K --scenarios $S --out results/kick_clips_kick --traces --jobs 4 --quiet --t-max 60 > results/kick_clips_kick.log 2>&1
C="--set max_speed=5.0 --set mpc_max_speed=5.0 --set chase_speed=5.0 --set mpc_max_accel=3.0 --set mpc_max_brake=3.0 --set speed_up=2.0 --set chase_brake=2.0 --set kick_plan_ahead=40 --set profile_brake_scale=0.7 --set recover_reverse=true --set hold_margin=0.9 --set track_walls=true --set kick_mode=true --set kick_commit=true"
for V in "0.1 0.1" "0.05 0.0" "0.1 0.0"; do set -- $V
  python3 -m ball_dribble.benchmark --controller fast $C --set kick_heading_tol=$1 --set kick_pos_tol=$2 --scenarios levineclosed_lap0x0_s0 --out results/kick_clips_lap_h$1_p$2 --traces --jobs 1 --quiet --t-max 150 > results/kick_clips_lap_h$1_p$2.log 2>&1 &
done; wait
