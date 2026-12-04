#!/bin/bash
# E33: kicking + finish release (kick_target) on the Levine lap set at the validated 0.8 m/s (compare e31_lap_v0.8/0.8b)
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
S="levineclosed_lap0x0_s0 levineclosed_lap5x2_s0 levineclosed_lap5x2_s1 levineclosed_lap5x2_s2 levineclosed_lap5x2_s3 levineclosed_lap5x2_s4 levineclosed_lap5x2_s5"
$PY -m ball_dribble.benchmark --controller lap --scenarios $S --perception lidar --lidar-det car \
   --set max_speed=0.8 --set mpc_max_speed=0.8 --set chase_speed=0.9 \
   --set kick_mode=true --set kick_commit=true --set track_walls=true --set kick_pos_tol=0.25 --set recover_reverse=true \
   --t-max 200 --jobs 4 --quiet --traces --out results/e33_kick_v0.8 > results/e33_kick_v0.8.log 2>&1
