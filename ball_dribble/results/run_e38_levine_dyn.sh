#!/bin/bash
# E38: full closed Levine laps with static + moving obstacles (lap5x2d3 s0-s7), the deployed controller (LAP, 0.8 m/s),
# once with the real-car LiDAR detector and once with ideal obstacle perception (8 m, velocities known). Clip 50 = ideal s7.
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
S=""; for i in 0 1 2 3 4 5 6 7; do S="$S levineclosed_lap5x2d3_s$i"; done
V="--set max_speed=0.8 --set mpc_max_speed=0.8 --set chase_speed=0.9"
$PY -m ball_dribble.benchmark --scenarios $S --perception lidar --lidar-det car $V --controller lap --t-max 250 --jobs 4 \
    --quiet --traces --out results/e38_levine_dyn > results/e38_levine_dyn.log 2>&1
$PY -m ball_dribble.benchmark --scenarios $S --perception ideal --obs-range 8 $V --controller lap --t-max 250 --jobs 4 \
    --quiet --traces --out results/e38_levine_dyn_ideal > results/e38_levine_dyn_ideal.log 2>&1
$PY scripts/make_football_video.py results/e38_levine_dyn_ideal levineclosed_lap5x2d3_s7 \
    ../videos/50_football_full_levine_lap_static_and_moving_defenders.gif --t0 0 --speedup 4 --minimap --hold 2.5 \
    --title "Full Levine lap: 14 static + 3 moving defenders, 0 contacts"
