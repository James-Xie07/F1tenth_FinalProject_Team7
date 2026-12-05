#!/bin/bash
# E36: ablation of the deployed method (config/car_lap.yaml = benchmark LAP at 0.8 m/s with the real-car LiDAR detector)
# on the closed Levine loop: the empty lap + 10 sparse obstacle laps (lap5x2 s0-s9; s6-s9 never used in development).
# One component removed per run; "baseline" = the original controller (no obstacle handling; it keeps its own 0.5 m/s).
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
while pgrep -f run_e35_kick_aids.sh > /dev/null; do sleep 30; done      # never two sweeps at once
S="levineclosed_lap0x0_s0"; for i in 0 1 2 3 4 5 6 7 8 9; do S="$S levineclosed_lap5x2_s$i"; done
V="--set max_speed=0.8 --set mpc_max_speed=0.8 --set chase_speed=0.9"
run() { out=$1; shift; $PY -m ball_dribble.benchmark --scenarios $S --perception lidar --lidar-det car $V --t-max 200 \
        --jobs 4 --quiet --traces --out results/$out "$@" > results/$out.log 2>&1; }
run e36_full          --controller lap
run e36_baseline      --controller baseline
run e36_no_planner    --controller lap --set ablate_planner=true
run e36_no_safety     --controller lap --set ablate_safety_filter=true
run e36_no_ballhold   --controller lap --set mpc_ball_hold=false
run e36_no_lagcomp    --controller lap --set mpc_lag_comp=false
run e36_stanley       --controller lap --set push_controller='"stanley"'
run e36_lidar4m       --controller lap --lidar-det max_range=4
run e36_no_unstick    --controller lap --set unstick_time=0
run e36_no_reserve    --controller lap --set profile_brake_scale=1.0 --set hold_margin=1.0
