#!/bin/bash
# E35: what would make kicking pay (SIMULATION ONLY, owner 2026-12-04)?  The 23 empty f1tenth_racetracks laps of E34 with
#   cam90   a wider / longer camera: 90 deg horizontal (fov is the HALF angle), 8 m (D435 depth noise model kept)
#   cam360  an all-round 10 m ball sensor (upper bound on perception; line of sight still blocked by walls)
#   sol3    a solenoid kicker (kick_solenoid_dv 3.0: plunger adds 0.75-3 m/s, no run-up, the car keeps its speed)
# with simmax (dribble only, the control for each camera) and simmaxkick.  E34's e34_empty_simmax(kick) = stock camera.
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
CAR="--car max_accel=5 --car max_brake=5 --obs-range 8"
A=""; for f in maps/rt_*.yaml; do n=$(basename $f .yaml); A="$A rt${n#rt_}_lap0x0_s0"; done
CAM90="--cam fov_deg=45 --cam max_range=8"
CAM360="--cam fov_deg=180 --cam max_range=10"
run() { out=$1; shift; $PY -m ball_dribble.benchmark --scenarios $A $CAR --jobs 4 --quiet --traces --out results/$out "$@" > results/$out.log 2>&1; }
run e35_kick_sol3        --controller simmaxkick --set kick_solenoid_dv=3.0
run e35_kick_cam90       --controller simmaxkick $CAM90
run e35_kick_cam360      --controller simmaxkick $CAM360
run e35_kick_sol3_cam360 --controller simmaxkick --set kick_solenoid_dv=3.0 $CAM360
run e35_drib_cam90       --controller simmax $CAM90
run e35_drib_cam360      --controller simmax $CAM360
