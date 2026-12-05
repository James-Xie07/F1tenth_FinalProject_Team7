#!/bin/bash
# E35c: the 360 deg sensor runs of E35 / E35b were dominated by a look-reverse deadlock (the reverse ended as soon as
# the ball was detected, which an all-round sensor does with the ball still behind the car; CHASE then re-started it
# every tick). Fixed: the look-reverse also needs the ball ahead of the camera (a no-op for forward cameras).
# Re-run of the two 360 deg kick sweeps.  The 23 empty f1tenth_racetracks laps.  SIMULATION ONLY.
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
CAR="--car max_accel=5 --car max_brake=5 --obs-range 8"
A=""; for f in maps/rt_*.yaml; do n=$(basename $f .yaml); A="$A rt${n#rt_}_lap0x0_s0"; done
CAM360="--cam fov_deg=180 --cam max_range=10"
run() { out=$1; shift; $PY -m ball_dribble.benchmark --scenarios $A $CAR --jobs 4 --quiet --traces --out results/$out "$@" > results/$out.log 2>&1; }
run e35c_kick_cam360         --controller simmaxkick $CAM360
run e35c_kick_follow_cam360  --controller simmaxkick --set kick_follow=true $CAM360
