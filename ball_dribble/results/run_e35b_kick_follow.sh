#!/bin/bash
# E35b: E35 found that most kicks fail because the car overtakes the ball after a wall bounce and then drives away from
# it (CHASE treats a ball behind as one a whole lap ahead).  kick_follow (opt-in) keeps the scoop behind the released
# ball and stops for a ball behind.  Also the recovery-reverse stop check fix (both E35 wall collisions).
# The 23 empty f1tenth_racetracks laps, as E34/E35.  SIMULATION ONLY.
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
while pgrep -f run_e36_ablation.sh > /dev/null; do sleep 30; done      # never two sweeps at once
CAR="--car max_accel=5 --car max_brake=5 --obs-range 8"
A=""; for f in maps/rt_*.yaml; do n=$(basename $f .yaml); A="$A rt${n#rt_}_lap0x0_s0"; done
CAM360="--cam fov_deg=180 --cam max_range=10"
run() { out=$1; shift; $PY -m ball_dribble.benchmark --scenarios $A $CAR --jobs 4 --quiet --traces --out results/$out "$@" > results/$out.log 2>&1; }
run e35b_drib                --controller simmax
run e35b_kick_follow         --controller simmaxkick --set kick_follow=true
run e35b_kick_follow_sol3    --controller simmaxkick --set kick_follow=true --set kick_solenoid_dv=3.0
run e35b_kick_follow_cam360  --controller simmaxkick --set kick_follow=true $CAM360
