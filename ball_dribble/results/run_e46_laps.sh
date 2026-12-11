#!/bin/bash
# E46 (Bonus, SIMULATION ONLY): the 23 f1tenth_racetracks empty laps, dribble only (SIMMAX) vs the hybrid kick
# controller (SIMHYBRID), the car's limits as in E34/E35.
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
CAR="--car max_accel=5 --car max_brake=5 --obs-range 8"
A=""; for f in maps/rt_*.yaml; do n=$(basename $f .yaml); A="$A rt${n#rt_}_lap0x0_s0"; done
run() { out=$1; shift; $PY -m ball_dribble.benchmark --scenarios $A $CAR --jobs 4 --quiet --traces --out results/$out "$@" > results/$out.log 2>&1; }
[ -n "$SKIP_DRIB" ] || run e46_lap_simmax --controller simmax
run ${HYB_OUT:-e46_lap_simhybrid} --controller simhybrid "$@"
