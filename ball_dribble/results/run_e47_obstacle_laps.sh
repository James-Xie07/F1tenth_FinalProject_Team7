#!/bin/bash
# E47 (owner, 2026-12-11): the hybrid kick controller (simhybrid) on obstacle laps, SIMULATION ONLY.  The 8 E34 obstacle
# tracks with sparse static obstacles (lap3x1: up to 3 per long straight, 1 per short one), ideal obstacle perception with
# the 8 m range, the car's limits; dribble only (simmax) vs simhybrid at speed caps where dribbling finishes.
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
CAR="--car max_accel=5 --car max_brake=5 --obs-range 8"
A=""; for t in budapest hockenheim ims monza oschersleben silverstone spielberg zandvoort; do A="$A rt${t}_lap3x1_s0"; done
for V in ${CAPS:-2.0 3.0}; do
  S="--set max_speed=$V --set mpc_max_speed=$V --set chase_speed=$V"
  for c in simmax simhybrid; do
    $PY -m ball_dribble.benchmark --scenarios $A $CAR --jobs 4 --quiet --traces --controller $c $S \
        --out results/e47_obs_${c}_v$V > results/e47_obs_${c}_v$V.log 2>&1
  done
done
echo done
