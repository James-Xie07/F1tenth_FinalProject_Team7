#!/bin/bash
# E32: SpatialTrajoptRacing tracks (scripts/setup_trajopt_maps.py), simulation at the car's limits (SIMFAST), dribble only
# vs with kicking (SIMKICK); empty lap and a sparse obstacle lap per track; ideal obstacle perception, 8 m look-ahead.
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
MAPS=${MAPS:-"strace1 strace2 stoperngasse stlevineblocked stf1aut stwall1 stspielberg"}
S=""
for m in $MAPS; do S="$S ${m}_lap0x0_s0 ${m}_lap3x1_s0"; done
for c in simfast simkick; do
  $PY -m ball_dribble.benchmark --controller $c --scenarios $S --car max_accel=5 --car max_brake=5 --obs-range 8 \
     --t-max 400 --jobs 4 --quiet --traces --out results/e32_maps_$c > results/e32_maps_$c.log 2>&1
done
