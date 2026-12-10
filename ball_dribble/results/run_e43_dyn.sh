#!/bin/bash
# E43: moving obstacles with the V notch (owner request 2026-12-10: "how does dynamic obstacle avoidance perform"; test
# only, no fixes).  Car stack (scripts/sim_car_config.py: ball.yaml + car_obstacles.yaml + config/car_notch.yaml, 0.5 m/s,
# V notch, plant wheelbase 0.47 + VESC deadband), static AND moving obstacles on several tracks, two perceptions:
#   lidar = the real-car LiDAR detector (no obstacle velocity: what the car has)
#   ideal = the episode's range-limited obstacle perception (8 m) WITH obstacle velocities (what tracking would give)
# results/e43_dyn/<perc>.jsonl (+ <perc>/traces, <perc>/scenarios).  Summary: python3 results/e42sum.py results/e43_dyn --per-run
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
export JOBS=${JOBS:-4}
S=""
for i in 0 1 2 3 4 5 6 7; do S="$S levineclosed_lap5x2d3_s$i"; done      # Levine lap: 14 static + 3 crossing
for i in 0 1 2 3 4; do S="$S levine2nd_dynamic_s$i levine2nd_level5_s$i"; done   # Levine segments: crossing only / hardest level
for i in 0 1 2; do S="$S race2_lap3x1d2_s$i stf1aut_lap3x1d3_s$i"; done  # other tracks, full laps
for i in 0 1; do S="$S stwall1_lap3x1d3_s$i"; done
S="$S stspielberg_lap3x2d4_s0"                                            # 342 m lap
D=results/e43_dyn; mkdir -p $D
for P in lidar ideal; do
  echo "== $P $(date +%T)"
  PERC=$P OUT=$D/$P TMAX=${TMAX:-900} $PY scripts/sim_car_config.py "$P" "car_notch.yaml" $S > $D/$P.jsonl 2> $D/$P.err
done
echo "== done $(date +%T)"
