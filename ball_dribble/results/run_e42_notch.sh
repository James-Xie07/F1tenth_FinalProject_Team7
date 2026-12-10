#!/bin/bash
# E42: the headline benchmarks again with the REAL pusher (V notch) and the car's own yaml stack (scripts/sim_car_config.py:
# ball.yaml + car_obstacles.yaml + extra, plant wheelbase 0.47 + VESC deadband 0.2, real-car LiDAR detector, ball in the scan).
#  A. Ablation at 0.5 m/s on the closed Levine loop (empty lap + lap5x2 s0-s5) with config/car_notch.yaml (car_obstacles +
#     the E41 set: obs_zone_speed, plan_rejoin, mpc_lag_comp), one component removed at a time; the E41 set itself was
#     built up one option at a time on the same laps (EXPERIMENT_LOG E41).  results/e42_abl/<variant>.jsonl (+ traces)
#  B. The 115-scenario Levine suite (E10 / r3_final set) at 0.5 m/s: car_notch.yaml vs the original controller.
#     results/e42_suite/<variant>.jsonl
# Summary: python3 results/e42sum.py results/e42_abl ; python3 results/e42sum.py results/e42_suite
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
while pgrep -f "run_e40_speed.sh|run_e41_regression.sh|devq[345].sh" > /dev/null; do sleep 30; done      # never two sweeps at once
export JOBS=${JOBS:-4}
LAPS="levineclosed_lap0x0_s0"; for i in 0 1 2 3 4 5; do LAPS="$LAPS levineclosed_lap5x2_s$i"; done
A=results/e42_abl; mkdir -p $A
abl() { echo "== A $1 $(date +%T)"; OUT=$A/$1 TMAX=200 $PY scripts/sim_car_config.py "$1" "$2" $LAPS > $A/$1.jsonl 2> $A/$1.err; }
abl full          "car_notch.yaml"
abl baseline      "BASELINE,min_drive_speed=0.3"
abl no_planner    "car_notch.yaml,ablate_planner=true"
abl no_safety     "car_notch.yaml,ablate_safety_filter=true"
abl no_ballhold   "car_notch.yaml,mpc_ball_hold=false"
abl no_lattan     "car_notch.yaml,profile_lat_tan=0"
abl yaw_from_hold "car_notch.yaml,mpc_yaw_rate_max=0"
B=results/e42_suite; mkdir -p $B
SUITE=$(ls results/r3_final/scenarios | sed 's/\.json$//' | tr '\n' ' ')
suite() { echo "== B $1 $(date +%T)"; OUT=$B/$1 TMAX=${3:-120} $PY scripts/sim_car_config.py "$1" "$2" $SUITE > $B/$1.jsonl 2> $B/$1.err; }
suite ours        "car_notch.yaml"
suite baseline    "BASELINE,min_drive_speed=0.3"
echo "== done $(date +%T)"
