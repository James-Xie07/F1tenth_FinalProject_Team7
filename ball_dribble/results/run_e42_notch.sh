#!/bin/bash
# E42: the headline benchmarks again with the REAL pusher (V notch) and the car's own yaml stack (scripts/sim_car_config.py:
# ball.yaml + car_obstacles.yaml + extra, plant wheelbase 0.47 + VESC deadband 0.2, real-car LiDAR detector, ball in the scan).
#  A. E36 ablation (closed Levine: empty lap + lap5x2 s0-s9) with config/car_lap.yaml (0.8 m/s), plus the real-car fixes
#     of E39/E40 removed one at a time.  results/e42_abl/<variant>.jsonl (+ traces in results/e42_abl/<variant>/)
#  B. The 115-scenario Levine suite (E10 / r3_final set) at 0.5 m/s (car_obstacles.yaml): ours vs the original controller.
#     results/e42_suite/<variant>.jsonl
# Summary: python3 results/e42sum.py results/e42_abl ; python3 results/e42sum.py results/e42_suite
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
while pgrep -f "run_e40_speed.sh|run_e41_regression.sh" > /dev/null; do sleep 30; done      # never two sweeps at once
export JOBS=${JOBS:-4}
LAPS="levineclosed_lap0x0_s0"; for i in 0 1 2 3 4 5 6 7 8 9; do LAPS="$LAPS levineclosed_lap5x2_s$i"; done
A=results/e42_abl; mkdir -p $A
abl() { echo "== A $1 $(date +%T)"; OUT=$A/$1 TMAX=200 $PY scripts/sim_car_config.py "$1" "$2" $LAPS > $A/$1.jsonl 2> $A/$1.err; }
abl full          "car_lap.yaml"
abl baseline      "BASELINE,min_drive_speed=0.3"
abl no_planner    "car_lap.yaml,ablate_planner=true"
abl no_safety     "car_lap.yaml,ablate_safety_filter=true"
abl no_ballhold   "car_lap.yaml,mpc_ball_hold=false"
abl stanley       "car_lap.yaml,push_controller=stanley"
abl no_lattan     "car_lap.yaml,profile_lat_tan=0"
abl vmin06        "car_lap.yaml,v_min=0.6"
abl no_yawlimit   "car_lap.yaml,mpc_yaw_rate_max=0"
abl no_seatcam    "car_lap.yaml,seat_from_camera=0"
abl no_heldbox    "car_lap.yaml,held_box_only=false,held_x_ahead=0.25,held_half_width=0.20,held_keep_x_ahead=0,held_keep_half_width=0"
abl no_approach   "car_lap.yaml,approach_reachable=false,approach_max_angle=0"
B=results/e42_suite; mkdir -p $B
SUITE=$(ls results/r3_final/scenarios | sed 's/\.json$//' | tr '\n' ' ')
suite() { echo "== B $1 $(date +%T)"; OUT=$B/$1 TMAX=${3:-120} $PY scripts/sim_car_config.py "$1" "$2" $SUITE > $B/$1.jsonl 2> $B/$1.err; }
suite ours        "car_obstacles.yaml"
suite baseline    "BASELINE,min_drive_speed=0.3"
echo "== done $(date +%T)"
