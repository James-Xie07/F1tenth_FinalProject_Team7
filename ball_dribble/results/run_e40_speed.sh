#!/bin/bash
# E40 speed sweep with the car's own parameter stack (scripts/sim_car_config.py: ball.yaml + car_obstacles.yaml + extra,
# notch pusher, plant wheelbase 0.47 + VESC deadband 0.2, real-car LiDAR detector, ball in the scan), levineclosed,
# empty lap + 6 layouts with 5 long + 2 short obstacles.  One JSON line per episode in results/e40_speed/<name>.jsonl.
# Summary: python3 results/e40sum.py results/e40_speed
cd "$(dirname "$0")/.."
OUT=results/e40_speed; mkdir -p $OUT
export TMAX=${TMAX:-200} JOBS=${JOBS:-4}
SCN="levineclosed_lap0x0_s0 $(for s in 0 1 2 3 4 5; do echo -n "levineclosed_lap5x2_s$s "; done)"
run() { echo "== $1 ($2) $(date +%T)"; python3 scripts/sim_car_config.py "$1" "$2" $SCN > $OUT/$1.jsonl 2> $OUT/$1.err; }
run v05          "car_obstacles.yaml"
run car_lap      "car_lap.yaml"
run car_fast     "car_fast.yaml"
run car_fastest  "car_fastest.yaml"
run top20        "car_fastest.yaml,max_speed=2.0,mpc_max_speed=2.0,chase_speed=2.0"
run car_fast_nolat    "car_fast.yaml,profile_lat_tan=0"
run car_fastest_nolat "car_fastest.yaml,profile_lat_tan=0"
echo "== done $(date +%T)"
