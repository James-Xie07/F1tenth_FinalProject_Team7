#!/bin/bash
# E47: final regression check after E46 (kicking, all opt-in): the car's yaml stack and the benchmark presets must give
# exactly the E45 results.  Car stack (scripts/sim_car_config.py): car_obstacles.yaml (= E45 abl/full, speed/v05) and
# car_fast.yaml (= E45 speed/car_fast), 7 laps each; presets: E45 part D (ideal_l03, e31set, e38set).
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
export JOBS=${JOBS:-4}
LAPS="levineclosed_lap0x0_s0"; for i in 0 1 2 3 4 5; do LAPS="$LAPS levineclosed_lap5x2_s$i"; done
R=results/e47_final_check; mkdir -p $R
OUT=$R/full TMAX=200 $PY scripts/sim_car_config.py full "car_obstacles.yaml" $LAPS > $R/full.jsonl 2> $R/full.err
OUT=$R/car_fast TMAX=200 $PY scripts/sim_car_config.py car_fast "car_fast.yaml" $LAPS > $R/car_fast.jsonl 2> $R/car_fast.err
D=$PWD/$R/reg; mkdir -p $D
L31="levineclosed_lap0x0_s0"; for i in 0 1 2 3 4 5; do L31="$L31 levineclosed_lap5x2_s$i"; done
L38=""; for i in 0 1 2 3 4 5 6 7; do L38="$L38 levineclosed_lap5x2d3_s$i"; done
V="--set max_speed=0.8 --set mpc_max_speed=0.8 --set chase_speed=0.9"
$PY -m ball_dribble.benchmark --controller improved --levels 0 1 2 3 --seeds 0-2 --jobs 4 --quiet --out $D/ideal_l03 > $D/ideal.log 2>&1
$PY -m ball_dribble.benchmark --controller lap --scenarios $L31 --perception lidar --lidar-det car $V --t-max 200 --jobs 4 --quiet --out $D/e31set > $D/e31.log 2>&1
$PY -m ball_dribble.benchmark --controller lap --scenarios $L38 --perception lidar --lidar-det car $V --t-max 250 --jobs 4 --quiet --out $D/e38set > $D/e38.log 2>&1
echo done
