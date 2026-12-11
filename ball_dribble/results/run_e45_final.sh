#!/bin/bash
# E45: the benchmarks again on the FINAL CODE (round 5h, commit 4c438b7: the code on the car), car-stack sim
# (scripts/sim_car_config.py: ball.yaml + car_obstacles.yaml + extra, V notch, plant wheelbase 0.47 + VESC deadband 0.2,
# real-car LiDAR detector, ball in the scan).  "car_obstacles.yaml" is now the full 0.5 m/s car config (= E42's "full",
# car_notch.yaml's values are in it) + ball.yaml's approach_hold_speed.  New folders, the E40-E42 ones are kept:
#  A. E42 ablation at 0.5 m/s, empty lap + lap5x2 s0-s5          -> results/e45_abl/<variant>.jsonl
#  B. E42 115-scenario Levine suite at 0.5 m/s                    -> results/e45_suite/<variant>.jsonl
#  C. E40 §9 speed sweep (v05 / car_lap / car_fast / car_fastest) -> results/e45_speed/<variant>.jsonl
#  D. E41 regression (benchmark presets, not the car yamls)        -> results/e45_reg/{ideal_l03,e31set,e38set}
# PARTS="A B C D" (default all).  Summary: python3 results/e42sum.py results/e45_abl results/e45_suite results/e45_speed
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
export JOBS=${JOBS:-4}
PARTS=${PARTS:-"A B C D"}
LAPS="levineclosed_lap0x0_s0"; for i in 0 1 2 3 4 5; do LAPS="$LAPS levineclosed_lap5x2_s$i"; done
run() {  # dir name spec tmax scenarios...
  local d=$1 n=$2 s=$3 t=$4; shift 4; mkdir -p $d
  echo "== $d $n ($s) $(date +%T)"
  OUT=$d/$n TMAX=$t $PY scripts/sim_car_config.py "$n" "$s" "$@" > $d/$n.jsonl 2> $d/$n.err
}
if [[ $PARTS == *A* ]]; then
  A=results/e45_abl
  run $A full          "car_obstacles.yaml"                              200 $LAPS
  run $A baseline      "BASELINE,min_drive_speed=0.3"                     200 $LAPS
  run $A no_planner    "car_obstacles.yaml,ablate_planner=true"           200 $LAPS
  run $A no_safety     "car_obstacles.yaml,ablate_safety_filter=true"     200 $LAPS
  run $A no_ballhold   "car_obstacles.yaml,mpc_ball_hold=false"           200 $LAPS
  run $A no_lattan     "car_obstacles.yaml,profile_lat_tan=0"             200 $LAPS
  run $A yaw_from_hold "car_obstacles.yaml,mpc_yaw_rate_max=0"            200 $LAPS
  run $A no_appr_hold  "car_obstacles.yaml,approach_hold_speed=false"     200 $LAPS   # = E42 "full" (new in round 5h)
fi
if [[ $PARTS == *B* ]]; then
  B=results/e45_suite
  SUITE=$(ls results/r3_final/scenarios | sed 's/\.json$//' | tr '\n' ' ')
  run $B ours          "car_obstacles.yaml"                              120 $SUITE
  run $B baseline      "BASELINE,min_drive_speed=0.3"                     120 $SUITE
fi
if [[ $PARTS == *C* ]]; then
  C=results/e45_speed
  run $C v05           "car_obstacles.yaml"                              200 $LAPS
  run $C car_lap       "car_lap.yaml"                                    200 $LAPS
  run $C car_fast      "car_fast.yaml"                                   200 $LAPS
  run $C car_fastest   "car_fastest.yaml"                                200 $LAPS
fi
if [[ $PARTS == *D* ]]; then
  D=$PWD/results/e45_reg; mkdir -p $D
  L31="levineclosed_lap0x0_s0"; for i in 0 1 2 3 4 5; do L31="$L31 levineclosed_lap5x2_s$i"; done
  L38=""; for i in 0 1 2 3 4 5 6 7; do L38="$L38 levineclosed_lap5x2d3_s$i"; done
  V="--set max_speed=0.8 --set mpc_max_speed=0.8 --set chase_speed=0.9"
  echo "== D ideal_l03 $(date +%T)"
  $PY -m ball_dribble.benchmark --controller improved --levels 0 1 2 3 --seeds 0-2 --jobs 4 --quiet --traces \
      --out $D/ideal_l03 > $D/ideal.log 2>&1
  echo "== D e31set $(date +%T)"
  $PY -m ball_dribble.benchmark --controller lap --scenarios $L31 --perception lidar --lidar-det car $V --t-max 200 \
      --jobs 4 --quiet --traces --out $D/e31set > $D/e31.log 2>&1
  echo "== D e38set $(date +%T)"
  $PY -m ball_dribble.benchmark --controller lap --scenarios $L38 --perception lidar --lidar-det car $V --t-max 250 \
      --jobs 4 --quiet --traces --out $D/e38set > $D/e38.log 2>&1
fi
echo "== done $(date +%T)"
