#!/bin/bash
# E45 §5-6: opt-in options on top of the final car configuration (simulation only; NOT in the car yamls), car-stack sim
# (scripts/sim_car_config.py), same scenarios as results/run_e45_final.sh:
#  S. mpc_ref_trailer (the PUSH MPC's rear-axle reference trails the ball path from the car's own pose; the corner swing,
#     E44 §3) on the speed-sweep set (empty lap + lap5x2 s0-s5) at every speed, and on the 115-scenario suite at 0.5 m/s
#  L. mpc_lat_tan 0.64 with a corner reserve (profile_turn_scale 0.8) or a soft braking floor (mpc_brake_soft)
# -> results/e45_opt/<variant>.jsonl.  Summary: python3 results/e42sum.py results/e45_opt --per-run
# WAIT=<log file>: start when that log has a "== done" line (the main E45 run), never two sweeps at once.
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
export JOBS=${JOBS:-4}
if [ -n "$WAIT" ]; then until grep -q "^== done" "$WAIT" 2>/dev/null; do sleep 30; done; fi
PARTS=${PARTS:-"S L"}
LAPS="levineclosed_lap0x0_s0"; for i in 0 1 2 3 4 5; do LAPS="$LAPS levineclosed_lap5x2_s$i"; done
O=results/e45_opt; mkdir -p $O
run() {  # name spec tmax scenarios...
  local n=$1 s=$2 t=$3; shift 3
  echo "== $n ($s) $(date +%T)"
  OUT=$O/$n TMAX=$t $PY scripts/sim_car_config.py "$n" "$s" "$@" > $O/$n.jsonl 2> $O/$n.err
}
TR=mpc_ref_trailer=true
if [[ $PARTS == *S* ]]; then
  run v05_trailer          "car_obstacles.yaml,$TR"   200 $LAPS
  run car_fast_trailer     "car_fast.yaml,$TR"        200 $LAPS
  run car_fastest_trailer  "car_fastest.yaml,$TR"     200 $LAPS
  run car_lap_trailer      "car_lap.yaml,$TR"         200 $LAPS
  SUITE=$(ls results/r3_final/scenarios | sed 's/\.json$//' | tr '\n' ' ')
  run suite_trailer        "car_obstacles.yaml,$TR"   120 $SUITE
fi
if [[ $PARTS == *L* ]]; then
  for c in car_fast car_fastest; do
    run ${c}_lt_turn08     "$c.yaml,mpc_lat_tan=0.64,profile_turn_scale=0.8"  200 $LAPS
    run ${c}_lt_soft       "$c.yaml,mpc_lat_tan=0.64,mpc_brake_soft=1.0"      200 $LAPS
  done
  run v05_lt_turn08        "car_obstacles.yaml,mpc_lat_tan=0.64,profile_turn_scale=0.8"  200 $LAPS
  run v05_lt_soft          "car_obstacles.yaml,mpc_lat_tan=0.64,mpc_brake_soft=1.0"      200 $LAPS
fi
echo "== done $(date +%T)"
