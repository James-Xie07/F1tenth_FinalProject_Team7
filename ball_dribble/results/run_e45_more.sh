#!/bin/bash
# E45 §5c: variants of the trailer reference and the planner's wall margin on the speed-sweep set (simulation only).
# -> results/e45_opt/<variant>.jsonl.  WAIT=<log file>: start when that log has a "== done" line.
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
export JOBS=${JOBS:-4}
if [ -n "$WAIT" ]; then until grep -q "^== done" "$WAIT" 2>/dev/null; do sleep 30; done; fi
LAPS="levineclosed_lap0x0_s0"; for i in 0 1 2 3 4 5; do LAPS="$LAPS levineclosed_lap5x2_s$i"; done
O=results/e45_opt; mkdir -p $O
run() { local n=$1 s=$2; echo "== $n ($s) $(date +%T)"; OUT=$O/$n TMAX=200 $PY scripts/sim_car_config.py "$n" "$s" $LAPS > $O/$n.jsonl 2> $O/$n.err; }
run v05_trailer_ease05       "car_obstacles.yaml,mpc_ref_trailer=true,mpc_ref_ease=0.5"
run car_fast_trailer_ease05  "car_fast.yaml,mpc_ref_trailer=true,mpc_ref_ease=0.5"
run v05_wall10               "car_obstacles.yaml,avoid_wall_margin=0.10"
run v05_trailer_wall10       "car_obstacles.yaml,mpc_ref_trailer=true,avoid_wall_margin=0.10"
echo "== done $(date +%T)"
