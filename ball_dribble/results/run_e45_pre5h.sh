#!/bin/bash
# E45 §3: the speed configs with the two round-5h options switched off (approach_hold_speed, obs_zone_brake), i.e. the
# round-5g stack (car_obstacles + the car_notch values + car_lap / car_fast / car_fastest), on the speed-sweep set, to see
# whether round 5h changed anything at speed.  -> results/e45_speed/<config>_pre5h.jsonl
# WAIT=<log file>: start when that log has a "== done" line.
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
export JOBS=${JOBS:-4}
if [ -n "$WAIT" ]; then until grep -q "^== done" "$WAIT" 2>/dev/null; do sleep 30; done; fi
LAPS="levineclosed_lap0x0_s0"; for i in 0 1 2 3 4 5; do LAPS="$LAPS levineclosed_lap5x2_s$i"; done
O=results/e45_speed
for c in car_lap car_fast car_fastest; do
  echo "== ${c}_pre5h $(date +%T)"
  OUT=$O/${c}_pre5h TMAX=200 $PY scripts/sim_car_config.py ${c}_pre5h "$c.yaml,approach_hold_speed=false,obs_zone_brake=false" $LAPS \
      > $O/${c}_pre5h.jsonl 2> $O/${c}_pre5h.err
done
echo "== done $(date +%T)"
