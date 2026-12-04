#!/bin/bash
# E31: LAP preset speed cap sweep on the 7-lap set, real-car LiDAR detector (scan does not see the ball)
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
S="levineclosed_lap0x0_s0 levineclosed_lap5x2_s0 levineclosed_lap5x2_s1 levineclosed_lap5x2_s2 levineclosed_lap5x2_s3 levineclosed_lap5x2_s4 levineclosed_lap5x2_s5"
# (E31 ran 1.0, then 0.8 split into e31_lap_v0.8 (s1, s3, s5) + e31_lap_v0.8b (the other four); 1.5 = E29)
for v in ${SPEEDS:-0.8 1.0}; do
  $PY -m ball_dribble.benchmark --controller lap --scenarios $S --perception lidar --lidar-det car \
     --set max_speed=$v --set mpc_max_speed=$v --set chase_speed=$(python3 -c "print($v+0.1)") \
     --t-max 200 --jobs 4 --quiet --traces --out results/e31_lap_v$v > results/e31_lap_v$v.log 2>&1
done
