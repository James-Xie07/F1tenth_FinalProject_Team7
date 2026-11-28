#!/bin/bash
# Empty closed loop, speed cap 5 m/s (car limits), kick off vs on, ball rolling decel 0.35 / 0.20 (FAST preset).
cd "$(dirname "$0")/.."
C="--set max_speed=5.0 --set mpc_max_speed=5.0 --set chase_speed=5.0 --set mpc_max_accel=3.0 --set mpc_max_brake=3.0 --set speed_up=2.0 --set chase_brake=2.0 --set kick_plan_ahead=40"
for R in 0.35 0.2; do for K in false true; do
  python3 -m ball_dribble.benchmark --controller fast $C --set ball_roll_decel=$R --sim-roll-decel $R --set kick_mode=$K \
    --scenarios levineclosed_lap0x0_s0 --out results/v5_k${K}_r$R --traces --jobs 1 --quiet > results/v5_k${K}_r$R.log 2>&1 &
done; done; wait
