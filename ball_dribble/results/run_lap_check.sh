#!/bin/bash
# Kick-phase checks on the closed Levine map (levineclosed, 1.25 m closing), MPC speed-lag fix on:
#  A) the 4 LiDAR-perception dev failures with the final detector settings
#  B) dribble-only laps, ideal vs LiDAR perception, 0.5 / 1.0 / 2.0 m/s
#  C) 2 m/s laps, kick vs dribble, simulated ball rolling decel 0.35 and 0.20
cd "$(dirname "$0")/.."
python3 -m ball_dribble.benchmark --controller improved --set max_speed=0.5 --set mpc_max_speed=0.5 --set mpc_max_accel=1.0 \
  --set mpc_max_brake=1.0 --set lat_accel_limit=3.0 --perception lidar --out results/lidar_dev2_v0.5 --traces --jobs 4 --quiet \
  --scenarios levine2nd_level3_s0 levine2nd_level3_s1 levine2nd_narrow_s0 levine2nd_near_target_s0 > results/lidar_dev2_v0.5.log 2>&1
L="levineclosed_lap0x0_s0 levineclosed_lap5x2_s0 levineclosed_lap5x2_s1 levineclosed_lap5x2_s2"
C="--set mpc_max_accel=1.0 --set mpc_max_brake=1.0 --set lat_accel_limit=3.0 --set mpc_lag_comp=true --set chase_lat_accel=3.0"
for V in 0.5 1.0 2.0; do
  for P in ideal lidar; do
    python3 -m ball_dribble.benchmark --controller improved --set max_speed=$V --set mpc_max_speed=$V --set chase_speed=$(python3 -c "print(max(1.6,$V))") $C \
      --perception $P --scenarios $L --out results/lapc_dribble_${P}_v$V --traces --jobs 4 --quiet > results/lapc_dribble_${P}_v$V.log 2>&1
  done
done
for R in 0.35 0.2; do
  for K in true false; do
    python3 -m ball_dribble.benchmark --controller improved --set max_speed=2.0 --set mpc_max_speed=2.0 --set chase_speed=2.0 $C \
      --set ball_roll_decel=$R --sim-roll-decel $R --set kick_mode=$K --scenarios $L --out results/lapc_kick${K}_r$R --traces \
      --jobs 4 --quiet > results/lapc_kick${K}_r$R.log 2>&1
  done
done
