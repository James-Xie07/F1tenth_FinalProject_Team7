#!/bin/bash
# LiDAR perception check: (1) static dev set at 0.5 m/s vs ideal perception (results/speed_v0.5);
# (2) laps on the closed Levine map, dribble only, with the MPC speed-lag fix, ideal vs LiDAR perception.
cd "$(dirname "$0")/.."
S="levine2nd_level0_s0 levine2nd_level1_s0 levine2nd_level2_s0 levine2nd_level2_s1 levine2nd_level3_s0 levine2nd_level3_s1 levine2nd_level4_s0 levine2nd_level4_s1 levine2nd_narrow_s0 levine2nd_near_target_s0 levine2nd_between_s0 levine2nd_approach_angle_s0"
python3 -m ball_dribble.benchmark --controller improved --set max_speed=0.5 --set mpc_max_speed=0.5 --set mpc_max_accel=1.0 \
  --set mpc_max_brake=1.0 --set lat_accel_limit=3.0 --perception lidar --scenarios $S --out results/lidar_dev_v0.5 --traces --jobs 4 --quiet > results/lidar_dev_v0.5.log 2>&1
L="levineclosed_lap0x0_s0 levineclosed_lap5x2_s0 levineclosed_lap5x2_s1 levineclosed_lap5x2_s2"
for V in 0.5 1.0 2.0; do
  for P in ideal lidar; do
    python3 -m ball_dribble.benchmark --controller improved --set max_speed=$V --set mpc_max_speed=$V --set mpc_max_accel=1.0 \
      --set mpc_max_brake=1.0 --set lat_accel_limit=3.0 --set mpc_lag_comp=true --perception $P \
      --scenarios $L --out results/lapc_dribble_${P}_v$V --traces --jobs 4 --quiet > results/lapc_dribble_${P}_v$V.log 2>&1
  done
done
