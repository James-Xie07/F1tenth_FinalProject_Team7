#!/bin/bash
# Speed study (HANDOFF.md §5): 12 static dev scenarios, current controller (E11 settings), max speed 0.5 .. 2.0 m/s.
cd "$(dirname "$0")/.."
S="levine2nd_level0_s0 levine2nd_level1_s0 levine2nd_level2_s0 levine2nd_level2_s1 levine2nd_level3_s0 levine2nd_level3_s1 levine2nd_level4_s0 levine2nd_level4_s1 levine2nd_narrow_s0 levine2nd_near_target_s0 levine2nd_between_s0 levine2nd_approach_angle_s0"
E11=""   # the IMPROVED preset already contains the kept E11 settings
for V in 0.5 1.0 1.5 2.0; do
  python3 -m ball_dribble.benchmark --controller improved $E11 --set max_speed=$V --set mpc_max_speed=$V \
    --set mpc_max_accel=1.0 --set mpc_max_brake=1.0 --set lat_accel_limit=3.0 \
    --scenarios $S --out results/speed_v$V --traces --jobs ${JOBS:-1} --quiet > results/speed_v$V.log 2>&1
done
