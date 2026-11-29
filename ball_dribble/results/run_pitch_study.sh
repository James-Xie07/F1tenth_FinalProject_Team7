#!/bin/bash
# E22: camera pitch vs closed-loop results (IMPROVED, measured plant), recovery-heavy scenarios.
cd "$(dirname "$0")/.."
S="levine2nd_separation_s0 levine2nd_separation_s1 levine2nd_separation_s2 levine2nd_separation_s3 levine2nd_approach_angle_s0 levine2nd_approach_angle_s1 levine2nd_between_s0 levine2nd_between_s1 levine2nd_level2_s0 levine2nd_level3_s1 levine2nd_level4_s0 levine2nd_near_ball_s0"
for P in 15 19 25 30; do
  python3 -m ball_dribble.benchmark --controller improved --cam pitch_deg=$P --scenarios $S --out results/pitch_p$P --jobs 4 --quiet > results/pitch_p$P.log 2>&1
done
