#!/bin/bash
# E34: f1tenth_racetracks tracks (scripts/setup_racetracks.py), SIMULATION ONLY, presets at the car's limits:
# simmax (dribble) vs simmaxkick (+ relaxed kick planner).  A: every track, empty lap.  B: 8 tracks, cluttered static
# (lap6x2) and moving obstacles (lap4x2d4).  Ideal obstacle perception, 8 m range.
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
CAR="--car max_accel=5 --car max_brake=5 --obs-range 8"
A=""; for f in maps/rt_*.yaml; do n=$(basename $f .yaml); A="$A rt${n#rt_}_lap0x0_s0"; done
B=""; for m in rtmonza rtspielberg rtsilverstone rtbudapest rthockenheim rtoschersleben rtims rtzandvoort; do B="$B ${m}_lap6x2_s0 ${m}_lap4x2d4_s0"; done
for c in simmax simmaxkick; do
  $PY -m ball_dribble.benchmark --controller $c --scenarios $A $CAR --jobs 4 --quiet --traces --out results/e34_empty_$c > results/e34_empty_$c.log 2>&1
done
for c in simmax simmaxkick; do
  $PY -m ball_dribble.benchmark --controller $c --scenarios $B $CAR --jobs 4 --quiet --traces --out results/e34_obs_$c > results/e34_obs_$c.log 2>&1
done
# C: the obstacle laps again with the held-ball speed capped at 1.5 m/s (~ the speed from which the ball-held braking,
#    0.18 m/s^2, still stops within the 8 m the car sees obstacles at): e34_obs_simmax_v1.5
$PY -m ball_dribble.benchmark --controller simmax --scenarios $B --set max_speed=1.5 --set mpc_max_speed=1.5 $CAR \
   --jobs 3 --quiet --traces --out results/e34_obs_simmax_v1.5 > results/e34_obs_simmax_v1.5.log 2>&1
# Side experiments of E34 (run by hand while tuning; the presets have since changed, so these reproduce only with the
# commit that recorded them):
#   e34_turn06:          simmax --set profile_turn_scale=0.6 (with profile_brake_scale 0.9), 8 empty laps
#   e34_turn06_brake06:  + --set profile_brake_scale=0.6, the 11 laps still failing
#   e34_kick_phantom:    simmaxkick --set phantom_time=0.5, 6 empty laps with kicks
#   e34_conf1 / e34_conf3: simmax --set safety_confirm=1 / 3, 4 obstacle laps cut at --t-max 40
