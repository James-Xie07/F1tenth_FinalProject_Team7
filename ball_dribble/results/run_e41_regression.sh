#!/bin/bash
# E41 regression check of rounds 5e + 5f (code at 3f02930 = before E39, vs HEAD), the existing benchmark presets:
#  (a) improved, ideal perception, levine2nd levels 0-3 seeds 0-2  (new Config fields are opt-in: must be identical)
#  (b) LAP 0.8 m/s, --perception lidar --lidar-det car (CAR_DETECTOR changed): the E31 lap set and the E38 moving set.
# OLD=<worktree of 3f02930>  (git worktree add --detach $OLD 3f02930)
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/roboracer_ws/.venv/bin/python3}
while pgrep -f 'run_e40_speed.sh|devq[34].sh' > /dev/null; do sleep 30; done      # never two sweeps at once
L31="levineclosed_lap0x0_s0"; for i in 0 1 2 3 4 5; do L31="$L31 levineclosed_lap5x2_s$i"; done
L38=""; for i in 0 1 2 3 4 5 6 7; do L38="$L38 levineclosed_lap5x2d3_s$i"; done
V="--set max_speed=0.8 --set mpc_max_speed=0.8 --set chase_speed=0.9"
for side in new old; do
  if [ $side = old ]; then D=$OLD/ball_dribble; else D=$PWD; fi
  OUT=$PWD/results/e41_reg_$side
  (cd $D && $PY -m ball_dribble.benchmark --controller improved --levels 0 1 2 3 --seeds 0-2 --jobs 4 --quiet --traces \
      --out $OUT/ideal_l03 > $OUT.ideal.log 2>&1
   $PY -m ball_dribble.benchmark --controller lap --scenarios $L31 --perception lidar --lidar-det car $V --t-max 200 \
      --jobs 4 --quiet --traces --out $OUT/e31set > $OUT.e31.log 2>&1
   $PY -m ball_dribble.benchmark --controller lap --scenarios $L38 --perception lidar --lidar-det car $V --t-max 250 \
      --jobs 4 --quiet --traces --out $OUT/e38set > $OUT.e38.log 2>&1)
done
echo done
