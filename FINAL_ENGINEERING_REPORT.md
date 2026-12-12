# Final engineering report — obstacle-aware ball dribbling

All numbers are from simulation runs in `ball_dribble/results/` (the folder is named next to every number). Simulation
only: the offline simulator (`episode.py`: car with actuator lags, rolling ball with scoop/wall/obstacle contact, D435-like
camera with latency and blind zone, noisy delayed pose) plus one live ROS run. Ball and wall parameters are assumed, not
measured.

**Summary.** On 95 seeded static-obstacle scenarios the final controller succeeds in **85 (89 %) with no collision** with an
obstacle or a wall; the original controller succeeds in 29 (31 %) and collides in 62 runs. Every remaining static failure is
a stall or a lost ball, never a collision. Moving obstacles (an extension) are reported separately: 7/15. Raising the speed
cap to 2 m/s on a static dev subset cut the time to target from 27.5 s to 12.1 s with 10/12 success and no collisions.

## 1. How the obstacle-aware controller works

The original controller (`obstacle_mode=false`, the default) pushes the ball along a fixed ball path with an MPC on the
car alone. Everything below is switched on by `obstacle_mode=true` plus the `benchmark.IMPROVED` settings (same values
in `config/sim_obstacles_levine2nd.yaml`).

### 1.1 What the car knows about obstacles

* **Perception model** (`episode.ObstaclePerception`, and the `obstacle_file` / `obstacle_topic` inputs of the ROS node):
  an obstacle is reported once it is within 4 m of the car and in line of sight (map walls occlude it).
* **Static obstacles** are remembered once seen (circle or oriented box, exact signed distance field).
* **Moving obstacles** are reported only while visible, with position and velocity. The controller predicts them with
  constant velocity, reflected off the walls (a patrolling obstacle turns round at a wall).
* `sudden` scenarios hide obstacles until the car is 1.2–1.8 m away (pop-ups).

### 1.2 Layer 1 — the ball-path planner (`avoid_planner.py`, every 0.25 s)

The planner re-plans the **ball's** path, not the car's, because the ball is what must reach the target. It works in
path coordinates (distance along the base path `s`, lateral offset `e`) over a 7 m window ahead of the ball:

1. **Grid search (DP).** Lateral offsets every 4 cm at stations along the path. A node is forbidden if:
   * the car body or scoop around a ball at that node would come within the margin of a **wall** (footprint discs
     against the signed wall distance); or
   * it falls inside the lateral interval swept by an **obstacle** while the car body passes it. For a moving obstacle,
     that is the interval it occupies during the time the car will be there.

   The cost rewards staying near the base path, small slopes, distance from obstacles, a pull towards the target, and
   consistency with the previous plan (so the side choice does not flip between replans).
2. **Smoothing (QP, Clarabel).** A smooth path inside the corridor the grid search chose, with a curvature limit
   (0.75 1/m) and the ball's current position and heading as the start.
3. **Fallbacks.** If nothing fits with the nominal margins, the planner tries again with the margins × 0.4 and the car
   creeps at 0.3 m/s (a "tight" plan). If that fails too, the passage is **blocked**: the car stops the ball before it
   (BLOCKED mode) and waits, which is the right answer when a moving obstacle will clear the way or the corridor really is
   shut.

New in E11 (option `avoid_dp_order=2` + `avoid_wall_heading`): the grid search also tracks the offset at the previous
station. That gives every step a path heading, and the wall check uses the heading the car would actually have, not the
base path's. Before this, a dodge across the sharp Levine junction looked blocked (see EXPERIMENT_LOG E11).

### 1.3 Layer 2 — the MPC (`push_mpc.py`, every 0.05 s)

The MPC tracks the planned ball path over a 2 s horizon (0.1 s steps), with:
* **Footprint discs:** clearance constraints to the 3 nearest obstacles and to the walls. Moving obstacles are evaluated
  at their predicted position at each step's time. Each constraint is softened with a heavily weighted slack, so the QP
  is always solvable.
* **Ball-hold constraint:** the scoop can push the ball but cannot pull it. The car may decelerate (including the
  `x_b·ω²` turning term) only as fast as rolling friction slows the ball: ≈ 0.26 m/s² with the current, unmeasured ball
  parameters.
* **Stop points:** the ball is brought to rest on the target, or before a blocked passage.

### 1.4 Layer 3 — the safety filter (every tick)

* **In PUSH with a successful MPC solve:** check the MPC's own predicted footprint over the next 0.8 s against the exact
  obstacle shapes and walls. Intervene only if it actually penetrates: brake at the ball's pace if there is room,
  otherwise stop.
* **In the other modes (APPROACH, CHASE, SEARCH — Stanley steering):**
  * roll the commanded steering forward; if it would come too close, steer to the nearest clear angle, or stop;
  * E11 adds a 2 cm margin floor and a **speed governor**: the speed is capped so the car can stop before the first
    predicted contact. This also covers the time the steering servo needs to reach an evasive angle.

### 1.5 Ball recovery and re-acquisition

* A Kalman tracker predicts the free ball (rolling model, camera latency, contact with the scoop).
* **APPROACH** plans a curve to a staging point 0.6 m behind the ball, aimed along the path and kept clear of walls and
  obstacles, then closes in on a line at ball speed + 0.15 m/s.
* **CHASE** drives along the path to a ball far ahead.
* **SEARCH** creeps along the path when the ball has not been seen yet (e.g. hidden behind an obstacle).
* New in E11 (option `unstick_time`): **REVERSE.** If the car has not moved for 2 s while it wants to move, it backs
  up 0.7 m on the steering arc that best re-aims the scoop at the path ahead of the ball, then re-acquires the ball.
  Before this the car could only drive forward, so a car wedged nose-first into a corner stayed there.

## 2. Where it succeeds and where it does not (`results/r2_improved_e10`, 0.5 m/s, before E11)

115 seeded scenarios on the Levine 2nd-floor map: levels 0–5 × 10 seeds, plus 11 targeted families × 5 seeds.

| Situation | Scenarios | Success | Notes |
|---|---|---|---|
| No obstacles (level 0) | 10 | 10/10 | 100 % contact |
| Sparse obstacles beside the path (level 1) | 10 | 10/10 | |
| Obstacles on the path (level 2, `direct`) | 15 | 13/15 | both failures are the same layout: wedged at the junction (fixed in E11) |
| Gates 0.55–0.75 m wide (level 3) and `narrow` gates/wall-attached obstacles | 15 | 15/15 | |
| Dense slalom, 5 obstacles (level 4) | 10 | 7/10 | 3 stalls at junction corners |
| Obstacle right in front of the ball (`near_ball`) / beside the car at the start (`near_vehicle`) | 10 | 9/10 | |
| Ball behind an obstacle (`between`), ball off the path at an angle (`approach_angle`) | 10 | 10/10 | recovery finds and re-aligns the ball |
| Pop-up obstacles (`sudden`) | 5 | 4/5 | the failure is the same junction layout as level 2 s2 |
| Ball knocked away near obstacles (`separation`) | 5 | 4/5 | the failure: ball knocked behind the car |
| Obstacles just before the target (`near_target`) | 5 | 2/5 | the hardest family: the ball must dodge and be back on the target within ~1 m |
| Fully blocked corridor (`blocked`, infeasible on purpose) | 5 | — | 4 controlled stops holding the ball, 1 ball lost; never a collision |
| **Static total** (levels 0–4 + static families) | 95 | **84 (88 %)** | **0 car–obstacle and 0 car–wall collisions** |
| Moving obstacles crossing the corridor (`dynamic`) | 5 | 5/5 | |
| Dense slalom with 1–2 patrolling movers (level 5) | 10 | 4/10 | 6 runs with a collision |

### Static obstacles — what works

* Obstacles anywhere in the 1.5 m corridor, gates down to ~0.55 m, an obstacle directly in front of the ball, a ball
  hidden behind an obstacle, and pop-up obstacles seen only 1.2 m ahead.
* No collision with an obstacle or a wall in any static run. For comparison, the original controller had 249
  car–obstacle collisions over the same 115 scenarios (`results/baseline_v2`).
* Contact losses happen (72 events in 43 of the 95 static runs) but 69 were recovered. Contact loss is therefore not
  what limits success.

### Static obstacles — what fails

* Every remaining static failure is a **stall**, never a collision: the car stops and cannot continue.
* They cluster at the sharp junction corners of the map and at targets placed just behind obstacles.
* E11 attacks these (reverse manoeuvre, heading-aware planning, safety governor). On the 10 stall scenarios, 4 succeed
  with E11 (`results/dev_wh2`), still with 0 collisions. The full-suite effect is in section 3.

### Moving obstacles — what works and what does not

* **Works:** obstacles crossing the corridor (`dynamic`, 5/5). The planner marks the stretch a mover will occupy while
  the car passes; the MPC keeps the footprint clear of its predicted position; the car waits (BLOCKED) when a mover is
  in the way and goes when it has passed.
* **Fails:** dense level 5 (4/10). Every collision had the car stationary or creeping (≤ 0.02 m/s) and a mover
  (0.18–0.30 m/s) walking into it, usually just after a BLOCKED wait ended.
  * The car is slow to get out of the way because it holds the ball: it may brake only at ≈ 0.26 m/s², it drives at
    0.5 m/s, and it never reverses.
  * Wall-reflecting prediction (E10) helped; a "do not stop inside a mover's sweep band" rule (E10b) made it worse and
    was reverted.
* As agreed, moving obstacles are an extension, reported separately, and not the focus.

## 3. Results

### 3.1 Final configuration

`benchmark.IMPROVED` = `config/sim_obstacles_levine2nd.yaml` = `config/car_obstacles.yaml` (real car):
`obstacle_mode`, MPC 2 s / 0.1 s horizon, 3 obstacles + walls as footprint-disc constraints (3 cm margin), ball-hold
constraint, Clarabel solver, planner margin 5 cm, unseen-ball search 0.4 m/s, **reverse when wedged (`unstick_time` 2 s)**
and the **safety-filter speed governor with a 2 cm margin floor** (E11). Kept as options, off: second-order planner DP and
the heading-aware planner wall/obstacle check (E8, E11c: fixed but not better on the dev set), `mpc_tight_scale`.

### 3.2 Baseline vs improved (`results/baseline_v2` vs `results/r3_final`, all 115 scenarios, 0.5 m/s)

| Metric | Baseline | Improved | Change |
|---|---|---|---|
| success rate | 26% | 80% | +54 pp |
| target reached | 52% | 82% | +30 pp |
| ball contact (time share) | 56.7% | 86.7% | +30 pp |
| lost-contact events / run | 0.58 | 1.23 | +112% |
| vehicle-obstacle collisions (total) | 249 | 45 | -82% |
| vehicle-wall collisions (total) | 1 | 0 | -100% |
| ball-obstacle contacts (total) | 86 | 4 | -95% |
| ball-obstacle impacts > 0.1 m/s (total) | 81 | 4 | -95% |
| time to target [s] (reached runs) | 29.4 | 32.1 | +9% |
| progress toward target | 64% | 87% | +23 pp |
| ball-to-scoop distance, mean [m] | 5.249 | 0.248 | -95% |
| ball tracking error RMS [m] | 0.040 | 0.107 | +170% |
| ball speed tracking error RMS [m/s] | 0.208 | 0.206 | -1% |
| vehicle tracking error RMS [m] | 0.021 | 0.102 | +392% |
| max ball deviation from base path [m] | 0.13 | 0.45 | +242% |
| control effort: integral of accel_cmd^2 | 1.91 | 10.84 | +468% |
| control effort: integral of steer_rate_cmd^2 | 72.1 | 87.2 | +21% |
| max |steering| [rad] | 0.419 | 0.419 | +0% |
| max |acceleration| [m/s^2] | 1.59 | 2.00 | +26% |
| min vehicle-obstacle clearance [m] | -0.198 | -0.152 | +23% |
| min vehicle-wall clearance [m] | -0.029 | +0.023 | +181% |
| MPC time, mean [ms] | 12.6 | 12.9 | +2% |
| MPC time, p95 [ms] | 19.9 | 17.4 | -12% |
| MPC time, max [ms] | 157.9 | 699.5 | +343% |
| MPC solves (total) | 68923 | 81414 | +18% |
| MPC solver failures (total) | 0 | 0 | +0 |
| MPC infeasible problems (total) | 0 | 0 | +0 |
| MPC solves with clearance slack > 2 cm | 0 | 11034 | +11034 |
| runs compared | 115 | 115 | |

Notes: "lost-contact events" rise because the original controller rarely gets past the first obstacle (it collides
instead). The original's "max acceleration" is lower because it rarely brakes for anything. The 600–700 ms MPC maxima are
three single slow solves in the `between` family (mean 12.5 ms, p95 16 ms); a 0.05 s control period means such a solve
would be dropped by the ROS node's timer, so they need watching on the real computer. "clearance slack > 2 cm" counts
solves where the soft footprint constraint was relaxed by more than 2 cm in the prediction; the executed clearance never
went below zero in a static run.

### 3.3 Static vs moving obstacles

| | runs | original | E10 (`r2_improved_e10`) | **final (`r3_final`)** |
|---|---|---|---|---|
| Static (levels 0–4 + static families) | 95 | 29 success, 62 collision runs | 84 success, 0 collision runs | **85 success, 0 collision runs** |
| `blocked` (infeasible on purpose) | 5 | 5 collision runs | 4 controlled stops, 1 ball lost, 0 collisions | 4 controlled stops, 1 ball lost, 0 collisions |
| Moving (level 5 + `dynamic`) | 15 | 1 success, 14 collision runs | 9 success, 6 collision runs | 7 success, 8 collision runs |

The final configuration trades 2 level 5 runs for 2 static ones (moving obstacles are an extension; the cause is the same
as in §2: the car is slow to get out of a mover's way while it holds the ball).

### 3.4 Per group (final)

| group | runs | original: success / collision runs | E10: success | final: success / collision runs | final: mean time to target [s] |
|---|---|---|---|---|---|
| level0 (no obstacles) | 10 | 10 / 0 | 10 | 10 / 0 | 29.2 |
| level1 (2 beside the path) | 10 | 10 / 0 | 10 | 10 / 0 | 29.6 |
| level2 (4 on the path) | 10 | 0 / 10 | 9 | 9 / 0 | 30.6 |
| level3 (2 gates + 1) | 10 | 0 / 10 | 10 | 10 / 0 | 31.0 |
| level4 (5, slalom) | 10 | 0 / 10 | 7 | 8 / 0 | 33.6 |
| level5 (5 + 1–2 moving) | 10 | 0 / 10 | 4 | 2 / 8 | 50.6 |
| approach_angle | 5 | 5 / 0 | 5 | 5 / 0 | 29.0 |
| between | 5 | 0 / 1 | 5 | 5 / 0 | 32.1 |
| blocked | 5 | 0 / 5 | 0 | 0 / 0 | — |
| direct | 5 | 0 / 5 | 4 | 4 / 0 | 29.6 |
| dynamic | 5 | 1 / 4 | 5 | 5 / 0 | 31.6 |
| narrow | 5 | 0 / 5 | 5 | 5 / 0 | 31.3 |
| near_ball | 5 | 0 / 5 | 4 | 5 / 0 | 35.5 |
| near_target | 5 | 0 / 5 | 2 | 2 / 0 | 32.7 |
| near_vehicle | 5 | 4 / 1 | 5 | 5 / 0 | 30.0 |
| separation | 5 | 0 / 5 | 4 | 3 / 0 | 32.5 |
| sudden | 5 | 0 / 5 | 4 | 4 / 0 | 29.9 |

Each scenario is a 13.6–14.4 m stretch of the 63 m Levine loop (start to target); obstacle counts per stretch: level 1: 2,
level 2: 4, level 3: 5, level 4: 4–5, level 5: 6–7 (1–2 moving), families 1–7. That is as dense as or denser than the
planned real setup (≤ 5 obstacles per long side, ≤ 2 per short side).

Remaining static failures (10): stalls or lost balls at the sharp junction corners (the same box-at-the-junction layout
appears as `direct`/`level2`/`sudden` s2) and targets just behind obstacles (`near_target`); `separation` s2/s3 (ball
knocked away). None collides.

Trajectories (original vs final): `ball_dribble/results/figures/final_compare.png` (level 2, 3, 4 s0, narrow s1: the
original collides in all four, the final succeeds).

### 3.5 Held-out validation

Seeds never used during development: levels 0–4 × seeds 10–13 and the 9 static families × seed 5 (29 scenarios,
`results/heldout_baseline`, `results/heldout_improved`; the 2 runs that reversed re-run with the plant fix, same outcome,
`results/heldout_improved_rev`).

| | success | collision runs | mean time to target (successes) |
|---|---|---|---|
| original | 9/29 (31 %) | 18 | 29.4 s |
| **final** | **25/29 (86 %)** | **0** | 31.8 s |

Failures of the final controller: `approach_angle` s5, `level4` s12, `separation` s5 (ball lost), `near_target` s5 (stall).
The held-out success rate (86 %) is close to the development suite's static rate (89 %): no sign of over-fitting to the
development seeds.

### 3.6 Speed study (`results/speed_v*`, 12 static dev scenarios, `results/run_speed_study.sh`)

Settings per speed V: `max_speed = mpc_max_speed = V`, `mpc_max_accel = mpc_max_brake = 1.0`, `lat_accel_limit = 3.0`
(the car's lateral limit); everything else as the final configuration. The ball parameters are unchanged (ball-hold
deceleration budget 0.26 m/s², unmeasured).

| speed cap | success | collision runs | mean time to target | ball contact | lost-contact events / run |
|---|---|---|---|---|---|
| 0.5 m/s | 12/12 | 0 | 27.5 s | 96 % | 0.3 |
| 1.0 m/s | 11/12 | 0 | 15.5 s | 87 % | 0.2 |
| 1.5 m/s | 10/12 | 0 | 12.5 s | 79 % | 0.3 |
| 2.0 m/s | 10/12 | 0 | 12.1 s | 76 % | 0.5 |

* 2 m/s gets the ball to the target 2.3× faster than 0.5 m/s with no collisions; the failures are lost balls
  (`level4` s1 from 1 m/s, `level2` s1 from 1.5 m/s), not collisions.
* 1.5 → 2.0 m/s gains almost nothing: the ball-hold limit (≈ 0.26 m/s² of braking, yaw rate ≤ 0.72 rad/s with the ball
  held) caps the speed in every dodge and corner, and stops need `v²/(2·0.26)` (7.7 m from 2 m/s). This is exactly what the
  kick phase targets (HYBRID_KICK_DESIGN.md: on the obstacle-free loop, kicking can save at most ≈ 15 % of the lap at 2 m/s,
  0 % at ≤ 1 m/s; what kicking finally achieved in simulation: §6).
* Not done yet for high speed (HANDOFF §5): speed-scaled look-ahead (`avoid_window` 7 m and the 4 m obstacle perception
  range are shorter than the 7.7 m held-ball stopping distance at 2 m/s), speed-dependent planner curvature cap. It
  worked here because the dev scenarios' obstacles are static and seen in time; a measured `ball_roll_decel` changes all
  of it.
* Figure: `ball_dribble/results/figures/speed_compare.png`.

### 3.7 Simulator correction found at the end

The car model snapped the speed to zero whenever the command was zero and the car was moving backwards (written for a
forward-only car), so a reversing car stopped instantly (96 m/s² in the metrics). Fixed in `physics.Car.step` (snap only
when the speed actually crosses zero); it cannot change runs without reversing. The 10 suite runs and the 3 speed-study runs
that reversed were re-run with the fix: same outcomes, 0 collisions (`results/r3_final_rev`, merged into `r3_final`; the
pre-fix rows are in `r3_final/pre_plant_fix/`; `results/speed_fix_v*`).

### 3.8 Limits and what is not verified

* Simulation only; ball rolling deceleration, wall restitution and scoop restitution are assumed (calibration scripts:
  `scripts/calibrate_ball.py`, `scripts/calibrate_wall.py`).
* The real car gets obstacles only from a file / topic (no obstacle detection); the camera pitch in `config/ball.yaml` is a
  guess.
* One live ROS-simulator run (level 2 s0, before E11); the E11 behaviour has not been run through ROS.
* Parameter sweeps were kept short by decision (see PARAMETER_TUNING_GUIDE.md §G for the values and their sensitivity
  as far as measured).

## 4. Later work: speed, LiDAR, closed loop, kicking, live ROS (details: EXPERIMENT_LOG E15–E18)

* **Closed rectangle** (`levineclosed`, like the real setup) and lap scenarios with ≤ 5 obstacles per long side and ≤ 2
  per short side.
* **Higher speeds** (`benchmark.FAST`):
  * fixes: the MPC speed set-point now leads the speed-loop lag (braking was ~1/5 of plan); a hard stop when the plan
    really penetrates; dodge curvature limited to what the ball-held car can follow at its speed.
  * closed laps with 14 obstacles, ideal perception: 1.0 m/s ≈ 63.8 s, 1.5 m/s ≈ 44.7 s, 2 m/s 39–86 s, all succeed.
    **0 collisions in 24 laps.** (0.5 m/s: ≈ 125 s.)
* **LiDAR obstacle detection** (`lidar_obstacle_node`): obstacles found from the scan against the map; closed laps
  4/4 at 1 m/s, 2/4 at 1.5 m/s, 3/4 at 2 m/s, 0 collisions. Detection circles are ~8 cm larger than the obstacles
  (safety), so 0.55–0.75 m gates look shut (the car stops safely).
* **Hybrid dribble/kick** (`kick_mode`): implemented with robust ball prediction and a final check at release; it never
  shortened a lap on this track (a ball released before a 90° corner hits the outer wall head-on and comes back), never
  caused a collision; off by default. Later rounds and the version that pays: §6.
* **Live ROS simulator:** a callback starvation in `ball_push_node` made it forget the obstacles under load
  (collisions in live runs only); fixed; live level 3/4 runs: 0 collisions.
* Videos of successes and failures: `videos/` (see its README).

## 5. Real car (E28-E40, E44) and the V-notch pusher in simulation (E40-E42)

**On the car** (the owner drove; every round was replayed from its bags through the current code before anything changed;
details: PROJECT_OVERVIEW §5 "Real car", EXPERIMENT_LOG E28-E40):
* E28-E31: the LiDAR saw the ball as an obstacle, stale obstacles, reverse clipped to 0, the VESC deadband (~0.2 m/s),
  phantom balls in walls -> ball exclusion, obstacle clearing, `min_drive_speed` 0.3, `ball_wall_reject`.
* E37: ghost balls, camera pitch ~15.5° not 19°, half the frames dropped -> `detector: robust`, camera pose from the
  floor, reliable image QoS.
* E39: **the pusher is a V notch** (walls at 33°, tips ±6.6 cm, apex 0.50 m), not the channel modelled until then. A ball
  beside the notch was counted as held; the car froze beside a LiDAR track overlapping its footprint; the car turns ~0.7x
  the commanded steering (effective wheelbase 0.47) -> held box = notch only, reachable approach, PF-jump follow, held-ball
  yaw limit 0.30 rad/s, safety filter ignores the current pose.
* E40: obstacles vanished up close (detector "moving zones") -> `moving_zone_scans 0`, `large_reseed`; corner losses with
  the camera seeing the ball seated -> `seat_from_camera`; `v_min` 0.3; the notch holds the ball sideways only while it is
  pressed in -> `profile_lat_tan` 0.64.
* E44 (the final runs, 0.5 / 1.0 / 1.5 m/s with obstacles, no collision, 13 ball losses): the obstacle slow-down works on
  the car (0.34-0.38 m/s near obstacles) -> into car_obstacles.yaml; APPROACH chased a loose ball at ~1 m/s into corners
  -> `approach_hold_speed`; the car drove on toward an obstacle seen ~4 m ahead at 0.85 m/s -> `obs_zone_brake` in the
  fast configs. The ball leaves the notch 10-60x more often when the commanded turn exceeds the hold budget, as the model
  says. Open: corners at ~0.5 m/s where the steering swings between the yaw limits (6 of the 13 losses).

**Simulation with the car's own parameter stack and the V notch** (`scripts/sim_car_config.py`; all numbers below are
one episode per lap, closed Levine loop, real-car LiDAR detector with the ball in the scan):
* Speed (E40 §9): empty lap car_fast (1.0 m/s) 86.8 s with no ball loss; car_fastest (1.5) 79.5 s with 4 losses; 2.0 m/s
  78.7 s. The corners and the held-ball braking (0.11-0.135 m/s²) set the lap time, not the top speed.
* Obstacle laps: **0/6 at every speed** with the E40 settings (with the old channel pusher, E36: 11/11 at 0.8 m/s). The
  notch tolerates much less: dodges at 0.5 m/s, a plan snapping back to the path at a corner, and too little braking
  without lag compensation threw the ball out (E41). An opt-in set (`config/car_notch.yaml`: slow to 0.3 m/s near
  obstacles, return to the path gradually, lead the speed loop) finishes **3/6 with 0 collisions** (170-172 s). Left:
  a corner 2-3 m after an obstacle, obstacles revealed late behind the ball, and a ball against a wall (cannot be seated).
  After the final car runs (E44) this set is part of `config/car_obstacles.yaml`.
* Benchmarks with this configuration (EXPERIMENT_LOG E42): ablation at 0.5 m/s, 4 of 7 laps with no collision vs the
  original controller's 1 of 7 with collisions in 6; 115-scenario suite **48 % vs 29 %** (static obstacles: 55 vs 31 of
  100 succeed, collision runs 7 vs 59; with the channel pusher and ideal perception it was 80 % vs 26 %). 5 of the 7
  static collisions are obstacles wider than the LiDAR detector's 0.8 m cluster limit, which it never reports.
* Regression of the E39-E41 code against the code before E39: ideal levels 0-3 12/12 (11/12 before; the only always-on
  change is E39's safety-filter fix), LiDAR lap set 7/7 in both, static-obstacle contacts with movers present 6 -> 1;
  contacts with walking movers remain (no velocity estimate for LiDAR tracks).
* **Benchmarks on the final code** (EXPERIMENT_LOG E45, the code on the car): ablation 4/7 laps, 0 collisions (= E42);
  115-scenario suite 55/115 = 48 % (the same 55 scenarios as E42; original controller 29 %); speed sweep: empty laps
  124.5 / 95.0 / **86.8 (car_fast, 0 losses)** / 79.5 s (car_fastest, 4 losses) as in E40, obstacle laps now 3/6 at
  0.5 m/s and 1/6 at 0.8, 1.0 and 1.5 m/s (0/6 in E40), collision runs at speed only from obstacles revealed late behind
  the ball (also without the round-5h options, which at speed help: car_fast 1 -> 2 laps, car_fastest 3 -> 1 collision
  runs); regression presets 27/27 identical. No regression: nothing changed on the car.
* **Simulation only, not on the car (E45 §5-7):** `mpc_ref_trailer`, a PUSH MPC reference that starts at the car's pose
  and trails the planned ball path like a trailer towed at the ball, removes the reference transient that lost the ball
  at the corner after a dodge: obstacle laps 4/7 -> **7/7** at 0.5 m/s, car_lap / car_fast / car_fastest 2/7 -> 5/7 / 5/7
  / 4/7, suite 48 -> **56 %** (static collision runs 7 -> 8, all after ball losses). On the car's own corner swings an
  open-loop replay shows a second cause it does not address: the MPC's wall rows near the inner wall (3 of 6). `mpc_lat_tan`
  with a corner reserve or a soft braking floor is no better than without it.

**Not verified:** of the E41 options only obs_zone_speed / plan_rejoin / mpc_lag_comp ran on the car (E44); the E44
fixes have been checked only by replay, unit tests and the car-stack sim benchmarks (E45), not on the car; the sim's notch is the
geometry measured on the camera bags with the measured rolling deceleration; how the ball leaves it in the sim has not
been compared with a recorded loss on the car.

## 6. Kicking: when releasing the ball pays (EXPERIMENT_LOG E17-E19, E25, E32-E35, E46; SIMULATION ONLY)

The hybrid controller compares, before each corner, the time to bring the ball to a common point by dribbling
(`J_dribble`, the held-ball profile) with a planned release (`J_kick`: run-up, the released ball rolled forward with walls
and obstacles, the car's catch, dribbling on). Until E46 it practically never paid: at the car's limits on the 23
f1tenth_racetracks the kick preset finished 2/23 laps (E34; with `kick_follow` 3/23, E35b; a solenoid kicker or a wider
camera did not help, E35). E46 found why (measured on a new corner bench, `scripts/kick_bench.py`):
* the release state was not the planned one (the MPC turned in for the corner during the run-up: 0.04-0.20 rad);
* the vetoes judged where a 40-60 m multi-bounce roll would end (chaotic), not where the car takes the ball back;
* the catch model counted a ball zig-zagging across the track after a wall bounce as caught;
* the re-catch knocked the rolling ball on (PUSH before contact, closing faster than the scoop can absorb, balls caught
  faster than the held-ball profile, which the scoop cannot slow), and the run-up could not brake on gentle bends.

The ball prediction itself was right. With a straight launch line, the release speed as a planning variable, every
release sample judged at its catch (expected time with a failure penalty, caught >= 5 m before the next curve), and the
car shadowing the free ball ~10 cm behind and re-seating it softly (preset `simhybrid`), **all 23 laps finish, 19 faster
than dribbling (0.9-6.0 s, 0.4-2.6 % of the lap), none slower** (`results/e46_lap_simhybrid3` vs `e46_lap_simmax`); every
executed kick saved more than predicted (clips 64-69). The gain is modest because it only uses the difference between
the free ball's rolling deceleration (0.187 m/s²) and the held-ball profile's braking reserve (0.107 m/s²). Kicks banked
off a corner wall, predicted at 5-12 s per corner, cannot be re-caught by this car and camera and were slower in every
test: the planner now rejects them. With obstacles (E47, 8 F1 tracks, sparse static obstacles) kicking does not help:
at 2 m/s, where dribbling finishes, no kick pays, and at 3 m/s dribbling past the obstacles already fails. Nothing of
this is on the real car (it needs 3-5 m/s and a free-rolling floor). A final regression check (E47) showed the car
configuration and the benchmark presets unchanged by all of it (41 runs identical).
