# Experiment log

Every change to the obstacle-aware controller, why it was made, what it was measured on, and whether it was kept.
All runs: standalone simulator (`ball_dribble/episode.py`), Levine 2nd-floor map, seeded scenarios from
`ball_dribble/scenarios.py`. "Full suite" = levels 0–5 × seeds 0–9 + 11 families × seeds 0–4 (115 scenarios).
Result directories are under `ball_dribble/results/`.

Machine: 4 cores, benchmarks run with 3 worker processes; all solve times are measured under that load.

## E0 — Baseline (original controller)

* **Configuration:** `push_controller=mpc`, `max_speed=0.5` (the launch-profile settings), obstacle-blind.
* **Suite:** full suite. `results/baseline/`.
* **Result:** 26 % success (30/115). 100 % on level 0, level 1, `approach_angle`; 0 % on levels 2–5. 252 vehicle–obstacle
  collisions. No MPC failures. MPC 11.4 ms mean. Details in `BASELINE_RESULTS.md`.

## E1 — First obstacle-aware controller (iteration 0)

* **Change:** `obstacle_mode=True`: Frenet DP + QP replanning of the ball path, MPC with 5-disc footprint clearance rows
  (L1+L2 slack per row), ball-hold constraint, 2.0 s / 0.1 s horizon, safety filter, target stop.
* **Quick check (3 scenarios: level 2 s0, level 4 s0, near_ball s0):** 3/3 success, 100 % contact, 0 collisions.
  MPC 25 ms mean, **144 ms max** (over the 50 ms control period), 2 MPC failures on near_ball. Planner QP printed
  `osqp_update_data_mat ... out of bounds` warnings.
* **Decision:** keep the architecture; fix the timing and solver problems (E2–E5) before the full suite.

## E2 — MPC clearance slack: one per row → one per step, vectorised rows

* **Hypothesis:** the 300 per-row slack variables (3 obstacles × 5 discs × 20 steps) triple the QP size; OSQP time and
  CVXPY canonicalisation dominate. Python loops in `obstacle_rows` cost 6 ms.
* **Change:** one slack variable per horizon step shared by all rows of that step; the rows as one matrix constraint;
  vectorised signed distance / gradient (`Obstacle.sdf_grad_vec`, checked equal to the scalar version to 2e-16).
* **Measured (level 4 s0, near_ball s0):** MPC total time mean 34 → 14 ms, p95 55 → 19 ms; near_ball MPC failures 2 → 0;
  both still succeed with 100 % contact and positive clearance.
* **Kept.**

## E3 — Planner QP solver: OSQP → Clarabel (correctness fix)

* **Finding:** a unit test showed the planner QP returning `user_limit`: OSQP needs ~7000 iterations (curvature is a
  second difference over ds² = 0.01, badly scaled), so the planner was silently falling back to the smoothed DP path.
  The repo's own `setup_levine2nd.py` switched its path QP to Clarabel for the same reason.
* **Change:** Clarabel for the planner QP; anchor weights strictly positive.
* **Measured:** status `optimal` on the failing case. **Kept.**
* **Note:** the E1 full-suite run (`results/iter0_improved/`) was started before this fix and therefore used the DP
  fallback for most replans.

## E4 — MPC solver: OSQP → Clarabel (`mpc_solver`)

* **Hypothesis:** the remaining `user_limit` MPC failures (OSQP 2500-iteration cap) come from the slack-weighted cost's
  conditioning; an interior-point solver does not depend on it.
* **Measured (near_ball s0, level 4 s0, level 3 s0, 18 s each, same load):**

  | solver | failures | mean ms | p95 ms | max ms |
  |---|---|---|---|---|
  | OSQP | 1 (`user_limit`) | 18.9–23.5 | 26.9–40.1 | 80–100 |
  | Clarabel | 0 | 12.0–12.3 | 13.9–14.4 | 18.7–25.2 |

  Trajectories, clearances and contact were the same.
* **Kept** for `obstacle_mode` (`mpc_solver='CLARABEL'` in the improved preset). The original controller keeps OSQP.

## E5 — Performance-only changes

* `PathRef` speed-profile passes on Python lists instead of numpy scalars: **bit-identical** profiles on all three
  shipped paths × 4 speed settings (checked against the original code), 34 → ~11 ms per path build.
* Planner QP rewritten to be DPP (anchor cost as `‖√w·e − √w·a‖²`): CVXPY no longer re-canonicalises every solve.
  Planner 30 → 8 ms per replan (steady state), status `optimal`.
* **Kept.**

## E6 — Search for a ball that has never been seen (`search_unseen_speed`)

* **Finding (baseline traces, `between` family):** an obstacle between the car and the ball blocks the camera; SEARCH
  commands 0 m/s until the ball has been seen once (`search_speed if tr.has else 0.0`), so the car never moves (4/5
  baseline runs, 5/5 in E1).
* **Change:** with `obstacle_mode`, creep along the obstacle-avoiding path at `search_unseen_speed` (0.4 m/s) while the
  ball has never been seen. Default 0 keeps the original behaviour.
* **Measured:** `between` s0, s1: ball_lost → success (no collisions). **Kept.**

## E1 full suite (`results/iter0_improved/`) and a metric bug it exposed

* Reported 77 % success (88/115), 16 vehicle–obstacle collisions (all level 5), but 136 MPC failures (OSQP, before E4).
* **Metric bug (pre-existing in `sim.run`, copied into `episode.py`):** walls were detected with `wall_clearance(...) < 0`
  on the unsigned distance field, which is exactly 0 inside walls — a wall hit could never be counted. Added a signed
  wall distance (`Track.sdist`, `MapWalls.sdist`, `World.sdist`; zero on the pixel edges) and made `wall_clearance` use it.
  Re-checked post hoc from the traces: baseline 1/115 runs touch a wall (2.7 cm, `separation` s1); **E1 33/115, 18 of
  them counted as successes.** E1's real success rate was 70/115 = 61 %.
* The cause is architectural: the original design relies on the fixed path being wall-clear, and E1 moved the path
  sideways without checking the car body against walls.

## Scenario generator fixes

* **G1 `blocked` barriers:** the barrier length came from the lateral room along one normal; at junctions a detour
  remained (the car used it in E1). Now lengthened until `check_feasibility` with a 4 m reach finds no passage.
* **G2 kinematic feasibility (Hybrid A\*):** a disc fitting through (bottleneck check) is not enough. `levine2nd_level4_s4`
  has a 0.28 m disc bottleneck but needs ~3 1/m curvature (car limit 0.97 1/m) between a junction corner and two
  obstacles. `scenarios.kinematic_feasibility` searches forward arcs of the whole disc-covered footprint; a layout that
  fails is re-drawn (`blocked` keeps it, labelled infeasible). Effect: only level 4 seed 4 re-drawn (1 of 105); all five
  `blocked` scenarios correctly infeasible. Every comparison from here on uses this suite; the baseline was re-run on it
  (`results/baseline_v2/`).

Development set used for E7–E10: 12 scenarios that failed or penetrated walls in E1
(`blocked` s0, s2; `narrow` s1; `separation` s2; level 5 s3; `near_target` s3, s4; level 4 s4, s7; level 3 s3; level 2 s5;
`direct` s1), then a 41-run sample (levels 2–5 × seeds 0–4, 7 families × seeds 0–2).

## E7 — Wall awareness (planner, MPC, safety filter)

* **E7a:** planner wall bounds intersected over the car's length; MPC footprint-disc rows against the signed wall field;
  safety filter also checks walls. Result on the 12: wall penetrations gone, but **new obstacle collisions** (level 2 s5,
  level 4 s4 previously clean). Cause 1: one slack per step was shared by wall and obstacle rows, so a wall row that needed
  slack relaxed every obstacle row of that step. Cause 2: the constant-steering safety rollout fired false positives at
  corners and braked at ~0.7 m/s² (3× the ball budget), losing the ball.
* **E7b:** planner checks the actual footprint (5 discs at the steady-turn rigid-body pose) at every DP node against the
  signed wall field; separate slack vectors for wall and obstacle rows; safety filter acts on predicted penetration only
  and brakes at the ball's pace when that still stops in time.
* **E7c:** (i) planner curvature `kappa/(1-kappa e) + e''/(1-kappa e)^2` linearised around the DP path instead of
  `kappa + e''` — with ~0.7 m offsets around a 1.6 m radius corner the old one under-estimated curvature by ~2×, which
  produced the kinked paths seen in level 4 s7; (ii) consistency term towards the previous plan (side choice no longer
  flips between replans); (iii) creep fix — at standstill the soft MPC could leak a few mm/s into an obstacle (level 4 s7
  crept 11 cm in 45 s); the safety filter now also checks commanded motion below 0.05 m/s.
* **E7d:** offset-path curvature per node in the footprint check; graceful degradation — if blocked with the nominal
  margins, re-plan with margins × 0.4 and go at `tight_speed` (0.3 m/s) instead of stopping.
* **Measured on the 12 (E7a → E7d):** runs with a collision 6 → 1 (level 5, moving obstacle); both `blocked` scenarios end in
  a controlled stop holding the ball; success 4 → 5.
* **41-run sample after E7d:** 80 % success, 0 wall collisions, 3 collision runs (all level 5), 5 stalls.
* **Kept.**

## E8 — Curvature-aware (second-order) planner DP (`avoid_dp_order=2`)

* **Hypothesis:** the first-order DP only limits lateral slope, so it can pick a side that needs more curvature than the
  car has, or call a passage blocked that a different lateral profile would get through.
* **Change:** DP state = (offset here, offset at the previous station) on 0.3 m stations; transitions above 0.9 1/m excluded.
* **Measured on 6 problem scenarios:** no change in outcome (3 stalls remain); planner time 12 → 29 ms.
* **Decision:** pending the full-suite comparison (`results/r3_improved_dp2/` vs `results/r2_improved_e10/`).

## E9 — Safety filter trusts the MPC prediction in PUSH

* **Finding:** all 5 stalls in the 41-run sample started with a hard stop by the safety filter (contact lost), followed by
  hundreds of vetoes. Its constant-steering rollout disagrees with the plan the MPC is executing on curves past obstacles.
* **Change:** in PUSH after a successful MPC solve, check the MPC's own predicted footprint (exact obstacle SDF, signed wall
  distance) over `safety_time`; intervene only if that penetrates (< 1 cm). The constant-steering rollout is kept for
  APPROACH / CHASE / SEARCH, which are driven by Stanley.
* **Measured (9 scenarios):** level 2 s2, `sudden` s2, `near_target` s4: stalled → success. Safety interventions in
  successful runs 14–1000 → 0–35. **Kept.**

## E10 — Moving obstacles: wall-reflecting prediction and dwell window

* **Finding:** every level 5 collision had the car stationary or creeping (v ≤ 0.02 m/s) and a mover (0.18–0.30 m/s)
  walking into it, usually just after a BLOCKED wait ended: with constant-velocity prediction a patroller heading to a wall
  looks gone, then turns round.
* **Change:** planner predicts movers with constant velocity reflected off the walls, and marks a station occupied over
  the whole time the car body takes to pass it (`(front_ext + rear_ext) / v`), not ±0.6 s around the ball's arrival.
* **Measured (level 5 × 10, `dynamic` × 5):** `dynamic` 5/5 success; level 5 4/10. **Kept.**

## E10b — "No-stop band" for moving obstacles (reverted)

* **Hypothesis:** the car still waits inside a mover's sweep band; stop before the band, and if already inside, clear it.
* **Measured (same 15):** level 5 4/10 → 2/10, `dynamic` 5/5 → 4/5, more collision events.
* **Reverted.** Committing to clear a band at the ball-hold-limited speed (0.5 m/s, 0.26 m/s² braking) is often slower
  than the mover's return; stopping earlier did not prevent hits by movers whose band reaches the stop point.

## E0b — Corrected baseline re-run (`results/baseline_v2/`)

* Original controller (`obstacle_mode=false`), same 115 scenarios as `r2_improved_e10`, metrics with the signed wall
  distance. Started before any E11 code change (and `obstacle_mode=false` does not reach the new code anyway).
* **Regression check vs `baseline/`:** 114 of 115 runs identical in outcome, time, contact, collisions, MPC solves and
  tracking error. The only difference is level 4 s4, the one scenario the generator fix changed. Success 30/115 (26 %) in
  both; car–obstacle collisions 252 → 249 (the level 4 s4 difference). **Walls now counted: 1 run touches a wall.**
* `baseline_v2/` is the baseline for all comparisons from here on.

## E11 — Static-obstacle stalls (work in progress)

Stall analysis on the 10 static stalls + 1 ball-lost run of `r2_improved_e10` (traces, per-tick debug hooks):
* **Wedged at a junction** (`direct`/`level2`/`sudden` s2 — the same layout — and `level4` s2): the first-order DP's
  footprint–wall check places the car with the *base path's* heading. At the Levine junction the base path turns sharply,
  so any offset of ±0.4 m swings the modelled rear into the walls: the planner saw only a 4 cm sliver free on either side
  of the box, declared the nominal plan blocked and fell back to the *tight* plan (margins × 0.4) through the 0.4 m gap
  between box and wall. The MPC (3 cm margins) could not follow it; the car drove into full lock and stopped with its nose
  at the wall. The scenario's own feasibility check gives a 0.28 m bottleneck clearance (0.57 m passage) on the other side.
* **Forward only:** once wedged, no forward motion fits; the controller never reverses.
* **Targets just behind obstacles** (`near_target` s2–s4): obstacles 0.7–1.5 m before a target on the centreline; the
  ball arrives 0.4+ m beside the target and the controller drives on (s2, s4), or the car wedges (s3).

Changes (all opt-in `Config` fields, defaults = previous behaviour):
* **E11a `unstick_time` (+ `unstick_dist`, `unstick_speed`, `unstick_margin`):** if the car has moved < 5 cm for
  `unstick_time` while the controller wants to move (PUSH/APPROACH/CHASE, not at the target, not a BLOCKED stop), back up
  `unstick_dist` on the constant-steering arc whose end pose points the scoop best at the path ahead of the ball, keeping
  the footprint clear; then the normal APPROACH re-acquires the ball. New mode `REVERSE`. (First version used |v| < 0.03
  as "standing still": never triggered, the speed signal has 2 cm/s noise. A nose already within the margin may back
  away.)
  On the 10: 2 fixed (`level4` s5, `near_ball` s4), 0 collisions (`results/dev_unstick1`).
* **E11b `mpc_tight_scale`** (MPC margins × scale while the plan is tight): no effect on `direct` s2 / `near_target` s3.
  Kept as an option, not used. (First attempt mutated the frozen `MPCConfig`: every solve raised and fell back to
  Stanley — results discarded.)
* **E11c `avoid_wall_heading`** (with `avoid_dp_order=2`): the footprint–wall check is done per DP transition with the
  heading of the planned path itself (9 heading bins, ±0.6 rad, from the slope between the previous and next coarse
  station); after the DP the fine-station wall mask for the QP corridor is recomputed with the chosen path's heading.
  `direct` s2 at t = 1 s: nominal plan no longer blocked, goes left of the box (0.47 m offset).
* **E11d `safety_margin_free`, `safety_governor`:** E11a+c produced 2 collisions on the 10 (`results/dev_wh1`):
  (i) `level4` s7: SEARCH at 0.8 m/s; the safety filter's "evasive steer" assumed the new steering acts instantly, Stanley
  and the filter alternated −0.33/−0.01 rad, the car never turned and the stop came 4 cm before contact;
  (ii) `level4` s2: APPROACH slew steps of 0.075 m/s skip the creep branch; with `safety_margin = 0` a 3 mm predicted
  clearance counted as clear and the plant lag carried the car 4 mm in. Fix outside MPC PUSH: margin floor 2 cm, and a
  governor that caps the speed so the car can stop (`chase_brake`, after `cmd_delay + speed_tau`) before the first
  predicted contact of the worse of the current and the chosen steering.
* **Measured on the 10 with E11a+c+d** (`results/dev_wh2`): success 1 → 4 (`direct` s2, `sudden` s2, `level4` s5,
  `near_ball` s4), 0 collisions. Still failing: `level4` s2, s7, `near_target` s3, `separation` s3 (ball lost),
  `near_target` s2, s4 (drives past the target). Full suite `results/r3_e11` running.
* **Full suite with E11a+c+d (`results/old/r3_e11`): regression.** Static 84/95 → 59/95 (0 collisions), moving 9/15 → 4/15.
  Isolation on level 1 s0 / level 3 s0 (`results/iso_*`): `avoid_wall_heading` alone breaks them; `avoid_dp_order=2`,
  `unstick_time`, the governor alone do not. Two causes found:
  1. `_dp2` sampled the node cost only at coarse stations, so the target pull (on one fine station) was dropped unless that
     station happened to be coarse. Fixed (added at the nearest coarse station). **This bug was also present in E8**, so
     the E8 measurements are void.
  2. The heading model was wrong: the car body was placed back along the ball path's forward *tangent*. A real car's heading
     lags the ball path (the rear axle is on ground the ball has passed), so when the path swings back from a wall, the
     tangent model puts the rear into the wall and the planner refuses to return to the centreline (ball passes the
     target 0.36–0.44 m to the side). Fixed: heading = chord from the previous coarse station.
* **After both fixes, 41-run static dev set** (every static run that failed in r2 or in r3_e11; `results/dev_fix2`): 28/41
  vs 30/41 for r2 — 9 stalls fixed, 11 previously good runs now lose the ball. **Not clearly better → `avoid_wall_heading`
  stays an option (off).**
* **E11a + E11d only (unstick + governor, first-order DP) on the same 41** (`results/dev_ug`): 31/41 vs 30/41, 0 collisions
  (+`level4` s5, +`near_ball` s4, −`separation` s2). **Kept: added to `benchmark.IMPROVED` and the ROS YAML.**
* Owner decision (2026-11-28): ≥ 90 % static success with 0 collisions is enough; the real track has few, sparse
  obstacles (≤ 5 per long side, ≤ 2 per short side, none just after a corner). Stall work stops here. Final check:
  `results/r3_final` (full suite with the new IMPROVED).

## E12 — Final configuration check (`results/r3_final`, full suite, 115 runs)

* `IMPROVED` + E11a (unstick) + E11d (governor, margin floor). Static **85/95, 0 collision runs** (E10: 84/95, 0); `blocked`
  4 controlled stops + 1 ball lost, 0 collisions; moving 7/15, 8 collision runs (E10: 9/15, 6). Changes vs E10:
  +`level4` s5, +`near_ball` s4, −`separation` s2 (static); −`level5` s3, s8 (collisions with movers).
* **Kept** (owner: ≥ 85 % static with 0 collisions is the bar; moving obstacles are an extension).
* Metric check found a **simulator artifact**: `physics.Car.step` snapped the speed to 0 whenever the command was 0 and the
  car moved backwards (written for a forward-only car) → a reversing car stopped instantly (|a| = 96 m/s² in the metrics).
  Fixed (snap only when the speed crosses zero; runs without reversing are unaffected). The 10 suite runs that reversed
  were re-run (`results/r3_final_rev`, merged into `r3_final`; pre-fix rows in `r3_final/pre_plant_fix/`): same outcomes,
  0 collisions, max |a| ≤ 2 m/s².

## E13 — Held-out validation (`results/heldout_baseline`, `results/heldout_improved`)

* Levels 0–4 × seeds 10–13 + 9 static families × seed 5 = 29 unseen scenarios. Original 9/29, 18 collision runs; final
  **25/29, 0 collision runs** (2 reversing runs re-run with the plant fix: same outcome, `results/heldout_improved_rev`).

## E14 — Speed study (`results/speed_v{0.5,1.0,1.5,2.0}`, `results/run_speed_study.sh`)

* 12 static dev scenarios, final configuration, `max_speed = mpc_max_speed = V`, `mpc_max_accel = mpc_max_brake = 1.0`,
  `lat_accel_limit = 3.0`. Success 12 / 11 / 10 / 10 of 12, 0 collisions at every speed; mean time to target 27.5 / 15.5 /
  12.5 / 12.1 s; contact 96 / 87 / 79 / 76 %. Failures are lost balls. 1.5 → 2.0 m/s gains little: the ball-hold limit
  binds in dodges and corners. `level4` s1 (the only reversing run) re-run with the plant fix: same outcome
  (`results/speed_fix_v*`). A first run of this study used the buggy E11c planner and was discarded.

## Kick phase — preparation

* `kick.py`: released-ball roll prediction (rolling, wall bounces, obstacle contacts, target crossing; robust set over
  speed / heading / roll_decel). `test/test_kick.py`.
* Upper bound on the kick gain (speed profiles, obstacle-free Levine loop, 3 m/s² lateral): dribble lap = car-only lap up
  to 1 m/s (the ball-hold limit does not bind below ≈ 1.1 m/s on this map); 2.8 % possible saving at 1.5 m/s, 15.3 % at
  2 m/s.
* `scripts/calibrate_wall.py`: wall restitution from camera data; self-test on simulated bounces: median of 3 bounces within
  0.02 of the true e (0.45–0.85).

## E15 — MPC speed set-point ignores the speed-loop lag (`mpc_lag_comp`)

* **Finding (2 m/s laps):** every dribble-only lap at 2 m/s lost the ball at the first corner. The speed profile and the
  MPC plan were right (planned −0.26 m/s², the ball-hold limit), but the MPC sent `v_pred + a0·0.05 s` as the speed
  set-point; the car's speed loop is a 0.25 s first-order lag, so a set-point 1.3 cm/s below the speed gives only
  ~0.05–0.08 m/s² of braking. The car reached the corner too fast; once turning, the `x_b·ω²` term uses up the whole hold
  budget and braking becomes forbidden (`amin = 0`).
* **Fix:** `out_time = control_period + speed_tau` (`mpc_lag_comp`). Obstacle-free Levine lap at 2 m/s: ball lost →
  **38.2 s, 100 % contact** (profile estimate 37.2 s). A profile braking margin (`profile_brake_scale` 0.8) is not
  needed (39.2 s).
* **Consequence:** the E14 speed-study numbers at ≥ 1 m/s were obtained without the fix (they hold for that controller).
  Not yet in `IMPROVED`; needs the 0.5 m/s regression check first.

## Closed map (`levineclosed`)

* Owner: the real track is a closed rectangle. `scripts/close_levine_map.py` turns free space farther than 1.25 m from the
  ball path into wall. A first version at 1.6 m left pockets at the old openings into which kicked balls rolled and got
  stuck (both kicks of the first closed-loop kick run) → 1.25 m (trims the widest corners by ≤ 0.3 m).

## LiDAR obstacle detection (`lidar_obstacles.py`, `lidar_obstacle_node.py`, `benchmark --perception lidar`)

* Owner: obstacles must be found by the car, not given. Scan → map points (localisation pose) → drop mapped walls
  (12 cm), far points, ball, car → clusters → circles; tracks confirmed after 3 hits, kept when out of view, dropped after
  15 scans in which they should be visible but are not; stable ids (the controller's tracker estimates velocities per id).
* Fit: a single scan sees one face of a box → radius underestimated (outline up to 16 cm outside the circle). Tracks keep
  their points from all viewpoints and fit the enclosing circle, unioned with the single-scan estimate. Evaluated on 4 lap
  layouts × 14 obstacles at the moment the car is 1.5 m before each obstacle: with `radius_scale` 1.3: outline outside
  ≤ 3.8 cm, radius +9.6 cm over the bounding radius; 1.15 (kept): ≤ ~5 cm, ≈ +8 cm; multi-view fit alone: up to 9 cm out.
* Static dev set (12, 0.5 m/s, `results/lidar_dev_v0.5`, radius_scale 1.3): 8/12 vs 12/12 ideal, **0 collisions**; the
  failures are blocked stops at gates (level 3, `narrow`, `near_target`): inflated circles make 0.55–0.75 m gates look
  shut. Re-run with 1.15 in `results/lidar_dev2_v0.5`.
* ROS node smoke test with real ROS 2 (`test/ros_lidar_node_smoke.py`): one obstacle published at 1 cm error.
* Not covered: the f1tenth_gym ROS simulator's scan does not contain the simulated obstacles.

## Kick planner (`kick.py`, `kick_mode`)

* "Release now at the current speed" never wins (≈ −0.5 s everywhere): the dribble speed near a corner is already low.
  The gain is skipping the held-ball braking before a corner, so the kick is a **plan**: dribble at full speed to a
  release point, let the ball go, re-catch it while it rolls once it has slowed to the dribble speed (`plan_release`).
* First plan model let the run-up pass through an earlier corner with the ball held at full speed (ball lost at that
  corner). Fixed: the run-up keeps the ball-hold limits for every curve before the release; only the NEXT corner is
  planned.
* Planned saving per lap (obstacle-free loop, analysis only), vs rolling deceleration of the ball:
  0.35 m/s² (current placeholder): ≈ 0 at 1–2 m/s, ~3.5 s at 3 m/s; 0.20: ~4.7 s of 45 s at 2 m/s; 0.10: ~5.6 s of 62 s
  at 2 m/s. **The rolling deceleration decides whether kicking is worth it — measure it.**
* Closed loop, 2 m/s, roll 0.35: the planner evaluates every corner and correctly never kicks (38.2 s, same as dribbling).
  Roll 0.20: kicks were executed but the balls rolled into the 1.6 m-closing pockets (see Closed map). Re-run in
  `results/lapc_kick*`.

## E16 — Higher speeds with obstacles (closed loop, `benchmark.FAST`)

Closed-loop laps with 14 obstacles (`levineclosed_lap5x2_s0..2`), dribble only, `mpc_lag_comp` (results/lapc_*):
ideal perception 3/3 at 0.5 and 1.0 m/s, 0/3 at 2 m/s (1 car–obstacle collision, 2 balls lost); LiDAR 3/3 at 0.5, 0/3 at
1.0 and 2.0 m/s (balls lost). Clips 09–15 in `videos/`.

* **2 m/s collision** (lap5x2 s0, obstacle 2.4 m past the start): from 1.25 s the MPC plan itself penetrated the obstacle
  by 13–35 cm (it can neither turn nor brake hard enough with the ball held); the PUSH safety filter trusted the plan,
  intervened only at 2.0 s and then braked at the ball's pace (0.26 m/s²); full stop at 11 cm clearance, too late.
  * **`safety_speed_aware`:** look ahead as far as a hard stop needs (`v/safety_hard_brake + delays + 0.4 s`); a predicted
    *penetration* (> 3 cm, `safety_penetration`) that ball-pace braking cannot stop before → brake hard now (lose the
    ball, not hit the obstacle); a mere graze → ball-pace braking as before. (First version used "within 1 cm" as the
    trigger: hard stops on every planned wall graze.) Lap5x2 s0 at 2 m/s: collision → none (4 hard stops, ball recovered
    each time).
  * **`avoid_kappa_speed`:** the planner's curvature cap (0.75 1/m, tuned at 0.5 m/s) let dodges curve more than the
    ball-held yaw-rate limit allows at speed (0.72 rad/s → 0.45 1/m at 1.6 m/s). Near the car (next 2.5 s of travel)
    the curvature a dodge adds is capped at `0.9·w_max/v` (corners themselves keep their curvature). Same lap: 4 → 3 hard
    stops; the rest come from obstacles appearing at the 4 m perception range at 2 m/s (held-ball stopping distance
    ~7.7 m).
* **LiDAR loss at 1 m/s** (S-bend, lap5x2 s0): not late detection (the two obstacles were first reported 4.3 and 6.0 m
  ahead) but inflation: circles 0.24 m vs true 0.15 m beside the path near the walls; the passage became too tight and
  the car stopped hard twice. With the LiDAR's own inflation already a margin, `avoid_margin` 0.05 → 0.02 and
  `mpc_obs_margin` 0.03 → 0.01 (results/dev_lidar_margins_v1.0, FAST preset): lap5x2 s0 and s1 both succeed, 63 s,
  0 losses, 0 collisions, min clearance 8.7 cm. LiDAR detector range 5 → 8 m (look-ahead at speed).
* `FAST` = IMPROVED + mpc_lag_comp + safety_speed_aware + avoid_kappa_speed + car limits (mpc accel/brake 1, lateral 3).
  Batch: results/lapf_{ideal,lidar}_v{1.0,1.5,2.0} (run_fast_laps.sh).

## Kick execution (E17, in progress)

* Closed-loop kick at roll 0.20 lost the ball: the plan assumed a release along the path heading at the release point;
  the car had already started steering into the corner, the ball left ~15° off, hit the outer wall nearly head-on and
  came back behind the car (forward-only → a lap to find it). The predictor itself was right (rest point predicted to
  1 cm from the actual release state).
* Fixes: plans must work for release headings ±0.25 rad (`kick_heading_tol`), and a **final check with the actual ball
  state at the release point** (`_kick_release_ok`) cancels the kick when the ball would roll back / hit an obstacle /
  stop at a wall. Re-run: the check cancelled the planned kick ("would roll back"), lap 44.9 s vs 46.0 s dribbling.
* Finding: on this loop (90° corners, 1.5–2 m corridor) a ball released before a corner hits the outer wall about
  head-on and comes back; a useful kick has to leave during the turn, which the ball-held car cannot do at speed. The
  hybrid controller therefore mostly (correctly) chooses to dribble; kicking is a target-approach / long-corner tool on
  this map.

## E15b — Speed-lag fix corrected

* The first version led the set-point by `a0·(control period + speed_tau)`: ~20 % more braking than planned (enough to
  exceed the ball-hold margin when stopping on a target) and, from standstill, a fast start in a corner where the MPC's
  low-speed steering locked the wrong way (`levine2nd_level0_s0` at 2 m/s: ball lost; without the lead: success).
* Now: `v_cmd = v_pred + a0·speed_tau` when braking, or when accelerating above 0.5 m/s. 2 m/s (`results/iso_fast_lag4`,
  FAST preset): closed lap 39.5 s, level 0 / 1 / 2 s0 10.6 / 10.6 / 9.7 s, all 100 % contact.
* All `FAST` results before this correction were discarded (lapf_*, dev_tkick_*, iso_fast_*); the batch
  `results/run_fast_laps.sh` was re-run.
* Also: `ExternalShutdownException` caught in every node's `main()` (Ctrl-C / launch shutdown no longer prints a
  traceback; with a fallback for stubbed rclpy).

## E17b — Finish release (`kick_target`)

* With `kick_mode`, when the target is within `kick_plan_ahead` and no corner is in between: compare "brake the held ball
  to rest on the target" (ball-hold budget) with "arrive at v_r and let the ball roll v_r²/(2·roll_decel) onto it". Only
  releases that land inside 0.8 × target radius for a rolling deceleration ±15 % are allowed (≈ the last 2 m at ≈ 1 m/s).
  The final check at the release point re-predicts with the actual ball state; after the release the car stops.
* Note: the benchmark counts success when the ball first ENTERS the target circle, so the target stop is already
  generous; the finish release matters most when the ball must come to rest on the target.

## E16b — FAST preset, closed-loop laps (`results/lapf_*`, run_fast_laps.sh)

FAST = IMPROVED + mpc_lag_comp (corrected) + safety_speed_aware + avoid_kappa_speed + car limits; LiDAR runs also with
avoid_margin 0.02 / mpc_obs_margin 0.01 and the 8 m detector range. 4 laps per cell (1 obstacle-free + 3 × 14 obstacles):

| | 1.0 m/s | 1.5 m/s | 2.0 m/s |
|---|---|---|---|
| ideal perception | 4/4, 63.6–63.9 s, 0 losses | 4/4, 44.5–44.9 s, 0 losses | 4/4 (39.2, 39.5, 43.0, 86.3 s; 7 losses in 2 laps) |
| LiDAR | 4/4, 63.6–64.5 s, 0 losses | 2/4 (+1 stall, +1 ball lost) | 3/4 (39.5, 95.7, 354.6 s; 1 ball lost) |

**0 car–obstacle and 0 car–wall collisions in all 24 laps** (before: 1 collision + 2 balls lost at 2 m/s ideal; LiDAR
0/3 at 1 m/s). LiDAR 1.5 m/s failures: s2 — ball pushed out beside an obstacle in the S-bend at 1.47 m/s, rolls into the
leftover pocket of the old junction opening and stops where the forward-only car cannot reach it; s1 — the target is
2 m after a corner exit, the ball leaves the corner ~0.4 m off-centre and passes beside the target circle, the car
drives another lap.

## E17c — Hybrid (kick_mode) vs dribble-only on closed laps (`results/lapk_*`, run_kick_laps.sh)

FAST preset, ideal perception, 4 laps per cell (1 obstacle-free + 3 × 14 obstacles); simulated ball and the controller
use the same rolling deceleration.

| | dribble only | kick_mode |
|---|---|---|
| 1.5 m/s, roll 0.35 | 4/4 (44.5–44.9 s) | identical |
| 1.5 m/s, roll 0.20 | 4/4 (49.1, 50.3, 50.4, 100.9 s) | 4/4 (49.1, 50.3, 50.4, 98.7 s) |
| 2.0 m/s, roll 0.35 | 4/4 (39.2–86.3 s) | identical |
| 2.0 m/s, roll 0.20 | 2/4 (46.7, 129.2 s) | 2/4 (48.1, 129.2 s) |

* The hybrid controller is safe (0 collisions) but does not shorten the lap on this track: the planner declines almost
  every corner (a ball released before a 90° corner of a 1.5–2 m corridor meets the outer wall nearly head-on and comes
  back), and where it did kick (2 m/s, roll 0.20, no obstacles) the lap was 1.4 s slower (re-acquisition).
* What would change this: a freer-rolling ball AND a faster re-acquisition, kicks during the turn (the car would have to
  turn faster than the ball-hold limit allows, i.e. release before the turn and take the corner without the ball), or a
  track with wider / more open corners. On this map, keep dribbling; kick_mode stays off by default.

## E18 — FAST at 0.5 m/s full suite; live ROS runs; obstacle subscription starvation in ball_push_node

* **FAST at 0.5 m/s, full suite** (`results/r4_fast_v0.5`): static 84/95 (IMPROVED: 85/95), 0 collision runs, mean time
  29.0 s (31.0); moving 7/15 (7/15) but the `dynamic` family drops 5/5 → 2/5 (3 collisions) while level 5 gains. →
  FAST is not made the default: IMPROVED at 0.5 m/s / with moving obstacles, FAST for higher speeds with static obstacles.
* **Live ROS runs** (f1tenth_gym_ros, `results/ros_live2/`): level 0 s0 success; level 3 / 4 s0 **collided** (2–4 times),
  repeatably. A throttled status log in ball_push_node showed "obstacles known: 5" in SEARCH but **0 once in PUSH**:
  every sensor subscription shared one MutuallyExclusive callback group and each waits for the lock the control loop
  holds during the (heavy) MPC / planner update; rclpy serves ready subscriptions in creation order, and the obstacle
  subscription (created last) starved; ObstacleTracker dropped the obstacles after `obstacle_timeout` 1 s, so the
  controller drove as if the corridor were empty. The offline simulator never exercises the node, so it was invisible
  there; the earlier single live success (level 2 s0) was luck.
* **Fix:** the obstacle subscription gets its own callback group; executor threads 3 → 4. Live: level 3 s0 2/2 success
  (27.3, 27.6 s, 100 % contact), level 4 s0 1/2 (27.4 s; the other run spent ~48 s in SEARCH before seeing the ball at
  the start, a separate issue), **0 collisions in all 4**, obstacles known throughout.
* Also while debugging: several of my debug launches were left running (failed kills) and loaded the machine; only
  process groups of my own launches were stopped. `sim_obstacles.launch.py` gained `params:=<file>` (extra parameter
  overrides for ball_push_node).
* Relevance for the real car: the same node runs there (obstacle_file / lidar_obstacles topic) — this fix matters.

## E17d — Kick clips and a flaw found while making them

* The current kick logic made one kick in 8 short scenarios at 2 m/s (`results/kick_demo_v2.0`): a finish release in
  level 1 s0 (success 10.42 s vs 10.61 s dribble-only). Clip: `videos/18_kick_finish_release_2ms.gif`.
* **Flaw:** in the closed-lap runs (E17c) the current version never reached KICK. In the one slower lap (2 m/s,
  roll 0.20, 48.1 vs 46.7 s) a corner kick was planned, the car ran up without the held-ball braking, the release check
  then cancelled the kick, and the car entered the corner too fast with the ball (3 losses). Fix to do: run the final
  release check (or abort) early enough in the run-up that ball-pace braking for the corner is still possible, i.e.
  re-evaluate the release with the predicted release state while the remaining distance ≥ the held-ball stopping
  distance.

## E19 — Speed cap up to the car's 5 m/s: does kicking take over at corners? (`results/v5*`, run_vmax5.sh)

* **Planning model** (closed loop, no obstacles, profiles with 3 m/s² lateral, speed_up 2 m/s²): with the ball held the
  car never exceeds ~3.3 m/s (roll 0.35) / 2.5 m/s (roll 0.20), whatever the cap — the held-ball braking (≈0.26 m/s²)
  before each corner eats the 18 m straights. Dribble lap 33.5 s at caps ≥ 4 m/s vs car-only 18.5 s at 5 m/s.
  Planned corner kicks (exact release heading) save 2.7 / 1.6 / 3.0 / −0.3 s per corner at a 5 m/s cap (≈ 7 s of a
  33.5 s lap, ~22 %); at 2 m/s ≈ 0 → **in the model, kicking does take over at corners at high speed.**
* **But the gain is fragile:** for the first corner, releases 1–4 m before it save 2.5–3.3 s with the exact heading; with
  a release heading error of ±0.1 rad (6°) every candidate becomes unsafe (ball rolls back or stops at a wall). The
  robust planner (±0.25 rad) refuses all.
* **Closed loop, 5 m/s cap, roll 0.35:** dribble-only loses the ball at the first corners (the car overshoots its
  profile while accelerating hard, then may only brake at the ball's pace); with `profile_brake_scale` 0.7 it succeeds:
  **37.9 s, top 2.81 m/s, no loss**. kick_mode (robust): identical (declines every corner). kick_mode with
  `kick_heading_tol` 0: plans a kick, runs up at 3.4 m/s, the final check with the actual ball state cancels it, and the
  ball is lost in the corner (the E17d flaw).
* Conclusion: on this rectangle the potential is there at high speed (~20 % in the model), but realising it needs
  (a) release-heading precision of a few degrees (= a car that holds its heading exactly at release) or a different kick
  (e.g. a straight release well before the corner plus a planned bank shot), and (b) the early-abort fix of E17d. Next
  round, task 4 in prompt.txt.

## E20 — Real-time readiness of ball_push_node (/drive at 10 Hz in the ROS simulator)

* **Profile** (`scripts/profile_tick.py`, offline, level 4 s0, IMPROVED): one `update()` 16–17 ms mean, p95 31 ms; MPC
  solve 11.4 ms mean; planner replan 9.7 ms per plan (every 0.25 s), first plan ~80 ms (planner construction); safety
  filter 0.7 ms; kick logic ≈ 0 when off. The tick fits 50 ms offline, so the live 10 Hz was not the controller alone.
* **Live, before** (`results/ros_rt/before_l4`, level 4 s0): /drive 9.7 Hz, 124 gaps > 0.1 s; the node's own tick log:
  duration 75–128 ms mean. Cause: the gym bridge publishes odom (and scan) at **250 Hz**; with rclpy's Python
  `MultiThreadedExecutor` (4 threads) the executor's per-message bookkeeping took the GIL from the control tick
  (ball_push_node at ~98 % of one core). The machine itself is also ~1.7× slower while the ROS sim runs (offline profile
  run concurrently with a launch: update 19.8 → 34.3 ms) — a 4-vCPU VM.
* **Fixes** (each measured):
  1. `executor` node parameter, default `events`: rclpy's C++ `EventsExecutor` (Jazzy, `rclpy.experimental`), single
     thread, so the E18 callback-group starvation cannot happen either (callbacks run between ticks). `multi` = before.
  2. MPC: CVXPY's `Parameter.value` setter validates every assignment (projection + `allclose`, ~75 per solve, 22 k calls
     per run = 17 % of the tick). `push_mpc._set` assigns with a shape check only: solve 11.4 → 8.5 ms, results
     identical (`results/rt_check_sync` = `r3_final` on 4 scenarios, bit for bit in the reported metrics).
  3. `avoid_async` (Config, default 0 = in the tick as before): 1 = the planner runs in a background thread and the tick
     keeps the last plan until the new one is installed (ROS configs set 1); 2 = computed in the tick, installed one
     tick later (deterministic offline model of 1). Offline with 2: same outcomes on the 4 scenarios (time ±0.02 s).
* **Live, after** (clean machine, same scenario; `results/ros_rt/clean_*`):

  | executor / planner | /drive Hz | gaps > 0.1 s | tick mean / p95 / max | result |
  |---|---|---|---|---|
  | multi, in tick (before) | 12.8 | 82 | 44–89 / 89–188 / 105–266 ms | success 28.6 s |
  | events, in tick | 19.9 | 2 | 16–18 / 30–31 / 36–61 ms | success 26.5 s |
  | **events, avoid_async 1** | **20.0** | 1 | **14–15 / 16–17 / 28–45 ms** | success 26.1 s |

  (An earlier set of "events" runs was discarded: a stray launch of mine was still running and loaded the machine.)
* The node logs `tick: … Hz, period …, duration …; replan …; mpc …` every 5 s; `ros_episode_monitor.py` now records
  `drive_hz`, `drive_dt_p95/max`, gaps and the first time each mode was seen.
* Real car: no 250 Hz gym topics there, but the same node; `car_obstacles.yaml` sets `avoid_async: 1`.

## E21 — Real-car measured values everywhere (owner's measurements, 2026-11-29)

Measured: wheelbase 0.33 m; scoop apex 0.52 m (ball centre ~0.553 m); LiDAR 0.275 m ahead of the rear axle; ball rolling
deceleration median 0.187 m/s² (→ controller 0.15 = 0.8 × median); wall restitution median 0.563 (0.547–0.609); along-wall
speed kept in a bounce 0.598; camera mount/pitch as configured.

* **Simulator plant** (`physics.py`): `BallParams.roll_decel` 0.35 → 0.187, `e_wall` 0.45 → 0.563, new
  `wall_tangential` 0.598 (applied on wall impacts above `e_speed`), `CarParams.wheelbase` 0.46 → 0.33, true scoop apex
  `SCOOP_APEX_X` 0.475 → 0.52. ROS sim (`ball_sim_node`, `sim_obstacles_levine2nd.yaml`): same ball values (the gym car
  keeps its own 0.3302 wheelbase).
* **Controller** (`Config` defaults and the real-car YAMLs `ball.yaml`, `car.yaml`): `wheelbase` 0.33, `scoop_apex_x`
  0.52, `ball_roll_decel` 0.15, `ball_wall_tangential` 0.598 (kick prediction), `kick_e_wall_lo/hi` 0.547 / 0.609,
  `lidar_offset_x` 0.275 (ball_push_node and lidar_obstacle_node).
* **Reproducing older results:** `benchmark --legacy` (physics.LEGACY_*, benchmark.LEGACY_CFG). Every result before E21
  used the legacy values.
* Consequence to keep in mind: the ball-hold budget is now `hold_margin · ball_roll_decel` = 0.75 × 0.15 = **0.11 m/s²**
  (was 0.26): held-ball stopping from 1 m/s takes 4.4 m (was 1.9 m), from 2 m/s 17.8 m. 0.15 already carries a 20 %
  margin below the measured 0.187, so `hold_margin` 0.75 on top is a double margin (effective 0.6 × measured).
* Tests: four tests encoded the legacy plant (lap-time bound, a kick target distance, a scoop-geometry MPC test, the sim
  node's settle time); pinned to legacy values where they test logic, or the bound relaxed (lap < 40 s).
* Closed-lap re-run: see E21b.
* Also part of E21: scenario generation keeps the geometry it was written with (`scenarios.GEN_APEX_X` 0.475), so scenario
  sets are identical across parameter changes; `scenarios.start_pose()` moves the car back by the scoop difference when a
  scenario starts with the ball in the scoop (offline and in the ROS launch). Before that fix the ball started 4.5 cm
  *behind* the new scoop's back wall. `--legacy` now reproduces `r3_final` exactly (level 2 s0 27.57 s, level 3 s1 31.04 s).
* Effect of the measured plant on IMPROVED at 0.5 m/s (ablation, `levine2nd_level2_s0` / `level3_s1`): ball values alone
  fewer losses (0 / 0), geometry alone +2 losses each, together with the camera 5–6 losses: every loss is a full stop of
  the IMPROVED PUSH safety branch ("plan within 1 cm and car within 5 cm → v = 0"), which the longer scoop triggers more
  often. With `safety_speed_aware` (FAST's branch): 0 losses on 7 of 8 dev scenarios, but one collision in
  `level4_s2` (a stall case): after the hard stop the car crept on at ball-pace braking. → E23.

## E22 — Camera model and pitch

* The detector uses depth aligned to colour and the colour `camera_info`, so the **colour** field of view applies
  (D435 ≈ 69.4° × 42.5°), not the 87° depth FOV the simulator assumed. With the lens at cam_x 0.29 / cam_z 0.18 m and
  the configured **30° pitch**, the whole ball is in the image only from 0.46 to **~1.0 m** ahead of the rear axle
  (it agrees with the config note "ball in the claw reads 29 cm from the camera": slant 0.30 m at this geometry).
* `physics.CameraParams` now models x, z, pitch, horizontal and vertical FOV (whole ball inside the image); `ball_sim_node`
  has the same parameters; `LEGACY_CAMERA` (+ `--legacy`) = the old model. `benchmark --cam pitch_deg=…`.
* Geometry (`scripts/camera_pitch_study.py`): the ball in the scoop is visible from 15° up (margin +0.8° at 15°, +4.8° at
  19°); the far limit is the 4 m depth limit up to ~22°, then 2.0 m at 25°, 1.0 m at 30°.
* Closed loop (IMPROVED, measured plant, 12 recovery-heavy scenarios, `results/pitch_p*`):

  | pitch | success | collision runs | time in SEARCH (sum) |
  |---|---|---|---|
  | 15° | 7/12 | 0 | 281 s |
  | 19° | 7/12 | 0 | 281 s |
  | 25° | 7/12 | 0 | 381 s |
  | 30° | 5/12 | 0 | 543 s |

  15° and 19° are identical (both see out to 4 m). **Recommendation: 19°** (17–21° all fine; margin both ways for the
  mount). Now the default in the simulator, `ball_sim_node`, `ball.yaml`, `car.yaml` and the detector's default.
  REAL_CAR_GUIDE §5d: how to set and check it (`scripts/check_ball_visibility.py`).
* The failures left at every pitch: `separation` 4/4 lost (the freer-rolling measured ball rolls ~6.5 m after a knock),
  `approach_angle_s1` (the ball starts at 41° bearing, outside the colour FOV, never seen). → E23.

## E23 — Recovery when the ball is lost close by (opt-in `recover_reverse`), `safety_latch`

* Cause of the old live "48 s in SEARCH" (`results/ros_live2/fix_l4_1`) and of the `separation` failures: the ball comes
  to rest 0.3–0.7 m from the car beside the scoop. The camera loses it at that range/bearing, and after `lost_time` SEARCH
  drives on along the path although the tracker still knows where the ball is (11 cm error). A forward-only car then
  needs a lap to see it again.
* `recover_reverse`: in SEARCH with an estimate within `recover_dist` (1.5 m) of the scoop, last seen < 10 s ago → back up
  (the existing unstick manoeuvre, steering chosen to point the scoop at the path ahead of the ball), at most 2 times per
  loss. Never seen at all (e.g. `approach_angle_s1`, ball at 41° bearing, outside the ±34.7° colour FOV): sweep the camera
  by backing up on a full-lock arc to the left, then to the right.
* 24-scenario static dev set (IMPROVED, measured plant, 19°): base 19/24, 45 losses; + recover_reverse 20/24;
  **+ recover_reverse + safety_speed_aware 22/24, 12 losses, 30.0 s vs 31.1 s on the common successes**, but 1 collision
  run (`level4_s2`, a dense level-4 stall case): after a hard stop the car crept on at ball-pace braking into a 1.4 cm
  graze. `safety_latch` (after a hard stop, stay stopped while the plan still penetrates) does not catch it (the
  penetration is below `safety_penetration`). Stopping hard for grazes too brought back the 0.5 m/s losses → reverted.
  `safety_stop_slack` −0.05: no change. Owner (2026-11-29): dense layouts / slaloms are not needed; IMPROVED left
  unchanged, the flags stay opt-in.

## E24 — Lap time with the measured plant (FAST, dribble only, closed 4-lap set)

* Speed caps (`results/lapv_*`, profile_brake_scale 0.7, ideal perception 4 m):

  | cap | empty lap | 3 laps × 14 obstacles |
  |---|---|---|
  | 1.5 | 60.0 s | 136.6–143.7 s, 3–5 losses each |
  | 2.0 | 59.2 s | 0/3 (balls lost / stall) |
  | 3.0 / 5.0 | 56.6 s | 0/3 |

  (Legacy plant: 44.5 s at 1.5, 39 s at 2.0.) The held-ball budget 0.11 m/s² is the limit. With obstacles, the car meets
  an obstacle reported 4 m ahead at a speed it cannot slow down from with the ball held; the speed-aware safety filter
  stops hard, the ball is lost and rolls on (the freer ball rolls ~2× as far), up to 75 s in SEARCH.
* Levers at 1.5 m/s (`results/e24_*`): obstacle range 8 m (what the LiDAR detector reports) alone: s1 55.9 s, others no
  better. `hold_margin` 0.9 (0.15 already is 0.8 × the measured 0.187) alone: 1 loss per lap, still ~140 s. **Both:**
  empty 56.5 s, s0 **55.4 s**, s1 **53.7 s**, 0 losses; s2: a 1 mm graze of an obstacle at 1.3 m/s in a curve — the
  yaw-rate term x_b·w² used the whole budget, so the MPC could not brake at all. → `profile_turn_scale` (steady turns
  use only this fraction of the budget).
* `profile_turn_scale` 0.7 (steady turns use 70 % of the budget) with range 8 + hold 0.9: worse (s0 lost, s1/s2 139–143 s;
  2.0 m/s: 142–153 s or lost) → stays 1.0 (off).
* Best dribble-only setting found: FAST + `--obs-range 8` (LiDAR range) + `hold_margin` 0.9, 1.5 m/s: 53.7–56.5 s,
  0 losses, but 1 of 3 obstacle laps with a 1 mm graze. Not yet a preset (needs the graze fixed and a LiDAR check).
  Empty loop, cap 5 m/s: 56.6 s (hold 0.75) / **52.75 s (hold 0.9)**.
* Clips: `videos/20_measured_plant_obstacle_lap_53.7s.gif`, `videos/21_measured_plant_FAIL_hardstop_before_dodge.gif`.

## E25 — Kicking with the measured ball (E17d fix, robustness)

* Planning model (`scripts/kick_potential.py`, empty closed loop, 5 m/s cap, hold 0.9): best release per corner saves
  **24 s per lap with the exact release state**; robust to ±0.1 rad heading and the e_wall range: 9.3 s; also robust to
  ±0.25 m release position: **5.9 s** (mostly the corner at s = 61, +4.2 s). (E19 with the legacy ball: ~7 s exact, 0
  robust.)
* **E17d fix, `kick_commit`:** at planning time the commit point is computed (the last point where the run-up, which
  has no held-ball braking, is still at or below the held-ball profile, i.e. the kick can still be called off). There
  `_kick_commit_ok` re-predicts the release with the ball's current lateral offset and the car's heading error. It calls
  the kick off if needed. Otherwise it commits, and the release happens at the release point without the late
  cancellation that left the car too fast with the ball (E17d). (A first version had an AttributeError in the commit
  check: 30 controller errors, ball lost. Fixed.)
* **`track_walls`:** the tracker's free-ball prediction ignored walls. After a kicked ball bounced out of view the
  estimate rolled on through the wall, 2+ m off, and recovery searched in the wrong place. Now opt-in: bounces off the
  map walls.
* Closed loop (empty loop, 5 m/s, hold 0.9, recover_reverse; dribble-only 52.75 s):
  - kick_commit, ±0.1 rad: commits the corner-29.7 kick; the actual release is 0.2 m earlier and 0.09 rad off the
    commit-time prediction, the ball comes to rest against the wall in the corner pocket, and the car cannot get behind it
    (also with track_walls: it stays next to the ball but loops PUSH/APPROACH/REVERSE) → lost. The release-time check
    had predicted exactly that.
  - + `kick_pos_tol` 0.25 (robust to the release position as well): the planner declines corner 29.7 (robust saving
    0.4 s < margin); for corner 61 the commit check calls the kick off ("would stop against a wall": the ball sat 9 cm
    off-centre in the scoop). **52.75 s, identical to dribbling, 0 losses.**
* Conclusion so far: kicking is now safe (it plans, commits or calls off in time, never leaves the car too fast with the
  ball), but on this 1.5–2 m corridor loop the kicked ball's outcome is chaotic: ±10 cm or ±0.1 rad at release decides
  between "rolls on into the next leg" and "rests in the corner pocket". To gain the planned ~4–6 s per lap, the release
  state must be controlled: centre the ball laterally before the release (the MPC's ball-lateral goal), hold the heading
  on the straight, or pick releases whose rest points stay clear of the pockets over a wider set (the corner-61 release
  at offset −1 m is the candidate). Next round.

## E26 — Live ROS runs after E20–E25; finish release with the measured ball

* Live ROS simulator (`results/ros_live3`, `run_ros_live3*.sh`; measured ball in ball_sim_node, 19° camera, EventsExecutor
  + async planner):

  | run | result | time | car–obstacle / wall | ball held | /drive |
  |---|---|---|---|---|---|
  | IMPROVED level 0 / 2 / 3 s0 / 3 s1 / 4 s0 | **5/5 success** | 26.1 / 26.4 / 27.6 / 30.9 / 26.3 s | 0 / 0 | 98–100 % | 19.6–20.1 Hz |
  | closed lap 14 obstacles, FAST, cap 0.5 (see below) | success | 126.5 s | 0 / 0 | 100 % | 20.0 Hz |
  | same, LiDAR in the loop (`lidar_obstacles:=true`) | success | 127.4 s | 0 / 0 | 99.8 % | 20.0 Hz |
  | same, FAST 1.0 m/s, ground-truth obstacles | target reached, **1 obstacle contact** | 67.2 s | 1 / 0 | 79 % | 20.0 Hz |
  | same, FAST 1.0 m/s, **LiDAR in the loop** | **success** | 67.3 s | 0 / 0 | 73 % | 20.0 Hz |
  | IMPROVED level 3 s0, LiDAR in the loop | no success (BLOCKED most of the run), 0 contacts | — | 0 / 0 | — | 20.0 Hz |

  Notes: the "FAST 1 m/s" laps first ran at 0.5 m/s: the launch's `max_speed` argument (default 0.5) overrode the params
  file. Fixed: `max_speed` now defaults to '' (= from the config files). `lidar_obstacle_node` was not an installed
  entry point (no rebuild since it was added); the launch now runs it as a module with the venv Python. The level 3 / 4
  LiDAR failures also happen offline with `--perception lidar` (dense obstacle pairs: not needed, owner). The 1 m/s
  ground-truth contact is the curve/dodge graze of E24 (task 1 of the next round).
* Finish release (`kick_target`) with the measured ball: it was evaluated only once, 14 m ahead at low speed. Now
  re-evaluated every second until a plan commits (kick_mode only). Still no gain: a release must be slow (≲ 0.75 m/s) to
  land inside the target for a ±15 % rolling-decel error with this free-rolling ball, so the saving stays < 0.5 s
  (`kick_margin`). With `kick_margin` 0.05 plans are made but the held ball enters the target circle (the benchmark's
  success) before the release point, so no KICK happens (`results/kick_clips_*`). A finish release only pays if the
  ball has to come to REST on the target.
* Corner-kick variants on the empty loop (5 m/s cap, hold 0.9): heading ±0.05 rad / no position tolerance: declines
  everything, 52.75 s; ±0.1 rad without (or ±0.1 m) position tolerance: commits the corner-29.7 kick, ball rests in the
  corner pocket, stall (`videos/23_kick_corner_FAIL_ball_in_corner_pocket.gif`).
* Clips: 22 (empty lap 52.8 s), 23 (corner-kick failure). There is no successful-kick clip with the measured ball yet.

### E22b — camera FOV from the real camera_info (2026-11-29)
Owner's K at the 640x480 colour stream: fx 612.198, fy 612.150, cx 303.5, cy 246.2 -> FOV 55.2 x 42.8 deg (the E22 model
used 69.4 x 42.5, the D435 16:9 value). physics.CameraParams, ball_sim_node and camera_pitch_study.py updated. Pitch
study rerun: the ball in the scoop is visible from 15 deg up, the far limit is the 4 m depth limit up to ~22 deg ->
19 deg stays the recommendation. The narrower HFOV (+-27.6 instead of +-34.7 deg) means balls off to the side are found
later. Check: the E22 recovery set at 19 deg with the new FOV (results/pitch_p19_fov55): 7/12 success, 0 collisions,
t_target 32.3 s -- the same as with 69.4 deg (7/12, 32.4 s). test_core's nominal lap starts with the ball at +28 deg in
a curve and the default controller (no sweep: recover_reverse is opt-in) waits forever with the new FOV, so that logic
test pins the old FOV. The E23-E26 lap/kick numbers were not rerun (the ball is held in view there).

### E27 — measured actuator values (identify_actuators.py, 5 runs on the car, 2026-11-30)
Owner's runs: speed delay 0.00-0.09 s (median 0.06), speed_tau 0.14-0.21 s (median 0.19), fit rms 0.03-0.04 m/s:
consistent -> `cmd_delay` 0.06, `speed_tau` 0.19, `lead` 0.14 (= 0.06 + steer_tau) in Config and the simulator
(CarParams.cmd_latency / speed_tau). The steering fit is NOT valid: effective wheelbase 2.2 m / inf / 38.9 m / inf /
0.27 m (true 0.33) = the recorded heading barely responded to the +-0.15 rad steps in 4 of 5 runs (steer_tau 0.49 =
the grid limit). `steer_tau` stays 0.08 until a valid run (check that /pf/pose/odom updates its heading during the run
and that the wheels really turn). `--legacy` keeps the old 0.10 / 0.25 / 0.18 (LEGACY_CAR, LEGACY_CFG).
Checks with the new plant + controller values:
* 12-scenario recovery set (IMPROVED, results/act_check_dev12): 9/12 success, 0 collisions, t_target 30.7 s (was 7/12, 32.3 s).
* E24 best lap setting (FAST 1.5 m/s, --obs-range 8, hold_margin 0.9; results/act_check_r8_h09): lap0x0 55.7 s (56.5),
  lap5x2_s0 50.8 s (55.4), s1 52.5 s (53.7), s2 no collision any more (was the 1 mm graze) but one ball loss and a long
  recovery: 133.6 s. Min obstacle clearance 7-9 mm on lap5x2 (was 11 mm).
* test_avoid_mpc near_ball: contact 0.81 (was 1.00; the speed_tau change alone gives 0.91 and both 0.81), no loss ->
  bound relaxed to 0.75.

## E28 — First real-car test (owner, 2026-12-01): LiDAR obstacle mode, actuator script, path, ball detection (2026-12-02)

Owner's report (owner_findings.txt): `car.launch.py` without obstacles works well on the car. With
`obstacles:=true lidar_obstacles:=true` the car swerved from the ball at the last moment, stalled (wheels turning, no
motion), and `/lidar_obstacles` showed obstacles on an empty track (saved in "Obstacle Topic Outputs": obs.txt = one
r 0.12 obstacle at the lap start; obs-after-some-time.txt = 18 obstacles, ids up to 209, one r 0.93). The actuator fit
gave wheelbase inf again; the car clipped walls in corners; ball detection failed at times (4 screenshots).

Findings:
* **Stall = REVERSE clipped to 0 (certain).** `ball_push_node.publish_drive` clipped speed to [0, max_speed]. The
  obstacle-mode unstick / recover_reverse manoeuvre commands -0.3 m/s and steers, so on the car (and in the live ROS
  sim) it stood still with the wheels slewing. Fixed: negative speed in REVERSE mode down to -unstick_speed
  (`allow_reverse`, default true).
* **LiDAR phantoms (hypotheses from the logs; the obstacle pipeline never uses the camera depth).** (a) The real scan
  sees the ball; points were removed only within 0.15 m of the ball estimate, and a track is confirmed after 3 scans
  (75 ms at 40 Hz) and then remembered as static. (b) Wall points that miss the map by > 0.12 m (pose heading error /
  scan-pose timing: 0.02 rad = 10 cm at 5 m; people; furniture) become remembered obstacles. A synthetic bag with
  0.02 rad heading noise on the Levine map reproduces a 0.75 m phantom with the old settings, not with the new ones
  (`scripts/replay_lidar_bag.py --compare`).
  New detector options (class defaults = old behaviour; real-car values = `lidar_obstacles.CAR_DETECTOR` =
  config/ball.yaml): `min_width` 0.10 (across-beam width: the 6.7 cm ball is never an obstacle), `ball_exclude` 0.25,
  `ball_track_clear` 0.12 for ball-sized tracks only, `max_track_radius` 0.5 plus a 1 s "moving zone" (people),
  `wall_reject_per_m` 0.02. Node: pose interpolated to the scan stamp, `~/points` debug topic, stats log (wall
  residual, pose age, rejections). ball_push_node drops ball-sized topic obstacles centred on its ball estimate.
* Offline check (`benchmark --perception lidar --lidar-ball`, new option: the simulated scan hits the ball; IMPROVED
  0.5 m/s; 10 approach_angle/separation runs + lap5x2 s0/s1; results/e28_*):

  | detector | ball in scan | success | vehicle–obstacle collisions |
  |---|---|---|---|
  | old | no (reference) | 5/12 | 0 |
  | old | yes | 6/12 | 0 |
  | car, first version (confirm 5, move_tol 0.3) | yes | 5/12 | **5** |
  | car, final (confirm 3, move_tol off) | yes | 5/12 | 0 |

  The owner's failure did NOT reproduce: the simulated ball estimate stays within the exclusion zone (also with
  `--cam p_detect=0.5 --cam range_sigma2=0.03`: old 5/5, car 5/5, 0 collisions; results/e28_badcam_*). The 6-7 failing
  approach/separation runs fail with every detector (ball lost: the pre-existing recovery weakness, E22b).
  (Final row re-run after the E29 detector changes: 5/12, 0 collisions.) Two first-version filters were harmful and are off: `confirm` 5 confirmed obstacles too late (separation s0/s1
  collisions gone with 3); `move_tol` 0.3 dropped a static box whose single-scan centre shifts with the viewpoint
  (lap5x2_s0: −0.12 m contact; with move_tol off, success, 0.10 m clearance). One-at-a-time ablation on those runs.
* **identify_actuators bug (certain, reproduced).** The heading fit used the whole 16 s with no steering-offset term: a
  trim of −0.02 rad gives exactly the owner's steer_tau 0.49 / wheelbase inf (+0.01..0.04 gives 0.19..0.08 m). The fix
  fits only the steering window with a trim term (selftest with ±0.02 rad trim: steer_tau, wheelbase and trim
  recovered). It prints heading-swing and pose-rate checks and records with a background executor (the old
  spin_once loop ran at capacity at ~90 msg/s).
* **Corner clipping (path).** `levine_ball_path.csv` (real car) keeps the ball 0.30 m from the walls. On
  maps/levine_2nd.yaml (same frame), with the car following 0.55 m behind, the car body clears the walls by 3–6 cm in
  the corners and is 0.135 m inside the wall at s≈39 m (`scripts/make_car_path.py check`). The simulator's
  `ball_path_levine2nd.csv` gives ≥ 0.23 m and is now ball.yaml's waypoint_file. A steering trim (above) may add to it.
* **Ball detection.** The screenshots show floor speckle or patches picked as the "largest blob", the ball's floor
  reflection merged into the blob, and far balls below min_area. New `ball_vision.py`, `detector: core`: inscribed
  circle (distance transform) + size check against depth / ground plane + horizon rejection. 640x480 frames: core
  4/4 within 6 px, old rule 0/4 (test_ball_vision.py). The frame with the detector's own readout (x 1.14, y +0.23)
  back-projects to a ball centre 0.10 m above the floor with pitch 19°; 23.5° fits it, and the plane-expected ball
  size of three frames (ratios 1.05 / 0.85 / 1.01). The node now logs the pitch that fits; x/y change < 1 cm.
* Camera mount cam_x 0.295 / cam_z 0.175 everywhere (`--legacy` keeps z 0.18). Tests: 40 pytest, mock ROS wiring,
  LiDAR node and detector node ROS smoke tests pass.

## E29 — LAP preset (prompt task 1) with the real-car LiDAR detector; the held ball's LiDAR shadow (2026-12-02)

`benchmark.LAP` = FAST at 1.5 m/s + chase 1.6, profile_brake_scale 0.7, hold_margin 0.9 (the E24/E27 best),
`config/car_lap.yaml`. 7 laps: lap0x0_s0 + lap5x2_s0..s5, `--perception lidar` (8 m detector range).

| perception | success | obstacle collisions | notes |
|---|---|---|---|
| ideal, `--obs-range 8` (s0–s5 only) | 2/6 | 0 | s0 131.7 s (E27: 50.8 s), s1 52.0; 4 ball losses |
| LiDAR, old detector, no ball in scan (s0–s5, margins 0.02/0.01) | 1/6 | 0 | 5 ball losses |
| LiDAR, old detector, ball in scan | 1/7 | 1 (+1 wall) | |
| LiDAR, car detector, ball in scan, first version | 2/7 | 3 | min_width rejected the slivers of obstacles |
| LiDAR, car detector, ball in scan, final | 2/7 | 1 | s3: hidden in the ball's shadow |
| LiDAR, car detector, no ball in scan, final | 3/7 | 0 | 2 stalls, 2 ball losses |

* **The LAP preset is not robust at 1.5 m/s on the 5x2 layouts in the current plant**: ball losses dominate with every
  perception (E27's 50.8 s on s0 became 131.7 s after only the 5 mm camera-mount update: chaotic at this speed).
  `config/car_lap.yaml` is marked NOT VALIDATED. Prompt task 1 stays open: ball-loss robustness at 1.5 m/s first.
* **min_width vs occlusion (fixed).** Diagnosis by tracing the detector before each collision (s2, s1). (a) An obstacle
  straight ahead behind the held ball shows only as 4–9 cm slivers at the edges of the ball's shadow; min_width
  rejected them. (b) A confirmed obstacle whose visible part shrank was rejected scan after scan, counted misses and
  was forgotten 1 m before the car reached it. Now a narrow cluster is kept when a nearer return borders it (an
  occlusion edge) or when it belongs to a confirmed track. Only a free-standing narrow cluster (a ball) is rejected.
  Unit tests for both cases; the scene of (a) fails with the E28 version.
* **The held ball's shadow (hardware).** If the scan plane cuts the ball, the held ball 0.28 m ahead of the LiDAR
  shadows ±7° straight ahead. In lap5x2_s3 an obstacle 3.3 m ahead stayed hidden until 2.25 m, too late with the
  ball-hold braking budget, and every detector collides. REAL_CAR_GUIDE §5e: check `/scan` with the ball in the
  scoop and raise the LiDAR if it sees the ball.
* Regression set (E28 12 runs, IMPROVED 0.5 m/s, ball in scan, final car detector): 5/12, 0 collisions, the same as
  the no-ball old-detector reference.

## E30 — Real-car bag lidar_dbg_1203_1648 (owner, 2026-12-03): stalls, ball avoidance, obstacle memory (2026-12-04)

Bag: 99 s, `car.launch.py obstacles:=true lidar_obstacles:=true`, max_speed 0.5, deadman held throughout (owner).
Topics: /scan, /pf/pose/odom (11 Hz: the particle filter runs at 11-15 iterations/s), /odom (VESC, 50 Hz), /drive, modes,
/ball/position (2.8 Hz), /lidar_obstacles, ~/points, /rosout. Analysis scripts: scratch (replay of the detector on the bag
in the venv, no ROS).

Findings (all from the bag; "certain" = directly visible in the data):
* **Two different stalls.**
  (a) 16.5 s in 9 episodes where /drive asks 0.50 m/s, nothing is within 1 m ahead (scan ±40°), the car is 0.4-0.55 m
  from the mapped walls, yet the VESC speed is exactly 0 (0.49 -> 0 within ~0.2 s, i.e. an active brake, then a sudden
  restart after 1-5 s). Certain: the command does not reach the motor; not the controller, not a wall. Cause downstream
  of /drive (mux priority input, joystick link, a safety/AEB node, VESC fault) -- not in the bag. ball_push_node now
  warns live ("/drive asks ... but the VESC speed has been 0 ..."); REAL_CAR_GUIDE §5f lists what to record.
  (b) Controller stall (certain, reproduced offline and in sim): the VESC does not turn below ~0.2 m/s (commands
  < 0.1: moving 6 %, 0.1-0.2: 17 %, 0.2-0.3: 50 %, 0.3-0.4: 91 %). From standstill the MPC outputs one tick of
  acceleration (~0.05-0.07 m/s); the car does not move, so it asks for the same again: 91-98 s in PUSH with the ball in
  the scoop. The final APPROACH (touch speed 0.15) creeps / stops the same way (37-40 s).
* **Ball "avoidance".** 16 % of the 282 ball detections lie INSIDE mapped walls (up to 0.36 m deep), 2-4 m ahead on the
  right wall, plus static yellow false positives at the walls (5.15,-35.1), (9.75,-39.3). They flip the controller
  between CHASE/APPROACH/SEARCH and stage the car behind a "ball" at the wall. The detector's pitch self-check reports
  23-24° throughout (configured 19°: the camera drooped, owner), and the detection height grows with range exactly as a
  4.5° pitch error predicts (z = 0.07 at 0.74 m, 0.2 at 2 m, 0.28 at 3 m): the ground-plane size check works with a
  wrong plane.
* **Obstacles.** Localisation was good (wall residual 1-3 cm). Remembered obstacles: 0 -> 7 tracks, mostly 0.15-0.3 m
  from the corridor walls (real things the LiDAR sees, plus a trail of points along the upper wall that follows the car
  over time: very likely a person walking alongside). Replay: one track was reported for 2 s although the scan saw through
  it in 26 of 30 scans; the plain `forget` rule ("not detected for 15 scans in view") is reset by any detection associated
  with the track. Tracks behind the car (outside the 270° FOV) are never re-checked. ball_push_node keeps no memory of its
  own (DELETEALL each message), so all memory is the detector's.

Changes (opt-in Config / DetectorParams fields; defaults keep earlier behaviour; real-car values in config/ball.yaml):
* `min_drive_speed` (car 0.3): a forward command meant to move the car (mode intent > 0.05; PUSH: speed plan >= floor,
  so target / blocked stops still stop) is raised to the floor. Unit test reproduces the 0.048 m/s PUSH stall.
* Simulator: `CarParams.speed_deadband` (`benchmark --car speed_deadband=0.2`) and `steer_offset` (servo trim).
* Detector free-space clearing `clear_scans` 3 (beams through the core of a remembered circle return from beyond its far
  side, or not at all, for 3 scans -> dropped; a track detected < 0.5 s earlier leaves a moving zone, so a walking
  person stays rejected) and `stale_time` 20 s (> 2 m away, not detected: dropped). Bag replay: obstacles reported mean
  3.5 -> 1.2, end 6 -> 1; every remaining seen-through case is outside the scan's field of view.
* `ball_wall_reject` (car 0.05 + 0.02 m per m of range): ball detections inside mapped walls ignored (bag: 26 of the 46
  in-wall detections, none outside a wall).
* `wall_guard` (car true, safety_margin_free 0.05): the safety filter (footprint rollout, nearest steering that keeps the
  margin, else slow / stop: already a discrete CBF-style filter) also without obstacle_mode. 0.3 ms per tick.
  car_obstacles.yaml: mpc_wall_margin 0.03 -> 0.06, safety_margin_free 0.02 -> 0.05.
* ball_push_node: motor-not-following-/drive warning.

Simulation checks (E28 regression set, 12 runs, IMPROVED 0.5 m/s, `--perception lidar --lidar-ball --lidar-det car`):

| run | success | vehicle collisions | lap5x2 | folder |
|---|---|---|---|---|
| E28 reference (no deadband) | 5/12 | 0 | 2/2, 140.0 s | e28_ball_car |
| + free-space clearing (no deadband) | 5/12 | 0 | 2/2, 139.9 s | e30_clear |
| VESC deadband 0.2, old controller | 3/12 | 0 | **0/2 stalled at the start** (the bag's PUSH stall) | e30_db02 |
| deadband 0.2 + min_drive_speed 0.3 | 6/12 | 0 | 2/2, 127.7 s | e30_db02_floor |
| deadband + floor + wall margins + ball_wall_reject (= car config) | 5/12 | 0 | 2/2, 126.8 s | e30_carcfg |

Original controller (car.launch.py without obstacles), lap0x0 + level0 s0-s4: reference 6/6; with deadband + floor 6/6 and
~1 s faster each; + wall_guard identical (the guard never had to act); with a 0.05 rad servo trim also 0 wall contacts
(e30_base_*, e30_trim_*). The sim does not reproduce the real wall contacts; the likeliest real cause in the bag is the
car staging behind in-wall phantom balls (ball_wall_reject), plus localisation lag (PF at 11 Hz).

## E31 — LAP speed for the car; ball losses in corners; recovery options (2026-12-04)

Question (prompt task 1): at what speed is the LAP preset robust with the real-car LiDAR detector? Set: levineclosed
lap0x0_s0 + lap5x2_s0..s5, `--controller lap --perception lidar --lidar-det car --t-max 200`, `--set max_speed=v
mpc_max_speed=v chase_speed=v+0.1` (`results/run_e31_speed.sh`, summary `results/lapsum.py`).

| v [m/s] | success | collisions | lap time (clean laps) | folder |
|---|---|---|---|---|
| 0.8 | **7/7** | 0 | 78.1-79.8 s (lap5x2_s0: 108.6 s, 5 losses recovered; s5 165 s) | e31_lap_v0.8, e31_lap_v0.8b |
| 1.0 | 4/7 | 0 | 65.0-65.8 s | e31_lap_v1.0 |
| 1.5 (E29) | 2-3/7 | 0-1 | | e29_* |

(1.25 m/s was not run: 1.0 already fails.) The 1.0 m/s failures are all the same: in PUSH at ~1 m/s the ball leaves the
scoop faster than the car (1.3 m/s) going into a corner, hits the wall and stops ~0.4 m away **beside the nose**, outside
the camera's ±27.6° view. Two estimator / recovery faults kept it lost:
1. The ball estimate kept rolling (the unobserved prediction): 0.85 m (pushed on by the predicted scoop contact) up to 4 m
   from the real ball, so SEARCH and recover_reverse looked in the wrong place.
2. recover_reverse backs up a fixed 0.7 m, which leaves a ball beside the nose still out of view.

New opt-in fields (defaults off):
* `unseen_roll_max` [m]: an estimate not seen for > 0.2 s moves at most this far from where it was last seen (also while
  the prediction says it is in the scoop). With 0.5 the s1 estimate stayed within 6 cm of the real ball. Unit test.
* `recover_look`, `recover_back_max` 1.5 m: the recovery reverse picks the arc that brings the estimate into the
  camera's view soonest (`_should_see`) and stops when the ball is seen.
* kicks, phantom_events and ball_wall_rejected are now episode metrics.
* (tried and removed: APPROACH an unseen close estimate instead of SEARCH: it drove on past the ball, 0/3.)

| 1.0 m/s, failing laps s1/s3/s5 | result |
|---|---|
| + recover_reverse | 0/3 (wrong estimate) |
| + recover_reverse + track_walls | 0/3 (re-acquires, loses again: 2-5 losses) |
| + recover_reverse + track_walls + unseen_roll_max 0.5 + recover_look (all 7 laps) | 4/7: the ball is found again every time, but it sits in the corner against the wall and the APPROACH / lose / reverse cycle repeats until t_max (e31_look_v1.0) |
| same at 0.8 m/s (all 7) | 6/7, slower lap5x2_s0 (118.8 s); s5 fails where the plain 0.8 run succeeds (e31_look_v0.8) |

Decision: **config/car_lap.yaml -> 0.8 m/s** (the validated speed); the LAP preset in benchmark.py stays at 1.5 m/s so
E27-E29 remain reproducible. The recovery options stay off (not better overall). The open problem at >= 1 m/s is getting a
ball out of a corner when it rests against the wall beside the nose (a reverse-and-re-stage manoeuvre aimed at a push
direction along the wall), not finding it.

## E32 — SpatialTrajoptRacing tracks at the car's limits; does kicking ever pay off? (2026-12-04)

Owner (2026-12-03): run the controller on the SpatialTrajoptRacing maps, simulation only, with the car's real limits.
Tracks: `scripts/setup_trajopt_maps.py` (cleaned maps + centred ball paths; laps via `laps.generate_lap`): race1 25.7 m,
race2 27.2, operngasse 29.4, levineblocked 63.0, wall1 87.0, f1aut 94.6, spielberg 342.0. Presets `simfast` (LAP at up
to 3 m/s, MPC accel / brake 3 m/s^2) and `simkick` (+ kick_mode, kick_commit, track_walls, kick_pos_tol 0.25,
recover_reverse); plant `--car max_accel=5 --car max_brake=5`, ideal obstacle perception with 8 m range, an empty lap
(lap0x0) and a sparse one (lap3x1: 3 obstacles per side class) per track (`results/run_e32_maps.sh`).

| track | simfast empty | simkick empty | simfast lap3x1 | simkick lap3x1 | mean / max speed (empty) |
|---|---|---|---|---|---|
| race1 | 38.0 s | 38.0 s | lost | stalled | 0.62 / 1.05 m/s |
| race2 | 39.5 s | 39.5 s | 114.1 s | 131.6 s | 0.63 / 1.14 |
| operngasse | 38.3 s | 38.3 s | lost | lost | 0.73 / 1.16 |
| levineblocked | lost | 73.4 s | 226.3 s | 269.7 s | (0.83 / 1.91 simkick) |
| wall1 | 78.9 s | 78.9 s | lost | stalled | 1.08 / 1.74 |
| f1aut | 91.2 s | 91.2 s | lost | lost | 1.01 / 1.70 |
| spielberg | 161.1 s | lost (after its kick) | lost | 216.1 s | 2.11 / 3.00 |
| **total** | 6/7 | 6/7 | 2/7 | 3/7 | |

0 collisions in both sets (after the fix below). The speed cap (3 m/s) is reached only on Spielberg's long straights:
everywhere else the held-ball braking budget (hold_margin x roll_decel = 0.135 m/s^2) sets the corner entry speed, so the
mean speed is 0.6-1.1 m/s on the tight tracks. Obstacle laps fail mostly by ball losses at dodges on narrow tracks.

**Kicking (metrics kick_evals / kick_plans / kick_saving_max added):** the planner evaluated 5-20 corners per lap. The
predicted saving exceeded kick_margin (0.5 s) only on Spielberg (1.6 s, one hairpin) and wall1 (1.9 s; cancelled at the
commit check). Elsewhere the best saving was <= 0.3 s: a kicked ball rolls only v^2 / (2 x 0.15) and the car must still
slow for the corner, so on tracks this tight the release gains nothing. The 2 real kicks (Spielberg) released cleanly at
1.1 m/s, but the ball rolled 1.3 m wide of the path in the corner, left the camera view while the car approached slowly
and was lost once (lap0x0) and recovered after 9 losses once (lap3x1). Answer to the owner: in simulation kicking works
mechanically but practically never pays off at these ball / track parameters; it would need wide, fast corners after
long straights (higher entry speed than the held-ball budget allows) and a reliable re-acquisition.

**Bug found and fixed (affects recover_reverse / unstick at speed):** the reverse manoeuvre could start while the car was
still driving forward (here from CHASE at 1.8 m/s). It turned the wheels to the reverse arc's full lock at once while
braking at 1 m/s^2, so the car steered itself into the wall (2 wall collisions in the first simkick run). Now the
steering is held until the car has stopped, the reverse distance counts from there, and a recovery reverse starts only
if the straight stopping distance is clear (`_stop_is_clear`). Both collisions gone; strace2 lap3x1 now succeeds.
(The real-car configs do not use recover_reverse; unstick starts only at standstill, so it is unchanged.)

## E33 — Kicking and finish release on the Levine lap set at 0.8 m/s (prompt tasks 2, 3) (2026-12-04)

`results/run_e33_kick.sh`: E31's 7 laps at 0.8 m/s, real-car LiDAR detector, + kick_mode, kick_commit, track_walls,
kick_pos_tol 0.25, recover_reverse (with the E32 fix). kick_target (finish release) is on with kick_mode.

| | success | collisions | kicks | lap5x2_s0 | lap5x2_s5 | other 5 laps |
|---|---|---|---|---|---|---|
| plain LAP 0.8 (E31) | 7/7 | 0 | - | 108.6 s | 165.2 s | 78.1-79.8 s |
| + kick stack (e33_kick_v0.8) | 7/7 | 0 | **0** (0 plans; best saving 0.0 s) | 106.4 s | 86.4 s | identical |

No corner kick and no finish release was ever predicted to save time at 0.8 m/s: the finish release needs a run-up faster
than the ball-held braking allows near the target, and dribbling is slow enough that braking the ball to rest costs
almost nothing. The gains on s0 / s5 come from recover_reverse + track_walls (a lost ball is found again faster). Tasks 2
and 3: answered negatively for the current ball (roll decel 0.15) and speeds; no kick lap gain exists to tune for.

## E34 — f1tenth_racetracks at the car's limits, simulation only: SIMMAX / SIMMAXKICK, videos (2026-12-04)

Owner (2026-12-04): run the controller on the f1tenth_racetracks maps "as fast as they can" (simulation only; the real
car stays on Levine), with and without obstacles (cluttered and simple moving ones), and save videos, including kicks
and interesting failures.

**Tracks.** `scripts/setup_racetracks.py` converts the 23 tracks of `../f1tenth_racetracks-main` (1:10 scale F1 / DTM
circuits, 2.2-2.6 m wide, 172-554 m long) to `maps/rt_<name>.png/.yaml` (only the corridor that contains the centre
line is free: the source maps also mark the outside free) and `paths/rt_<name>.csv` (the centre line, resampled every
0.1 m; where it curves more than 0.7 1/m, the most centred path that respects it). Scenario names
`rt<name>_lap<n>x<m>[d<k>]_s<seed>`: `d<k>` = k obstacles crossing the track (new, `laps.generate_lap(n_dyn=)`,
0.2-0.5 m/s). t_max = max(400, 1.5 L + 100) s off Levine.

**Presets** (benchmark.py, simulation only; `--car max_accel=5 --car max_brake=5 --obs-range 8`): SIMMAX = SIMFAST at
5 m/s / 5 m/s^2 with the sim ball's own rolling deceleration (0.187, hold_margin 0.95); SIMMAXKICK = + the kick stack
with a relaxed planner (kick_margin 0.2 s, plan 30 m ahead, run-up at kick_accel 3 m/s^2, no release position tolerance,
heading tolerance 0.1 rad). Getting there needed these fixes, one at a time (Spielberg / Monza smoke laps, then all 23
empty laps); each is an opt-in Config field, default = previous behaviour:

| # | Symptom (sim, SIMMAX) | Cause | Change |
|---|---|---|---|
| 1 | car locks the steering at full lock from standstill, ball lost at once, with any cap > 3 m/s | linearised MPC around a bad nominal: plan oscillates +-0.42 rad with wall slack | `mpc_relinearize`: when the first QP is infeasible-ish (wall/obstacle penetration or slack > 0.05), linearise again around the reference's own steering / acceleration and keep the cheaper solution |
| 2 | acceleration stuck at ~1 m/s^2 | `speed_up` 1.0 (real-car value) | `speed_up` 3.0 |
| 3 | hard stops at 2.9-3.8 m/s on straights | safety_speed_aware looks v/safety_hard_brake (0.9: real car) ahead = several seconds, extrapolating the MPC plan straight into the walls of a curving track | `safety_hard_brake` 5.0 (the sim car) |
| 4 | after a kick / loss the car crawls (0.7 m/s approach, 0.8 m/s search) or overshoots the ball | real-car chase limits; CHASE slows only in the last 2 m | faster chase / approach / search; `chase_brake_profile` (brake into the final approach along sqrt(v^2 + 2 a d)); `chase_back` (ball <= 8 m behind and slow: stop and back up to it instead of a whole lap) |
| 5 | 10 of 12 failed empty laps: wall collision in REVERSE at 0.1-0.4 m/s | the 1 m/s look-reverse starts stopping only when it reaches its planned distance and rolls v^2/2 + delay v (~0.6 m) on, into the wall (0.1 m at the real car's 0.3 m/s) | `unstick_stop_profile`: limit the reverse speed so it stops at the planned distance; also re-plan the arc if the car rolled > 0.3 m while stopping. 0 collisions after (clip 24 shows the failure) |
| 6 | ball dropped by a hard stop that is clear again one tick later | at > 2 m/s a stop at the ball's pace (0.18 m/s^2) never fits, so any one-tick penetration of the MPC plan hard-stops | `safety_confirm` 3: hard stop only after 3 consecutive ticks; brake at the ball's pace meanwhile |
| 7 | 11 of 23 empty laps lose the ball in PUSH at 2-4 m/s, car 0.5-1.2 m off the path, steering pinned at the held-ball yaw-rate limit | the MPC lags the speed profile into corners by 0.1-0.4 m/s; there the turn itself uses most of the ball-hold budget (w^2 x_b), so the MPC may brake only ~0.09 m/s^2 and has ~0.1-0.2 rad/s of yaw left to correct; the lateral error grows (or oscillates: clip 26) until the ball rolls off or the safety stop drops it. Same cause: Monza / Silverstone passing the target 0.46-0.53 m wide at 1.9 m/s in a corner (a second lap; clip 25) | `profile_turn_scale` 0.6 (steady turns use 60 % of the budget) and `profile_brake_scale` 0.6 (the profile brakes for corners at 60 %): 6 tracks 3/6 -> with both 11/11 failing tracks succeed, 0 losses on 10 |

Fix 7 also covers the unstick fix found with the kick preset: the plain (non-look) reverse uses a fixed 0.7 m that can
be longer than the room behind the car, so `unstick_stop_profile` also limits it to the arc's free length (Sepang kick
run: wall hit -> none).

**Empty laps, final presets** (`e34_empty_simmax`, `e34_empty_simmaxkick`; ideal perception of the ball by the camera
model, 4 m / 55 deg; the car's limits). Lap time = the ball first within 0.35 m of the target, 1.5 m short of a lap.

| Track | length [m] | SIMMAX lap [s] | mean / top speed [m/s] | losses | SIMMAXKICK | kicks released | best predicted saving [s] |
|---|---|---|---|---|---|---|---|
| austin | 419 | 242.9 | 1.72 / 4.2 | 0 | ball_lost | 0 | 14.9 |
| brandshatch | 356 | 148.1 | 2.39 / 4.4 | 0 | ball_lost | 1 | 11.5 |
| budapest | 402 | 199.2 | 2.01 / 4.0 | 0 | ball_lost | 2 | 13.7 |
| catalunya | 416 | 197.8 | 2.09 / 4.6 | 0 | stalled | 1 | 9.8 |
| hockenheim | 358 | 191.9 | 1.85 / 4.1 | 0 | ball_lost | 0 | 16.6 |
| ims | 293 | 61.0 | 4.77 / 5.0 | 0 | 61.0 s | 0 | -0.0 |
| melbourne | 472 | 232.0 | 2.03 / 4.0 | 0 | stalled | 1 | 13.5 |
| mexicocity | 354 | 201.4 | 1.75 / 4.8 | 0 | stalled | 1 | 5.3 |
| montreal | 284 | 178.8 | 1.57 / 3.9 | 1 | ball_lost | 2 | 11.1 |
| monza | 445 | 183.5 | 2.41 / 4.7 | 0 | 183.5 s | 0 | 10.2 |
| moscowraceway | 322 | 199.7 | 1.60 / 4.1 | 0 | ball_lost | 1 | 14.7 |
| nuerburgring | 445 | 212.8 | 2.08 / 4.2 | 0 | ball_lost | 1 | 14.4 |
| oschersleben | 260 | 142.0 | 1.81 / 3.4 | 0 | ball_lost | 1 | 6.0 |
| sakhir | 441 | 233.8 | 1.88 / 4.4 | 0 | ball_lost | 1 | 16.1 |
| saopaulo | 343 | 159.9 | 2.13 / 4.5 | 0 | ball_lost | 1 | 8.0 |
| sepang | 485 | 240.7 | 2.01 / 4.2 | 0 | stalled | 1 | 9.4 |
| shanghai | 497 | 242.9 | 2.04 / 4.9 | 0 | ball_lost | 1 | 6.2 |
| silverstone | 457 | 208.8 | 2.18 / 4.6 | 0 | stalled | 1 | 8.9 |
| sochi | 462 | 250.0 | 1.84 / 4.5 | 0 | stalled | 2 | 13.4 |
| spa | 553 | 233.2 | 2.36 / 4.9 | 0 | ball_lost | 1 | 11.6 |
| spielberg | 342 | 157.3 | 2.16 / 3.8 | 0 | ball_lost | 2 | 11.7 |
| yasmarina | 395 | 258.3 | 1.52 / 4.1 | 2 | stalled | 0 | 1.3 |
| zandvoort | 387 | 182.6 | 2.11 / 4.4 | 0 | ball_lost | 1 | 10.6 |

SIMMAX: **23/23 laps, 0 collisions, 0 ball losses on 21** (Montreal 1, Yas Marina 2, both recovered). Mean speed 1.5-2.4
m/s (IMS oval 4.8), top 3.4-5.0 m/s: the held ball (rolling deceleration 0.187 m/s^2, which is also all the braking and
turning it can follow) limits every road course, not the 5 m/s cap. The reserve of fix 7 costs time where the lap
already worked: Spielberg 123.9 -> 157.3 s, Spa 184.2 -> 233.2 s (11 of 23 laps failed without it).

SIMMAXKICK: **2/23** (IMS: no kick plan; Monza: plans, none released), 0 collisions. The relaxed planner now plans
kicks on 22 tracks (best predicted saving 5-17 s per lap) and releases 22 kicks on 18 tracks, but:
* **Re-catching fails:** 3 of 22 kicked balls are caught again: after 12.9 and 13.8 s (Budapest, Montreal) and, on
  Sochi, a whole search lap (241 s) later. After a 2-5 m/s release the ball rolls
  5-10 s (up to ~50 m, wall bounces) and rests 0.3-1.5 m off the line, often round a corner. Then (a) the car cannot see
  it: 4 m range and 55 deg field of view; coming round a curve a ball 0.5 m off the car's line stays outside the view
  until it is beside the car (Spielberg passes it 3 times; clip 30); the estimate (no wall bounces) is 2.5 m off and the
  car drives through it and "pushes" a phantom; (b) APPROACH / REVERSE loops at a ball resting by the wall (the corner
  pocket problem of E26); (c) the ball comes back past the car (clip 28: re-caught after a 7 m back-up).
* **Actual vs predicted saving** (ball position 30 / 60 m past the release vs the dribble run): Budapest predicted up
  to 13.7 s, actual **-7.4 s**; Montreal predicted up to 11.1 s, actual **-8.0 s** (30 m). The planner's model of the
  release is not the problem (the kicks happen where planned); the missing piece is the re-catch, which it assumes
  takes a chase at kick_accel to a ball in view.
* **A called-off run-up drops the ball:** the run-up drives at the release speed, beyond the held-ball profile
  (Hockenheim 2.5 -> 4.9 m/s); when the release check then fails, the car is too fast for the corner with the ball
  still held (Austin, Hockenheim, Yas Marina: lost without a kick; clip 33).
* phantom_time 0.5 (E30's phantom check) does not change this (`e34_kick_phantom`: 0/6).

So the answer to "does kicking work there": it is chosen now, and the release itself works, but with this camera
(4 m, 55 deg) a ball sent 20-50 m ahead round corners is not found again quickly enough; kicking would need the car to
keep the ball in view (stay close behind it, or a wider / longer-range sensor) and a run-up that never leaves the car
unable to keep the ball. Not attempted further here (owner: do not add tasks unless necessary).

**Obstacle laps** (`e34_obs_*`; 8 tracks: the cluttered static layout `lap6x2` = up to 6 obstacles per straight >= 8 m
and 2 per 3-8 m straight, and `lap4x2d4` = up to 4 / 2 + 4 obstacles crossing the track at 0.2-0.5 m/s; ideal obstacle
perception, 8 m range). Cells: lap time, or how it ended.

| Track / layout | obstacles (moving) | SIMMAX 5 m/s | SIMMAXKICK 5 m/s | SIMMAX capped 1.5 m/s |
|---|---|---|---|---|
| budapest lap4x2d4 | 36 (4) | collision | collision | 293.9 s |
| budapest lap6x2 | 48 (0) | ball lost | ball lost | 295.9 s |
| hockenheim lap4x2d4 | 43 (4) | ball lost | ball lost | 277.9 s |
| hockenheim lap6x2 | 52 (0) | ball lost | ball lost | 280.4 s, but grazed one obstacle (0.0 mm, 1.1 m/s) |
| ims lap4x2d4 | 8 (4) | 61.3 s | 61.3 s | 197.2 s |
| ims lap6x2 | 6 (0) | 61.1 s | 61.1 s | 196.2 s |
| monza lap4x2d4 | 22 (4) | stalled | stalled | 314.3 s |
| monza lap6x2 | 26 (0) | ball lost | ball lost | 314.9 s |
| oschersleben lap4x2d4 | 39 (4) | ball lost | stalled | 189.3 s |
| oschersleben lap6x2 | 46 (0) | collision | collision | 188.0 s |
| silverstone lap4x2d4 | 38 (4) | stalled | ball lost | 332.3 s, but grazed one obstacle (1 mm, 1.4 m/s) |
| silverstone lap6x2 | 45 (0) | collision | ball lost | 330.1 s |
| spielberg lap4x2d4 | 20 (4) | collision | collision | 246.5 s |
| spielberg lap6x2 | 24 (0) | collision | collision | no finish: the ball passes the target 0.40 m wide (radius 0.35) on both laps |
| zandvoort lap4x2d4 | 31 (4) | collision | ball lost | 279.2 s |
| zandvoort lap6x2 | 38 (0) | ball lost | ball lost | 282.1 s |

* **At the 5 m/s cap only the IMS oval finishes** (its obstacles sit by the walls). 6 (SIMMAX) / 4 (SIMMAXKICK) laps hit
  an obstacle, all in PUSH with the ball held at 2.2-3.0 m/s, several at the first obstacle (clip 35). With the ball held
  the car can brake at 0.18 m/s^2 (16 m from 2.4 m/s, twice what it sees) and turn at ~0.6 rad/s (0.08 rad of steering
  at 2.4 m/s); the MPC's dodge flips between plans tick to tick, and the PUSH safety filter checks the MPC's own
  prediction, which always "avoids" the obstacle, so it does not fire. safety_confirm 1 instead of 3 does not change
  this (`e34_conf1` / `e34_conf3`: 3 vs 4 of 4 collide within 40 s).
* **Capped at 1.5 m/s** (about the speed from which the held ball stops within the 8 m look-ahead): **13/16 laps
  finish cleanly**, 0 ball losses on 14 (Monza lap6x2 and Silverstone lap4x2d4: 1 each, recovered); 2 more finish but graze one obstacle (0-1 mm at
  1.1-1.4 m/s, mid-lap); Spielberg lap6x2 does not finish (the obstacle line passes the target 0.40 m to the side; the
  planner's target pull loses against it). The price: IMS 61 -> 197 s. A speed limit from the sensing range (v <=
  sqrt(2 budget (range - margin))), applied only where obstacles are known, would keep the empty stretches fast; not
  added (owner: no new tasks unless necessary).
* Kicks with obstacles (5 m/s): planned on 6 of 8 tracks, released 4 times; none of those laps finishes; no better
  than SIMMAX.


**Videos** (`videos/`, clips 24-38; index in videos/README.md): fast empty laps (27 Spielberg, 31 IMS at 5 m/s, 32
Monza), obstacle laps (34 IMS with crossing obstacles at 5 m/s, 36 Budapest 48 obstacles, 37 Monza with crossing
obstacles, 38 a real-time dodge of a crossing obstacle), a 5 m/s kick that is re-caught (28), and failures: false hard
stop + reverse into the wall (24), target missed after a too-fast corner (25), lateral oscillation at the yaw limit
(26), kicked ball lost off-line (29), unseen ball + phantom push (30), a called-off kick run-up (33), too fast to dodge
with the ball held (35). `scripts/make_video.py` gained `--minimap` (whole-track inset) and `--duration` (sets the
speed-up for long laps).

Tests: pytest 49 passed; test/mock_ros_test.py passed; ROS smoke tests (ros_lidar_node_smoke, ros_detector_smoke)
passed. Default behaviour (obstacle_mode false, and every preset other than SIMMAX / SIMMAXKICK) is unchanged: all new
fields default to the previous behaviour.

## E35 — What would make kicking pay: solenoid kicker, wider / longer-range camera (2026-12-04, simulation only)

Owner (2026-12-04): would a solenoid ("hit it like a snooker ball") make kicking more likely to be used, and would a
wider camera help? Run both. All on the 23 f1tenth_racetracks empty laps, SIMMAXKICK, `--car max_accel=5 --car
max_brake=5 --obs-range 8`; control = `e34_empty_simmax` (dribbling, 23/23). `results/run_e35_kick_aids.sh`.

**Solenoid model** (opt-in `kick_solenoid_dv`, default 0 = off). `kick.plan_release(solenoid_dv=)`: the car stays on the
held-ball profile up to the release (no run-up) and the solenoid adds dv in {1/4, 1/2, 3/4, 1} x kick_solenoid_dv along
the heading; release loss 0; the planner keeps the dv with the best predicted saving, and the release check uses v + dv.
Simulator (`episode.py`): the impulse is applied only if the ball is seated (|bx - x_b| < 0.04 m, |by| < 0.05 m in the
car frame), with 5 % speed and 0.03 rad direction scatter (events `solenoid` / `solenoid_miss`). **Cameras:** `--cam
fov_deg=45 --cam max_range=8` (90 deg / 8 m; fov is the half angle) and `--cam fov_deg=180 --cam max_range=10` (all
round, 10 m); the depth noise grows with range (0.004 + 0.004 r^2).

| Sweep | Laps | Kicks released | Re-caught (after) | Collisions |
|---|---|---|---|---|
| E34 stock (`e34_empty_simmaxkick`) | 2/23 | 22 on 18 tracks | 3 | 0 |
| `e35_kick_sol3` (solenoid 3 m/s) | 2/23 (IMS; Spa 238.0 s vs 233.2 dribbling) | 27 on 22 | 6 (5.8-139 s) | 1 wall (Moscow, reverse bug) |
| `e35_kick_cam90` | 2/23 | 20 on 18 | 4 (3.8-284 s) | 1 wall (Zandvoort, reverse bug) |
| `e35_kick_cam360` | 2/23 | 18 on 18 | 0 | 0 |
| `e35_kick_sol3_cam360` | 1/23 | 24 on 22 | 3 (6.7-16.4 s) | 1 wall touch at ~0 m/s in a corner pocket (Silverstone) |
| `e35_drib_cam90`, `e35_drib_cam360` (no kicks) | 23/23 | - | - | 0; identical to the control |

Actual saving (the ball's progress 60 / 100 m past the release vs the dribble run): every re-caught kick lost time
(solenoid: -7.5, -24.8, -4.8, -150 s; best case sol3+cam360 Spielberg -0.4 s). Solenoid: the planner's best predicted
saving per lap fell from 5-17 s to 1.3-7 s: without a run-up the ball starts at most 3 m/s faster than the held-ball
speed and then rolls out at the same 0.187 m/s^2 the profile already brakes at, so a kick buys little per corner.

**Diagnosis of the re-catch failure** (clip 39, cam360 Brands Hatch; scratch `postkick.py`, `los.py`): after a 5 m/s
release the ball hits the outer wall of the next corner (4.7 -> 2.6 m/s in 0.5 s) and the car, still at ~5 m/s,
overtakes it. CHASE works on the signed path distance d; a ball behind the car with forward speed >= 1 m/s is not
covered by `chase_back`, so CHASE drives on at up to 5 m/s: in effect a lap round to the ball. (The 360 deg sensor's 0
re-catches were first read as "not a perception problem"; they were a look-reverse deadlock instead, found and fixed in
E35c below.)

**Reverse-start bug** (Moscow sol3, Zandvoort cam90): `_stop_is_clear` checked the stop distance with the measured speed
while the car was still accelerating to its command (SEARCH 2.0 m/s / CHASE); the REVERSE manoeuvre then brakes at 1
m/s^2 and rolled into the wall. Fix: use max(v, v_cmd) (unconditional; affects only `recover_reverse`, which LAP and the car config do not enable).
Applied after the last E35 sweep had loaded its code, so E35 is consistent.

**Follow-up: `kick_follow`** (opt-in; `kick_follow_gap` 1.0 m, `kick_follow_time` 30 s): for 30 s after a release (or
until the ball is pushed for 1 s), CHASE limits the car to v_ball + sqrt(2 chase_brake (d - gap)) while the ball is
ahead, and stops while the ball is up to chase_back + 2 m behind (it rolls back to the car). Smoke test (Brands Hatch,
Sepang): 2 of 4 kicks re-caught (20.3, 10.9 s); Sepang +7.8 s at 100 m (-2.8 s at 60 m); both laps still lost the
ball later. Full sweep: see E35b / E35c.

Clips 42-44 (owner request): solenoid best case (Spielberg sol3+cam360, re-caught after 6.7 s, -0.4 s), Spa (re-caught
after 12 s, lap 238.0 vs 233.2 s), typical failure (Sakhir: ball rests by the wall outside the view, car drives past).

Also `ablate_planner` / `ablate_safety_filter` (default false) for E36.

## E35b / E35c — kick_follow; a look-reverse deadlock with an all-round sensor (2026-12-04, simulation only)

`results/run_e35b_kick_follow.sh`, `results/run_e35c_cam360_fix.sh`; the 23 empty laps as E35; control `e35b_drib`
(SIMMAX after the `_stop_is_clear` fix: identical to `e34_empty_simmax`, 23/23, same lap times and losses).
Analysis: kick -> re-catch time, and the ball's progress 60 / 100 m past the release vs the control.

| Sweep | Laps | Kicks | Re-caught (after) | Ahead of dribbling |
|---|---|---|---|---|
| `e35b_kick_follow` | 3/23 (IMS, Monza, **Budapest 208.4 s with 3 kicks** vs 199.2 s) | 24 on 18 | **8** (9.9-20.3 s, one 287 s) | Sepang +7.8 s at 100 m (-2.8 at 60), Budapest +0.8 s at 100 m |
| `e35b_kick_follow_sol3` | 1/23 | 28 on 22 | 8 (4 within 12-16 s, others 150-290 s) | none |
| `e35b_kick_follow_cam360` | 2/23 | 18 on 18 | 0 | - (deadlock, below) |
| `e35c_kick_cam360` (fix) | 3/23 (Melbourne 225.7 s) | 21 on 18 | 4 (9.6, 12.4, 14.0, 219 s) | none (best -4.3 s) |
| `e35c_kick_follow_cam360` (fix) | 3/23 (Melbourne 224.9 s) | 21 on 18 | 4 (6.4-12.6 s) | Sepang +6.9 s at 60 m |

**Deadlock with the 360 deg sensor** (all 360 deg sweeps of E35 / E35b): a ball resting up to chase_back behind the
scoop -> CHASE starts the look-reverse (`_start_look_reverse`), which ends when the ball is detected (`_unstick_step`:
"in view again"). The all-round sensor detects it at once, so it ended in the same tick and CHASE restarted it: the car
stood still (60k+ REVERSE episodes < 0.25 s on 19-22 of 23 tracks; e.g. Sepang: ball 1.44 m behind from 30 s to the
end). With the stock / 90 deg camera the ball behind is out of view and the reverse runs (Sepang: 4.4 s, re-caught).
Fix: the look-reverse also needs the ball ahead of the camera (car-frame x > cam_x), always true for a camera of
less than 180 deg (stock-camera Budapest / Sepang kick runs bit-identical after the fix). After it, 5.8k / 17k short
episodes remain: the car stopped 0.3-0.6 m from a ball resting against a wall (Spa, Sochi, Nuerburgring, Montreal),
the reverse blocked: the corner-pocket problem (E26), not addressed.

Melbourne (both fixed 360 deg runs) is the only lap that finished faster with a kick (224.9-225.7 vs 232.0 s), but
it reached the kick point 11.7 s ahead of the dribble run (the runs had diverged earlier: two recovered losses); from
the kick point it took 69.8 s vs 64.4 s. The kick cost 5.4 s.

Conclusion: the re-catch behaviour, not the sensor, limits kicking (kick_follow 3 -> 8 re-caught with the stock
camera; the 360 deg sensor alone 3 -> 4); no kick pays over a lap. Clip 45: the Sepang kick of `e35b_kick_follow`.

Tests: pytest 49 passed, mock_ros_test passed, ROS smoke tests (lidar node, detector) passed.

## E36 — Ablation of the car configuration, one component at a time (2026-12-04, simulation)

Owner (2026-12-04): ablation studies for the report. The deployed method (`config/car_lap.yaml` = benchmark LAP at 0.8
m/s, `--perception lidar --lidar-det car`: the real-car LiDAR detector in the loop) on the closed Levine loop: the
empty lap + `lap5x2` s0-s9 (14 obstacles each; s6-s9 never used in development), t_max 200 s.
`results/run_e36_ablation.sh`; table `python3 results/ablsum.py results/e36_*`. New opt-in fields for it:
`ablate_planner` (always the base path, no re-planning) and `ablate_safety_filter` (filter returns the commands
unchanged); both default false.

| Variant | Laps | Runs with obstacle collision (contacts) | Wall coll. | Ball-obs contacts | Losses | Median lap [s] |
|---|---|---|---|---|---|---|
| `e36_full` | **11/11** | 0 | 0 | 0 | 6 | 79.8 |
| `e36_baseline` (original controller; keeps its own 0.5 m/s, the max_speed override does not reach it) | 1/11 | 10 (171) | 0 | 29 | 19 | 124.2 |
| `e36_no_planner` | 8/11 | 0 | 0 | 0 | 13 | 81.7 |
| `e36_no_safety` | 9/11 | 1 (1) | 2 | 0 | 4 | 79.5 |
| `e36_no_ballhold` | 1/11 | 0 | 0 | 1 | 26 | 78.4 |
| `e36_stanley` | 5/11 | 0 | 0 | 0 | 61 | 79.6 |
| `e36_no_lagcomp` | 10/11 | 0 | 0 | 0 | 10 | 79.7 |
| `e36_no_reserve` | 10/11 | 0 | 0 | 0 | 10 | 79.9 |
| `e36_lidar4m` | 10/11 | 0 | 0 | 0 | 3 | 79.2 |
| `e36_no_unstick` | 11/11 | 0 | 0 | 0 | 4 | 79.8 |

* No planner: the MPC's own soft obstacle constraints (push_mpc obstacle rows) still dodge obstacles near the path
  (car path error up to 0.57 m); on s1 / s4 / s7 an obstacle needs a wider detour, the safety filter holds the car in
  front of it (2910-3821 interventions), the ball is lost, and 145-194 s of SEARCH do not find it. Successful laps 81.1-82.6 s.
  It finishes s0 and s5 faster than the full method (82.5 / 82.3 vs 113.5 / 165.2 s, where the full method lost and
  recovered the ball): single losses are chaotic.
* No safety filter: 0 interventions; s7 hits an obstacle at 81 s, s6 at 163 s; 2 wall collisions.
* No ball hold in the MPC: 26 losses, 10 laps end in SEARCH. Stanley: 61 losses, 6 fail.
* Lag compensation / reserve / 4 m range: each fails one different lap (one loss, then 130-160 s of search without
  finding the ball); within run-to-run noise at 0.8 m/s. These were added for higher speeds (E15, E24, E34).
* Unstick: the full method reversed once (s0, 7.2 s); without it s0 also finishes (108.6 vs 113.5 s). No effect here.

Demo clips 40 (full method, s7, 80.2 s) and 41 (baseline, s7: first obstacle hit at 8.4 s).

## E37 — Robust ball detector, camera pose from the floor, camera bags cam_dbg / _2 / _3 (2026-12-09, real-car data)

Owner (2026-12-08/09): the detector predicts ghost balls inside the walls and on random objects, sometimes ignores the
ball right in front of the car and goes for something that is clearly not the ball (seen in Foxglove while driving),
and the circle does not always cover the whole ball. Data: 14 new screenshots in `Ball Detection Issues/` and three
camera bags `cam_bags/cam_dbg`, `cam_dbg_2`, `cam_dbg_3` (colour + aligned depth + camera_info, car mostly still,
ball rolled / carried / held in the scoop; 2305 colour frames at every 2nd frame). Not committed (2.7 GB each); the
hard frames are copied to `ball_dribble/test/data/cam_frames/`.

**What was wrong**
1. **The camera pose.** A plane fit to the floor in the depth images (`ball_vision.fit_floor`, RANSAC + SVD, ~1.5 ms):
   pitch **15.5 deg** (single frames 13.0-17.2: the car rocks), **roll 4.3 deg** (left side up), lens **0.189 m** above
   the floor — the config said 19 / 0 / 0.175. With 19 deg every 3-D height and the ground-plane size check were off
   (the ball itself measured -0.08 m high), so the checks that should reject wall blobs could not be strict.
2. **Colour.** HSV (h 20-48, s >= 58) passes the floor's warm speckle, the olive baseboard, wooden doors / kick plates
   and a pale, washed-out ball fails it (S ~ 30 on its lit top). In CIE Lab, y = b* - a* (yellow minus red) separates
   them: at 0.5 % false-positive pixels 96 % of the ball pixels pass vs 30 % for S.
3. **Selection.** 'core' took the best inscribed circle of any blob: on the bags **667 of its 2100 detections (32 %)
   were > 0.3 m from the ball** (baseboard, door frames, kick plates, reflections), the largest jump between
   consecutive detections 3.38 m. The ball cut by the image border or half under the scoop got a small circle on the
   visible part.

**New detector `detector: robust`** (`ball_vision.detect_robust`, default in `ball_detector_node` and the configs):
* mask: Lab hysteresis (weak y >= 13 & L >= 50; a blob is kept if >= 15 % of it is strong: y >= 20 & L >= 70);
  a* >= -35 (saturated green = drawn overlays); bright colourless pixels (scoop, seam, highlights) = "unknown";
* per blob: holes filled, inscribed circle (core); depth = median of the central core; early gates on the core's
  size vs the size a ball has at that depth and its 3-D height;
* circle: vectorised RANSAC over outline points that border known background (not the scoop / image border), constrained
  to contain the core and to the radius window 0.7-1.25 x the depth-expected radius with a soft prior; least-squares
  refinement; the core circle when the outline is mostly hidden / ragged or the fit takes in the reflection;
* checks: visible part >= 0.5 (balls cut by the border are kept), fill >= 0.6, isolation ring (1.15r..1.7r without
  the lower sector where the floor reflection is) <= 0.3 colour pixels (rejects bands: baseboard, door edges),
  radius / expected 0.7-1.45, 3-D centre height within 0.05 + 0.03 m/m of the ball radius;
* score: radius x size agreement x isolation x fill, x1.3 near the previous detection (< 0.3 s old).
* Deterministic (RANSAC seeded per call). 6.5-7.2 ms p50, 10 ms p95 per 640x480 frame (one core of this PC).

**Results on the bags** (every 2nd colour frame, pose 15.5 / 4.3 / 0.189):

| Bag | Frames | 'core' (19 deg config) published | of which > 0.3 m off the ball | robust published | robust off the ball |
|---|---|---|---|---|---|
| cam_dbg | 887 | 859 | 334 | 835 | 0 |
| cam_dbg_2 | 930 | 866 | 155 | 882 | 0 |
| cam_dbg_3 | 488 | 375 | 178 | 488 | 0 |

"robust off the ball" was checked by eye on contact sheets of every 10th frame of all three bags (ball held in the scoop,
cut by the border, on the red stripe, rolling with blur, 3.3 m away; empty corridor frames). Largest jump between
consecutive robust detections 0.22 m (ball rolling). Misses: ball beyond ~4 m / no valid depth, out of view, single
motion-blurred frames. Screenshots in `Ball Detection Issues/` (the green overlays inpainted, no depth): robust is on
the ball in 15 of the 17 that show one, and finds nothing in the one without a ball (12-09 00:03:09, where the old
detector had drawn a ghost). The 2 misses are balls ~4 m away at the end of the corridor on the 12-08 mount (another
pitch; rejected as "above the horizon" by the no-depth ground-plane check; with depth they are beyond max_depth).

**Camera pose in the node (`auto_floor: true`)**: every 5th frame the floor is fitted (inliers >= 0.8, within
10 deg / 5 cm of the configured pose, else ignored = a wall fills the view), the median of the last 15 fits is used for
the height check and the published position. Until 3 fits exist the configured pose is used with a wider height
tolerance (0.09 m/m). Every 5 s the node logs detection rate, ms/frame, the measured pose (with "MOUNT MOVED?" when it
differs from the config by > 2 deg) and the median ball height. `cam_roll_deg` added (detector + the launch file's
camera tf). Configs: cam_pitch_deg 15.5, cam_roll_deg 4.3, cam_z 0.189 (ball.yaml, car.yaml).

**Camera timing** (bags): colour and depth arrive at ~30-33 Hz (dt 30.1 / 33.5 ms) although 60 / 90 fps were
requested; 95-97 % of colour frames have a depth frame with the identical stamp, the rest are one frame (30-34 ms)
apart (the node's 30 ms sync slop then drops them).

**Follow-up (owner, 12-09 on the car, `ros2 topic hz`):** with the bags' launch (depth 90 / colour 60 fps requested)
colour 15 Hz (gaps 5-262 ms) and aligned depth 28 Hz; at 30 / 30 fps colour 5 Hz (gaps 3-964 ms), depth 16 Hz.
`ros2 topic hz` subscribes best effort (qos_profile_sensor_data), as did the detector; the bag recorder (reliable,
like the realsense publisher) got ~30 Hz of both. The bursty gaps and the larger colour frame (0.9 MB vs 0.6 MB)
losing more point to whole images dropped on a lost fragment, not to the camera. ball_detector_node: `image_qos`
param (reliable on the car), input-rate log, no-input warning; checked offline with every publisher / subscriber
QoS pairing (reliable sub + best-effort pub = no data + warning) and the smoke test.
**On the car (reliable):** colour 27.9-33.7 / depth 28.3-35.4 / pairs 23.9-29.1 Hz, ball found 100 % (134, 120, 146
frames), 28.8-36.6 ms/frame (one Jetson core nearly full). Floor fits 16.4 / 1.4 / 0.183, 15.3 / 0.9 / 0.187,
15.4 / 0.8 / 0.188 (roll 4.3 -> ~0.9 since the bags), ball height 0.036-0.039 m (true 0.034); configs set to the
medians 15.4 / 0.9 / 0.187. `image_queue` 2 (was 5): offline, a 45 ms/frame callback fed 30 Hz reliable images
processes frames 58 ms old (median) instead of 161 ms.

**Tests**: test_ball_vision.py 13 tests (8 bag frames with labels: baseboard / door scenes, a pale ball at 2.2 m, the ball
in and under the scoop, cut by the border, on the red stripe, an empty corridor; floor fit on bag frames and synthetic
floors with roll; roll round trip; a synthetic ghost disc on a wall that must not be detected); ros_detector_smoke.py
also plays a bag frame through the node configured at 19 / 0 / 0.175 and checks that it calibrates to 15.6 / 4.4 /
0.189 and publishes the ball at z 0.033 m. `scripts/ball_detect_tune.py` compares core / robust / overrides on a bag,
with `--floor` for the pose; `replay_lidar_bag.read_bag` opens a bag whose .mcap was renamed (cam_dbg_0-001.mcap).

## E38 — Full Levine laps with static AND moving obstacles; football-view clips (2026-12-09, simulation only)

Owner request: a full-lap clip on Levine with static and moving obstacles, in the football style of clips 46-49.
No Levine closed-loop run with moving obstacles existed (the moving-obstacle laps of E34 are on the world circuits),
so `levineclosed_lap5x2d3_s0..7` were run (laps.py: up to 5 static per long side, 2 per short side, + 3 circles crossing
the corridor at 0.2-0.5 m/s; 16-17 obstacles). Controller as deployed: `--controller lap`, 0.8 m/s, chase 0.9,
`--t-max 250`.

| perception | success | contacts with a moving / static obstacle | notes |
|---|---|---|---|
| LiDAR, real-car detector (`results/e38_levine_dyn`) | 0 / 8 | 65 / 5 | the car meets the movers at full 0.8 m/s: the detector has no velocity, so a crossing obstacle is planned around where it *was* |
| ideal, 8 m, with velocities (`results/e38_levine_dyn_ideal`) | 4 / 8 (s1, s2, s3, s7: 80-83 s, 0 contacts) | 18 / 2 | 16 of the 18 contacts: the car is stopped (< 0.15 m/s) and a mover, which patrols blindly, walks into it |

* Moving obstacles were always an extension (owner's bar is static obstacles; the real setup has none moving), and the
  narrow Levine corridor (~2 m) leaves little room once a mover sweeps across it. With the LiDAR detector, moving
  obstacles would need tracking with a velocity estimate (the planner and MPC already take obstacle velocities with
  ideal perception). Not changed here: presentation media only.
* Clip 50 = `levineclosed_lap5x2d3_s7`, ideal perception: 81.8 s, 14 static + 3 moving, 0 contacts, ball never more
  than 2 cm from the scoop; each mover is passed within ~0.4 m.
* `scripts/make_football_video.py` (clips 46-50): top-down and to scale. The car is drawn at its footprint, with a
  striped number-10 livery, the scoop and steered front wheels. Each obstacle is a jersey in a random kit and number,
  inside its tinted true footprint; moving obstacles leave a fading trail. The ball is drawn 0.09 m across (real 0.066).
  Camera on the ball path, turned with it. `--minimap` (whole track), a goal drawn at the target (line at the near edge
  of the target circle, so the ball crosses it as the run registers the reach), "GOAL!" at the target_reached event, "FOUL!" on
  car-obstacle contact.

## E39 — Real-car obstacle-mode runs: "avoids the ball", freezes, erratic steering (2026-12-09, real-car bags)

**Data:** three runs with `car.launch.py obstacles:=true lidar_obstacles:=true` at 0.5 m/s: LiDAR/controller bags
`bags/lidar_dbg_1209_1742 / _1748 / _1750` (run 1 / 2 / 3) and camera bags `bags/cam_dbg_1209_174224 / _174855 /
_175035`, logs `bags/logs_run{1,2,3}.txt` (all untracked). Tools (new): `scripts/bag_to_run.py` (bag -> pickle) and
`scripts/replay_controller.py` (the current controller replayed tick by tick on the recorded pose / speed / ball
detections / LiDAR obstacles). On the code that was on the car the replay reproduces the car's decisions: mode agreement
96 / 96 / 92 %, median steering difference 1.1 / 0.7 / 1.5 deg. Replays are open loop (the car moves as recorded), so
they compare decisions, not outcomes.

**Findings**

1. **Freeze (run 3, 3.7-11.6 s at 0 m/s):** a remembered LiDAR obstacle (from hits at the edge of the scan, -130..-135
   deg, behind-right; present while the car stood) overlapped the car's own rear-right footprint. The safety filter's
   rollouts started with the current pose, so every steering already "violated" the margin and `c0 >= here + 0.005`
   could never hold: stop, forever (the unstick reverse was blocked by the same track). The PUSH-MPC branches had the
   same flaw (the current pose counted as a penetration at 0 m).
2. **The pusher is not the 'channel' scoop the controller modelled.** Camera bags (white top faces projected to their
   4 cm height): a V notch between two wedges, tips at x 0.603 / y +-0.066 m (17 frames, sd 3 / 1 mm), bottom of the V
   ~0.50 m, outer faces straight back (+-0.077..0.085). Seated ball: x 0.560, y 0.000. While seated it hardly moves:
   run 1, 4-25 s, |y| < 7 mm for 90 % of 357 detections. New `make_scoop('notch')`. Check against the bags (ball driven by
   the recorded car motion, 1 s predictions from every seated detection): notch |ex| 2 mm median / 4-5 mm p90, |ey|
   2-4 mm / 3-7 mm; channel |ey| 10-12 mm median.
3. **"Avoids the ball", three mechanisms (run 2):**
   * 15.5 s: PUSH ("held") with the ball at (0.82, -0.14) in the car frame: the held box was 0.25 m ahead of the apex
     and +-0.20 m wide. PUSH follows the path, so it steered +19..+23 deg, away from the ball.
   * 4.0-8.0 s: a hard right steer at the start of PUSH (-3 -> -17 deg in 0.15 s) lifted the ball onto the left wedge
     (camera frames). It then rode 5-9 cm ahead of the seat (x 0.61-0.65) for 3 s, still "held", while the MPC steered
     back to the path (left). The free ball went straight and left over the right tip (y -0.13 at 8 s).
   * 21-24 s: final approach to a ball 0.33 m off the path. The push direction `A - B + 0.8 (P - B)` was 45 deg off the
     path, toward the side the car was already on; no staging curve fitted, and Stanley onto that unreachable line drove
     past the ball (steering +17 deg away).
4. **What unseats the ball (all runs):** yaw rate while it stayed seated |w| p50 0.08 / p90 0.19 / p99 0.42 rad/s; it
   left the seat at 0.28-0.49 rad/s. Steering swing within 0.8 s: kept seated p90 0.24 rad, losses 0.3-0.7 rad (start of
   PUSH, after a localisation jump, evasive safety steering at 5 rad/s).
5. **Particle-filter jumps:** run 1 at 25.73-25.78 s 0.095 + 0.200 + 0.077 m in 50 ms (odometry: ~0.01 m); also run 1
   6.3 s, run 2 30.0 s, run 3 17.4 / 33.6 s. The ball estimate is a map position, so the seated ball jumped to (0.23,
   -0.09) "behind the scoop": safety stop, CHASE with +24 deg, ball lost (the replay CHASEs at up to 1.09 m/s).
6. **The car turns 0.70 x as much as the controller's model** (`v tan(steer) / 0.33`): heading change over 1 s windows
   vs the commanded steering through the actuator model, 0.69 / 0.73 / 0.78 in the three runs (correlation 0.96 / 0.99
   / 0.84, best lag 0.10-0.15 s), 0.61-0.75 across steering sizes; trim 0.36 deg (negligible). The VESC speed agrees
   with the particle filter (distance ratio 0.96-1.03), so it is the steering: effective wheelbase 0.47 m (the "old
   effective 0.46"). The MPC, safety filter and planner expected 1.4x more turn than the car made.
7. **Corridor slope:** in run 2 (26-31 s) a free ball rolled 2.3 m at ~0.48 m/s without slowing down. There a pushed ball
   is not pressed into the notch, and any turn lifts it out.

**Changes** (all `Config` fields default to the original behaviour; the car gets them from `config/ball.yaml`)

* Safety filter: a predicted pose counts only below `min(margin, clearance now - 5 mm)` (`_safety_threshold`), and only
  the poses after the current one (Stanley rollouts, speed governor, `_mpc_first_penetration`, `_mpc_prediction_clear`).
  Moving parallel to or away from something already too close is allowed; getting closer still stops the car.
* `scoop_kind: notch`, `scoop_apex_x: 0.50` (tracker physics, seat 0.561, MPC x_b); `physics.scoop_apex` (centre-line
  back of the scoop; `rider_x` handles any polyline).
* Held = in the notch: `held_x_ahead 0.09`, `held_half_width 0.03`, hysteresis `held_keep_x_ahead 0.13`,
  `held_keep_half_width 0.045`, `held_box_only` (scoop contact alone does not count), `ball_rel_now` (ball vs the car
  pose at the same time, not 0.14 s ahead; in a turn that moved a seated ball ~5 cm sideways).
* Final approach: `approach_max_angle 0.35` (push direction within 20 deg of the path), `approach_reachable` (no
  staging curve and not lined up: of the wanted / path / +-20 deg / line-of-sight directions, the one the car can reach).
* `pose_jump_follow 0.05`: a pose update > 5 cm (or 0.1 rad) away from the odometry prediction moves the tracker's map
  state (estimate, snapshots, pose history) with the car (`BallTracker.shift_frame`); the node logs each jump.
* `mpc_yaw_rate_max 0.30` (held-ball yaw limit, also in the speed profile and the planner's speed-dependent curvature).
* `wheelbase 0.47` (effective) in ball.yaml; `config/car_wheelbase_033.yaml` puts 0.33 back for a comparison.

**Checks (owner 2026-12-09: car first, no benchmark suites)**

* Replays with the new config, at the failure moments: run 2 15.5 s APPROACH steering -20..-24 deg (toward the ball)
  instead of PUSH +19..+23; 21-22 s -20..-24 instead of -7 -> +4; 6-8 s APPROACH steering right toward the drifting ball
  instead of left; run 1 25.8 s ball stays at (0.58, 0.00), PUSH continues (without `pose_jump_follow`: CHASE); run 3
  3.7-11.6 s commands 0.40-0.50 m/s instead of 0 (and at 3.8-4.1 s no evasive -18..-24 deg steer).
* Tests: 63 existing + `test/test_real_car_fixes.py` (6: notch geometry, freeze, still stops before going deeper,
  held box + hysteresis, localisation jump, reachable approach); mock ROS wiring test; ball_push_node starts with
  ball.yaml + car_obstacles.yaml (scoop=notch, 1.5 ms per tick).
* Five simulation episodes (Levine L0 s0 / s1, L2 s0, L3 s1, near_ball s0; IMPROVED + the car's 0.5 m/s settings) with
  the notch and a simulated car that turns like the real one (`CarParams(wheelbase=0.47)`), sanity check only:

  | controller | success | obstacle hits | ball losses |
  |---|---|---|---|
  | old settings (channel model, box, L 0.33) | 2 / 5 | 2 | 4 |
  | new, L 0.33 | 2 / 5 | 3 | 5 |
  | **new, L 0.47 (ball.yaml)** | **3 / 5** | **0** | 5 |

  L3 s1 and near_ball s0 fail in every notch variant (they pass with the channel scoop): the ball sits beside an
  obstacle, the safety filter keeps the car off it and the notch does not hold the ball through the dodge. Default
  (channel) controller unchanged: 4 / 4 on L0 s0, L2 s0, L3 s1, near_ball s0; L3 s1 identical to the last commit.

**Not done yet:** benchmark suites (after the car test); LiDAR detector side of finding 1 (tracks at the scan edge next
to a standing car); PUSH start / safety steering swings are bounded only by the yaw limit.

## E40 — Real-car runs on the E39 settings: obstacles vanish up close, corner losses, car_fast vs car_lap (2026-12-09 night, real-car bags)

**Data** (`bags/Newer Run/`, untracked): six runs with `car.launch.py obstacles:=true lidar_obstacles:=true` on the E39
code: `lidar_dbg_1209_2044 / _2046 / _2047 / _2052` at 0.5 m/s, `_2102` with `params:=car_fast.yaml` (1.0 m/s),
`_2104` with `params:=car_lap.yaml` (0.8 m/s); camera bags `cam_dbg_1209_2044*..2104*`, logs `logs_new*.txt`. Owner:
"runs mostly fine with a few hitches around the corners", "does not avoid the ball anymore", "objects disappear from
Foxglove when the car gets close (collided a few times or lost the ball)", "car_fast performed better". The
wheelbase 0.33 comparison (REAL_CAR_GUIDE §5i B) was not run. Pickles: `scripts/bag_to_run.py`. New tools:
`scripts/replay_detector.py` (the LiDAR detector replayed on a run, every track's birth / drop / reason),
`scripts/eval_detector_bags.py` (coverage of real objects near the car, phantoms), `scripts/sim_car_config.py`
(closed-loop sim with the car's own yaml stack, notch pusher, a plant that turns like the car).

**1. Obstacles vanish up close = the detector's "moving zones" cascade.** A confirmed track whose circle grew beyond
`max_track_radius` 0.5 (a chair / box seen from new viewpoints, pose drift) was dropped as "large", and its place became
a *moving zone* (0.5 m, 40 scans) in which every new detection was dropped as "moving" - for 2 s, then the same thing
again. Per run 573-896 "moving" drops; every one was a static object (no person walked through the runs). Close to the car
(x -0.1..1.5 m, |y| < 0.45 in the car frame) only **51.2 %** of the real non-wall LiDAR points were inside a reported
obstacle, 348 scans with >= 3 uncovered points. Changes (`DetectorParams`, both off by default; on in `CAR_DETECTOR` and
`config/ball.yaml`): `moving_zone_scans: 0` (no zones) and `large_reseed: true` (an oversized confirmed track restarts
from its latest detection instead of being dropped; merges that would produce an oversized track are skipped).
Replay on the six runs: covered **92.9 %**, scans with >= 3 uncovered points 36; see-through phantoms 40 obstacle-scans
(unchanged); per run 2052 95 %, 2102 86 %, 2104 98 %. A person walking through is now reported as a chain of small
circles at its latest positions (was: not reported); the test asserts that.

**2. Corner losses: the camera saw the ball seated while the map-frame estimate said "not held".** The particle filter's
heading jumps 3-13 deg per update in corners (below the 0.1 rad `pose_jump_follow` threshold); the ball estimate is a
map position, so it slid out of the held box and the next images were gated out by the Kalman filter. Camera-seated time
(ball within 6 cm / 4.5 cm of the seat, image <= 0.25 s old, deadman held) not in PUSH on the car: 2044 8 %, 2046 38 %,
2047 4 %, 2052 17 %, 2102 31 %, 2104 7 %; APPROACH at a seated ball steers toward it, i.e. off the path. New
`seat_from_camera: 0.25` (Config, 0 = off; on in ball.yaml): an image <= 0.25 s old that shows the ball in the PUSH keep
box makes the ball held, the MPC gets the image's lateral offset, and the tracker accepts that image despite the gate. A
newer image of the ball elsewhere ends it. Replay (current code, recorded inputs):

| run | seated ticks | PUSH while seated, car | replay | replay w/o seat_from_camera | PUSH with the ball clearly out (car / replay) |
|---|---|---|---|---|---|
| 2044 | 182 | 92 % | 99 % | | 0 / 0 % |
| 2046 | 32 | 62 % | 100 % | | 0 / 0 % |
| 2047 | 542 | 96 % | 99 % | | 3 / 6 % |
| 2052 | 554 | 83 % | 92 % | 77 % | 0 / 0 % |
| 2102 (car_fast) | 310 | 69 % | 99 % | 75 % | 0 / 0 % |
| 2104 (car_lap) | 196 | 93 % | 99 % | | 1 / 2 % |

("clearly out": x > 0.70 or |y| > 0.08; no new false holds.) Whole-run mode agreement replay vs car 95 / 81 / 79 / 92 %
(2047 / 2052 / 2102 / 2104): the differences are this effect.

**3. Corner speed: `v_min` 0.6 overrode the held-ball yaw limit.** `PathRef._profile` applies `v <= 0.9 x
mpc_yaw_rate_max / kappa` and then the floor `v_min` (0.6): in the tight corners the plan asked for 0.33-0.39 rad/s, above
the 0.28 rad/s at which the ball left the notch (E39). `v_min: 0.3` in ball.yaml: planned yaw rate <= 0.27 rad/s
everywhere; corner minimum 0.41 m/s on the car's path. Unit test.

**4. Wheelbase 0.47 vs 0.33 (owner: "takes the turns with a bigger radius").** Heading change over 1 s windows vs the
commanded steering through the actuator model, new runs: effective wheelbase 0.47-0.54 m at 0.5-1.0 m/s; 1 s heading
prediction error rms 0.047-0.057 rad with 0.47, 0.081-0.114 rad with 0.33. **Keep 0.47.** The bigger radius is the car:
the wheels turn ~0.7x the commanded angle (24 deg commanded lock -> ~16 deg effective); 0.33 in the controller would only
make it plan turns it cannot make. Worth checking on the car: the VESC servo gain / min-max (`steering_angle_to_servo_gain`,
servo limits) - with the right servo mapping the physical 0.33 would be correct again. Small steering commands are
followed at only ~0.42 (servo deadzone / offset).

**5. Why car_fast "performed better".** In 40 s it covered 35 m (0.88 m/s mean) vs 22-24 m in the 0.5 m/s runs; on the
straights the ball rode seated at 1 m/s (pushing presses it into the V); losses per 10 m 0.8 vs 0.4-0.5, almost all in
the left corner, from finding 2 (31 % of its seated time not in PUSH). car_fast also has `mpc_lag_comp`,
`safety_speed_aware`, `avoid_kappa_speed` and smaller margins (0.02 / 0.01: the LiDAR circles are already inflated), which
the 0.5 m/s config does not. car_lap (0.8) has the same plus `profile_brake_scale 0.7` / `hold_margin 0.9`.

**6. Controller tick on the Jetson: 8-17 Hz** (40-83 ms between ticks, target 20 Hz; detector 50-78 ms per frame). Desktop
profile of the replay (2047): `update()` mean 22.5 ms, p95 63 ms; MPC solve 12 ms per tick (cvxpy overhead ~half), the
avoidance planner 44 ms per replan at 2.4 replans/s while obstacles are in range, the tracker's ball physics ~1 ms.
The Jetson is ~3x slower: this explains the tick. Tried: replanning only when an obstacle changes by > 5 cm (127 -> 125
replans: no effect, removed); `avoid_period` 0.5 s: -28 % replans, -10 % mean tick, same decisions - not applied (small
gain, untested on the car). Not changed in this round.

**Speed study (planned PUSH lap on the car's path `paths/ball_path.csv`, 63.1 m; `PathRef` profile only):**

| config | top speed | lap | distance at top speed |
|---|---|---|---|
| car_obstacles (ball.yaml) | 0.5 | 126.5 s | 62.0 m |
| car_lap | 0.8 | 89.8 s | 40.4 m |
| car_fast | 1.0 | 79.9 s | 33.9 m |
| car_fast, top 1.5 | 1.5 | 70.8 s | 22.2 m |
| car_fast, top 2.0 | 2.0 | 68.7 s | 6.4 m |
| car_fast, top 1.5, hold_margin 0.9 | 1.5 | 69.0 s | 24.9 m |
| car_fast, top 2.0, hold_margin 0.9 | 2.0 | 66.2 s | 11.5 m |
| car_fast, top 1.5, yaw limit 0.4 | 1.5 | 61.6 s | 23.8 m |

The corners decide the lap: the held-ball yaw limit (0.27 rad/s planned) gives 0.41 m/s in the tight ones, and the ball
lets the car brake only at `hold_margin x ball_roll_decel` = 0.11-0.135 m/s^2 (2.0 -> 0.4 m/s takes ~14 m). Above
1.5 m/s the straights are too short to gain anything.

**7. Sim with the car's own parameter stack (`scripts/sim_car_config.py`: ball.yaml + car_obstacles.yaml + extra yaml,
notch, plant wheelbase 0.47 + VESC deadband 0.2, real-car LiDAR detector, ball in the scan), levineclosed.** A first
sweep (car_fast, 7 laps) was stopped after 5 episodes: all failed. Two mechanisms, traced (`hook` per tick):
* **The V notch holds the ball sideways only while it is pressed in.** Walls at a = atan(0.066 / 0.103) = 33 deg to the
  car's axis: lateral v^2 kappa <= (ball rolling decel - car decel) / tan(a). The profile charged the turn only w^2 x_b, so
  it braked into the corner at the full budget and left no lateral hold: empty lap, steady left turn at 0.61 m/s /
  0.30 rad/s, the ball rode up the outer wedge (x 0.59 -> 0.63, y -0.02 -> -0.05) and left over the tip (19.6 s, again at
  21.5 s at 0.8 m/s / 0.35 rad/s). New `profile_lat_tan` (Config, 0 = off; **0.64 in ball.yaml**): the profile also
  charges tan(a) v^2 kappa_rear to the budget (steady turns and braking into them). Unit test (0 = bit-identical, the
  budget holds along the path).
* **Obstacles seen late at speed:** lap5x2_s2, two boxes come into view at 2.7 s (just after a corner) with the car at
  1.0 m/s; the dodge plan asks for 0.28-0.37 m/s on curvature 1.06 at once, the held ball lets the car brake at only
  ~0.11 m/s^2 (still 0.93 m/s in the dodge), yaw 0.37-0.49 rad/s, ball lost; then APPROACH <-> REVERSE at a ball
  beside a box (the E39 limitation). The same with the pre-5f controller (`seat_from_camera 0`, `v_min 0.6`) and with
  the old detector (identical run): not a regression. A physical limit: with the ball held, an obstacle that appears
  less than v^2 / (2 x 0.135) ahead (3.7 m at 1.0 m/s, 8.3 m at 1.5) cannot be dodged without losing the ball. Not
  changed (would need a new planner feature).

| 45 s episodes (sim) | without profile_lat_tan | with 0.64 |
|---|---|---|
| car_fast, lap0x0_s0 (empty) | 2 losses (19.6 s, 21.5 s) | **0 losses**, contact 100 %, progress 0.52 |
| car_fastest, lap0x0_s0 | 2 losses (recovered), progress 0.69 | 1 loss, progress 0.62 |
| car_lap, lap0x0_s0 | 0 losses, progress 0.50 | 0 losses, progress 0.46 |
| 0.5 m/s (ball.yaml), lap0x0_s0 | | 0 losses, contact 100 % |
| 0.5 m/s, lap5x2_s2 | 1 loss in 40 s, contact 93 % | 2 losses in 45 s, contact 95 % |
| car_fast, lap5x2_s2 | lost at 3.9 s (late obstacle) | lost at 4.0 s (late obstacle) |

Planned lap on the car's path with 0.64: 0.5 m/s 127.4 s (+0.9), car_lap 96.2 s, car_fast 87.8 s (was 79.9),
car_fastest 78.4 s, top 2.0 m/s 77.1 s (peak 1.86, never 2.0). One episode per cell: indicative only; the full 7-lap
sweep per config is for the next session (prompt.txt).

**8. E39 open item: LiDAR tracks at the edge of the scan beside a standing car (checked 2026-12-10, no change).** The
current detector (config/ball.yaml) replayed on the six runs (`replay_detector.run`), every reported obstacle whose
circle comes within 0.35 m of the car body at a bearing beyond 115 deg from the LiDAR (behind-left / behind-right), split by
odometry speed (< 0.03 m/s = standing), and the same on the obstacles the car published (/lidar_obstacles in the bags):

| run | replay: scans with such a track, standing (overlapping the body) / moving | on the car: standing / moving / overlapping |
|---|---|---|
| 2044 | 0 / 18 | 15 / 26 / 7 |
| 2046 | 0 / 0 | 0 / 0 / 0 |
| 2047 | 0 / 164 | 0 / 87 / 58 |
| 2052 | 125 (63) / 187 | 1 / 61 / 26 |
| 2102 | 83 (31) / 132 | 30 / 123 / 81 |
| 2104 | 78 (15) / 74 | 83 / 103 / 122 |

Every standing period with such tracks (2052 51-55 s, 2102 44-48 s, 2104 15-18 s and the ends of the runs) began after
the deadman (joystick button 8) was released, while the controller still commanded 0.3-0.7 m/s: the car stood because
the owner stopped it, and the tracks overlapping the body there are most likely the owner's legs walking up to the car.
No stop in the six runs was caused by them (E39's safety-filter fix: the current pose no longer counts as a violation).
The one controller stop (2044, 15.0-15.4 s, deadman held) was the wall guard: the ball had come to rest ~0.9 m ahead
against the corridor wall, the car's nose 0.37-0.44 m from that wall; the owner released the deadman after 0.4 s.
**Not changed.** Tool: `scripts/edge_tracks_bags.py <pickle folder> 2044 2046 ...`.

**9. Speed sweep with the car's parameter stack (2026-12-10, `results/run_e40_speed.sh` -> `results/e40_speed/`,
table: `python3 results/e42sum.py results/e40_speed --per-run`).** `scripts/sim_car_config.py` (V notch, plant wheelbase
0.47 + VESC deadband 0.2, real-car LiDAR detector with the ball in the scan), levineclosed: the empty lap (lap0x0_s0)
and six obstacle laps (lap5x2_s0-s5), TMAX 200 s, one episode each. Losses are classified by what was within 1.5 m of
the ball when contact ended: an obstacle ("obstacle"), a corner (|kappa| > 0.3, "corner"), else "other".

| config | empty lap | empty-lap losses | obstacle laps done | runs with an obstacle collision | losses obstacle / corner / other (all 7 laps) |
|---|---|---|---|---|---|
| car_obstacles.yaml (0.5) | 123.4 s | 0 | 0/6 | 0 | 12 / 15 / 0 |
| car_lap (0.8) | 95.0 s | 1 (corner, 94 s) | 0/6 | 1 | 15 / 2 / 1 |
| **car_fast (1.0)** | **86.8 s** | **0** | 0/6 | 2 | 19 / 4 / 0 |
| car_fastest (1.5) | 79.5 s | 4 (3 on straights at 1.06-1.36 m/s, 1 corner) | 0/6 | 1 | 17 / 7 / 3 |
| car_fastest + 2.0 m/s top | 78.7 s | 4 (3 straights, 1 corner) | 0/6 | 2 | 22 / 10 / 5 |
| car_fast, profile_lat_tan 0 | not finished (progress 0.82) | 4 (corners) | 0/6 | 0 | 17 / 16 / 0 |
| car_fastest, profile_lat_tan 0 | 73.0 s | 5 (4 corners, 1 straight) | 0/6 | 2 | 20 / 10 / 2 |

* **car_fastest vs car_fast:** 7 s faster on the empty lap (79.5 vs 86.8 s) but it lost the ball 4 times on it (and
  recovered); car_fast none. The "other" losses are on the straights at 1.06-1.36 m/s, in the braking zones before the
  corners (yaw rate ~0): from 1.5 m/s the held-ball braking budget is used to the limit and the speed loop lags. 2.0 m/s
  top gains 0.8 s more and loses as often. **car_fast stays the recommended fast config; car_fastest.yaml unchanged
  (its comment now carries these numbers), only for an empty loop after car_fast works.**
* **profile_lat_tan is needed:** without it car_fast does not finish the empty lap (4 corner losses).
* **Every obstacle lap fails in this sim, at every speed** (with the old 'channel' pusher E36 had 11/11 at 0.8 m/s).
  At >= 0.8 m/s the first loss is at 3-7 s, at the first obstacle pair (obstacle losses: late-revealed obstacles, E40 §7,
  dominate: 15-22 per config); at 0.5 m/s the first dodge loses the ball in 3 of 6 laps and the losses after that are
  mostly corners while the car recovers off the path. Collisions: 0-2 runs per config, all after a loss (recovery
  near a box). The cause analysis and the fixes tried are E41.

## E41 — Obstacle laps with the V notch in the car-stack sim: why they fail, and an opt-in set that finishes 3/6 (2026-12-10, simulation only)

**Question.** E40 §9: with the real pusher (V notch) and the car's yaml stack every obstacle lap fails in
`scripts/sim_car_config.py`, at every speed. What throws the ball out, and what can be changed without real-car data?
Dev set: the six obstacle laps lap5x2_s0-s5 at 0.5 m/s (`car_obstacles.yaml`), TMAX 200 s, one episode each, traces kept
(per-tick tools: `trace npz` fields car/ball/mode/v_des; loss cause as in E40 §9).

**Mechanisms found (traced tick by tick):**
1. **Dodges at 0.5 m/s throw the ball out of the notch** (first obstacle pair, 6-7 s in s2/s3): the plan asks for 10-17 deg
   of steering, yaw 0.2-0.3 rad/s, and the held ball lets the car brake at only ~0.11 m/s^2, so it is still at 0.46 m/s in
   the dodge. With the ball's LiDAR shadow (~13 deg straight ahead) an obstacle half behind the ball is fitted from its
   outer part only: its circle misses the hidden side by up to 16 cm (`BALLSCAN=0`, a diagnostic that takes the ball out of
   the scan, lost fewer balls on s3 / s5), so the dodge is late.
2. **The plan snaps back to the base path at a corner after a dodge**: once the obstacle is > 1.5 m behind, the planner
   drops the plan for the base path while the car is still 0.3 m off it; the MPC steers -16 deg (yaw -0.29 rad/s) right at
   the corner entry and the ball rides out of the notch (s5 46.5 s).
3. **Without `mpc_lag_comp` the car does not brake for corners**: the profile asks 0.36-0.41 m/s at the corner entry, the
   car stays at 0.49 (the speed loop realises a fraction of the planned braking, as found in E15 for FAST).
4. Recovery after a loss: CHASE overtakes a ball beside the nose and SEARCH then laps the loop; APPROACH next to a box
   is blocked by the safety margin (APPROACH <-> REVERSE, 20 reverses in s0). A ball resting against a wall cannot be
   seated in the notch at all (12 wall scenarios, ball touching the wall on straights and corners: 0/12, the car drives
   past it): a physical limit of the V notch (its tips are +-0.066 m, the car's half width ~0.14 m).

**Options tried (all opt-in Config / DetectorParams fields, defaults unchanged; one change at a time):**

| variant (on car_obstacles.yaml) | laps done | runs w/ collision | losses obstacle / corner |
|---|---|---|---|
| none (E40 §9) | 0/6 | 0 | 12 / 15 |
| `plan_rejoin 0.10` alone | 0/6 | 0 | 7 / 10 |
| `unstick_search` | 0/6 | 0 | 12 / 17 |
| `plan_ball_heading` (plan anchored at the ball's direction of motion; 2 laps, 12 s) | no change | | (removed) |
| **`obs_zone_speed 0.3`** (PUSH speed cap while an obstacle within 1.5 m of the path is < 3 m ahead of the ball) | 0/6 | 1 | 6 / 18 |
| + **`plan_rejoin 0.10`** (after a dodge keep planning without obstacles until the ball is within 0.10 m of the path) | 0/6 (s0 reached the end) | 1 | 4 / 6 |
| + **`mpc_lag_comp`** | **3/6** (170-172 s) | **0** | 7 / 12 |
| + `shadow_fill 0.15` (detector) | 3/6 (173 s) | 0 | 5 / 13 |

* The set `obs_zone_speed 0.3` + `plan_rejoin 0.10` + `mpc_lag_comp` is **`config/car_notch.yaml`** (overlay for 0.5 m/s:
  `params:=car_notch.yaml`). Not in ball.yaml / car_obstacles.yaml: no real-car evidence yet; the car checklist has an A/B.
* `shadow_fill` (DetectorParams, 0 = off): a cluster that borders a nearer return (the ball) is extended up to 0.15 m behind
  it; unit test: the hidden side sticks out 0.16 m -> covered. In the closed loop no clear change (different laps fail,
  one episode each): left off.
* `mpc_lat_tan` (MPC / planner yaw-rate cap from the notch's lateral hold) and `unstick_search` (unstick reverse also
  in SEARCH): no measurable gain on this set, left off.
* Remaining losses (sim): one corner (s ~40-42 m, kappa 0.57) 2-3 m after an obstacle in all six laps: the car speeds back
  up past the obstacle, then cannot brake to the corner speed with the ball held (0.42-0.45 instead of 0.36) and swings on
  entry; obstacles revealed late behind the ball's shadow.
* Tests: `test/test_real_car_fixes2.py` (obs_zone_speed caps the speed; shadow_fill covers the hidden side); 70 unit
  tests, mock ROS, LiDAR node smoke pass. Speeds above 0.5 m/s with the set: not run (E42 is at 0.5 m/s).

## E42 — Regression check of rounds 5e-5g, and the benchmarks with the V notch (2026-12-10, simulation only)

**1. Regression** (`results/run_e41_regression.sh` -> `results/e41_reg_new/` = this code, `results/e41_reg_old/` = 3f02930,
the code before E39; same commands, same scenarios, one episode each):

| set | this code | before E39 |
|---|---|---|
| improved, ideal perception, levine2nd levels 0-3 seeds 0-2 | **12/12**, 0 collisions, 14 losses | 11/12 (level2_s2 ball lost), 0 collisions, 17 losses |
| LAP 0.8 m/s, LiDAR car detector, E31 lap set (7) | **7/7**, 0 collisions, 2 losses | 7/7, 0 collisions, 6 losses |
| same, E38 set with moving obstacles (8) | 0/8, contacts in 8 runs: 95 with movers, **1 with a static obstacle**, 1 wall touch; 30 losses | 0/8, contacts in 8 runs: 65 with movers, 6 with static obstacles; 11 losses |

* **Ideal levels 0-3 are not bit-identical** (4 of 12 runs; the level-0 runs without obstacles are). The new Config fields
  are all opt-in with the old defaults (checked hunk by hunk in `git diff 3f02930 HEAD -- ball_control.py`); the one
  always-on change is E39's safety-filter fix (a pose already inside the margin no longer counts as a violation, the
  prediction starts 0.1 s ahead). With only its threshold patched back, level2_s2 fails exactly as before E39 (ball lost,
  1 loss): the difference is that fix, and it helps (12/12 vs 11/12, times ~1 s shorter where the filter acted).
* **E31 lap set:** no new collision, fewer losses.
* **E38 moving set:** static-obstacle contacts 6 -> 1 (E40's detector fix keeps static objects reported up close). Mover
  contacts 65 -> 95: s7 (45 in both versions) and now s5 (32; 6 before E39) are the same trap. After the ball is lost
  the car stands in SEARCH with the safety filter holding it, while a patrolling mover walks through the car's front
  corner every few seconds (`scripts/diag_benchmark_episode.py <scenario.json> 20 0:20 8`; s7 stands still from 9 s to
  the end in both versions). With `unstick_search` (opt-in, reverse when stuck in SEARCH too) s5 32 -> 12, s7 45 -> 36
  contacts: less, not none. **Walking persons still cause contacts and standstills with the LiDAR detector**, which has
  no velocity estimate (as found in E38); this is not new in rounds 5e-5g, but it is not fixed. On the car a person
  stops and the deadman is held, so it matters less there; a velocity estimate for LiDAR tracks would be the fix.
* The E38 runs lost the ball more often with this code (30 vs 11 losses, 0/8 laps in both): every lap with movers is a
  failure either way; not analysed further.

**2. Ablation with the V notch at 0.5 m/s** (`results/run_e42_notch.sh` A -> `results/e42_abl/`; car-stack sim, empty lap +
lap5x2 s0-s5, one episode each; `full` = `config/car_notch.yaml`; the E41 options themselves were added one at a time in
E41's table):

| variant | laps done (of 7) | runs w/ obstacle / wall collision | losses obstacle / corner |
|---|---|---|---|
| **full** (car_notch.yaml) | **4** (empty 124.5 s; obstacle laps 170-172 s) | 0 / 0 | 7 / 12 |
| baseline (original controller, min_drive_speed 0.3) | 1 (empty only) | **6** / 0 | 12 / 0 |
| no planner (`ablate_planner`) | 2 | 0 / 0 | **35** / 0 |
| no safety filter | 4 | 0 / **2** | 5 / 8 |
| no held-ball limits in the MPC (`mpc_ball_hold false`) | 1 (empty only) | 1 / 0 | 9 / 7 |
| no notch lateral term in the profile (`profile_lat_tan 0`) | 3 | 0 / 0 | 6 / 16 |
| yaw limit from the hold budget instead of 0.30 rad/s | 3 | 0 / 0 | 9 / 15 |

The same roles as in E36 with the channel pusher: the held-ball limits matter most, the planner avoids most obstacle
losses, the safety filter is what keeps the walls untouched (2 wall collisions without it), the original controller
drives into obstacles. The notch-specific terms (`profile_lat_tan`, the 0.30 rad/s yaw limit) each save a lap and a
third of the corner losses. One episode per lap: differences of one lap are within run-to-run variation.

**3. The 115-scenario Levine suite with the V notch and the car stack at 0.5 m/s** (`run_e42_notch.sh` B ->
`results/e42_suite/`; real-car LiDAR detector, ball in the scan; static = no moving obstacle in the scenario):

| | ours (car_notch.yaml) | original controller |
|---|---|---|
| success, all 115 | **55 (48 %)** | 33 (29 %) |
| static (100): success / runs with a collision | **55 / 7** | 31 / 59 |
| moving (15): success / runs with a collision | 0 / 10 | 2 / 13 |
| failures | ball lost 34, collision 17, stalled 8, blocked stop 1 | collision 72, ball lost 10 |
| time to target, successes (median) | 36.5 s | 25.7 s |

(r3_final, the channel pusher with ideal perception: 80 % vs 26 %.) With the notch the original controller's numbers barely
change (it never dodged); ours loses the ball more often (34 lost-ball failures) and is slower (it slows to 0.3 m/s near
obstacles). **5 of the 7 static collision runs are the `blocked` family** (a 1.7 m long box across the corridor): the LiDAR
detector drops every cluster wider than `max_size` 0.8 m (meant for unmapped walls and people), so the blocking box is
never reported and the car drives into it. With ideal perception, or with `DET=max_size=2.0,max_track_radius=1.0`, the
car stops 0.48 m before it (blocked_s0). **On the car: an obstacle wider than ~0.8 m as the LiDAR sees it is invisible.**
Not changed (a larger max_size may bring back phantom obstacles from unmapped walls, E28; needs a car check): documented
in REAL_CAR_GUIDE §5k and PARAMETER_TUNING_GUIDE. The other two (level4_s5, near_target_s0) follow ball losses.
Moving obstacles: the detector has no velocity estimate (E38, §1 above).

## E43 — Moving obstacles with the V notch on several tracks (2026-12-10, simulation only, test only: nothing changed)

Owner request: "test the dynamic obstacle avoidance with the new V notch ... static and dynamic obstacles on various
tracks; you don't have to fix things". `results/run_e43_dyn.sh` -> `results/e43_dyn/{lidar,ideal}.jsonl`: car stack
(`scripts/sim_car_config.py`, ball.yaml + car_obstacles.yaml + **config/car_notch.yaml**, 0.5 m/s, V notch, plant wheelbase
0.47 + VESC deadband), TMAX 900 s, one episode each. 27 scenarios: Levine full laps `levineclosed_lap5x2d3_s0-7` (14 static +
3 circles crossing the corridor at 0.2-0.5 m/s), Levine segments `levine2nd_dynamic_s0-4` (crossing only) and
`levine2nd_level5_s0-4` (hardest level, static + moving), full laps on `race2` (s0-2), `stf1aut` (95 m, s0-2), `stwall1`
(s0-1) and `stspielberg` (342 m, s0) with static + 2-4 moving. Two perceptions: **lidar** = the real-car LiDAR detector
(no obstacle velocity, what the car has); **ideal** = range-limited (8 m) perception with obstacle velocities (what a
tracker with velocity would give). The simulated movers patrol blindly: they do not stop for the car.

| | lidar | ideal (with velocities) |
|---|---|---|
| success (target, no contact) | **0 / 27** | **5 / 27** (Levine laps s2 178 s, s6 169 s; segments dynamic_s1, _s4; stf1aut_s0 239 s) |
| reached the target (with contacts) | 6 / 27 | 11 / 27 |
| runs with a car-obstacle contact | 24 | 17 |
| contact episodes with a **moving** obstacle: car moving / car stopped (< 0.1 m/s) | **105 / 149** | 15 / 43 |
| contact episodes with a static obstacle | 5 | 2 |
| ball losses (near an obstacle / corner / other) | 93 / 15 / 0 | 87 / 23 / 1 |

(contact episode = car-obstacle contact events with the same obstacle less than 1 s apart; classified from the traces.)

* **Static obstacles are handled** (5 and 2 contact episodes in 54 runs, car at 0.10-0.44 m/s). Every other
  contact is with a mover.
* **LiDAR detector:** the car drives into crossing movers (105 episodes with the car moving, typically in PUSH at
  0.3-0.4 m/s within the first 10 s of a lap: the planner avoids where the mover *was*; clip 55). This is the E38 result
  (0/8 at 0.8 m/s with the channel pusher) and the E42 §1 open item: no velocity estimate for LiDAR tracks.
* **With velocities** the car itself rarely hits a mover (15 episodes with the car moving, most below 0.2 m/s); 43 of 58
  are the car standing (BLOCKED / APPROACH / SEARCH) while a mover walks into it (clips 58, 60). A real person would stop,
  so these overstate the problem; the car has no "back away from an approaching obstacle" behaviour either.
* **The V notch makes movers costly for the ball:** dodging or braking for a crossing mover throws the ball out of the
  notch (87-93 losses near obstacles; clips 58, 59), and every loss means a search with movers about. Compare E38 (channel pusher,
  0.8 m/s, ideal perception): 4/8 of the same Levine laps; here 2/8 (different pusher and speed, so not one change).
* Clips 54-60 (videos/README). Not changed: moving obstacles are outside the owner's bar (static obstacles; the real setup
  has none moving).

## E44 — The final real-car bags: what lost the ball, and the fixes in the final code (2026-12-10, car bags + replay + unit tests; no benchmarks)

**Data** (owner, 2026-12-10, untracked): `bags/Final Run/lidar_dbg_<config>_<n>/` + `logs_final_*.txt`; the folder name is the
config: `basic` = ball.yaml + car_obstacles.yaml (0.5 m/s), `notch` = + car_notch.yaml, `fast` = + car_fast.yaml (1.0),
`fastest` = + car_fastest.yaml (1.5); all with `obstacles:=true lidar_obstacles:=true` and obstacles on the course. No camera
bags, no notes. Pipeline as E39/E40: `scripts/bag_to_run.py` -> pickles, `scripts/replay_controller.py` (the current
controller on the recorded inputs: mode agreement with what the car did 91-97 %), `scripts/eval_detector_bags.py` (now
takes `RUNS=name,...`).

| run | driven with the deadman held | ball losses | |
|---|---|---|---|
| basic_1 / basic_2 | 51 m / 39 m | 1 / 2 | |
| notch_1 / notch_2 | 44 m / 55 m | 1 / 1 | |
| fast_1 / fast_2 | 43 m / 26 m | 2 / 1 | top 1.02 m/s |
| fastest_1 / fastest_2 | 42 m / 39 m | 2 / 3 | top 1.45 m/s |

No run completed a lap; no car-obstacle contact in the scans; no motor stall with the deadman held (the "VESC 0" lines are
deadman releases); the camera seat (`seat_from_camera`, E40) worked: with the camera seeing the ball seated the car was
in PUSH 95-100 % of the time.

**The 13 losses by cause** (time in the run, path position s on the 63 m Levine path):

| cause | n | runs | changed |
|---|---|---|---|
| **APPROACH re-seats the ball at speed just before a corner**: the ball slips a few cm out of the notch, APPROACH drives at ball speed + closing speed (0.5-0.65 -> 0.9-1.06 m/s in 0.5 s, its only caps are max_speed and the car-only profile); re-seated there, PUSH cannot brake with the ball held and steers to full lock in the corner | 3 | fast_1 6.7 s (corner B), 42.6 s (C); fastest_2 9.5 s (D) | **`approach_hold_speed`** |
| **Corner at 0.44-0.6 m/s with the steering swinging between the held-ball yaw limits** (+-16 deg = +-0.30 rad/s, ~2 s period; heading off the path by up to 45 deg) | 6 | basic_2 8.0 (D), 61.2 (A); notch_1 77.6 (C); notch_2 17.9 (D); fastest_1 13.2 (B), 41.2 (C) | not changed (§3) |
| **Obstacle ahead at 0.75-0.85 m/s**: the safety filter stops the car, the ball rolls on | 2 | fast_2 26.8 (an object moving ahead of the car, reported 3.9 m ahead 3.7 s earlier: the car never slowed); fastest_2 47.2 (two obstacles reported first 1.6-1.9 m ahead) | **`obs_zone_brake`** for the first; the second is the known limit (E40 §7) |
| Straight at 1.45 m/s, yaw rate 0.23 rad/s: the notch's sideways hold tan(a) v w = 0.21 > budget 0.135 | 1 | fastest_2 31.9 | not changed (§5: `mpc_lat_tan` regressed in the sim) |
| Localisation: a 0.55 m sideways particle-filter jump, phantom obstacles | 1 | basic_1 70.6 | not changed |

**1. Hold budget on the car.** 5085 PUSH ticks with the camera seeing the ball seated; the commanded yaw rate (recorded
steering, effective wheelbase 0.47, measured speed) charged as x_b w^2 + 0.64 |v w| against 0.75 x 0.15 m/s^2; "left" = the
camera saw the ball out of the notch within 1 s and not back:

| budget use | ticks | ball left within 1 s | mean v | mean abs w |
|---|---|---|---|---|
| < 0.5 | 72 % | 0.4 % | 0.55 | 0.05 |
| 0.5-1.0 | 14 % | 0.7 % | 0.70 | 0.16 |
| 1.0-1.3 | 7 % | 4.4 % | 0.56 | 0.27 |
| 1.3-1.7 | 3 % | 7.9 % | 0.68 | 0.28 |
| > 1.7 | 4 % | 24 % | 1.03 | 0.33 |

The model of E40 (yaw + sideways hold + braking within 0.75 x roll decel) predicts the car well: above the budget the ball
leaves 10-60x more often.

**2. basic vs notch (the §5k A/B).** PUSH speed with an obstacle 0.3-3.3 m ahead: basic 0.50 / 0.48 m/s, notch
0.34 / 0.38 (without one: 0.44-0.49 in both): `obs_zone_speed` works on the car. Ball losses 3 in 90 m (basic) vs 2 in
99 m (notch); no contact in either. -> **car_notch.yaml's values are now in car_obstacles.yaml** (car_notch.yaml is kept,
redundant, so `params:=car_notch.yaml` still launches).

**3. The corner swing (6 of 13 losses, not changed).** In basic_2 6.1-8.0 s the car entered corner D on line (heading 14
deg behind the path tangent at the ball, which the steady turn needs), then steered full right for 1 s (heading 45 deg off),
then full left, and the ball left. Replaying it (`mpcdbg`, scratch): the PUSH MPC's reference starts 2-9 cm to the right of
the car pointing 4-6 deg right and curves left 0.5 m on; the MPC follows it to the right. The reference is the avoid
planner's ball path (replanned every 0.25 s from the ball's current place) converted to the rear axle with the steady-turn
lag atan(x_b k): it changes shape between replans in corners. Particle filter: jumps > 0.10 m in 0-0.6 % of updates;
0.5 s windows in which the PF moved < 60 % of the odometry distance: 18 % on straights, 13 % in corners, and large steering
is not more frequent in them: not the cause. A fix (plan continuity / a smoother rear-axle reference) changes the MPC
reference everywhere: next session, in the sim first (prompt.txt).

**4. LiDAR detector on these bags** (`eval_detector_bags.py base`): real objects near the car covered 80 % (93 % on the
12-09 bags), lowest fast_2 50 %: points at the edge of the box beside the car (|y| 0.40-0.45 m) and an object moving ahead
of the car after the loss. No contact, no false stop found. Not changed.

**5. Changes** (opt-in `Config` fields, on in the car yamls; the original controller stays the default):
* `approach_hold_speed` (bool, ball.yaml **true**): in the final approach (ball just ahead, about to be seated) the speed is
  also capped at the held-ball profile at the car's position (floor touch_speed). Replay: fast_1 4.0-4.5 s APPROACH
  0.57-0.61 m/s (the car did 0.73-0.99), fastest_2 8.3-8.7 s 0.43-0.47 (car 0.71-0.98); mean APPROACH speed with the
  ball within 0.2 m of the notch fast_1 0.75 -> 0.64, fastest_1 0.98 -> 0.85, fastest_2 0.79 -> 0.72; 0.5 m/s runs
  unchanged (+-0.02). Unit test: re-seat <= the profile (0.6 m/s) where the default went to 1.0.
* `obs_zone_brake` (bool, car_fast.yaml / car_fastest.yaml **true**): with `obs_zone_speed`, an obstacle beyond the zone
  caps PUSH at sqrt(obs_zone_speed^2 + 2 mu (d - obs_zone_dist)) (mu = held-ball budget x profile_brake_scale), so the car
  reaches the zone speed at the zone: at 1.0 m/s it starts braking ~4 m earlier. An open-loop replay cannot show it (the
  recorded speed comes back each tick); unit test: braking from 5 m out at <= the budget, nothing for an obstacle 12 m out.
* car_obstacles.yaml += `obs_zone_speed 0.3`, `obs_zone_dist 3.0`, `plan_rejoin 0.10`, `mpc_lag_comp true` (§2).
* **Tried and not kept: `mpc_lat_tan: 0.64`** in ball.yaml (the MPC charges the sideways hold too). The open-loop replay
  looked good (seated-ball commands > 1.3x the budget 17-29 % -> 4-12 % at 1.0-1.5 m/s), but in the car-stack sim car_fast
  and car_fastest lost the ball in corner C of the empty lap (0.77 / 0.85 m/s) and did not finish, also with
  `approach_hold_speed` off, and the 0.5 m/s obstacle lap lap5x2_s0 lost the ball at an obstacle at 15 s; with
  `mpc_lat_tan 0` all three are back to E40 / E42 (§6). Cause: the MPC's braking floor -hold + x_b w^2 + tan(a)|v w| is a
  hard constraint, and with the profile using the whole budget in corners it reaches 0 there: once slightly fast in a
  corner the car cannot brake at all. It needs a corner reserve (`profile_turn_scale` < 1) or a soft floor: next
  session, sim.
* `profile_turn_scale` (corner reserve) not changed: 0.8 would cost 2.7 s per lap at 0.5 m/s and 4.1 s with car_fast
  (planned), and an open-loop replay cannot show its effect.

**6. Checks** (basic testing only): replay of all 8 runs with the yaml stack each run used vs the final stack (the basic
runs then include the car_notch values): mode agreement unchanged (91-97 %), no controller error, safety-filter ticks
within 2 of the old stack or fewer (fastest_1 109 -> 63, fastest_2 229 -> 216). Seated-ball commands > 1.3x the budget:
unchanged at speed (the open-loop replay keeps the recorded speed), basic runs 3.4 / 1.2 % -> 4.4 / 3.7 % (the car_notch
values re-plan near obstacles; on the car the notch runs had 1.0 / 2.1 %); unit tests 72 (2 new, `test/test_real_car_fixes3.py`),
mock ROS wiring test, LiDAR node smoke test pass; the push node starts with ball.yaml + car_obstacles.yaml +
car_fastest.yaml and reads every new value. Car-stack sim (scripts/sim_car_config.py, levineclosed), one
episode each:

| config (final yaml stack) | scenario | result | reference |
|---|---|---|---|
| 0.5 m/s (car_obstacles.yaml) | empty lap | 124.45 s, 0 losses | E42 full 124.45 s, 0 |
| 0.5 m/s | lap5x2_s0 / s2 / s4 (the laps E42 finished) | 171.23 / 170.02 / 172.16 s, 3 / 4 / 4 losses, 0 collisions | E42 full: identical |
| car_fast | empty lap | 86.84 s, 0 losses | E40 86.8 s, 0 |
| car_fastest | empty lap | 79.5 s, 4 losses | E40 79.5 s, 4 |
| car_fast / car_fastest **+ mpc_lat_tan 0.64** | empty lap | ball lost in corner C (0.77 / 0.85 m/s), not finished | (reverted) |
| 0.5 m/s **+ mpc_lat_tan 0.64** | lap5x2_s0 | ball lost at an obstacle at 15 s, not finished | (reverted) |

The final configuration reproduces the E40 / E42 episodes exactly: in these scenarios the sim never produced the
car's loose-ball-at-speed situation, and no obstacle comes into view at speed on an empty lap, so the two new options
were inactive there (their effect is shown by the replays and the unit tests). Benchmarks: next session (prompt.txt).

## E45 — Benchmarks on the final code; the corner swing in the sim (2026-12-10, simulation only)

The final code (round 5h, 4c438b7: what runs on the car) through the benchmarks of E40 §9 and E42, with the car stack
(`scripts/sim_car_config.py`: ball.yaml + car_obstacles.yaml + extra, V notch, plant wheelbase 0.47 + VESC deadband 0.2,
real-car LiDAR detector with the ball in the scan; `avoid_async 0` in the sim, so every episode is deterministic and one
episode per scenario is exact). `car_obstacles.yaml` is now the full 0.5 m/s car config (= E42's "full" = car_notch.yaml,
plus ball.yaml's `approach_hold_speed`). Script `results/run_e45_final.sh` -> `results/e45_{abl,suite,speed,reg}/`; tables
`python3 results/e42sum.py results/e45_abl results/e45_suite results/e45_speed --per-run`.

**1. Ablation at 0.5 m/s** (empty lap + lap5x2 s0-s5, `results/e45_abl/`; E42 §2 in brackets):

| variant | laps done (of 7) | runs w/ obstacle / wall collision | losses obstacle / corner / other |
|---|---|---|---|
| **full** (car_obstacles.yaml, final) | **4** [4] (empty 124.5 s; obstacle laps 170.0-172.2 s, = E42) | 0 / 0 [0 / 0] | 7 / 10 / 0 [7 / 12] |
| full without `approach_hold_speed` | 4 | 0 / 0 | 7 / 12 / 0 (= E42 "full", every run identical) |
| baseline (original controller) | 1 [1] | 6 / 0 [6 / 0] | 12 / 0 / 0 [12 / 0] (identical) |
| no planner | 2 [2] | 0 / 0 | 35 / 0 / 0 [35 / 0] (identical) |
| no safety filter | 4 [4] | 0 / 2 [0 / 2] | 5 / 9 / 0 [5 / 8] |
| no held-ball limits (`mpc_ball_hold false`) | 1 [1] | 1 / 0 [1 / 0] | 6 / 5 / 2 [9 / 7] |
| no notch lateral term (`profile_lat_tan 0`) | 3 [3] | 0 / 0 | 6 / 14 / 0 [6 / 16] |
| yaw limit from the hold budget | 3 [3] | 0 / 0 | 10 / 9 / 0 [9 / 15] |

Same laps finished in every variant; the only change is `approach_hold_speed` re-seating the ball a little slower after
a loss (2 fewer corner losses in the full config, a few losses moved in the ablations). The three laps that fail (s1, s3, s5)
still fail at the same corner after an obstacle (progress 0.44, s ~ 28 m): §5.

**2. 115-scenario Levine suite at 0.5 m/s** (`results/e45_suite/`): **ours 55/115 (48 %), the same 55 scenarios as E42**;
static 55/100 with 7 collision runs (E42: 55 / 7); moving 0/15 with 8 collision runs (E42 10); failures ball lost 41,
collision 15, stalled 3, blocked stop 1 (E42 34 / 17 / 8 / 1: runs that stalled now lose the ball, both failures); median
time of the successes 36.5 s (= E42). Original controller: identical to E42 (33/115, 29 %; static collision runs 59).

**3. Speed sweep** (`results/e45_speed/`; E40 §9 in brackets, which ran before car_notch's values were in
car_obstacles.yaml):

| config | empty lap | empty-lap losses | obstacle laps done | runs w/ obstacle collision | losses obstacle / corner / other (7 laps) |
|---|---|---|---|---|---|
| car_obstacles.yaml (0.5) | 124.5 s [123.4] | 0 [0] | **3/6** [0/6] | 0 [0] | 7 / 10 / 0 [12 / 15 / 0] |
| car_lap (0.8) | 95.0 s [95.0] | 1 [1] | **1/6** [0/6] (161.4 s) | 2 [1] | 14 / 4 / 0 [15 / 2 / 1] |
| car_fast (1.0) | **86.8 s** [86.8] | **0** [0] | **1/6** [0/6] (166.3 s) | 3 [2] | 8 / 3 / 0 [19 / 4 / 0] |
| car_fastest (1.5) | 79.5 s [79.5] | 4 [4] | **1/6** [0/6] (170.8 s) | 1 [1] | 16 / 6 / 4 [17 / 7 / 3] |

The empty laps are identical to E40 (no obstacle and no loose ball at speed there, so the round-5h options are inactive).
With obstacles every speed now finishes a lap (car_notch's slow zone: an obstacle lap takes 161-172 s at any top speed,
the 0.3 m/s zones dominate), and car_fast loses the ball far less (8 vs 19 at obstacles). The obstacle-collision runs at
0.8-1.5 m/s (6 runs) are all the first obstacle pair 3.6-4.5 s after the start or right after a loss: an obstacle 4 m
ahead of the start, straight behind the ball, hidden in the ball's LiDAR shadow until ~1 m ahead of the ball, met at
0.9-1.0 m/s with ~0.1 m/s^2 of held-ball braking (car_fast s2: obstacle zone cap first active at 2.7 s, contact 3.8 s at
0.92 m/s): the late-reveal limit of E40 §7 / E41, not new. §3b checks whether round 5h changed anything at speed.

**3b. Did round 5h change anything at speed?** The same three configs with the two round-5h options off
(`approach_hold_speed false`, `obs_zone_brake false` = the round-5g stack with car_notch's values; `run_e45_pre5h.sh` ->
`results/e45_speed/*_pre5h.jsonl`), same 7 laps:

| config | round-5h options off: laps / collision runs / losses | final code |
|---|---|---|
| car_lap (only `approach_hold_speed` applies) | 2/7 / 2 / 16 | 2/7 / 2 / 18 (different runs: s1, s5) |
| car_fast | 1/7 / 3 / 17 | **2/7 / 3 / 11** |
| car_fastest | 2/7 / **3** / 25 | 2/7 / **1** / 26 |

Empty laps identical. **No regression from round 5h**; at 1.0-1.5 m/s it finishes one more lap with car_fast and has two
collision runs fewer with car_fastest. The collision runs at speed exist without the round-5h options too (the late-reveal
limit above).

**4. Regression** (`results/e45_reg/`, the benchmark presets of `run_e41_regression.sh`, not the car yamls): ideal
perception levels 0-3 12/12, E31 LiDAR lap set 7/7, E38 moving set 0/8 with the same contacts: **all 27 runs identical to
`results/e41_reg_new`** (time, losses, contacts). Round 5h changed nothing outside its opt-in fields.

**5. The corner after an obstacle in the sim, and `mpc_ref_trailer` (opt-in, prompt task 2a).** All three laps the final
code fails (s1, s3, s5) lose the ball at the same left corner 2-4 m after an obstacle pair (s ~ 38-41 m). Per-tick
diagnosis (`scripts/diag_car_episode.py car_obstacles.yaml levineclosed_lap5x2_s3 60:75`): after the dodge the avoid plan
is re-anchored at the ball every 0.25 s; `push_reference` turns each point of the planned ball path into a rear-axle pose
with the steady-turn lag atan(x_b k), so with the car not yet at that heading the first reference points lay 7-10 cm
*beside* the car while pointing 7 deg the *other* way. The MPC (lateral weight 14 + 28 against 10 on heading) balanced the
two and held the car 17 deg off the path for 6 s; the ball drifted 0.58 m to the inside, the next plan pulled it back
across the path at 30 deg, the car ended 33 deg to the outside of the corner and the ball rolled out (clip 61). This is
the shape change between replans of E44 §3, here in the sim.
**`mpc_ref_trailer`** (new `Config` field, `push_mpc.push_reference(rear0=...)`, default off): the reference starts at the
car's own rear axle and trails the ball path like a trailer towed at the ball point x_b ahead (each 1 cm of ball travel
the axle moves toward the next path point and stays x_b behind it). In a steady turn it is the old reference (unit test);
off the path it converges within ~x_b (exp(-d / x_b)); its heading never points away from where the ball must go. Same
corner with it: ball offset <= 0.22 m, heading error <= 15 deg, no loss (clip 62). **`mpc_ref_ease`** (with it, m): the towing
point starts at the car's own ball point and eases onto the path over that length.
Car-stack sim, same 7 laps per config (`results/e45_opt/`, `run_e45_options.sh`, `run_e45_more.sh`):

| config | final code: laps / collision runs / losses (obst / corner / other) | + `mpc_ref_trailer` | + trailer, `mpc_ref_ease 0.5` |
|---|---|---|---|
| 0.5 m/s (car_obstacles.yaml) | 4/7 / 0 / 7-10-0 | **7/7** / 0 / 3-0-0 | **7/7** / 0 / 1-0-0 |
| car_lap (0.8) | 2/7 / 2 / 14-4-0 | **5/7** / 0 / 8-5-0 | |
| car_fast (1.0) | 2/7 / 3 / 8-3-0 | **5/7** / 1 / 5-1-0 | 4/7 / 2 / 5-0-1 |
| car_fastest (1.5) | 2/7 / 1 / 16-6-4 | **4/7** / 1 / 8-1-3 | |
| empty lap 0.5 / car_lap / car_fast / car_fastest | 124.5 / 95.0 / 86.8 / 79.5 s, losses 0 / 1 / 0 / 4 | 124.5 / 95.6 / 87.6 / 80.1 s, losses 0 / 0 / 0 / 1 | 124.4 / - / 87.6 / - |
| 115-scenario suite (0.5) | 55 (48 %); static 55 / 7 collision runs; moving 0 / 8 | **64 (56 %)**; static 64 / 8; moving 0 / 10 | |

* Corner losses on the 28 laps: 23 -> 7. The remaining failures at speed are the first obstacle pair 4 m after the start,
  revealed late behind the ball (§3).
* Successful obstacle laps take 173-182 s instead of 170-172 s: in the 0.3 m/s obstacle zones the old reference's points
  lead the car and it actually drove 0.329 m/s (lap5x2_s0), with the trailer 0.307 m/s: it keeps the cap instead of
  exceeding it by 10 %. Empty laps +0-0.8 s.
* Suite: 12 scenarios gained, 3 lost (level2_s8 stalled, level3_s7 / near_target_s3 ball lost); static collision runs
  7 -> 8: the three new ones (level2_s5, level4_s0, separation_s3) were failures (ball lost) before too and touch an
  obstacle once at 0.29-0.36 m/s 1-2 s after a loss, while recovering; 5 of the 8 are the `blocked` family (wider than
  the LiDAR `max_size`, E42 §3). Median time of the successes 36.5 -> 38.9 s.
* `mpc_ref_ease 0.5`: 0.5 m/s one loss in 7 laps, but car_fast 4/7 with 2 collision runs: not better than the plain
  trailer at speed. Planner wall margin `avoid_wall_margin 0.10` (§6): alone 5/7 at 0.5 m/s, with the trailer 7/7 (= trailer).

**6. The car's corner swings (E44 §3) in the open-loop replay.** `mpcdbg` / a wall-clearance hook on the Final Run pickles
(basic_2 corner D, 5.9-7.0 s): with `mpc_ref_trailer` (and with `mpc_ref_ease 0.5 / 1.0`) the reference becomes a smooth
left curve from the car's pose, **but the MPC still commands full right lock** (-16 deg) as on the car. The term that does
it: the MPC's **wall rows** (`mpc_walls=false` removes it; no obstacle rows / no held-ball rows do not): on the car's map the
footprint discs were 0.00-0.02 m from the inner wall of corner D (the base path keeps >= 0.14 m everywhere on that map;
here the avoid plan had shifted the ball path 0.10-0.12 m inward for an object 1.08 m off the path on the outside, and the
car was another 4-9 cm inside the plan), so the soft wall rows (margin 0.06) pushed the car to the outside of the left corner.
The same wall-row slack is active in 3 of the 6 corner-swing losses (basic_2 D, notch_1 C, notch_2 D; basic_2 A: obstacle
rows; fastest_1 B / C: no constraint active, the speed limit of the notch). The planner keeps only `avoid_wall_margin`
0.04 m while the MPC wants 0.06 m; with 0.10 the replayed reference moves off the wall (basic_2 -0.065 -> -0.020 m,
notch_1 -> +0.022 m) but an open-loop replay keeps the car where it drove, so it cannot show the closed-loop effect.
**Conclusion:** the sim's corner losses after a dodge are the reference transient (fixed by `mpc_ref_trailer` in the sim);
on the car about half of the corner swings are the inner wall (planner/MPC wall margins, the map vs the real wall, a few cm
of localisation), which the trailer does not address. Neither is enabled on the car.

**7. `mpc_lat_tan 0.64` with a corner reserve or a soft braking floor (prompt task 2b).** New opt-in `mpc_brake_soft`
(MPCConfig.brake_soft: the held-ball braking floor becomes soft, slack cost per m/s^2; unit test). Same 7 laps:

| variant | 0.5 m/s | car_fast | car_fastest |
|---|---|---|---|
| final code | 4/7, 0 coll. runs, empty 124.5 s | 2/7, 3, empty 86.8 s 0 losses | 2/7, 1, empty 79.5 s 4 losses |
| + `mpc_lat_tan 0.64`, `profile_turn_scale 0.8` | 3/7, 0, empty 127.1 s | 1/7, 2, **empty lap not finished** (2 corner losses) | 1/7, 3, empty not finished |
| + `mpc_lat_tan 0.64`, `mpc_brake_soft 1.0` | 2/7, 0, empty 124.5 s | 2/7, 3, empty 88.0 s 0 losses | 2/7, 3, empty 79.5 s 2 losses |

The soft floor fixes what made `mpc_lat_tan` fail in E44 (the empty laps finish again, car_fastest 4 -> 2 losses), but
obstacle laps are no better and at 0.5 m/s worse; the corner reserve alone makes it worse. **`mpc_lat_tan` stays off.**

**8. Verdict.** No benchmark shows a regression of round 5h (§1-4, §3b): **nothing changes on the car.** The new options
(`mpc_ref_trailer`, `mpc_ref_ease`, `mpc_brake_soft`) are opt-in, default off, in no car yaml; 77 unit tests + mock ROS pass.
`mpc_ref_trailer` is the strongest sim result since E41 (0.5 m/s obstacle laps 4/7 -> 7/7, suite 48 -> 56 %) but it changes
the MPC reference everywhere and is untested on the car: a candidate for a future car A/B (REAL_CAR_GUIDE §5m), not part of
the final code. Clips 61-63.

## E46 — Bonus: why the kicking controller does not take over, and a hybrid that pays (2026-12-11, SIMULATION ONLY)

Owner (2026-12-11): find the main reasons the kick controller never takes over, go through the cost functions and how
they interact, make kicking more prevalent and better at predicting where the ball will be, and keep going until there is
a stable dribble + kick controller or kicking is shown infeasible; save videos where it predicts a gain and gets it.
Simulation only, speed raised (SIMMAX: 5 m/s, 5 m/s^2, the sim ball's own 0.187 m/s^2). Every change is an opt-in Config
field, default off; no car yaml changed. Preset `simhybrid` (benchmark.py) = SIMMAXKICK + all of them.

**Tools.** `scripts/kick_bench.py`: segment scenarios (ball held, 60 m before a corner, target 40 m after it), dribble vs
kick on the same segment, and for every committed plan the planner's predicted saving against the actual one (time the
ball needs from the decision point to the plan's comparison point s_cmp, in both runs). `scripts/make_kick_video.py`:
the same segment as a clip, kick run in colour, dribble run as a grey ghost, predicted / measured saving on screen.
`kick.predict_roll_batch`: the released-ball prediction for K samples at once (identical to predict_roll, 6x faster).

### 1. How the cost terms work and interact (before E46)

* `J_dribble` = time to bring the held ball from the decision point to s_cmp under the held-ball profile v_ref
  (brake <= profile_brake_scale x hold_margin x roll_decel = 0.6 x 0.95 x 0.187 = 0.107 m/s^2, w^2 x_b <= turn budget).
* `J_kick` (`plan_release`) = run-up (no held-ball braking for the next corner, held-ball limits on curves before the
  release) + the worst case over the release samples (wall restitution range x heading +-tol x position +-tol) of the
  catch model `_catch_time`: the car drops release_loss, follows the car-only profile v_free, cannot pass the ball, and
  "catches" it as soon as it is level with it along the path and the ball is no faster than v_ref + 0.15; + 0.5 s
  overhead + dribbling on to s_cmp.  s_cmp = worst rest point + 2 m.
* Eligibility (hard vetoes): any sample hits an obstacle, rolls back, or **comes to rest** within 10 cm of a wall.
* Decision: kick if `J_dribble - J_kick > kick_margin`; once per corner, from kick_plan_ahead; `kick_commit` checks once
  more at the commit point, `_kick_release_ok` at the release point (but a committed kick is released regardless).

### 2. Why it does not take over (baseline: SIMMAXKICK + kick_follow, 24 corners of 8 tracks)

14 releases in 24 corner runs: 1 run faster than dribbling (Budapest corner 0: predicted 12.8 s, measured 13.8 s), 3
slower, 12 lost the ball or stalled (`results/e46_bench/baseline/`: per-corner logs + summary.txt).
The chain, measured on the bench:
1. **The release state is not the planned one.** The run-up MPC sees the corner in its 2 s horizon and turns in early;
   while the ball is still in the scoop the release step steers into the corner too. Heading errors at release 0.04-0.20
   rad, ball up to 0.4 m off the path (`kick_bench` prints them). The planned heading tolerance (0.1 rad) does not cover it.
2. **The veto looks at the wrong place.** A 4-5 m/s ball rolls 40-60 m with several wall bounces; where it would finally
   stop is close to random (3 cm of lateral offset at release flipped "rolls on" to "stops at a wall" — the commit check
   called off plans the planner had accepted a tick before). But the catch model takes the ball back seconds before that.
3. **The catch model is far too optimistic.** It catches the ball when the car is level with it along the path, wherever
   the ball is across the corridor and whichever way it is moving. After a corner bounce the ball zig-zags across the
   track at 1-2 m/s (lateral offset +1.2, -1.3, +1.0 m); the real car overtakes it, loses it from view, and the tracker's
   estimate drifts by up to 2 m.
4. **The re-catch execution knocks the ball on.** A rolling ball within 25 cm of the scoop counts as held, so PUSH starts
   before contact; its reference is anchored at the ball, so the MPC accelerates to close the "position error" and hits
   the ball (scoop restitution above 0.25 m/s). In APPROACH the braking near the ball is limited to the hold budget, so a
   car that closes fast cannot shed it. And the scoop cannot slow a ball down: one caught while faster than the held-ball
   profile runs away from the car into the next corner.
5. **The run-up cannot brake.** On a gentle bend at 2.9 m/s the turn alone uses the whole hold budget (x_b w^2 >= 0.178),
   so the MPC's braking floor is 0 and the car reached the release point 1.4 m/s faster than planned.

### 3. What was built (all opt-in)

| field | what it does |
|---|---|
| `kick_launch` | run-up reference beyond the release point is a straight line along the release heading, braking at chase_brake after it; the MPC may brake / turn at the car's limits from the predicted release step on (`TrackingMPC.free_from`); the release step holds the heading until the ball is off the scoop; release points only on straights |
| `kick_lat_tol` | release samples also +-this across the scoop |
| `kick_v_options`, `kick_v_min`, `kick_screen`, `kick_offsets_far` | the release SPEED is a decision variable (5 speeds 1.5-5 m/s), release points up to 25 m before the corner; one nominal roll ranks all candidates, the best 4 get the robust check; the run-up follows the planner's own speed profile (curve limits with the profile's reserves, braking to the release speed) |
| `kick_catch_wall`, `kick_catch_angle`, `kick_catch_e` | judge each sample where it is CAUGHT, not where it would rest: catchable only while moving along the path (0.4 rad), near it (0.6 m) and clear of the walls; caught only once no faster than the held-ball profile + 0.05 (the scoop cannot slow a ball) |
| `kick_fail_cost`, `kick_min_success` | the samples are draws of the release: J_kick = mean, an uncaught sample costs dribbling + 15 s; >= 70 % must be caught |
| `kick_no_bounce` | a sample that touches a wall before the catch counts as failed (straight kicks only) |
| `kick_follow_pred` | follow the ball's PREDICTED progress (wall bounces included); shadow a rolling ball ~10 cm behind along its own course, braking at the car's rate; re-seat softly (closing 0.05 + 0.4 x gap) once it is at the profile speed or a curve is within 3 m; PUSH only once it is seated (6 cm), the ball predicted over the command lead like the car |
| `kick_catch_clear` | the ball must be caught >= 5 m before the next curve (a sample that reaches it uncaught failed); the re-seat starts that far before it too |
| `kick_release_window` | a committed kick releases at the first tick within 1 m before the point whose actual state passes the check; at the end of the window it is called off if the held ball can still make the corner |

### 4. Results

**Bounce kicks** (released into the corner, the ball banked off the outer wall; predicted 5-12 s per corner): with the
release-state, catch-model and follow fixes, still only 1 of 8 kicked corner runs finished, slower than dribbling (61.7 s vs 54.9 s); 7 lost the ball or stalled
(`results/e46_bench/bounce/`, before the seated-time fix below). After a bounce the ball's course depends on +-0.05 rad / +-3 cm at release and it crosses the
corridor at 1-2 m/s; the car cannot get in behind it while it moves, and where it stops (often by the wall) is the old
corner-pocket problem. Re-run on the final code (`simhybrid` with `kick_no_bounce false`, `results/e46_bench/bounce_final/`):
the planner adds two plans whose samples bounce; both finish now, but both are SLOWER than dribbling (predicted +3.7 /
+0.95 s, measured -1.1 / -0.45 s), while the three straight kicks are unchanged. **With this car, camera and ball, bounce
kicks do not deliver what they predict**; the planner treats a sample that touches a wall before the catch as failed
(`kick_no_bounce`).

**Straight kicks.** What remains is physical: a free ball slows at its own rolling deceleration (0.187 m/s^2), the held
ball only at the profile's 0.107 m/s^2 (the MPC needs the reserve), so letting it roll before a corner and taking it back
at the corner speed beats braking with it held. Most "straights" bend a little, and a ball rolling straight drifts off a
path of curvature kappa by ~kappa d^2 / 2, so the free roll is short (16-20 m before the corner at 1.6-2.5 m/s).

Bugs found on the way (all in the new code, fixed before the numbers below): the predicted-progress follow limit ignored
the ball's own speed (the car hovered 1.3 m behind) and held the car back at the final centimetres; the seated-time
stamp was only updated in PUSH, so after a kick the follow phase ended on the first PUSH tick and none of the soft
re-seat protections acted on full laps (found when three successive fixes changed nothing, bit-identical traces).

Corner bench (`kick_bench`, 9 corners of Budapest / Spielberg / Brands Hatch, preset `simhybrid`; `results/e46_bench/final/`):

| corner | dribble only | simhybrid | kicks | predicted saving | measured saving at s_cmp |
|---|---|---|---|---|---|
| Budapest 0 | 53.0 s | **51.3 s** | 1 | 1.11 s | 1.70 s |
| Budapest 1, 2 | 53.7, 54.9 s | same | 0 | (no plan >= 0.5 s) | |
| Spielberg 0, 1 | 44.9, 50.1 s | same | 0 | | |
| Spielberg 2 | 49.0 s | **47.5 s** | 1 | 0.58 s | 1.10 s |
| Brands Hatch 0, 2 | 54.1, 40.0 s | same | 0 | | |
| Brands Hatch 1 | 46.5 s | **45.0 s** | 1 | 0.62 s | 1.15 s |

Every executed kick saved time and more than predicted (the catch model is conservative: it assumes the car only catches
the ball when level with it; shadowing ~10 cm behind is quicker). Earlier versions with the 0.2 s margin and no clearance
kicked more often (`results/e46_bench/straight_e7/`: 6 of 9 faster, 2 lost: the two smallest predicted savings, 0.3-0.4 s).

**Full laps** (23 f1tenth_racetracks, empty, `results/e46_lap_simmax` / `e46_lap_simhybrid3`, `run_e46_laps.sh`; same
plant and presets as E34; SIMMAX reproduces E34 exactly):

| track | dribble only (SIMMAX) | SIMMAXKICK (E34) | **simhybrid** | saved | kicks |
|---|---|---|---|---|---|
| austin | 242.9 s | ball_lost | 239.1 s | +3.8 s | 2 |
| brandshatch | 148.1 s | ball_lost | 147.0 s | +1.1 s | 1 |
| budapest | 199.2 s | ball_lost | 197.5 s | +1.6 s | 1 |
| catalunya | 197.8 s | stalled | 195.1 s | +2.7 s | 2 |
| hockenheim | 191.9 s | ball_lost | 187.6 s | +4.3 s | 2 |
| ims | 61.0 s | 61.0 s | 61.0 s | +0.0 s | 0 |
| melbourne | 232.0 s | stalled | 226.0 s | +6.0 s | 3 |
| mexicocity | 201.4 s | stalled | 196.1 s | +5.3 s | 3 |
| montreal | 178.8 s | ball_lost | 177.7 s | +1.2 s | 1 |
| monza | 183.5 s | 183.5 s | 180.1 s | +3.5 s | 2 |
| moscowraceway | 199.7 s | ball_lost | 197.8 s | +1.8 s | 1 |
| nuerburgring | 212.8 s | ball_lost | 212.8 s | +0.0 s | 0 |
| oschersleben | 142.0 s | ball_lost | 142.0 s | +0.0 s | 0 |
| sakhir | 233.8 s | ball_lost | 228.7 s | +5.1 s | 3 |
| saopaulo | 159.9 s | ball_lost | 158.9 s | +0.9 s | 1 |
| sepang | 240.7 s | stalled | 235.7 s | +5.0 s | 3 |
| shanghai | 242.9 s | ball_lost | 240.5 s | +2.4 s | 1 |
| silverstone | 208.8 s | stalled | 208.8 s | +0.0 s | 0 |
| sochi | 250.0 s | stalled | 248.7 s | +1.3 s | 1 |
| spa | 233.2 s | ball_lost | 232.0 s | +1.2 s | 1 |
| spielberg | 157.3 s | ball_lost | 154.5 s | +2.8 s | 2 |
| yasmarina | 258.3 s | stalled | 255.8 s | +2.6 s | 2 |
| zandvoort | 182.6 s | ball_lost | 181.4 s | +1.2 s | 1 |

**23/23 laps finish, 19 faster than dribbling, none slower** (4 plan no kick: IMS, Nuerburgring, Oschersleben,
Silverstone); 53.7 s saved in total, 0.9-6.0 s per lap (0.4-2.6 %); every kick was re-seated within 3-6 s and the lap
finished. E34's SIMMAXKICK finished 2/23 (E35b with kick_follow 3/23). Intermediate versions: before the catch clearance
14/23 (13 faster by 3-14 s, São Paulo 168 s slower after a lost ball); with the clearance but the seated-time bug 17/23.

A more aggressive setting (`--set kick_margin=0.2 --set kick_catch_clear=3`, `results/e46_lap_simhybrid_aggr`): 20/23,
19 faster, 70.2 s saved on those (Sepang -12.5 s, Spielberg -6.2 s), but Melbourne, Sakhir and Yas Marina lose the ball
after a kick. **The preset keeps margin 0.5 s / clearance 5 m: every lap finishes and none is slower.**

### 5. Answer to the owner

* **Why the kick did not take over:** not one cost term but the chain from §2. The prediction of the ball itself was
  right (predicted vs actual rest point within cm when the release state was right); what was wrong was (1) the release
  state the plan assumed, (2) the place the vetoes looked at, (3) the catch model, and (4) a re-catch that could not take
  a rolling ball back without knocking it on. Bigger kicks (banked off the corner wall) are predicted to save 5-12 s per
  corner, but after a bounce the ball is not catchable by this car: they are infeasible here.
* **What works:** short straight kicks before corners, chosen by an expected-time comparison over release samples that
  are followed up to the catch, executed on a straight launch line with the ball shadowed and re-seated before the
  corner. It is never slower in these runs and the measured gains exceed the predictions, but the gain is modest
  (~1-2.5 % of a lap), because what it exploits is only the difference between the free ball's deceleration and the
  held-ball profile's reserve.
* SIMULATION ONLY. Not for the car: it needs 3-5 m/s, a free-rolling floor and a camera that keeps a rolling ball in
  view 10 cm ahead of the pusher; the V notch, LiDAR obstacles and the car's yamls were not part of this.

Side effect on the old kick presets only (`simkick`, `simmaxkick`, kick_mode): `plan_release` now refuses a run-up that
cannot brake the held ball to its release speed in time (it used to teleport the speed down); dribble presets, the
car yamls and the default Config are unaffected (`simmax` laps identical to E34).

Tests: 83 pass (+6: test/test_e46_kick.py: batch roll = scalar roll, defaults off, run-up release cap, launch path, MPC
free braking after the release step, expected-cost decision). Clips: 64-69 (`scripts/make_kick_video.py`, `simhybrid` vs `simmax` on one corner segment each, the
dribble run drawn as a grey ghost; Monza, Austin, Mexico City, Hockenheim, Melbourne, Sepang): in each the planner
predicted a saving of 0.7-1.4 s and the kick measured 1.2-1.9 s at the same point; between release and re-seat the car
never drops below 1.57 m/s (modes KICK -> SHADOW -> PUSH only: no search, no waiting, no reversing). On the Sepang
segment the dribble-only run stalls while the kick run finishes.

## E47 — Project close: final regression check and the hybrid on obstacle laps (2026-12-11, SIMULATION ONLY)

**1. Regression after E46** (`results/run_e47_final_check.sh`, `results/e47_final_check/`): the car's yaml stack in the
car-stack sim (`car_obstacles.yaml` = the final car config, and `car_fast.yaml`, 7 Levine laps each) and the benchmark
presets of E45 part D (ideal levels 0-3 × 3 seeds, the E31 LiDAR lap set, the E38 moving set): **all 41 runs identical to
E45** (success, failure, time, contact losses, collisions). Every E46 change is opt-in: nothing changes on the car.

**2. `simhybrid` on obstacle laps** (owner, `results/run_e47_obstacle_laps.sh`, `results/e47_obs_*`): the 8 E34 obstacle
tracks with sparse static obstacles (`lap3x1`), ideal obstacle perception with 8 m range, dribble only (`simmax`) vs
`simhybrid` at speed caps of 2.0 and 3.0 m/s.

| cap | dribble only | simhybrid | kicks | note |
|---|---|---|---|---|
| 2.0 m/s | 5/8 (2 laps with obstacle collisions, 1 stall) | 5/8, **identical** | 0 | no release predicted to save >= 0.5 s: at 2 m/s the held-ball profile is already close to what a free ball does |
| 3.0 m/s | 1/8 (3 obstacle collisions, 3 stalls, 1 ball lost) | 1/8 (IMS, = dribbling) | 5 on 4 laps | the laps fail for dribbling too; the hybrid's collisions (Budapest at 72 / 84 s, Spielberg wall at 114 s) happen in PUSH / CHASE 38+ s after the last kick, after the runs diverged |

**Conclusion:** with obstacles there is no speed at which kicking helps: where dribbling finishes the obstacle laps
(<= 2 m/s) no kick pays, and where kicks would pay (3-5 m/s) dribbling past obstacles already fails (E34). The hybrid is
a tool for obstacle-free stretches at high speed; no obstacle-lap clips were made (nothing to show that wins).

**3. Close-up.** Every TASK_CHECKLIST item closed ([x] / [~] / [-] with reasons); the working prompts removed; trace files
(`results/*/traces`, git-ignored, regenerable by re-running the scripts) deleted to free ~0.7 GB.
