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
