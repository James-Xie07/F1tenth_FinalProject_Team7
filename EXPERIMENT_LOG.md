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
