# Obstacle-aware ball dribbling — task checklist

Status legend: [x] done and verified · [~] partially done / caveats · [ ] not done.  See `HANDOFF.md` for state and next steps.

## Milestone 1 — Repository audit and parameter identification
- [x] Read every source, launch, config, map, path, script and test file in the repo
- [x] Run the existing test suite (6 pytest + mock ROS wiring test: all pass)
- [x] Run the standalone simulator with Stanley and MPC push controllers
- [x] Inspect the f1tenth_gym / gym_bridge vehicle model the ROS sim uses
- [x] REPOSITORY_ARCHITECTURE.md
- [x] PARAMETER_TUNING_GUIDE.md (with top-10 list and §G)

## Milestone 2 — Baseline metrics and simulation tests
- [x] Scenario-based episode runner with full instrumentation (`episode.py`)
- [x] Baseline (original controller) on 115 seeded scenarios incl. obstacle-free level 0 (`results/baseline/`)
- [~] BASELINE_RESULTS.md + machine-readable logs — written; wall-collision column invalid (metric bug found later, see
      EXPERIMENT_LOG); corrected re-run `baseline_v2` not done

## Milestone 3 — Randomized obstacles
- [x] Obstacle model (circle / box, static / moving), signed distance, exact collision check (verified vs dense sampling)
- [x] Seeded generator with difficulty levels 1–5 and 11 scenario families
- [x] Spawn exclusion (car, ball, target, walls) and feasibility check (disc bottleneck + Hybrid-A* kinematic)
- [x] Scenario configs saved per experiment (JSON)
- [x] Baseline (original controller) on obstacle scenarios

## Milestone 4 — Obstacle-aware MPC with joint car–ball constraints
- [x] Obstacle-aware reference planner (DP + QP, footprint wall check, tight-margin fallback)
- [x] MPC: footprint-disc obstacle and wall constraints with slack, ball-hold constraint, terminal cost option
- [x] Obstacle-aware recovery (approach staging, unseen-ball search, safety filter)
- [x] Target-aware stopping and controlled stop before a blocked passage
- [x] Unit tests (obstacles, scenarios, planner/MPC/controller, ROS obstacle wiring)

## Milestone 5 — Automated simulation and failure analysis
- [x] Benchmark CLI (parallel, seeded, named scenarios, overrides) and report/plot tools
- [x] Failure classification (success / vehicle_collision / blocked_stop / stalled / ball_lost)
- [~] Live ROS simulator run: 1 scenario (level 2 s0, success); more runs pending

## Milestone 6 — Iterative optimization
- [x] Experiment log with controlled changes, keep/revert decisions (E0–E10b, one revert)
- [x] Full-suite result of the current controller (`r2_improved_e10`: static 84/95 success, 0 collisions)
- [x] Corrected baseline re-run `baseline_v2` (114/115 identical to `baseline/`, 30/115 success, 1 wall-collision run)
- [x] Baseline-vs-improved comparison table (FINAL_ENGINEERING_REPORT.md §3)
- [x] Fix static-obstacle stalls (as far as the owner wants) — E11 (reverse/unstick, heading-aware planner walls, safety speed governor): 4 of the 10
      fixed on the dev set with 0 collisions; full-suite check `results/r3_e11` running. Owner: stop chasing the rest
      (≥ 90 % static success with 0 collisions is enough)
- [x] E8 decision: off (its results were void because of a target-pull bug, fixed; not better on the dev set)
- [~] Parameter sweeps — cut short by the owner's decision; §G documents values and what was measured
- [x] Held-out seed validation (25/29, 0 collisions)

## Speed (project requirement: ~2 m/s eventually; see HANDOFF.md §5)
- [x] Expose MPC speed/accel caps as Config fields (`mpc_max_speed`, `mpc_max_accel`, `mpc_max_brake`)
- [ ] Measure / set ball_roll_decel and hold_margin; speed-dependent look-ahead and curvature cap
- [x] Speed study on a 12-scenario static dev subset, 0.5–2.0 m/s (report §3.6)

## Milestone 7 — Reports
- [x] Trajectory plots (results/figures: baseline_examples, final_compare, speed_compare)
- [x] FINAL_ENGINEERING_REPORT.md
- [x] ROS-node integration of the new behaviour (opt-in parameters, obstacle file/topic, sim launch)
- [x] HANDOFF.md

## Next phase — hybrid dribble / kick controller (after obstacle avoidance; see HANDOFF.md §9)
- [x] Design write-up: HYBRID_KICK_DESIGN.md
- [x] Kick model: predict the released ball (kick.py); calibration script for e_wall (scripts/calibrate_wall.py)
- [ ] Cost terms J_constant_dribble and J_active_kick (time-to-finish based), mode choice with hysteresis, curvature-aware
- [ ] Obstacle-aware kick direction and repositioning path; re-acquisition via the existing APPROACH/CHASE
- [ ] Evaluate on lap time / time-to-target vs. dribble-only (contact share only as a diagnostic)
