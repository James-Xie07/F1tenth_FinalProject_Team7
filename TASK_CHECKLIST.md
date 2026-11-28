# Obstacle-aware ball dribbling — task checklist

Status legend: [x] done and verified · [~] partially done / caveats · [ ] not done.  See `HANDOFF.md` for state and next steps.

## Milestone 1 — Repository audit and parameter identification
- [x] Read every source, launch, config, map, path, script and test file in the repo
- [x] Run the existing test suite (6 pytest + mock ROS wiring test: all pass)
- [x] Run the standalone simulator with Stanley and MPC push controllers
- [x] Inspect the f1tenth_gym / gym_bridge vehicle model the ROS sim uses
- [x] REPOSITORY_ARCHITECTURE.md
- [~] PARAMETER_TUNING_GUIDE.md (with top-10 list) — §G (parameters added by this work) still to fill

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
- [ ] Full-suite result of the current controller (`r2_improved_e10` was running at handoff)
- [ ] E8 decision (curvature-aware DP) from a full-suite run
- [ ] Parameter sweeps
- [ ] Held-out seed validation

## Milestone 7 — Reports
- [~] Trajectory plots (baseline examples, debug figures); baseline vs improved comparison figures pending
- [ ] FINAL_ENGINEERING_REPORT.md
- [x] ROS-node integration of the new behaviour (opt-in parameters, obstacle file/topic, sim launch)
- [x] HANDOFF.md
