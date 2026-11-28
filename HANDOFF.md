# Handoff — obstacle-aware ball dribbling (WIP)

Branch `mpc_dribble`, WIP commit on top of `b3a06b2`. Task spec: `f1_obstacle_prompt.txt` (untracked, left as is).
Work stopped on request mid-Phase 7; no final report yet. Everything below is what exists and what was verified.

## What is running right now

* **One background benchmark process (not ROS):** `python3 -m ball_dribble.benchmark --controller improved ... --out
  results/r2_improved_e10` (PID 53741 at handoff), 82/115 runs done when work stopped. It is the current controller on the
  full suite and will finish on its own (~10 min) and write `summary.md`. Its parent queue script was stopped, so the two
  queued follow-ups (`baseline_v2`, `r3_improved_dp2`) will **not** start. `results/r2_improved_e10/` is intentionally not
  in the commit (incomplete). Check: `ps -p 53741`; stop: `kill 53741`.
* **No ROS processes** are running (checked by executable name after the last live run).

## State of the code

The original controller is unchanged when `obstacle_mode` is false (default). Obstacle-aware behaviour is opt-in through
new `Config` fields, which are automatically ROS parameters of `ball_push_node`.

| File | Status |
|---|---|
| `ball_dribble/ball_dribble/obstacles.py` | new — circle/box obstacles, static/moving (patrol), SDF + gradient (vectorised), `World` wall+obstacle field, ball–obstacle contact, exact car-outline clearance, footprint disc cover |
| `scenarios.py` | new — seeded generator, levels 0–5, 11 families, spawn exclusion, disc-bottleneck + Hybrid-A\* kinematic feasibility, JSON save/load |
| `episode.py` | new — instrumented closed-loop runner (same plant/sensor model as `sim.run`), all spec metrics, events, traces, debug hook |
| `benchmark.py`, `report.py`, `plotting.py` | new — parallel seeded benchmark CLI, tables/comparisons, trajectory figures |
| `avoid_planner.py` | new — Frenet DP (+ optional curvature-aware DP) + Clarabel QP replanning of the ball path; footprint wall check; tight-margin fallback; moving-obstacle prediction with wall reflection |
| `push_mpc.py` | extended — optional footprint-disc obstacle and wall rows with separate per-step slack, ball-hold constraint, terminal / Δa terms, solver choice, solve stats. Defaults build the original QP |
| `ball_control.py` | extended — `obstacle_mode` integration, target stop, blocked stop, safety filter, obstacle-aware staging, unseen-ball search; `PathRef(data=...)`; profile loops ~5× faster (bit-identical) |
| `physics.py`, `track.py`, `mapwalls.py` | **metric bug fix**: signed wall distance `sdist`; `wall_clearance` uses it. The old unsigned field is 0 inside walls, so wall hits were never counted (also in the original `sim.run`) |
| `ball_push_node.py`, `ball_sim_node.py`, `ros_obstacles.py` | obstacles via `obstacle_file` / MarkerArray `obstacle_topic`; `~/plan`; sim node: obstacle physics, occlusion, `~/obstacles`, `~/car_collision`, `ball_x/ball_y` |
| `launch/sim_obstacles.launch.py`, `config/sim_obstacles_levine2nd.yaml` | new ROS sim launch (scenario JSON → start pose, ball, target, obstacles) |
| `scripts/run_ros_scenario.sh`, `scripts/ros_episode_monitor.py` | one scored live ROS run |
| `test/test_obstacles.py`, `test_scenarios.py`, `test_avoid_mpc.py`, `test_ros_obstacles.py` | new tests |

The tuned controller preset is `benchmark.IMPROVED` (also in `config/sim_obstacles_levine2nd.yaml`).

**Last verification:** full `pytest test/` passed (24 tests) plus `test/test_ros_obstacles.py` (3 tests) and
`test/mock_ros_test.py` (PASSED). After that only the launch/config/monitor/run-script files were added (not imported by
the tests). The suite was not re-run after the final edits because work was stopped.

## Results folders (`ball_dribble/results/`)

| Folder | What | Trust |
|---|---|---|
| `baseline/` | E0: original controller, 115 scenarios. 26 % success, 252 car–obstacle collisions | Valid for obstacle collisions, contact, time, MPC. **Wall collisions column is invalid** (bug above; post-hoc from traces: 1/115 runs touched a wall). `ball_obs_impacts` over-counted. Scenario set predates the `blocked`/kinematic generator fixes (only `blocked` s0–4 and level 4 s4 differ) |
| `iter0_improved/` | E1 first obstacle-aware version | Superseded. Reported 77 %; with walls counted, 61 % (33 runs penetrated walls) |
| `iter1_improved_aborted/` | aborted run (pre-wall-fix) | Ignore / delete (not committed) |
| `dev_e7d/` | 41-run dev sample after E7d | 80 % success, 0 wall collisions, 3 collision runs (all level 5), 5 stalls |
| `r2_improved_e10/` | current controller, full suite | **Running** at handoff (not committed) |
| `ros_live/` | one live ROS-simulator run (f1tenth_gym ST dynamics + ball_sim_node + ball_push_node), level 2 s0 | Success: target in 29.8 s, 0 car–obstacle / 0 wall collisions, ball within 3 cm of the scoop 91 % of samples. The `ball_sim_node` traceback in the log is an `ExternalShutdownException` at SIGINT, after the run |
| `figures/baseline_examples.png` | baseline trajectories | |

`traces/` subfolders are git-ignored (~30 MB of `.npz`); they stay on disk and are needed by `report.py plot`.
Dev runs E7–E10b live only in the session scratchpad (temporary); their numbers are in `EXPERIMENT_LOG.md`.

Reproduce a result: `cd ball_dribble && python3 -m ball_dribble.benchmark --controller {baseline|improved} --levels 0 1 2 3 4 5 --seeds 0-9 --families all --family-seeds 0-4 --out results/<name> --traces`
(`--scenarios levine2nd_level4_s7 ...` for named ones, `--set key=value` for Config overrides).
Compare: `python3 -m ball_dribble.report compare results/<A> results/<B>`.

## Key findings so far

* Baseline is good without obstacles (100 % contact, 0 MPC failures in 67 568 solves) and obstacle-blind with them.
* The original MPC predicts only the car; the ball-hold braking limit lived outside it (MPC planned 0.55 m/s², execution
  allowed 0.26). Now inside it.
* Biggest problems fixed along the way: wall-blind avoidance (E7), planner curvature linearisation and side flip-flopping
  (E7c), OSQP iteration limits (E3/E4 → Clarabel), safety filter fighting the MPC (E9), hidden ball never searched (E6).
* Remaining failure modes: level 5 (moving obstacles walking into a stopped car; 4/10 success in the last check), planner
  false "blocked"/stalls at tight junction corners (level 4 s7, `near_target` s3), ball knocked behind the forward-only car.
* Environment: the workspace's entry points were built with `/usr/bin/python3`, which lacks CVXPY/Clarabel/f1tenth_gym, so
  the stock `ros2 launch` of the MPC profiles fails at import here. `sim_obstacles.launch.py` runs the Python nodes under
  `$VIRTUAL_ENV/bin/python3` (`python:=` argument). Rebuilding the workspace with the venv active would also fix it.

## Next steps (in order)

1. Let `r2_improved_e10` finish; run `baseline_v2` (baseline on the corrected scenario set with the fixed metrics — also the
   regression check that `obstacle_mode=false` reproduces `baseline/` apart from the corrected metrics) and
   `r3_improved_dp2` (decides E8). Commands are in `results/run_queue_1.sh`.
2. Held-out validation: same suite with seeds 10–19 (levels) and 5–9 (families) for baseline and final.
3. Parameter sweeps on a dev subset: `avoid_margin`, `mpc_obs_margin`, `mpc_horizon_s`, `hold_margin`.
4. More live ROS runs (`scripts/run_ros_scenario.sh <scenario.json> <out_dir>`), a few per level.
5. Write `FINAL_ENGINEERING_REPORT.md` (comparison tables, per-level results, plots via `report.py plot`), fill
   `PARAMETER_TUNING_GUIDE.md` §G with the new parameters, update the package README.
6. Code follow-ups: catch `ExternalShutdownException` in the nodes' `main()`; better moving-obstacle handling (level 5);
   reverse manoeuvre for a ball behind the car (out of scope so far).
7. No physical-car testing: all of this is simulation-only and unreviewed for hardware.
