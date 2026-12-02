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
- [x] BASELINE_RESULTS.md + machine-readable logs — correction note added (wall column invalid); corrected re-run
      `baseline_v2` done (EXPERIMENT_LOG E0b)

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
- [x] Live ROS simulator runs (results/ros_live2): found and fixed obstacle-subscription starvation in ball_push_node
      (E18); level 0/3/4 s0 live: 0 collisions after the fix; one run lost time searching for the ball at the start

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
- [~] Speed-dependent look-ahead and curvature cap (FAST preset: mpc_lag_comp, safety_speed_aware, avoid_kappa_speed,
      LiDAR range 8 m); measuring ball_roll_decel / e_wall is for the owner (scripts/calibrate_ball.py, calibrate_wall.py)
- [x] Speed study on a 12-scenario static dev subset, 0.5–2.0 m/s (report §3.6)

## Milestone 7 — Reports
- [x] Trajectory plots (results/figures: baseline_examples, final_compare, speed_compare)
- [x] FINAL_ENGINEERING_REPORT.md
- [x] ROS-node integration of the new behaviour (opt-in parameters, obstacle file/topic, sim launch)
- [x] HANDOFF.md

## LiDAR obstacle detection / closed map (owner, 2026-11-28)
- [x] lidar_obstacles.py + lidar_obstacle_node.py + benchmark --perception lidar; ROS 2 smoke test
- [x] Closed Levine map (levineclosed) and lap scenarios (laps.py)
- [x] Videos (videos/, scripts/make_video.py)

## Next phase — hybrid dribble / kick controller (after obstacle avoidance; see HANDOFF.md §9)
- [x] Design write-up: HYBRID_KICK_DESIGN.md
- [x] Kick model: predict the released ball (kick.py); calibration script for e_wall (scripts/calibrate_wall.py)
- [x] Cost terms J_dribble / J_kick (time to a common point; kick.plan_release, kick_decision), per-corner decision once
      with a margin (hysteresis), robust over e_wall 0.45-0.85 and release heading +-0.25 rad; finish release (kick_target)
- [~] Kick prediction with walls and known obstacles (ball must not hit an obstacle / roll back / stop at a wall), final
      check at release with the actual ball state; re-acquisition via APPROACH/CHASE. No separate repositioning path
- [x] Evaluate on lap time vs. dribble-only (E17c): no gain on this track, 0 collisions; kick_mode stays off by default

## Real-car documentation (2026-11-28)
- [x] REAL_CAR_GUIDE.md: what to start in which order, launch variants, what to watch, calibration procedures
- [x] PARAMETER_TUNING_GUIDE.md "★ Real car" section: parameters sorted by importance (tiers 1-4)
- [x] config/car_fast.yaml + car.launch.py params:=; lidar_obstacle_node section in config/ball.yaml
- [x] REPOSITORY_ARCHITECTURE.md §0 (current architecture)
- [x] Kick clips (videos/18, 19)

## Round 3 (prompt.txt, 2026-11-29)
- [x] Real-time readiness of ball_push_node: EventsExecutor, faster MPC parameter updates, planner in a background thread
      (`avoid_async`); live /drive 9.7 -> 20.0 Hz, tick p95 16 ms (E20)
- [x] Owner's measured values in the simulator, controller defaults, real-car and ROS-sim configs; `--legacy` reproduces
      older results (E21)
- [x] Camera model with the real mount (pitch, height, colour FOV); pitch study -> recommend ~19 deg (E22,
      REAL_CAR_GUIDE §5d, scripts/camera_pitch_study.py, scripts/check_ball_visibility.py)
- [x] Actuator identification script (scripts/identify_actuators.py, REAL_CAR_GUIDE §5c)
- [x] Foxglove: car body + scoop + ball (`/ball_sim_node/scene`); gym map with obstacles (its LiDAR sees them);
      `lidar_obstacles:=true` launch option
- [x] Live ROS: ball lost beside the scoop -> long SEARCH explained + recover_reverse (E23); live runs E26: IMPROVED 5/5,
      FAST 1 m/s lap with LiDAR in the loop success (67.3 s), with ground truth 1 contact (graze, task 1 next round)
- [x] Old results cleaned up (results/README.md); prompt.txt for the next round
- [x] Measured-plant lap set (E24): held-ball budget 0.11 m/s^2 limits dribbling; best: 8 m look-ahead + hold_margin 0.9
      (53.7-56.5 s, one 1 mm graze left)
- [x] Kick: E17d fixed (`kick_commit`), wall-aware tracker (`track_walls`), release-position tolerance (`kick_pos_tol`):
      safe, no lap gain yet (E25)
- [ ] Kick lap gain: control the release state (ball centred, heading), corner-61 release
- [ ] Dribble: fix the 1 mm graze at 1.3 m/s; validate 8 m range with --perception lidar; then a preset
- [-] Moving obstacles, dense/slalom layouts: dropped (owner, 2026-11-29)

## Round 4 (owner_findings.txt, first real-car test 2026-12-01; prompt.txt carried over)
- [x] Camera mount cam_x 0.295 / cam_y 0.035 / cam_z 0.175 everywhere (configs, detector default, simulator camera,
      ball_sim_node, pitch study; `--legacy` keeps z 0.18)
- [x] identify_actuators.py: steering fit bug found and fixed (whole-run fit without a trim term: 1 deg of trim ->
      steer_tau 0.49 / wheelbase inf, reproduced); background-thread recording; trim / swing / pose-rate checks; selftest
      with trim cases passes. Owner to re-run on the car.
- [x] Corner clipping: real-car path leaves the car body 3-6 cm in corners and 13 cm inside a wall on the Levine map;
      ball.yaml -> centred ball_path_levine2nd.csv; scripts/make_car_path.py check|build. Owner to check against their map.
- [x] LiDAR obstacle mode: causes found (ball in the real scan, pose/timing wall points, reverse clipped to 0);
      detector filters (CAR_DETECTOR), pose interpolation, diagnostics topic/log, node-side ball filter, reverse allowed;
      unit tests; ROS smoke test; offline reproduction with `--lidar-ball` (E28)
- [x] Ball detection: `detector: core` (ball_vision.py) + tests on the owner's frames + ROS smoke test; pitch self-check
- [x] Data-collection plan and tools for the next car session (REAL_CAR_GUIDE §5e, replay_lidar_bag.py, ball_detect_tune.py)
- [ ] Owner: re-run identify_actuators, path check, pitch log, LiDAR hand-push bag (REAL_CAR_GUIDE §5e)
- [x] LiDAR detector validated in sim against regressions (E28 set 5/12 = reference, 0 collisions); harmful filters
      found by ablation and fixed (confirm 5, move_tol, min_width vs occlusion slivers) (E28/E29)
- [~] prompt.txt task 1: LAP preset + config/car_lap.yaml exist, but NOT robust: 2-3/7 laps at 1.5 m/s (ball losses;
      held-ball LiDAR shadow) (E29). Next: ball-loss robustness at 1.5 m/s on lap5x2
- [ ] prompt.txt tasks 2-5 (kick gain, finish release, live ROS runs, phantom-ball check)
- [ ] SpatialTrajoptRacing maps/racelines for more test tracks (owner: after the rest)
