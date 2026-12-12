# Obstacle-aware ball dribbling — task checklist

Status legend: [x] done and verified · [~] partially done / caveats · [-] dropped / not pursued (reason given) ·
[ ] not done (none left: the project was closed on 2026-12-11, see the last section).  See `HANDOFF.md` for state and next steps.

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
- [x] Kick prediction with walls and known obstacles (ball must not hit an obstacle / roll back / stop at a wall), final
      check at release with the actual ball state; re-acquisition via APPROACH/CHASE (E46: judged at the catch; the car
      shadows the free ball and re-seats it, which replaced a separate repositioning path)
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
- [x] Kick lap gain: control the release state (ball centred, heading): done in E46 (launch line, heading hold; straight
      kicks pay on 19 of 23 F1-track laps); the corner-61 bank-shot release is a wall bounce and was dropped (E46 §4)
- [~] Dribble: 8 m range validated with --perception lidar and made a preset (LAP / car_lap at 0.8 m/s, E31); the 1 mm graze
      at 1.3 m/s was not chased (the car runs <= 1.5 m/s with obs_zone_speed near obstacles, E41/E44)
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
- [~] Owner: re-run identify_actuators, path check, pitch log, LiDAR hand-push bag (REAL_CAR_GUIDE §5e): actuators re-run
      and the 2026-12-03 LiDAR bag (E30); the rest superseded by the later camera / LiDAR sessions (E37-E40)
- [x] LiDAR detector validated in sim against regressions (E28 set 5/12 = reference, 0 collisions); harmful filters
      found by ablation and fixed (confirm 5, move_tol, min_width vs occlusion slivers) (E28/E29)
- [x] prompt.txt task 1: LAP speed with the real-car detector: 0.8 m/s 7/7, 1.0 m/s 4/7, 1.5 m/s 2-3/7 ->
      config/car_lap.yaml at 0.8 m/s (E31). Above 1 m/s the ball escapes in corners and rests beside the nose; the new
      estimator cap / look-reverse find it again but do not get it out of the corner (opt-in, off)
- [x] prompt.txt task 2 (kick lap gain): measured, none to get: at 0.8 m/s on Levine the planner never predicts a saving;
      on the trajopt tracks only Spielberg / wall1 (E32, E33). Kick metrics added (kicks, kick_evals/plans/saving_max)
- [x] prompt.txt task 3 (finish release on laps): never predicted to pay at 0.8 m/s (E33)
- [x] prompt.txt task 4: live ROS runs of car_lap.yaml (0.8 m/s) with the LiDAR detector in the loop (real-car settings,
      new `lidar_params:=` launch argument): lap5x2_s0/s1/s2 3/3, 0 collisions, /drive 20 Hz (results/ros_live4)
- [x] prompt.txt task 5: phantom-ball check (`phantom_time`, opt-in) and `benchmark --obstacle-file` (E30)
- [x] SpatialTrajoptRacing maps: 7 tracks + centred paths + lap generation (scripts/setup_trajopt_maps.py); simfast /
      simkick presets at the car's limits: empty laps 6/7, sparse obstacle laps 2-3/7, 0 collisions (E32)
- [x] Reverse manoeuvre at speed steered into the wall: fixed (E32)

## Round 5 (real-car bag lidar_dbg_1203_1648, 2026-12-03; owner message 2026-12-04)
- [x] Bag analysis: motor ignores /drive for 16.5 s (downstream of the controller: mux / joystick / VESC), MPC below the
      VESC deadband from standstill, 16 % of ball detections inside walls, camera pitch 23-24 deg (E30)
- [x] min_drive_speed 0.3, ball_wall_reject, motor-stop warning in ball_push_node (E30)
- [x] Obstacle memory (owner's question): free-space clearing (seen through 3 scans -> dropped) + stale_time; bag
      replay 3.5 -> 1.2 obstacles (E30)
- [x] Walls: wall_guard (the footprint safety filter without obstacle_mode = discrete CBF-style filter), wider margins
- [x] Servo offset / wheelbase: kept as they are (owner)
- [x] Simulator: VESC deadband and servo trim (`--car speed_deadband=0.2`, `--car steer_offset=...`)
- [x] Phantom-ball check (`phantom_time`, opt-in) and `benchmark --obstacle-file` (prompt task 5)
- [x] REAL_CAR_GUIDE §5f: findings and the next session's steps
- [~] Owner: camera mount / pitch, motor-stop bag, drive with the new config (REAL_CAR_GUIDE §5f): 19 deg mount and camera
      bags (E37), drives with the new config (E39-E40); no separate motor-stop bag

## Round 5b (owner message 2026-12-04: f1tenth_racetracks, "as fast as they can", sim only, videos)
- [x] 23 f1tenth_racetracks tracks as sim maps + paths (scripts/setup_racetracks.py, scenarios `rt<name>_...`); moving
      obstacles in lap layouts (`lap<n>x<m>d<k>`) (E34)
- [x] SIMMAX / SIMMAXKICK presets (simulation only) at the car's limits; seven failure causes found and fixed with
      opt-in fields (mpc_relinearize, safety_confirm, unstick_stop_profile, chase_brake_profile, chase_back,
      profile turn / brake reserve, ...): empty laps 11/23 -> 23/23, 0 collisions (E34)
- [x] Obstacle laps (cluttered static + crossing obstacles): 2/16 at 5 m/s; capped at 1.5 m/s 13/16 clean + 2 with a
      0-1 mm graze (E34)
- [x] Kicking at speed (relaxed planner): chosen and released on 18 tracks, but the kicked ball is re-caught only 3 of
      22 times; predicted vs actual saving: +13.7 / +11.1 s predicted, -7.4 / -8.0 s actual (E34)
- [x] Videos 24-38 (fast laps, obstacles, a kick, 9 failure cases) + make_video --minimap / --duration

## Round 5c (owner messages 2026-12-04: kick aids; presentation overview + ablations)
- [x] Solenoid kicker model (`kick_solenoid_dv`, planner + simulator) and wider / longer-range cameras on the 23 tracks:
      no kick saves time; the re-catch fails because the car overtakes the wall-bounced ball and drives on (E35, clip 39)
- [x] `_stop_is_clear` uses the commanded speed too (recovery reverse rolled into walls while accelerating) (E35)
- [x] `kick_follow` re-catch (opt-in) and its sweep (E35b)
- [x] Look-reverse deadlock with an all-round sensor fixed; 360 deg runs repeated (E35c)
- [x] Ablation study of the car configuration, one component at a time (`ablate_planner`, `ablate_safety_filter`, ...) (E36)
- [x] PROJECT_OVERVIEW.md: problem, method, results, baseline, demos, ablations, challenges (for the presentation)
- [~] Team: record the whole method on the real car (PROJECT_OVERVIEW §5, REAL_CAR_GUIDE §5f): recorded as bags
      (`bags/Final Run`, E44: 0.5 / 1.0 / 1.5 m/s with LiDAR obstacles, no collision); a video is left to the team

## Round 5d (owner messages 2026-12-08/09: ball detection robustness, camera bags; prompt.txt replaced)
- [x] Robust detector (`detector: robust`): Lab colour, outline circle fit (scoop / border), isolation, 3-D height (E37)
- [x] Ghosts in walls / on objects: 0 off-ball detections on the 3 bags (old 'core': 667 of 2100); circles cover the
      whole ball when partly hidden (scoop, image border)
- [x] Camera pose from the floor (`fit_floor`, `auto_floor` in the node, logged every 5 s); roll added everywhere
- [x] Configs: cam_pitch_deg 15.5, cam_roll_deg 4.3, cam_z 0.189 (measured from depth; config said 19 / 0 / 0.175)
- [x] cam_bags reviewed: camera timing (~30 Hz, sync), depth valid to ~4 m, ball in the scoop visible
- [x] Tests on labelled bag frames, floor fit, roll, wall ghost; ROS smoke test with auto calibration
- [x] ball_detect_tune.py: robust / --floor / jump metric; read_bag opens renamed .mcap files
- [x] Presentation (owner 2026-12-09): problem, methodology with all costs / constraints, results vs baseline, sim demo,
      23 world circuits, real-car slide (video placeholder), ablations, extensions (kick / solenoid / 360°), failures,
      challenges; `presentation/` + https://claude.ai/artifact/R2rLesXtp8MZBR63cSrEk5
- [x] Camera rate on the car (owner's `topic hz`: colour 15 Hz, bag 30 Hz): detector `image_qos: reliable`, input-rate
      log, no-input warning; REAL_CAR_GUIDE §5g camera launch rewritten
- [x] Owner: detector input on the car: pairs 24-29 Hz, ball 100 %, 29-37 ms/frame -> image_queue 2
- [x] Camera pose from the car's floor-fit log: configs 15.4 / 0.9 / 0.187
- [~] Team: add the real-car video and team names to the deck: placeholders are in the deck (cover, slide "On the real
      car"); only the team can fill them
- [x] Owner: re-run on the car (REAL_CAR_GUIDE §5g), check the floor-fit log line, record a detector bag while driving
      (camera bags + floor fits, E37; driving runs, E39)
- [x] Owner: LiDAR bags -> obstacle detector review (next round); what to record: REAL_CAR_GUIDE §5h (E39, E40)
- [x] Football-view clips (owner 2026-12-09): car in a number-10 livery, obstacles as jerseys in their true footprints;
      videos 46-50, deck cover + "reel" slide; full Levine lap with static + moving obstacles (E38, clip 50)
- [-] Moving obstacles with the LiDAR detector: 0/8 Levine laps (E38) — would need obstacle tracking with velocity
      (extension; the real setup has static obstacles only; dropped)

## Round 5e (owner message 2026-12-09 evening: LiDAR + camera bags, "avoids the ball", erratic decisions)
- [x] Bag pipeline: scripts/bag_to_run.py + scripts/replay_controller.py (replay reproduces the car: 92-96 % modes)
- [x] Freeze beside a LiDAR track overlapping the footprint: safety threshold min(margin, now - 5 mm) (E39)
- [x] Real pusher measured from the camera bags: 'notch' scoop (tips 0.603 / +-0.066, seat 0.560); config notch 0.50
- [x] Held only in the notch (box + hysteresis, held_box_only, ball_rel_now); approach line reachable / <= 20 deg
- [x] Particle-filter jumps: pose_jump_follow (ball estimate kept relative to the car; node logs each jump)
- [x] Steering response 0.70x the model: wheelbase 0.47 (effective) in ball.yaml, car_wheelbase_033.yaml to compare
- [x] Held-ball yaw limit 0.30 rad/s (mpc_yaw_rate_max); unit tests (test_real_car_fixes.py), mock ROS, node start
- [x] Owner: car runs + bags with the new config (REAL_CAR_GUIDE §5i): `bags/Newer Run`, E40
- [x] LiDAR detector: tracks at the scan edge next to a standing car: analysed on the 5f bags, no controller stop from them (E40 §8)
- [x] Benchmark suites with the notch scoop (after the car works; owner 2026-12-09): round 5g, E42

## Round 5f (owner message 2026-12-09 night: bags/Newer Run — 4 runs at 0.5 m/s, car_fast, car_lap; "obstacles disappear when the car gets close")
- [x] Bags -> pickles (scripts/bag_to_run.py), detector replay on all six runs (EXPERIMENT_LOG E40)
- [x] Obstacles vanishing up close: the detector's "moving zones" cascaded (573-896 drops per run): `moving_zone_scans: 0`,
      `large_reseed: true` (config/ball.yaml, CAR_DETECTOR); replay: real objects near the car covered 51 % -> 93 %
- [x] Corner losses: camera saw the ball seated while the PF-noisy map estimate said APPROACH (4-38 % of camera-seated time):
      `seat_from_camera: 0.25`; replay: PUSH while seated 62-96 % -> 92-100 %
- [x] Corner speed: `v_min` 0.6 floor overrode the held-ball yaw limit (corners at 0.33-0.39 rad/s): `v_min: 0.3`
- [x] Wheelbase: new bags give 0.47-0.54 effective (0.5-1.0 m/s): keep 0.47 (0.33 predicts heading 2x worse)
- [x] Tests: test_real_car_fixes2.py (5), test_lidar_obstacles walking-person test updated to the new policy
- [x] Controller tick on the Jetson: 8-17 Hz: profiled (E40 §6: MPC 12 ms + planner 44 ms per replan on the desktop,
      Jetson ~3x). Replan-on-change tolerance tried (no effect, removed); `avoid_period 0.5` -10 % tick: not applied
- [x] car_fast "performed better": analysis (E40 §5) + speed study on the car's path (E40) + `config/car_fastest.yaml`
      (1.5 m/s top, hold_margin 0.9, profile_brake_scale 0.8; planned lap 78 s vs 88 s with profile_lat_tan; replay OK)
- [x] Sim with the car's yaml stack: notch lateral hold -> `profile_lat_tan: 0.64` (ball.yaml; car_fast empty lap 2 -> 0
      losses); late obstacles at speed = physical limit (E40 §7); unit test
- [x] Full 7-lap sim sweep per car config (0.5 / car_lap / car_fast / car_fastest / 2.0): round 5g, E40 §9
- [x] Benchmark suites with the notch scoop + the car configs (`scripts/sim_car_config.py`): round 5g, E41 / E42
- [x] Docs: EXPERIMENT_LOG E40, HANDOFF §0---, REAL_CAR_GUIDE §5j (car checklist)
- [x] Tools into the repo: `scripts/replay_detector.py`, `scripts/eval_detector_bags.py`, `scripts/sim_car_config.py`
- [x] Knowledge docs (PARAMETER_TUNING_GUIDE, PROJECT_OVERVIEW, FINAL_ENGINEERING_REPORT, results/README): round 5g
- [x] LiDAR tracks at the scan edge beside a standing car (E39 open item) on the new bags: present while standing, but
      every such stop began with the deadman released; no controller stop from them (E40 §8). Not changed

## Round 5g (2026-12-10, prompt.txt; owner away ~12 h: long runs allowed; simulation only, no new bags)
- [x] Speed sweep with the car stack, 7 laps x 7 configs (E40 §9, results/e40_speed): car_fast 86.8 s / 0 losses on the
      empty lap, car_fastest 79.5 s / 4 losses; obstacle laps 0/6 at every speed; car_fastest.yaml comment updated
- [x] Why obstacle laps fail with the V notch (E41): dodges at 0.5, plan snapping back at a corner, no braking without lag
      comp, recovery loops, wall balls (physical limit)
- [x] Opt-in fixes: `obs_zone_speed`, `plan_rejoin`, `mpc_lat_tan`, `unstick_search`, `DetectorParams.shadow_fill`
      (tests); set -> `config/car_notch.yaml` (0/6 -> 3/6 laps, 0 collisions)
- [x] REAL_CAR_GUIDE §5k: car checklist with the car_notch A/B
- [x] Regression check (E42 §1): ideal L0-3 12/12 (not identical: E39 safety fix), E31 7/7, E38 movers: pre-existing trap
- [x] E42 notch benchmarks: ablation at 0.5 m/s (4/7 vs 1/7), 115-scenario suite 48 % vs 29 %; wide-obstacle limit found
- [x] Videos with `--scoop notch` (51-53, from the E41 traces of the same config); videos/README
- [x] FINAL_ENGINEERING_REPORT §5 / PROJECT_OVERVIEW / results/README with E40-E42; PARAMETER_TUNING_GUIDE (speed configs,
      LiDAR max_size); presentation: new slide "notch" + car slide pointer (repo copy presentation/deck_source)
- [x] Owner request: moving obstacles with the V notch on 5 tracks, test only (E43: LiDAR 0/27, with velocities 5/27;
      static obstacles handled, movers hit or walk into the stopped car; clips 54-60)
- [x] Owner: car runs per REAL_CAR_GUIDE §5k (plain 0.5 vs car_notch.yaml A/B, car_fast, car_fastest): `bags/Final Run`, round 5h
- [-] Open (only if the car needs it): LiDAR obstacles wider than max_size 0.8 m are never reported (E42 §3); corner
      2-3 m after an obstacle (E41): the car never met a wide obstacle; the corner case is addressed in sim by the opt-in
      `mpc_ref_trailer` (E45); car testing is finished

## Round 5h (2026-12-10, owner: final bag collection `bags/Final Run` — "this will be the final code"; basic testing only)
- [x] Bags -> pickles, loss list by cause (13 losses in 8 runs), hold-budget statistics, basic vs notch A/B, detector
      coverage, particle-filter check (EXPERIMENT_LOG E44)
- [x] `approach_hold_speed` (new, ball.yaml true): APPROACH re-seats no faster than the held-ball profile (3 car losses)
- [x] `obs_zone_brake` (new, car_fast / car_fastest true): the obstacle slow-down starts early enough at speed
- [x] car_notch.yaml's values -> car_obstacles.yaml (car A/B: slower near obstacles, fewer losses); car_notch.yaml kept, redundant
- [x] `mpc_lat_tan 0.64` tried in ball.yaml and reverted (car-stack sim: car_fast / car_fastest lost the ball in a corner)
- [x] Checks: replay old vs final on all 8 runs, unit tests (+2: test_real_car_fixes3.py), mock ROS, LiDAR node smoke,
      push node with the full yaml stack, one-episode car-stack sims (empty lap x3 configs, 0.5 m/s obstacle laps)
- [x] Docs: EXPERIMENT_LOG E44, REAL_CAR_GUIDE §5l, PARAMETER_TUNING_GUIDE Tier 2b, HANDOFF §0-----, prompt.txt (benchmarks next)
- [x] Next session (prompt.txt): benchmarks / sims on the final code (E42 ablation + suite at 0.5, E40 speed sweep,
      regression); corner swing in the sim (E44 §3); mpc_lat_tan only with a corner reserve: round 5i, E45
- [~] Owner: run the final code on the car (REAL_CAR_GUIDE §5l): the Final Run bags were the last car session; the E44
      fixes made from them were checked by replay, unit tests and the car-stack sim (E45, E47), not driven; team: video +
      names in the deck (placeholders)

## Round 5i (2026-12-10/11, prompt.txt: benchmarks and sims on the final code; simulation only, car yamls unchanged)
- [x] E42 ablation on the final code (results/e45_abl): full 4/7, 0 collisions, = E42; no_appr_hold = E42 full exactly
- [x] 115-scenario suite (results/e45_suite): 55/115 = 48 %, same scenarios as E42; original 33/115 identical
- [x] E40 §9 speed sweep (results/e45_speed): empty laps = E40; obstacle laps 3/6, 1/6, 1/6, 1/6; collisions at speed = late reveal
- [x] Round-5h options off at speed (`*_pre5h`): no regression from round 5h (car_fast 1 -> 2 laps, car_fastest 3 -> 1 coll.)
- [x] Regression presets (results/e45_reg): 27/27 identical to e41_reg_new
- [x] Corner after a dodge in the sim diagnosed (scripts/diag_car_episode.py): steady-turn reference transient after a
      re-anchored plan; opt-in `mpc_ref_trailer` (+ `mpc_ref_ease`): 0.5 m/s 7/7 laps, suite 56 %; NOT on the car
- [x] Car corner swings re-examined in the replay: MPC wall rows near the inner wall in 3 of 6 (planner 0.04 vs MPC 0.06
      wall margin); open loop cannot show a fix; documented (E45 §6)
- [x] `mpc_lat_tan` with `profile_turn_scale 0.8` / new `mpc_brake_soft`: no gain, stays off (E45 §7)
- [x] Clips 61-63 (football view, V notch); videos/README
- [x] Unit tests (+5, test/test_e45_options.py; 77 pass), mock ROS, LiDAR node smoke
- [x] Docs: EXPERIMENT_LOG E45, results/README, HANDOFF §0------, REAL_CAR_GUIDE §5m, PARAMETER_TUNING_GUIDE Tier 2b,
      FINAL_ENGINEERING_REPORT §5, PROJECT_OVERVIEW, presentation (slide "notch")
- [-] Owner (optional): car A/B of `mpc_ref_trailer` (REAL_CAR_GUIDE §5m): not run, car testing finished; the option stays
      opt-in, off in every car yaml
- [-] Open (not needed for the final code): late-revealed obstacles at speed; planner / MPC wall-margin consistency in
      corners (closed-loop check needs the car or a sim with the car's localisation error); moving obstacles (no velocity):
      dropped with the end of the project; documented as limits (FINAL_ENGINEERING_REPORT §3.8 / §5, PROJECT_OVERVIEW §7)

## Bonus (2026-12-11, owner: why does the kicking controller not take over; make it predict better and win where it can;
## SIMULATION ONLY, speed raised; EXPERIMENT_LOG E46). Everything opt-in, default and car yamls unchanged.
- [x] Committed and pushed the pending presentation work first (slide "mounts", 90e4cdc)
- [x] Corner test bench `scripts/kick_bench.py` (segment = straight + corner + 40 m; dribble vs kick; predicted vs actual
      saving per plan); baseline (SIMMAXKICK + kick_follow) on 24 corners of 8 tracks
- [x] Diagnosis of the cost terms (J_dribble / J_kick / eligibility / commit / release checks) and why kicks fail
- [x] Batched ball-roll prediction (`kick.predict_roll_batch`, identical to predict_roll, 6x faster)
- [x] Release-state control: `kick_launch` (straight launch reference + MPC free braking after the release step, heading
      hold until the ball has left the scoop), `kick_lat_tol`
- [x] Planner: release speed as a decision variable (`kick_v_options`, `kick_v_min`, `kick_screen`, `kick_offsets_far`);
      run-up brakes to the planned release speed
- [x] Catch-based eligibility (`kick_catch_wall`, `kick_catch_angle`, `kick_catch_e`), expected-cost decision with a
      failure penalty (`kick_fail_cost`, `kick_min_success`), optional `kick_no_bounce`
- [x] Execution: `kick_follow_pred` (follow the ball's predicted progress, close in on a rolling ball),
      `kick_release_window` (committed kick releases at the first good tick)
- [x] Catch clearance before curves (`kick_catch_clear`), soft PUSH re-seat with eased reference, PUSH hysteresis;
      seated-time bug fixed (the follow phase ended on the first PUSH tick after a kick)
- [x] Bench on the 9-corner set (bounce kicks: not feasible; straight kicks: every executed kick faster, measured > predicted)
- [x] Full laps, 23 racetracks: `simhybrid` 23/23, 19 faster (0.9-6.0 s), none slower, 53.7 s in total (E34 kick: 2/23);
      aggressive variant 20/23 (more gain, 3 losses) -> preset keeps margin 0.5 s / clearance 5 m
- [x] Videos 64-69 (Monza, Austin, Mexico City, Hockenheim, Melbourne, Sepang): predicted gain, measured gain, ghost of
      the dribble run; the car never stops or searches between release and re-seat
- [x] Unit tests (test_e46_kick.py, 83 pass); docs: EXPERIMENT_LOG E46, HYBRID_KICK_DESIGN status, HANDOFF §0-------,
      results/README, videos/README
- [x] Owner: all project documents brought up to date: README (root + package), REPOSITORY_ARCHITECTURE §0 (also configs,
      scripts, presets), FINAL_ENGINEERING_REPORT §6, PROJECT_OVERVIEW §3.4 / demos / §6.3 / challenges,
      PARAMETER_TUNING_GUIDE (Tier 4, §G kicking table), REAL_CAR_GUIDE §5n, prompt.txt; deck slides "kicking" and
      "kickdemos" (artifact + presentation/deck_source, clip 64)
- [x] Owner (2026-12-11): `simhybrid` on obstacle laps (E47 §2: 8 F1 tracks, sparse static obstacles): at 2.0 m/s no kick
      pays (identical to dribbling, 5/8), at 3.0 m/s dribbling itself fails (1/8 both); kicking does not help with
      obstacles, so no obstacle-lap clips. The real car: out of scope (needs 3-5 m/s, free-rolling floor; REAL_CAR_GUIDE §5n)

## Project close (2026-12-11, owner: "conclude the project"; EXPERIMENT_LOG E47)
- [x] Final regression after E46: car yaml stack (car_obstacles.yaml, car_fast.yaml) + E45 presets, 41 runs identical (E47 §1)
- [x] `simhybrid` on obstacle laps (E47 §2): no gain with obstacles; documented
- [x] Every open item above closed as [x] / [~] / [-] with its reason; owner items marked by what was done on the car
- [x] Documents brought up to date (README, PROJECT_OVERVIEW, FINAL_ENGINEERING_REPORT, REPOSITORY_ARCHITECTURE,
      PARAMETER_TUNING_GUIDE, REAL_CAR_GUIDE, HYBRID_KICK_DESIGN, HANDOFF, results / videos README, deck)
- [x] Removed: prompt.txt (in git history), owner_findings.txt, f1_obstacle_prompt.txt; trace files and caches (~0.7 GB,
      regenerable); kept: the owner's raw data (bags/, Mounts/, Ball Detection Issues/, the PDF, the two track repos)
