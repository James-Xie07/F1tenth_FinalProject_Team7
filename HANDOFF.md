# Handoff — obstacle-aware ball dribbling (WIP)

Branch `mpc_dribble`. WIP commit `8853857` on top of `b3a06b2` (original code). Original task spec:
`f1_obstacle_prompt.txt` (untracked). This file is the single entry point for whoever continues; read it fully, then
`TASK_CHECKLIST.md` and `EXPERIMENT_LOG.md`.

## 0. Priorities from the project owner (read first)

1. **Static obstacles are the goal.** Moving obstacles (level 5 and the `dynamic` family) are a nice-to-have extension, not
   the focus. Report them separately; do not spend most effort there.
2. **The car must eventually dribble much faster, ~2 m/s in the real world.** Everything so far ran at **0.5 m/s** (see §5).
   Speed is not the top priority yet, but nothing should be built that only works at 0.5 m/s, and the remaining work should
   include a speed study. Real car limits: 5 m/s, 5 m/s² longitudinal, 3 m/s² lateral — not expected to be reached here.
3. Simulation only. No deployment to the physical car without separate review and an emergency stop.
4. **Do not hyper-optimise for continuous contact.** Short contact losses are acceptable when the ball is recovered
   (it usually is, see §7). The figure of merit is the time for the ball to reach the target / finish without collisions,
   not the contact share. The next phase (§9) deliberately gives up contact by kicking the ball at sharp corners.

## 1. What is running / latest state (2026-11-28, kick phase in progress)

* Obstacle-avoidance phase finished and committed (`792849f`): static 85/95, 0 collisions; held-out 25/29
  (FINAL_ENGINEERING_REPORT.md).
* **Since then (uncommitted at the time of writing, see EXPERIMENT_LOG "Kick phase"):**
  * **Closed map `levineclosed`** (`maps/levine_2nd_closed.*`, `scripts/close_levine_map.py`): the Levine loop with the
    side corridors / junction closed, as it will be for the real tests (owner, 2026-11-28). **Use it for all lap / kick
    work.** The original `levine2nd` map has open side corridors where a kicked or lost ball can roll away for good.
  * **LiDAR obstacle detection** (owner wants obstacles found, not given): `lidar_obstacles.py` (detector, simulated
    scan), `lidar_obstacle_node.py` (ROS, publishes `/lidar_obstacles`), `car.launch.py lidar_obstacles:=true`, offline
    `benchmark --perception lidar`. Obstacles must cross the LiDAR scan plane. The ROS-simulator (f1tenth_gym) scan does
    not contain the simulated obstacles; only the offline simulator tests the full chain.
  * **MPC speed-lag bug** (`mpc_lag_comp`): the MPC sent `v + a0·0.05 s` as the speed set-point; the car's first-order
    speed loop (0.25 s) then realised ~1/5 of the planned braking. Harmless at 0.5 m/s, fatal at 2 m/s (ball lost at the
    first corner of every lap). With the fix the obstacle-free 2 m/s lap takes 38.2 s, 100 % contact. **All earlier 2 m/s
    numbers (speed study) were obtained without it.** Not yet in `IMPROVED` (needs the 0.5 m/s regression check).
  * Kick planner: `kick.py` (`plan_release`, `kick_decision`), controller `kick_mode` (KICK mode). See §9 and
    HYBRID_KICK_DESIGN.md. Lap scenarios: `laps.py` (`levineclosed_lap5x2_s0` = ≤ 5 obstacles per long side, ≤ 2 per
    short side).
* Owner decisions: ≥ 85 % static with 0 collisions is enough; lap time at a decent speed is the main metric; obstacles
  sparse, never right after a corner; obstacles should be detected by the LiDAR; the real track is a closed rectangle.

## 2. State of the code

The original controller is unchanged when `obstacle_mode` is false (default). Obstacle-aware behaviour is opt-in through new
`Config` fields in `ball_control.py`, which are automatically ROS parameters of `ball_push_node`. The tuned preset is
`benchmark.IMPROVED` (same values in `config/sim_obstacles_levine2nd.yaml`).

| File (under `ball_dribble/`) | Status |
|---|---|
| `ball_dribble/obstacles.py` | new — circle/box obstacles, static/moving (patrol), SDF + gradient (vectorised), `World` wall+obstacle field, ball–obstacle contact, exact car-outline clearance, footprint disc cover |
| `scenarios.py` | new — seeded generator, levels 0–5, 11 families, spawn exclusion, disc-bottleneck + Hybrid-A\* kinematic feasibility, JSON save/load |
| `episode.py` | new — instrumented closed-loop runner (same plant/sensor model as `sim.run`), all spec metrics, events, traces, debug `hook` |
| `benchmark.py`, `report.py`, `plotting.py` | new — parallel seeded benchmark CLI, tables/comparisons, trajectory figures |
| `avoid_planner.py` | new — Frenet DP (+ optional curvature-aware DP, `avoid_dp_order=2`) + Clarabel QP replanning of the ball path; footprint wall check; tight-margin fallback; moving-obstacle prediction with wall reflection |
| `push_mpc.py` | extended — optional footprint-disc obstacle and wall rows with separate per-step slack, ball-hold constraint, terminal/Δa terms, solver choice, solve stats. Default `MPCConfig` builds the original QP |
| `ball_control.py` | extended — `obstacle_mode` integration, target stop, blocked stop, safety filter (trusts the MPC prediction in PUSH), obstacle-aware approach staging, unseen-ball search; `PathRef(data=...)`; profile loops ~5× faster (bit-identical) |
| `physics.py`, `track.py`, `mapwalls.py` | **metric bug fix**: signed wall distance `sdist`; `wall_clearance` uses it (the unsigned field is 0 inside walls, so wall hits were never counted, also in the original `sim.run`) |
| `ball_push_node.py`, `ball_sim_node.py`, `ros_obstacles.py` | obstacles via `obstacle_file` / MarkerArray `obstacle_topic`; `~/plan`; sim node: obstacle physics, camera occlusion, `~/obstacles`, `~/car_collision`, `ball_x/ball_y` |
| `launch/sim_obstacles.launch.py`, `config/sim_obstacles_levine2nd.yaml` | ROS sim launch from a scenario JSON (start pose, ball, target, obstacles) |
| `scripts/run_ros_scenario.sh`, `scripts/ros_episode_monitor.py` | one scored live ROS run |
| `test/test_obstacles.py`, `test_scenarios.py`, `test_avoid_mpc.py`, `test_ros_obstacles.py` | new tests |

Last verification: `python3 -m pytest test/` passed (24) + `test/test_ros_obstacles.py` (3) + `test/mock_ros_test.py`
(PASSED). Only launch/config/script files were added afterwards; the suite was not re-run after them.

## 3. Results (`ball_dribble/results/`)

**Final results: FINAL_ENGINEERING_REPORT.md §3** (`r3_final`, `baseline_v2`, `heldout_*`, `speed_v*`). The E10 table below
is kept for history. E10 controller, full suite (`r2_improved_e10/`, 115 scenarios, 0.5 m/s):

| | runs | success | runs with a car collision | other failures |
|---|---|---|---|---|
| Static obstacles (levels 0–4, all families except `dynamic`, `blocked`) | 95 | **84 (88 %)** | **0** | 10 stalls, 1 ball lost behind the car |
| Moving obstacles (level 5, `dynamic`) | 15 | 9 | 6 (all level 5) | — |
| `blocked` (infeasible on purpose) | 5 | — | 0 | 4 controlled stops holding the ball, 1 ball lost |

Overall 93/115 (81 %); 0 wall collisions; 0 MPC failures; MPC 12.9 ms mean. Stalls by group: level 4 (3), `near_target` (3),
level 2, `direct`, `near_ball`, `sudden` (1 each). Per group: `python3 -m ball_dribble.report table results/r2_improved_e10`.

| Folder | What | Trust |
|---|---|---|
| `baseline/` | E0, original controller, 115 scenarios: 26 % success, 252 car–obstacle collisions | Obstacle collisions, contact, time, MPC valid. **Wall-collision column invalid** (bug above; post-hoc 1/115 runs touched a wall). `ball_obs_impacts` over-counted. Scenario set predates the `blocked`/kinematic generator fixes (only `blocked` s0–4 and level 4 s4 differ) |
| `r2_improved_e10/` | current controller, full suite | valid; same scenario set the next baseline run will use |
| `iter0_improved/` | E1, first obstacle-aware version | superseded (77 % reported, 61 % with walls counted) |
| `dev_e7d/` | 41-run dev sample after E7d | historical |
| `ros_live/` | one live ROS-simulator run (f1tenth_gym dynamics), level 2 s0 | success, 29.8 s, 0 collisions. The `ball_sim_node` traceback in the log is an `ExternalShutdownException` at SIGINT after the run |
| `figures/baseline_examples.png` | baseline trajectories | |

`*/traces/` (per-run `.npz`, ~40 MB) are git-ignored but on disk; `report.py plot` needs them. A fair baseline-vs-improved
comparison still needs `baseline_v2` (same scenarios, fixed metrics).

## 4. How to watch the simulations

All commands from `ball_dribble/` with the workspace venv active (`source ~/roboracer_ws/.venv/bin/activate`).

**A. Offline simulator + trajectory figure (fast, deterministic, no ROS).** Same scenario, original vs improved:

```bash
S="levine2nd_level0_s0 levine2nd_level3_s0 levine2nd_level4_s0 levine2nd_narrow_s1"   # level0 = no obstacles
python3 -m ball_dribble.benchmark --controller baseline --scenarios $S --out results/view_base --traces
python3 -m ball_dribble.benchmark --controller improved --scenarios $S --out results/view_impr --traces
python3 -m ball_dribble.report plot results/view_base results/view_impr --labels original improved --scenarios $S --out results/view.png
```
Figures can also be drawn straight from the existing runs, e.g.
`python3 -m ball_dribble.report plot results/baseline results/r2_improved_e10 --labels original improved --scenarios levine2nd_level4_s0 --out results/l4.png`.

**B. Live ROS simulator (real time, f1tenth_gym car dynamics).**

```bash
source /opt/ros/jazzy/setup.bash && source ~/roboracer_ws/install/setup.bash
python3 -c "from ball_dribble.scenarios import generate; generate(0,0).save('results/l0.json'); generate(3,0).save('results/l3.json')"
ros2 run foxglove_bridge foxglove_bridge                                                        # terminal 1 (viewer)
ros2 launch $PWD/launch/sim_obstacles.launch.py scenario:=$PWD/results/l3.json                   # terminal 2: improved
ros2 launch $PWD/launch/sim_obstacles.launch.py scenario:=$PWD/results/l3.json obstacle_mode:=false   # original controller
ros2 launch $PWD/launch/sim_obstacles.launch.py scenario:=$PWD/results/l0.json                   # no obstacles
```
In Foxglove (https://app.foxglove.dev, connection `ws://localhost:8765`) add a 3D panel with `/map`, `/ball_sim_node/marker`
(ball), `/ball_sim_node/obstacles`, `/ball_push_node/plan` and `/tf`; `/ball_push_node/mode` shows the mode. The real ball is
6.6 cm; `ros2 run ball_dribble ball_viz_node` publishes an enlarged one. The launch runs the Python nodes with
`$VIRTUAL_ENV/bin/python3` (see §6) and starts the gym bridge headless. Scored, non-interactive run:
`scripts/run_ros_scenario.sh results/l3.json results/ros_l3 90`.

Verified: the scored run (`run_ros_scenario.sh`) on level 2 s0. **Not yet verified:** the Foxglove viewing setup above and
`obstacle_mode:=false` through this launch file.

## 5. Speed: where 0.5 m/s comes from and what has to change for ~2 m/s

Verified facts:
* Every obstacle run used `max_speed = 0.5`. More importantly, `push_mpc.MPCConfig.max_speed = 0.50` and `max_accel = 0.45`
  are **hard caps**: `BallPusher` builds the MPC with `min(cfg.max_speed, MPCConfig().max_speed)`, so raising `max_speed`
  alone does nothing in PUSH with MPC. They need to become `Config` fields (e.g. `mpc_max_speed`, `mpc_max_accel`).
* Without obstacles the original Stanley push mode reached 2.5 m/s on the race2 track (lap 25.1 s, 91 % contact, seed 1);
  MPC mode at the same setting stayed at 0.5 m/s (lap 64.3 s). Nothing faster has been tried with obstacles.

The binding limit is the ball, not the car. The scoop can push the ball but never pull it back, so the car may only
decelerate (including the `w²·x_b` turning term) as hard as rolling friction slows the ball:
`decel + x_b·w² ≤ hold_margin · ball_roll_decel` = 0.75 × 0.35 = **0.26 m/s²** with the current (unmeasured) values.

| Consequence at the current ball parameters | 0.5 m/s | 1 m/s | 2 m/s |
|---|---|---|---|
| stopping distance with the ball held, `v²/(2·0.26)` | 0.5 m | 1.9 m | **7.7 m** |
| max ball-path curvature from the yaw-rate limit `w ≤ √(0.26/x_b)` = 0.72 rad/s | 1.4 1/m | 0.72 1/m | 0.36 1/m (R ≥ 2.8 m) |
| car lateral limit 3 m/s² for comparison | — | 3 1/m | 0.75 1/m |

Dodging a 0.3 m obstacle in the 1.5 m Levine corridor needs ~0.5–0.75 1/m, so at the current `ball_roll_decel` dodges
cap the speed at ~1–1.4 m/s and stops/targets need several metres. The real value of `ball_roll_decel` (placeholder 0.30
in the real-car YAMLs) decides how fast this can go: measure it first (`scripts/calibrate_ball.py`).

To try higher speeds (in this order):
1. Measure `ball_roll_decel`; set `hold_margin` (0.75) for the margin wanted.
2. Expose and raise the MPC caps (`MPCConfig.max_speed`, `max_accel`, `max_brake`) through `Config`; raise `max_speed`.
3. Fix the speed-profile floor: `PathRef._profile` applies `v_min` (0.6) after the cap; at high speed it must not override
   the corner limits. Use `lat_accel_limit` (≤ 3 m/s²) for the car's own cornering limit.
4. Scale look-ahead with speed: `avoid_window` (7 m) ≥ stopping distance + ~3 m; `mpc_horizon_s` × v ≥ ~3–4 m;
   obstacle perception range (`episode.ObstaclePerception`, 4 m; camera `max_range` 4 m); `safety_time`; `tight_speed`.
5. Planner curvature cap `avoid_kappa` (0.75) must fall with speed (yaw-rate limit above), or the planner should get a
   speed-dependent cap / the speed profile must slow down for planned dodges (it does via `PathRef` curvature, check it).
6. Benchmark with `--set max_speed=1.0` etc. on the static suite; report success, contact and time vs speed.

## 6. Environment notes

* The workspace entry points were built with `/usr/bin/python3`, which lacks CVXPY/Clarabel/f1tenth_gym, so the stock
  `ros2 launch` of the MPC profiles (`sim_levine2nd.launch.py`) fails at import here. Putting the venv on `PYTHONPATH`
  breaks SciPy's compiled extensions. `sim_obstacles.launch.py` uses `python:=$VIRTUAL_ENV/bin/python3` (default). The
  clean fix is rebuilding the workspace with the venv active (`colcon build --symlink-install`), which writes outside this
  repo, so it was not done.
* Benchmarks: 4 cores, `--jobs 3`, a full suite takes ~25 min; the simulator is deterministic regardless of load, only
  the measured solve times depend on it.

## 7. Key findings so far

* Baseline: good without obstacles (100 % contact, 0 MPC failures in 67 568 solves), obstacle-blind with them.
* The original MPC predicted only the car, and the ball-hold braking limit lived outside it (MPC planned 0.55 m/s²,
  execution allowed 0.26). Both are now in the MPC.
* Fixed along the way: wall-blind avoidance (E7), planner curvature linearisation and side flip-flopping (E7c), OSQP
  iteration limits (E3/E4 → Clarabel), safety filter fighting the MPC (E9), hidden ball never searched (E6).
* **Ball recovery works well; contact loss is not the main failure.** In the 95 static runs of `r2_improved_e10` there were
  72 contact-loss events (> 0.3 s without touching) in 43 runs; 69 were recovered, and 35 of those runs still succeeded.
  Recovery also handles a ball that starts away from the car: `approach_angle` 5/5 (ball off the path, car at an angle),
  `between` 5/5 (ball hidden behind an obstacle, found by searching), `separation` 4/5 (ball knocked away twice).
* How recovery works (original design, made obstacle-aware): the Kalman tracker predicts the free ball with the rolling
  model and the camera latency; APPROACH plans a Hermite curve to a staging point 0.6 m behind the ball, pointing along the
  path, then closes in on a line at ball speed + 0.15 m/s; CHASE follows the path to a ball that is far ahead; SEARCH
  drives along the path (with `search_unseen_speed` also before the ball has ever been seen).
* Recovery limits: the car only drives forward, so a ball that ends up **behind** it is reached by going round the loop
  (63 m) — the one unrecovered `separation` run. The camera sees ±43.5° and 0.28–4 m, and obstacles occlude it. A known,
  unfixed estimator weakness: when the ball sticks against something while the car moves on unseen, the contact-aware
  prediction can keep a "phantom" ball in the scoop (seen once in E1 with a wall-penetrating car); a missing-detection check
  (ball predicted inside the visible zone but not detected for ~0.5 s → lost) would fix it.
* **10 of the 11 static failures are stalls** (the 11th is the ball knocked behind the car, `separation` s3): the car stops
  at a tight junction corner (planner reports "blocked", or plans a path the car cannot follow) and cannot continue
  forward. 7 stalls had a contact loss beforehand (in 5 the ball had already been recovered), 3 had none (`near_target` s2,
  s3, `near_ball` s4). Part of the cause is that the controller insists on
  keeping the ball held (ball-hold constraint, ball-aware speed profile, car-plus-ball footprint): the kick mode of §9 is a
  natural answer for exactly these corners.

## 8. Next steps (in order) — items 1–5 and 7 done 2026-11-28 (sweeps cut short by decision, see FINAL_ENGINEERING_REPORT §3.8)

1. Run `baseline_v2` (done 2026-11-28, `results/baseline_v2`) for a fair comparison and as the regression check that
   `obstacle_mode=false` reproduces `baseline/` apart from the corrected metrics; commit `r2_improved_e10` and it.
2. Fix the static-obstacle stalls (§7); E8 (`avoid_dp_order=2`) is one candidate (`r3_improved_dp2` run in the queue file).
3. Held-out validation (levels with seeds 10–19, families 5–9), baseline and final.
4. Parameter sweeps on a static dev subset (`avoid_margin`, `mpc_obs_margin`, `mpc_horizon_s`, `hold_margin`).
5. Speed study (§5).
6. A few more live ROS runs per level; verify the viewing commands in §4.
7. Write `FINAL_ENGINEERING_REPORT.md` (comparison tables, per-level results, plots), fill `PARAMETER_TUNING_GUIDE.md` §G
   (new parameters, incl. the speed-related ones), update the package README.
8. Lower priority: catch `ExternalShutdownException` in the nodes' `main()`; phantom-ball check (§7); moving obstacles.
9. **Then the next phase: the hybrid dribble/kick controller (§9).** Do not spend the obstacle-avoidance phase squeezing out
   the last contact losses; fix stalls and collisions, then move on.

## 9. Next phase: hybrid controller — continuous dribbling or an intentional kick

Project owner's intent (in their words, condensed): instead of always dribbling, the car may intentionally push or
launch the ball forward when that is better, especially at sharp corners where keeping constant contact is hard. It uses
the contact-free time to reposition and orient itself for the next section, then re-acquires the ball and regains
control. Goal: a hybrid controller that chooses between the two strategies to **minimise the total time for the ball to
reach the finish**. The choice will likely depend on the upcoming curvature (higher curvature → kicking more attractive).
The MPC predicting where the kicked ball will end up is considered important for robustness. Suggested starting point:
cost terms `J_constant_dribble` and `J_active_kick`, `J = min(J_constant_dribble, J_active_kick)` — or a better formulation.

Why it fits the physics found so far: while dribbling, the car may decelerate (incl. the `x_b·w²` turning term) only by
`hold_margin · ball_roll_decel` ≈ 0.26 m/s², which caps corner speed (yaw rate ≤ ~0.72 rad/s) and makes stops long (§5).
A free ball has none of these limits on the car: it rolls on with constant deceleration (rolls `v²/(2·roll_decel)`, 5.7 m
from 2 m/s at 0.35 m/s²) while the car takes its own line through the corner and comes back in behind it.

What already exists to build on:
* Ball prediction: `physics.ball_step` (rolling, wall and scoop contact) and `obstacles.ball_obstacle_contact`; the same
  model runs inside `BallTracker`. Kicked-ball prediction = roll it forward from the release state, with walls/obstacles.
* Contact is one-sided: the scoop pushes, cannot pull. A "kick" is the car decelerating faster than the ball (the ball
  leaves at the car's speed) or accelerating into it (restitution `e_scoop` 0.35 above 0.25 m/s impact speed). The kick
  model in `physics.py` is simulator-assumed; calibrate it on the real ball before trusting it.
* Re-acquisition: APPROACH / CHASE (§7), obstacle-aware staging, `episode.py` metrics (loss events, recoveries).
* Evaluation: score time-to-target / lap time first; the closed track (`ball_path_levine2nd.csv`, 63 m) and `sim.run`
  give lap times; corner curvature is in the path CSV.

Design points for whoever implements it (suggestions, not decided):
* Decide per corner (or per receding window), with hysteresis so it does not flip between modes.
* `J_active_kick` should include: kick + roll time of the ball, the car's repositioning path and time, re-acquisition time
  (approach curve), a risk term for the predicted ball path (walls, obstacles, rolling out of the corridor or stopping
  in a bad spot, leaving the camera's view), and the deviation of the ball's resting point from the path.
  `J_constant_dribble`: time along the path under the ball-hold speed profile plus avoidance cost.
* Kicking needs a predicted ball trajectory that stays clear of obstacles and walls (obstacle-aware kick direction).
* Contact share becomes a diagnostic, not an objective; keep the collision metrics as hard requirements.
