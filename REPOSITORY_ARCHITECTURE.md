# Repository architecture — F1TENTH Team 7 ball dribbling

**Section 0 is the current architecture (updated 2026-12-11, after EXPERIMENT_LOG E46).** Sections 1–7 are the original audit of commit `b3a06b2`
(before obstacle avoidance), kept for reference; line numbers there refer to that commit.

## 0. Current architecture

### 0.1 Runtimes

All control logic is ROS-free (`ball_control.py`, `push_mpc.py`, `avoid_planner.py`, `kick.py`, `lidar_obstacles.py`).
It runs in three places:

| Runtime | Car | Ball / camera | Obstacles | Entry point |
|---|---|---|---|---|
| **Offline simulator** (development, all benchmarks) | `physics.Car`: kinematic bicycle, servo / speed lags, 0.1 s latency | `physics.ball_step` + `Camera` | true obstacles; perception `ideal` (`episode.ObstaclePerception`: 4 m, line of sight) or `lidar` (`lidar_obstacles.SimLidarPerception`: ray-cast scan + detector) | `episode.run`, `benchmark.py`, `laps.py` |
| **ROS simulator** | `f1tenth_gym_ros` (dynamic single-track) | `ball_sim_node` | `ball_sim_node` publishes the true obstacles (`~/obstacles`); the gym scan does NOT contain them | `launch/sim_obstacles.launch.py`, `scripts/run_ros_scenario.sh` |
| **Real car** | VESC + servo, particle filter | RealSense + `ball_detector_node` | `lidar_obstacle_node` (scan vs map) or an obstacle file | `launch/car.launch.py` (REAL_CAR_GUIDE.md) |

### 0.2 Data flow (real car)

```mermaid
flowchart LR
  CAM["RealSense"] --> DET["ball_detector_node\nHSV + depth"]
  SCAN["/scan"] --> LID["lidar_obstacle_node\nscan minus mapped walls\n-> clusters -> tracked circles"]
  MAP["/map"] --> LID
  PF["/pf/pose/odom"] --> LID
  DET -- "/ball/position" --> PN
  LID -- "/lidar_obstacles\n(MarkerArray)" --> PN
  FILE["obstacle_file\n(optional)"] --> PN
  PF --> PN
  MAP --> PN
  VESC["/odom speed"] --> PN
  subgraph PN["ball_push_node -> BallPusher.update() @ 20 Hz"]
    direction TB
    TRK["BallTracker (KF)"] --> MODE{"mode"}
    PLAN["AvoidPlanner (every 0.25 s)\nFrenet DP + QP ball path\naround obstacles / walls"] --> MODE
    MODE -- PUSH --> MPC["TrackingMPC\nfootprint discs vs obstacles + walls,\nball-hold limits"]
    MODE -- "APPROACH / CHASE / SEARCH" --> STAN["Stanley + staging curve"]
    MODE -- REVERSE --> REV["back up (unstick)"]
    MODE -- "KICK (kick_mode, sim only)" --> KICK["planned release, shadow + re-seat\n(kick.py plan_release)"]
    MPC & STAN --> SAF["safety filter\n(hard stop / speed governor)"]
  end
  SAF -- "/drive" --> CAR["VESC"]
```

### 0.3 Controller layers (`ball_control.BallPusher`)

1. **Estimation**: `BallTracker` (contact-aware Kalman filter, camera-latency rewind) and `ActuatorModel` (pose
   prediction over the command delay).
2. **Ball-path planning** (`avoid_planner.AvoidPlanner`, `obstacle_mode`):
   - a Frenet grid search (DP) over lateral offsets, with footprint-wall checks and obstacle intervals;
   - QP smoothing with a curvature cap (speed-dependent with `avoid_kappa_speed`);
   - "tight" and "blocked" fallbacks;
   - output: `PathRef` with the ball-hold speed profile.
3. **Mode logic**:
   - PUSH (ball held) → MPC;
   - APPROACH / CHASE / SEARCH → Stanley and staging curves (re-acquire a free ball);
   - BLOCKED → controlled stop;
   - REVERSE → `unstick_*`;
   - KICK → `kick_*` (off by default; simulation only). The hybrid dribble / kick layer (`kick.py` + `BallPusher._kick_*`):
     before a corner it compares J_dribble (held-ball profile) with J_kick (run-up + the released ball rolled forward
     with walls / obstacles + the car's catch); with the E46 options (preset `simhybrid`) the planner chooses release
     point and speed, judges every release sample at its catch (expected time with a failure penalty), and the car
     releases on a straight launch line, shadows the free ball (APPROACH) and re-seats it before the next curve.
     HYBRID_KICK_DESIGN.md, EXPERIMENT_LOG E17-E19, E25, E32-E35, E46.
4. **MPC** (`push_mpc.TrackingMPC`, Clarabel):
   - horizon 2 s, steps of 0.1 s;
   - footprint-disc clearance to the 3 nearest obstacles and the walls (soft, slack-penalised);
   - ball-hold deceleration and yaw-rate limits;
   - speed-lag compensation (`mpc_lag_comp`);
   - optional trailer reference (`mpc_ref_trailer`, E45) and, for a planned kick, free braking after the predicted
     release step (`TrackingMPC.free_from`, E46).
5. **Safety filter**: checks the MPC's predicted footprint, with a hard stop on a real predicted penetration
   (`safety_speed_aware`). In the Stanley modes, a speed governor plus a margin floor.

### 0.4 Files added by the obstacle / speed / kick / LiDAR work (`ball_dribble/ball_dribble/`)

| File | Role |
|---|---|
| `obstacles.py` | circle / box obstacles (static or patrolling), SDF and gradient, footprint discs, exact car-outline clearance, ball–obstacle contact |
| `avoid_planner.py` | the ball-path planner above |
| `kick.py` | released-ball roll prediction (walls, obstacles, target; `predict_roll_batch` for many samples), `kick_decision` (eligibility at the rest point, or at the catch with the E46 options, expected cost), `plan_release` (run-up incl. a chosen release speed, J_dribble vs J_kick) |
| `ball_vision.py`, `ball_detector_node.py` | HSV + depth ball detector (real camera) |
| `ball_sim_node.py`, `ball_viz_node.py` | ROS simulator ball / camera, Foxglove scene |
| `lidar_obstacles.py` | ROS-free LiDAR obstacle detector + simulated scan (`simulate_scan`, `SimLidarPerception`) |
| `lidar_obstacle_node.py` | ROS wrapper → `/lidar_obstacles` |
| `ros_obstacles.py` | obstacle file loading, MarkerArray ↔ Obstacle, `ObstacleTracker` |
| `scenarios.py` | seeded scenarios (levels 0–5, 11 families), maps (`levine2nd`, `levineclosed`), feasibility checks |
| `laps.py` | lap scenarios on the closed loop (`<map>_lap<long>x<short>_s<seed>`) |
| `episode.py` | instrumented offline runner (metrics, traces, `perception='lidar'`) |
| `benchmark.py` | parallel benchmark CLI; presets `improved` (0.5 m/s), `fast`, `lap`, and simulation-only presets at the car's limits `simfast` / `simkick` / `simmax` / `simmaxkick` / `simhybrid` (E46: the kicking controller that pays) |
| `report.py`, `plotting.py` | tables, comparisons, figures |

Scripts (`scripts/`):
- calibration / identification: `calibrate_ball.py`, `calibrate_wall.py`, `identify_actuators.py`, `camera_pitch_study.py`,
  `ball_detect_tune.py`;
- maps and paths: `close_levine_map.py`, `setup_levine2nd.py`, `setup_racetracks.py` (f1tenth_racetracks),
  `setup_trajopt_maps.py` (SpatialTrajoptRacing), `make_ball_path.py`, `make_car_path.py`, `map_with_obstacles.py`,
  `make_wall_scenarios.py`;
- real-car data: `bag_to_run.py`, `replay_controller.py`, `replay_detector.py`, `replay_lidar_bag.py`,
  `eval_detector_bags.py`, `edge_tracks_bags.py`;
- simulation diagnostics: `sim_car_config.py` (the car's yaml stack in the offline sim), `diag_car_episode.py`,
  `diag_benchmark_episode.py`, `profile_tick.py`, `check_ball_visibility.py`;
- kicking: `kick_potential.py` (planning-model potential per corner), `kick_bench.py` (corner bench, predicted vs
  measured saving), `make_kick_video.py` (kick vs dribble-ghost clips);
- clips: `make_video.py`, `make_football_video.py`; scored ROS runs: `run_ros_scenario.sh`, `ros_episode_monitor.py`.

Configs (`config/`, real car: `car.launch.py` loads `ball.yaml`, + `car_obstacles.yaml` with `obstacles:=true`, + the
`params:=` file last):
- `ball.yaml`: real car base settings (V notch, measured camera / actuators); `car.yaml` is an older variant no launch
  file loads;
- `car_obstacles.yaml`: obstacle mode at 0.5 m/s, the final car configuration (incl. the former `car_notch.yaml`);
- `car_lap.yaml` (0.8 m/s laps), `car_fast.yaml`, `car_fastest.yaml` (higher speeds); `car_notch.yaml` (kept, now
  redundant), `car_wheelbase_033.yaml` (comparison only), `ball_vnarrow.yaml` (narrow-V pusher);
- `sim*.yaml`, `gym_levine2nd.yaml`, `sim_obstacles_levine2nd.yaml`: ROS simulator; `obstacles_example.yaml`.
- No kick option is in any car yaml.

Tests:
- `test/` (pytest, 83 tests; `test_e46_kick.py` covers the E46 kick options);
- `test/mock_ros_test.py`: stub-ROS wiring test;
- `test/ros_lidar_node_smoke.py`, `test/ros_detector_smoke.py`: real ROS 2.

### 0.5 Defaults

With `obstacle_mode=false` (the default), `BallPusher` behaves exactly like the original controller. Every addition is
an opt-in `Config` field (= ROS parameter), documented in PARAMETER_TUNING_GUIDE.md §G.


## 1. What the repository is

One ROS 2 (Jazzy) `ament_python` package, `ball_dribble/`. A car with a passive 3D-printed "scoop" on its front bumper pushes a
6.6 cm tennis ball along a predefined closed **ball path** around a corridor loop. It never steers the ball with anything except
the car body: the scoop's back wall pushes the ball forward and its side walls push it sideways. Nothing can pull the ball back.

The control logic is ROS-free (`ball_control.py`, `push_mpc.py`, `physics.py`). It is shared by three runtimes:

| Runtime | Car dynamics | Ball | Ball sensing | Entry point |
|---|---|---|---|---|
| Standalone Python sim | `physics.Car` (kinematic bicycle + servo/speed lags + 0.1 s latency) | `physics.ball_step` | `physics.Camera` (D435-like model) | `sim.run()`, `scripts/experiments.py`, `test/test_core.py` |
| ROS sim | `f1tenth_gym` ST dynamic single-track model, 100 Hz, via `f1tenth_gym_ros/gym_bridge.py` | `ball_sim_node` (same `ball_step`) | `ball_sim_node` (same `Camera`) | `launch/sim_levine2nd.launch.py`, `launch/sim.launch.py` |
| Real car | VESC + servo | real ball | `ball_detector_node` (RealSense D435i, HSV + depth) | `launch/car.launch.py` |

Before this work there were **no obstacles anywhere** in the system. The only things to avoid were the map walls.

## 2. Architecture diagram

```mermaid
flowchart LR
  subgraph Sensing
    PF["/pf/pose/odom (particle filter, LiDAR pose)\nor /ego_racecar/odom (gym, rear axle)"]
    VESC["/odom (VESC speed)"]
    CAM["RealSense D435i"] --> DET["ball_detector_node\nHSV mask, blob, depth median\n-> ball centre in car frame"]
    SIMB["ball_sim_node\nball_step + Camera model"]
    MAP["/map OccupancyGrid"]
  end
  DET -- "/ball/position\nPointStamped, frame rear_axle,\nstamp = image time" --> NODE
  SIMB -- "/ball/position" --> NODE
  PF --> NODE
  VESC --> NODE
  MAP -- "MapWalls (distance field)" --> NODE
  subgraph NODE["ball_push_node (ROS shell)"]
    direction TB
    BP["BallPusher.update() @ 20 Hz"]
    BT["BallTracker\nworld-frame KF, contact-aware\nprediction, latency rewind"]
    ACT["ActuatorModel\ncommand-history pose\nprediction over 0.18 s"]
    SM{"mode =\nSEARCH / PUSH /\nAPPROACH / CHASE"}
    MPC["TrackingMPC (push_mpc.py)\nLTV-QP, CVXPY+OSQP"]
    ST["Stanley (path / line / Hermite)"]
    PR["PathRef\nball path + ball-hold\nspeed profile"]
    BP --> BT --> SM
    BP --> ACT --> SM
    PR --> SM
    SM -- PUSH, push_controller=mpc --> MPC
    SM -- other modes / stanley --> ST
    MPC & ST --> SLEW["speed slew (ball-hold\ndecel budget) + steer\nrate limit"]
  end
  SLEW -- "/drive AckermannDriveStamped" --> CAR["VESC / gym_bridge"]
  CAR -- "car pose" --> SIMB
```

Standalone sim (`sim.run`) replaces every ROS box with direct calls: physics at 500 Hz (`dt=0.002`), controller at 20 Hz,
camera at 30 Hz with 70 ms latency, pose with 30 ms latency and Gaussian noise.

## 3. Answers to the audit questions

### 3.1 Vehicle state (position, velocity, orientation, steering)
* **Frame**: everything in the controller is about the **rear axle**, x forward, y left (`physics.py:3`, `ball_control.py:16`).
  `ball_push_node.odom_callback` (`ball_push_node.py:120`) converts the particle filter's LiDAR pose to the rear axle with
  `lidar_offset_x = 0.27 m`; the gym bridge already publishes the rear axle (`gym_bridge.py:587`, base_link = rear axle,
  CoG `lr = 0.17145 m` ahead).
* **State used by the controller**: pose `(x, y, yaw)`, scalar speed `v`, yaw rate (finite-differenced and low-passed from
  successive poses in the node, `ball_push_node.py:142`). Steering is **not measured**: it is reconstructed from the command
  history by `ActuatorModel` (`ball_control.py:94`) which models `cmd_delay = 0.10 s`, first-order servo `steer_tau = 0.08 s`
  and speed loop `speed_tau = 0.25 s`, and predicts the pose `lead = 0.18 s` ahead. This prediction is the MPC initial state.
* **Sim car** (`physics.Car`, `physics.py:198`): kinematic bicycle, `wheelbase 0.46`, servo lag + 4 rad/s rate limit,
  speed lag clipped to +4 / −2 m/s², commands applied after `cmd_latency 0.10 s`. No tyre slip.
* **Gym car**: f1tenth ST dynamic model with tyres (`mu 1.0489`, `C_Sf 4.718`, `C_Sr 5.4562`, `m 3.74`, `I 0.04712`,
  `lf 0.15875`, `lr 0.17145` → wheelbase 0.3302, steering velocity ±3.2 rad/s). That is why `config/sim*.yaml` set
  `wheelbase: 0.3302` for the controller.

### 3.2 Ball state
* **Truth** (sim and `ball_sim_node`): world position `p` and velocity `v` (2-D). `BallParams` (`physics.py:93`): radius
  0.033 m, constant rolling deceleration `roll_decel 0.35 m/s²`, restitution 0.35 vs scoop and 0.45 vs walls above 0.25 m/s
  (inelastic below), stops below 0.015 m/s. No spin, no mass, no friction cone: a point-mass disc with Coulomb-like constant
  deceleration.
* **Estimate** (`BallTracker`, `ball_control.py:271`): 4-state world-frame Kalman filter `[px, py, vx, vy]`. Its process
  model is **the same `ball_step` physics including the scoop contact**, driven by the interpolated car pose history, so a
  ball in the camera blind zone keeps riding with the car. It rewinds to snapshots for delayed images (camera latency),
  gates outliers (Mahalanobis 25) and re-acquires when 8 rejected images agree with each other.

### 3.3 Ball detection / estimation
* Real: `ball_detector_node.py` — HSV threshold, morphological cleanup, largest compact blob, median depth of the blob centre,
  centre = surface depth + radius, pinhole back-projection, fixed camera mount transform to the rear-axle frame
  (`cam_x/y/z`, `cam_pitch_deg`). Publishes `/ball/position` stamped with the image time.
* Sim: `physics.Camera.sense` — field of view ±43.5°, blind zone `< 0.28 m`, range 4 m, `p_detect 0.97`, range/bearing
  noise, wall occlusion (line-of-sight test against the distance field), 30 Hz, 70 ms latency.
* With the default channel scoop the ball sits 0.508 m ahead of the rear axle; the sim camera at 0.15 m sees it at 0.36 m,
  just outside its 0.28 m blind zone. With the real-car profile (`ball.yaml`: `scoop_apex_x 0.507`, `cam_x 0.29`) the held
  ball centre is ~0.25 m ahead of the lens — inside the sim model's blind zone, close to the detector's `min_depth 0.18 m`.
  While the ball is unseen, contact is tracked purely by the tracker's contact-aware prediction.

### 3.4 How contact with the ball is maintained
There is **no closed-loop contact force or gap control**. Contact is maintained by three mechanisms:
1. **Geometry**: the `channel` scoop (`physics.make_scoop`, `physics.py:42`) is a funnel into a 0.10 m wide channel with a flat
   back wall, so lateral pushes are rigid within ±1.7 cm of play.
2. **Speed profile** (`PathRef._profile`, `ball_control.py:197`): the ball only slows by rolling resistance, so the scoop
   point must never decelerate faster than that. With yaw rate `w` the scoop point at `x_b` ahead of the rear axle has an extra
   backward acceleration `w² x_b`, giving the constraint `decel + w² x_b ≤ hold_margin · roll_decel` (0.2625 m/s² by default).
   Forward/backward passes enforce it along the path.
3. **Slew limit in PUSH** (`ball_control.py:534`): the speed command may only fall at the remaining budget
   `budget − (v κ_rear)² x_b`.

"Held" = predicted ball inside a box in front of the scoop or touching within the last 0.25 s (`ball_control.py:516`).

### 3.5 How the dribbling trajectory is generated
Offline. `scripts/setup_levine2nd.py` cleans the Levine map, finds a contour through the corridor, and solves a QP (CVXPY +
Clarabel) for the most centred closed path with curvature below `kcap` (0.5 1/m) and `clearance` (0.25 m) to walls.
Output CSV columns `x, y, yaw, curvature, wall_distance` at 5 cm spacing. Online, nothing is replanned: `PathRef` only
smooths curvature (9-point box filter) and computes the speed profile.

### 3.6 How the MPC predicts vehicle and ball motion
`push_mpc.TrackingMPC` (`push_mpc.py:80`) predicts **only the car**. State `X = [x, y, v, yaw]` of the rear axle, control
`U = [accel, steer]`, midpoint-discretised kinematic bicycle, linearised by central differences around a rollout of the
previous plan (shifted one step) — an LTV MPC solved once per tick (no SQP iterations). The ball is not a state. It enters
only through:
* the **reference**: `push_reference` (`push_mpc.py:31`) converts the ball path into a rear-axle path using the steady-turn
  geometry (`rear_yaw = ball_yaw − atan(x_b κ_rear)`);
* a **lateral term** `q_ball_lateral · (nᵀ p − (nᵀ p_ref + clip(y_ball_car, ±0.06)))²` that shifts the whole rear-axle
  reference sideways by the ball's current lateral offset in the scoop.

The ball-hold deceleration limit is **not** in the MPC: the MPC may plan braking at `max_brake = 0.55 m/s²`, which is then
overridden by the external slew to ≤ 0.26 m/s². The plan the MPC warm-starts from is therefore not the one executed.

### 3.7 How the optimisation problem is built
CVXPY problem built once with `Parameter`s (DPP-compliant: `A_k, B_k, C_k`, initial state, reference, normals). Cost:
`q_xy‖Δp‖² + q_yaw‖Δψ‖² + q_speed‖Δv‖² + q_ball_lateral‖lat‖² + r_accel‖a‖² + r_steer‖δ‖² + rd_steer‖Δδ‖²`, equal weights over the
horizon, **no terminal cost**. Constraints: `0 ≤ v ≤ 0.5`, `−0.55 ≤ a ≤ 0.45`, `|δ| ≤ 0.4189`, `|Δδ| ≤ 2.0·dt` (including
from the last command). OSQP, `eps 1e-3`, `max_iter 2500`, `warm_start=False`. Horizon = 1 s rounded to the control period
(20 × 0.05 s). Output: `v_cmd = v0 + dt·a0`, `steer = δ0`. A failed solve raises; the ROS node publishes zero speed/steer.

### 3.8 How commands reach the vehicle
`BallPusher.update` returns `(v_cmd, steer_cmd)`; `ball_push_node.control_callback` (20 Hz timer) publishes
`AckermannDriveStamped` on `/drive` (speed clipped to `[0, max_speed]`, steering to float32-safe `±max_steer`). On any
controller exception, stale pose (> 0.5 s) or `enable:=false` it publishes zero.

### 3.9 How the simulation works
* `sim.run` (`sim.py:19`): one loop at `dt = 0.002 s`. Controller every 50 ms on a 30 ms-old noisy pose; camera every
  1/30 s into a 70 ms latency queue; optional ball "knocks"; `Car.step`; `ball_step` against scoop and walls. Metrics every
  5 steps: wall-clearance of a sampled car outline (`footprint_points`), ball–wall hits, ball lateral deviation, lap
  progress along the path, contact time, loss events (> 0.3 s without touch), recoveries. Stops after one lap.
* `ball_sim_node`: steps the ball on each gym odom message (capped at `max_odom_gap`), publishes simulated detections.
* Map walls everywhere are a smoothed Euclidean distance field (`track.Track`, `mapwalls.MapWalls`) with `dist()`/`grad()`.

### 3.10 How obstacles and maps are represented
* Maps: `maps/levine_2nd.{png,yaml}` (cleaned SLAM map, 0.05 m/px) and `paths/race2_track.npz` (race2 free-space mask
  rebuilt from a picture because the original `.pgm` was corrupt, `track.py:3`).
* Obstacles: **none.** The only "obstacles" are walls via the distance field. The controller only uses walls for the
  approach planner (`BallPusher._plan_stage`), which checks a single point (the scoop apex) along a Hermite curve against
  `stage_clear = 0.05 m`. PUSH and CHASE are wall-blind — they rely on the offline path being clear.

## 4. Important files and functions

| File | Key items | Role |
|---|---|---|
| `ball_dribble/ball_control.py` | `Config`, `ActuatorModel`, `PathRef`, `BallTracker`, `BallPusher.update`, `_plan_stage` | Whole controller and estimator, ROS-free |
| `ball_dribble/push_mpc.py` | `MPCConfig`, `push_reference`, `bicycle_step`, `linearize`, `TrackingMPC.solve` | PUSH-mode LTV MPC |
| `ball_dribble/physics.py` | `make_scoop`, `rider_x`, `ball_step`, `car_velocity_field`, `Car`, `Camera`, `footprint_points`, `wall_clearance` | Shared physics for sim, tracker and ball_sim_node |
| `ball_dribble/sim.py` | `run`, `report` | Standalone closed-loop sim + metrics |
| `ball_dribble/track.py`, `mapwalls.py` | `Track.from_map_yaml`, `MapWalls` | Wall distance fields from map files / `/map` |
| `ball_dribble/ball_push_node.py` | `BallPushNode` | ROS shell: params = every `Config` field + topics |
| `ball_dribble/ball_sim_node.py` | `BallSimNode` | Simulated ball + camera for f1tenth_gym_ros |
| `ball_dribble/ball_detector_node.py` | `make_mask`, `find_ball`, `surface_depth`, `camera_to_car` | Real D435i ball detector |
| `ball_dribble/ball_viz_node.py` | | Enlarged ball + path markers for Foxglove |
| `scripts/setup_levine2nd.py` | `centered_path` | Builds Levine map/path/configs (needs an external `.pgm`) |
| `scripts/experiments.py` | `GROUPS` | Robustness sweeps (floor, sensing, actuation, disturbances) |
| `scripts/calibrate_ball.py` | `fit` | Fits rolling deceleration from recorded rolls |
| `test/` | `test_core`, `test_push_mpc`, `test_sim_node`, `mock_ros_test` | Offline tests, stub-ROS wiring test |

## 5. Component status (verified)

| Component | Status | Evidence |
|---|---|---|
| Standalone sim, Stanley PUSH | **Functional** | race2 lap 25.1 s, 91 % contact, 0 hits (seed 1, `max_speed 2.5`) |
| Standalone sim, MPC PUSH | **Functional, slow** | race2 lap 64.3 s, 97 % contact; MPC caps PUSH at 0.5 m/s whatever `max_speed` says |
| Unit tests | **Pass** | `pytest test/` 6/6, `mock_ros_test.py` PASSED |
| ROS sim launch | Present, built (symlink install) | Not part of the offline tests |
| Real-car detector | Experimental | `cam_pitch_deg 30.0 # GUESS` in `ball.yaml`; README still says "never run on hardware" while YAML comments cite measurements |
| Obstacle handling | **Missing** | No obstacle data type, topic, cost or constraint anywhere |
| Target / goal | **Missing** | Only endless laps of a closed path |
| `scripts/make_ball_path.py build()` | **Broken** | `from centerline import …` raises `ModuleNotFoundError` (module is `ball_dribble.centerline`) |
| `scripts/setup_levine2nd.py` | Not reproducible from this repo | Needs `levine_2nd_new.pgm` from another repo and `~/sim_ws/.../sim.yaml` |
| `track.build()`, `centerline.py __main__` | Not reproducible | Need `centerline.png` / `raceline.csv` not in the repo |
| `config/car.yaml` | Unused | No launch file loads it (`car.launch.py` loads `ball.yaml`) |
| `config/gym_levine2nd.yaml` `map_path` | Hard-coded `/home/truares/...` | Harmless: overridden by the launch file's `map_path` argument |

## 6. Issues found during the audit

1. **Speed floor above the cap.** `Config.v_min = 0.6` is applied after `max_speed`, so with `max_speed 0.5` the whole
   profile is 0.6 m/s (`ball_control.py:211`). The MPC then clips to its own 0.5. Harmless today, but the profile no longer
   encodes the corner limits at low `max_speed`.
2. **MPC and the ball-hold budget disagree.** MPC plans braking up to 0.55 m/s², the executed slew allows ~0.26 m/s².
3. **Ball not in the MPC.** No ball state, no contact constraint, no ball clearance. Fine for an empty corridor, not for
   obstacles.
4. **Short horizon.** 1 s at ≤ 0.5 m/s = 0.5 m preview. Dodging a 0.3 m obstacle with a held ball needs ≈ 1.5–2 m of
   preview because curvature is limited by both steering (R_min 1.03 m at L 0.46) and ball hold (`|w| ≤ 0.72 rad/s`).
5. **Solver exceptions crash `sim.run`.** The ROS node catches them and stops; the standalone sim does not, so a single
   infeasible QP aborts an experiment.
6. **Collision checks are wall-only and outline-sampled** (`footprint_points`, 4 cm spacing). Good enough for walls.
7. **`reverse_count` is a constant 0** in `sim.run` results.

## 7. Where the new work plugs in

The architecture is modular enough to extend without replacing it:
* Anything with `dist(x, y)` / `grad(x, y)` works as "walls" for `ball_step`, `Camera.sense`, `wall_clearance` and
  `_plan_stage`. A composite map + obstacle field therefore makes the ball bounce off obstacles, the camera occluded by
  them, and the approach planner avoid them, with no change to those functions.
* `PathRef` is the single reference for PUSH, APPROACH, CHASE and SEARCH. Replacing it with an obstacle-avoiding path moves
  every mode around obstacles at once.
* `TrackingMPC` is parameterised (DPP), so extra constraints can be added as `Parameter`s without recompiling per tick.

See `FINAL_ENGINEERING_REPORT.md` for what was built on top of this.
