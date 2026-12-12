# Parameter tuning guide — obstacle-aware ball dribbling

Which physical, dynamic and optimisation parameters decide whether the car keeps the ball, where each one lives, what its
value is, how to measure or tune it, and how much it matters.

**Source column:**
* **M?** — the repo's comments say it was measured on the physical car. I have not verified these measurements myself.
* **S** — assumed by a simulator (standalone `physics.py` or `f1tenth_gym`). Not a real-world value.
* **T** — a controller tuning choice.
* **P** — a placeholder or guess (marked so in the repo).
* **—** — missing: no such parameter exists in the code.
* **N** — new in this work (see §G and `FINAL_ENGINEERING_REPORT.md`).

Paths are relative to `ball_dribble/`. "Sim car" = `physics.CarParams`, "gym" = `f1tenth_gym` `F1TENTH_VEHICLE_PARAMETERS`.

## ★ Real car: what to tune, in order of importance (start here)

How to run everything: `REAL_CAR_GUIDE.md`. Every controller parameter is a ROS parameter of `ball_push_node`
(`config/ball.yaml`, then `config/car_obstacles.yaml` with `obstacles:=true`). Detector parameters belong to
`ball_detector_node` (`config/ball.yaml`) and `lidar_obstacle_node`.

Work through the tiers in order. Each tier assumes the one before it is right; a wrong Tier 1 value makes tuning
anything below it pointless.

### Tier 1: measure before the first autonomous run (wrong = ball lost or car in the wrong place)

| # | What | Parameter(s) | Now | How to get it |
|---|---|---|---|---|
| 1 | **Localisation**: particle-filter pose of the LiDAR, and the LiDAR position on the car | PF tuning; `lidar_offset_x` (**0.275, measured** to the middle of the LiDAR), `odom_is_laser_pose` (true) | offset measured | Drive slowly by hand; the PF pose must not jump. Every obstacle and path position depends on it. Measure the LiDAR → rear-axle distance with a tape measure. |
| 2 | **Camera mount**: position and tilt of the RealSense relative to the rear axle | `cam_x` 0.295, `cam_y` 0.035 (left), `cam_z` **0.187**, `cam_pitch_deg` **15.4**, `cam_roll_deg` **0.9**, `auto_floor` true | x / y measured with a tape (owner 2026-12-01); pitch / roll / height **measured by the node itself** from floor fits on the car (E37, 2026-12-09; the nominal 19° mount is really ~15.5°) | `auto_floor: true` fits the floor plane every 5th frame and logs `floor fit: pitch .. roll .. height ..` every 5 s: copy those values into the config when they differ by > 1° / 1 cm. Check: ball at known spots (0.5 / 1 / 2 m ahead, ±0.3 m sideways), `/ball/position` within ~2 cm. One degree of pitch ≈ 2–3 cm of error at 1 m. |
| 3 | **Ball detection** | `detector: robust` (Lab colour + circle fit + 3-D height check, E37), `image_qos: reliable`, `image_queue` 2; HSV `h_min/h_max/s_min/v_min` only for the old `core` / `blob` detectors | robust: 0 detections off the ball on the camera bags | View `/ball_detector_node/debug_image` under the real lighting; the node logs `input colour / depth / pairs Hz` and `ball found in n/m frames` every 5 s (pairs should be 24–29 Hz on the Jetson; best-effort QoS lost half the frames). |
| 4 | **The pusher and where the ball sits in it** | `scoop_kind: notch`, `scoop_apex_x` **0.50** (E39: the real pusher is a V notch, not the simulator's channel: wedge tips at x 0.603 / y ±0.066, faces 33° to the car axis) | measured from the camera bags | A seated ball sits at x ≈ 0.561, y 0.000 (bags: 0.560). Check with the ball resting in the notch: `/ball/position` x ≈ 0.56. The V holds the ball sideways only while it is pressed in, which is why the held-ball limits below (`profile_lat_tan`, `mpc_yaw_rate_max`) exist. |
| 5 | **Ball rolling deceleration**: the single most important physics number | `ball_roll_decel` (**0.15** = 0.8 × measured median 0.187) | measured | `scripts/calibrate_ball.py` (REAL_CAR_GUIDE §4). Set it to ~0.8 × the measured median. It decides how hard the car may brake and turn with the ball, so it sets every safe speed. |
| 6 | **Command latency and actuator lags** | `cmd_delay` 0.06, `speed_tau` 0.19 (measured 2026-11-30), `steer_tau` 0.08 (default: the steering fit was invalid) | measured / default | `scripts/identify_actuators.py record` (REAL_CAR_GUIDE §5c): hold the deadman, it sends speed / steering steps and fits all three. `speed_tau` matters most for `mpc_lag_comp` (FAST preset). |
| 7 | **Steering calibration / effective wheelbase** | VESC servo offset and gain; `wheelbase` **0.47 = effective** (physical 0.33) | heading vs commanded steering on the 12-09 bags: 0.47–0.54 m effective at 0.5–1.0 m/s (E39, E40); 1 s heading error rms 0.05 rad with 0.47, 0.08–0.11 with 0.33 | The wheels turn only ~0.7× the commanded angle (24° lock → ~16°): `wheelbase` 0.47 makes the controller plan the turns the car really makes. If the VESC servo gain / limits (`steering_angle_to_servo_gain`) are corrected so the wheels reach the commanded angle, go back to 0.33 (`params:=car_wheelbase_033.yaml`). Small commands are followed at only ~0.42 (servo deadzone). |

### Tier 2: before obstacles (wrong = collisions or needless stops)

| # | What | Parameter(s) | Now | Guidance |
|---|---|---|---|---|
| 8 | **Real braking**: the car brakes weakly (median ~0.9 m/s² measured) | `safety_hard_brake` (1.5, FAST preset), `chase_brake` (1.0) | assumed | Set `safety_hard_brake` to the measured braking deceleration (≈ 0.9). Too high, and the emergency stop starts too late. |
| 9 | **Obstacle margins** | `avoid_margin` (0.05), `mpc_obs_margin` (0.03); **with LiDAR detection: 0.02 / 0.01** | sim-tuned | Larger = safer but more "blocked" stops. With the LiDAR, its circles already add ~8 cm, so use the smaller pair. |
| 10 | **LiDAR detector** | `wall_reject` 0.12 + `wall_reject_per_m` 0.02, `max_range` 8.0, `min_width` 0.10, `ball_exclude` 0.25, `ball_track_clear` 0.12, `move_tol` 0 (off), `max_track_radius` 0.5, `confirm` 3, `forget` 15, **`moving_zone_scans` 0, `large_reseed` true** (E40: obstacles no longer vanish up close), `clear_scans` 3, `stale_time` 20 (`config/ball.yaml` = `lidar_obstacles.CAR_DETECTOR`; class defaults = the old sim values) | first real test 2026-12-01 → E28 | The real LiDAR sees the ball, and pose/timing errors put wall points off the walls. `min_width` must stay below your smallest obstacle's width and above the ball's 6.7 cm. Check with the node's log (`wall residual`, `obstacles`) and `/lidar_obstacle_node/points` while pushing the car by hand (REAL_CAR_GUIDE §5e). Obstacles must cross the scan plane. |
| 11 | **Controller timing on the car's computer** | `control_period` 0.05; MPC `mpc_dt` 0.1 / `mpc_horizon_s` 2.0 | sim | The MPC + planner must finish well inside 50 ms; check the `/drive` rate (`ros2 topic hz /drive` ≈ 20 Hz). In the ROS simulator on this PC it was only ~10 Hz. If it's slow: `mpc_horizon_s` 1.5, or `control_period` 0.08. |
| 12 | **Safety margin to the ball limits** | `hold_margin` (0.75) | tuning | Fraction of the measured rolling deceleration the car may use for braking and turning. Lower = gentler and safer, but slower. |
| 13 | **Unstick (reverse) manoeuvre** | `unstick_time` 2.0, `unstick_dist` 0.7, `unstick_speed` 0.3; ball_push_node `allow_reverse` (true) | sim-tuned | The car backs up 0.7 m when wedged. Before 2026-12-02 the ROS node clipped the reverse speed to 0, so on the car it stood still and only turned its wheels. Keep the space behind it clear; set `unstick_time` 0 or `allow_reverse: false` to disable. |
| 10b | **Widest obstacle the LiDAR reports** | `max_size` (cluster), `max_track_radius` (lidar_obstacle_node) | 0.8 m, 0.5 m (code defaults, not in ball.yaml) | Anything wider is treated as an unmapped wall / a person and never reported: a box across the corridor is invisible and the car drives into it (E42 §3: 5 of 7 static collisions in the suite). Raise to 2.0 / 1.0 only for wide obstacles, and check for phantoms on the walls (E28). |

### Tier 2b: keeping the ball in the V notch (real-car rounds E39-E40, E44; all opt-in `Config` fields, set in `config/ball.yaml` / the car yamls)

The simulator defaults are the old channel scoop's; the car gets these from `config/ball.yaml`. Each was found on a
real-car bag and checked by replaying the recorded inputs through the current controller (`scripts/replay_controller.py`).

| What | Parameter(s) | Car value (default) | Why / evidence |
|---|---|---|---|
| Held = inside the notch only | `held_box_only`, `held_x_ahead`, `held_half_width`, `held_keep_x_ahead`, `held_keep_half_width` | true, 0.09, 0.03, 0.13, 0.045 (false, 0.25, 0.20, 0, 0) | E39: the 0.25 m x ±0.20 m box called a ball beside or ahead of the notch "held", so PUSH drove along the path past it. Keep values are the hysteresis once in PUSH. |
| The camera's view of a seated ball wins | `seat_from_camera` | 0.25 s (0 = off) | E40: particle-filter heading noise (3-13° per update in corners) slid the map-frame estimate out of the held box while the camera saw the ball seated: PUSH while seated 62-96 % -> 92-100 % in the replay, no new false holds. |
| Held-ball yaw-rate limit | `mpc_yaw_rate_max` | 0.30 rad/s (0 = from the hold budget) | E39: at 0.28-0.49 rad/s the ball rode up a wedge and left the notch (start of PUSH, evasive steering). |
| Corner speed floor | `v_min` | 0.3 m/s (0.6) | E40: the 0.6 floor overrode the yaw limit in tight corners (planned 0.33-0.39 rad/s); with 0.3 the plan stays <= 0.27 rad/s. |
| Lateral hold of the V | `profile_lat_tan` | 0.64 = tan 33° (0 = off) | E40 §7: the V holds the ball sideways only while it is pressed in, so the profile charges tan(a) v² κ to the braking budget: sim car_fast empty lap 2 losses -> 0. |
| Reachable final approach | `approach_max_angle`, `approach_reachable` | 0.35 rad, true (0, false) | E39: a 45° push line the car could not reach made it drive past the ball. |
| Re-seat no faster than PUSH may go | `approach_hold_speed` | true (false) | E44: a ball slipping out of the notch at speed made APPROACH chase it at ball speed + closing speed (0.5 -> 1.0 m/s) just before a corner; PUSH then could not brake with the ball held (3 car losses). Caps the final approach at the held-ball profile. |
| Slow down near obstacles | `obs_zone_speed`, `obs_zone_dist`, `plan_rejoin`, `mpc_lag_comp` (car_obstacles.yaml); `obs_zone_brake` (car_fast / car_fastest) | 0.3 m/s, 3.0 m, 0.10 m, true; true (0, 3.0, 0, false; false) | E41 sim (obstacle laps 0/6 -> 3/6) and E44 car (pushed at 0.34-0.38 m/s near obstacles, fewer losses). `obs_zone_brake`: above ~0.85 m/s the held ball cannot brake from full speed to 0.3 within 3 m, so the cap ramps down from further out. |
| (not used) MPC sideways-hold charge | `mpc_lat_tan` | 0 (0) | E44: 0.64 cut over-budget steering in the bag replays, but in the car-stack sim car_fast / car_fastest lost the ball in a corner: its hard braking floor reaches 0 in corners planned at the full budget. Only with a corner reserve (`profile_turn_scale` < 1), after sim tests. |
| (sim only, not on the car) PUSH MPC reference from the car's own pose | `mpc_ref_trailer`, `mpc_ref_ease` | false, 0 (false, 0) | E45 §5: the rear-axle reference trails the planned ball path like a trailer towed at the ball, instead of each path point's steady-turn offset (which, after a re-anchored plan, put the first reference points beside the car pointing the other way). Car-stack sim: obstacle laps at 0.5 m/s 4/7 -> 7/7, car_fast 2/7 -> 5/7, 115 suite 48 % -> 56 %; empty laps +0-0.8 s. Open-loop replay of the car's corner swings: no change (those involve the MPC wall rows, E45 §6). Untested on the car. |
| (sim only) Soft held-ball braking floor | `mpc_brake_soft` | 0 (0 = hard floor) | E45 §7: lets `mpc_lat_tan` finish the empty laps (car_fast 88.0 s, 0 losses) but obstacle laps are no better and at 0.5 m/s worse (2/7 vs 4/7): `mpc_lat_tan` stays off. |
| Pose jumps carry the ball | `pose_jump_follow`, `ball_rel_now` | 0.05 m, true (0, false) | E39: a 0.37 m PF jump put the held ball "behind the scoop". |
| Motor deadband | `min_drive_speed` | 0.3 m/s (0) | E30: the VESC does not move the car below ~0.2 m/s; the MPC from standstill asked 0.05. |
| Safety filter beside an overlapping track | (code fix, always on) | | E39: a LiDAR track overlapping the car's own footprint froze the car 8 s; the current pose no longer counts as a violation. |

### Tier 3: speed (after Tiers 1–2 work at 0.5 m/s)

| # | What | Parameter(s) | Guidance |
|---|---|---|---|
| 14 | **Speed cap** | `max_speed`, `mpc_max_speed` (default MPC cap 0.5) | Raise both together, 0.5 → 0.8 → 1.0 → 1.5. Above 0.5 m/s use the **FAST settings**: `mpc_lag_comp: true`, `safety_speed_aware: true`, `avoid_kappa_speed: true`, `mpc_max_accel: 1.0`, `mpc_max_brake: 1.0`, `lat_accel_limit: 3.0`, `chase_lat_accel: 3.0`, `chase_speed` ≥ max_speed. |
| 15 | **Look-ahead** | `avoid_window` 7 m, LiDAR `max_range` 8 m | The held-ball stopping distance is v²/(2·0.75·roll_decel): from 1.5 m/s with roll 0.3 that is 5 m. Keep the look-ahead above it plus ~3 m. |
| 16 | **Cornering** | `lat_accel_limit`, `profile_brake_scale` (1.0) | If the ball is lost in corners at speed, lower `hold_margin` first, then `profile_brake_scale` (e.g. 0.8). |
| 17 | **Speed configs** (`params:=` on car.launch.py, loaded last) | `car_obstacles.yaml` 0.5, `car_lap.yaml` 0.8, `car_fast.yaml` 1.0, `car_fastest.yaml` 1.5 | Sim with the car's stack and the V notch (E40 §9), empty lap: 123.4 / 95.0 / **86.8 s with 0 losses** / 79.5 s with 4 losses (3 on straights braking from 1.1-1.4 m/s); 2.0 m/s top 78.7 s, 4 losses. Use car_fast as the fast config; car_fastest only on an empty loop after car_fast works. The corners and the held-ball braking (0.11-0.135 m/s²) limit the lap, not the top speed. |

### Tier 4: optional features

| What | Parameter(s) | Note |
|---|---|---|
| Kicking (simulation only) | `kick_mode` (false), `kick_e_wall_lo/hi` (0.547/0.609, measured min/max), `ball_wall_tangential` 0.598, `kick_margin` 0.5; the E46 set below (§G, "Kicking") | Off by default and in every car yaml. The version that pays in simulation is the preset `simhybrid` (EXPERIMENT_LOG E46: 23/23 F1-track laps, 19 faster by 0.9-6.0 s, none slower); it needs 3-5 m/s and a free-rolling floor. |
| Target stop | `target_x`, `target_y`, `target_radius` | Leave unset to dribble round the loop. |
| Moving obstacles | (IMPROVED preset) | The FAST preset is worse with crossing obstacles (EXPERIMENT_LOG E18). |

**First real run, recommended:**
1. 0.5 m/s, no obstacles, the `IMPROVED` settings (`car.launch.py`): Tiers 1 and 2.
2. Static obstacles with `lidar_obstacles:=true`.
3. Raise the speed with the FAST settings (Tier 3).

## A. Vehicle parameters

| Parameter | Current value | File / location | Units | Source | How to measure | How to tune | Priority |
|---|---|---|---|---|---|---|---|
| Wheelbase (controller) | 0.46 (real-car default), 0.3302 (ROS sim YAMLs) | `ball_control.Config.wheelbase`; `config/sim*.yaml` | m | M? ("effective wheelbase, steering response measured") | Drive constant steer δ at low speed, measure circle radius R; L_eff = R·tan δ. Fit over several δ. | Not tuned; must match the plant. Mismatch biases every MPC prediction and the curvature limit. | **High** |
| Wheelbase (sim car / gym) | 0.46 / 0.3302 (lf 0.15875 + lr 0.17145) | `physics.CarParams.wheelbase`; gym | m | S | — | Match the controller value for nominal runs; perturb for robustness tests. | Medium |
| Body length / width | 0.58 × 0.31 (`BODY_FRONT 0.4551`, `BODY_REAR −0.1249`, `HALF_WIDTH 0.155`) | `physics.py:18`; gym `length/width` | m | S (gym f1tenth defaults) | Tape measure incl. bumpers, LiDAR, wheels | Footprint for collision checks: measure, do not tune. | **High** for obstacles |
| Scoop geometry | channel: apex 0.4751, mouth 0.20 deep, ±0.17 wide; `ball.yaml`: apex 0.507 | `physics.make_scoop`; `Config.scoop_apex_x` | m | M? (`ball.yaml` comment) / S (channel shape) | Tape: rear axle → back wall of the scoop; scoop outline | Measure. It sets `x_b` (ball centre ahead of rear axle), which enters every contact constraint. | **High** |
| Mass | 3.74 | gym only | kg | S | Scale | Not used by the kinematic controller. Matters only in the gym's tyre model. | Low |
| Centre of mass | CoG 0.17145 ahead of the rear axle (`lr`), height `h` 0.074 | gym only | m | S | Corner-weight scales | Not used by the controller. | Low |
| Yaw inertia | 0.04712 | gym only | kg·m² | S | Bifilar pendulum | Not used by the controller. | Low |
| Max steering angle | 0.4189 | `Config.max_steer`, `MPCConfig.max_steer`, gym `s_max` | rad | S (gym default; never confirmed on the car) | Measure wheel angle at full servo command | Use the real value minus a margin. | Medium |
| Max steering rate | sim servo 4.0; controller slew 5.0; MPC 2.0; gym 3.2 | `CarParams.steer_rate`; `Config.steer_rate_limit`; `MPCConfig.max_steer_rate` | rad/s | S / T | Step steer command, log servo feedback or video, fit rate | MPC value ≤ physical. Lower = smoother ball, slower dodge. | Medium |
| Steering servo lag | 0.08 (not yet measured) | `Config.steer_tau`, `CarParams.steer_tau` | s | P ("identify on the car") | Step steer, fit first-order τ | Must match plant. | Medium |
| Max acceleration | sim car 4.0; MPC 0.45; push slew `speed_up` 1.0 | `CarParams.max_accel`; `MPCConfig.max_accel`; `Config.speed_up` | m/s² | S / T | Log VESC speed after a step command | Pushing needs little: ball accelerates with the car. | Low |
| Max braking | sim car 2.0; MPC 0.55; real car "median ~0.9" | `CarParams.max_brake` comment; `MPCConfig.max_brake` | m/s² | M? (comment) / T | Log speed after stop command at several speeds | Physical limit for emergency stops. With the ball held, braking is limited far below this (§C). | **High** for safety |
| Max velocity | `Config.max_speed` 2.5 default, 0.5 in launch YAMLs; MPC cap 0.50 | `Config.max_speed`; `MPCConfig.max_speed` | m/s | T | — | Start low (0.4–0.5) near obstacles; corner speed is set by the ball-hold limit anyway. | **High** |
| Speed-loop lag | 0.19 (measured) | `Config.speed_tau`, `CarParams.speed_tau` | s | P ("identify on the car") | Step speed command, fit τ | Must match plant. | Medium |
| Command latency | 0.06 (measured) | `Config.cmd_delay`, `CarParams.cmd_latency` | s | P ("identify on the car") | Timestamp `/drive` vs. first IMU/odom response | Must match plant; `lead` (0.14 s) ≈ cmd_delay + servo lag. | **High** |
| Tyre friction | 1.0489 | gym `mu` | — | S | Skid-pad / max lateral accel test | Not used by the controller; speeds here (≤ 1 m/s) are far from the tyre limit. | Low |
| Cornering stiffness | C_Sf 4.718, C_Sr 5.4562 | gym | 1/rad | S | Steady-state steer tests | Not used by the kinematic MPC. Irrelevant at dribbling speeds. | Low |

## B. Ball parameters

| Parameter | Current value | File / location | Units | Source | How to measure | How to tune | Priority |
|---|---|---|---|---|---|---|---|
| Radius | 0.033 (controller, sim), 0.0335 (detector) | `Config.ball_radius`, `BallParams.radius`, detector `ball_radius` | m | M? (tennis ball) | Calipers | Measure. | Medium |
| Mass | — **missing** | — | kg | — | Scale (~0.058 kg for a tennis ball) | Not needed by the model: the car is ~65× heavier, contact is kinematic. | Low |
| Moment of inertia | — **missing** | — | kg·m² | — | Hollow-sphere formula 2/3 m r² | Absorbed into `roll_decel`; no spin state. | Low |
| Rolling deceleration | controller 0.35 (default), **0.30 in real-car YAMLs (PLACEHOLDER)**; sim truth 0.35 | `Config.ball_roll_decel`, `BallParams.roll_decel`, `ball_sim_node ball_roll_decel` | m/s² | P | `scripts/calibrate_ball.py` on recorded free rolls; use ≈ 0.8 × median | Measure; then set the controller value slightly below truth for margin (`experiments.py floor` group). | **Highest** |
| Restitution vs scoop / walls | 0.35 / 0.45 above 0.25 m/s | `BallParams.e_scoop`, `e_wall`, `e_speed` | — | S | Drop/roll the ball into the scoop and a wall at known speed, video | Matters for re-acquisition and knocks. | Low |
| Stop speed | 0.015 | `BallParams.stop_speed` | m/s | S | — | Numerical. | Low |
| Ball–floor / ball–scoop friction | — **missing** (no tangential friction; contacts are frictionless) | — | — | — | Incline test | Would matter for spin-off at the funnel; ignored. | Low |
| Ball velocity / acceleration | estimated online by `BallTracker` (process noise `accel_sigma` 0.5) | `ball_control.Config` | m/s, m/s² | T | — | `accel_sigma`, `meas_sigma 0.015`, `gate 25` trade lag against noise. | Medium |
| Ball–vehicle contact geometry | ball centre `x_b` = 0.5081 m ahead of rear axle (channel default), 0.540 (`ball.yaml`), 0.584 (`vnarrow`) | `physics.rider_x` | m | M? / S | Measure seated ball position from rear axle | Every contact constraint and reference conversion scales with `x_b`. | **High** |

## C. Dribbling parameters

| Parameter | Current value | File / location | Units | Source | How to measure | How to tune | Priority |
|---|---|---|---|---|---|---|---|
| Desired ball-to-car distance | implicit: `x_b` (ball against the back wall) | `physics.rider_x` | m | geometry | — | Not a set-point; geometry. | — |
| Desired contact point | back wall of the channel, `y = 0` | `make_scoop('channel')`; MPC lateral term clips ±0.06 | m | T | — | `q_ball_lateral` 28 pulls the car under the ball's lateral offset. | Medium |
| Contact tolerance | "touching" = within 4 mm of the scoop; "held" = touched within 0.25 s or predicted inside `[apex−0.04, apex+0.25] × ±0.20` | `ball_step`; `BallTracker.contact`; `BallPusher.update` | m, s | T | — | Box size decides when PUSH hands over to APPROACH. | Medium |
| Max permissible separation | implicit: leaving the box above → APPROACH | `BallPusher.update` | m | T | — | — | Medium |
| Ball-hold deceleration budget | `hold_margin` 0.75 × `roll_decel` = 0.2625 | `Config.hold_margin`; `PathRef.budget` | m/s² | T | — | Lower = safer contact, slower corners/stops. | **High** |
| Ball-hold yaw-rate limit | √(budget / x_b) = 0.72 at defaults | derived, `PathRef._profile` | rad/s | derived | — | Follows from the two above. | **High** |
| Desired ball velocity | `PathRef.v_ref` (profile) ∧ `max_speed` ∧ MPC 0.5 | `PathRef._profile` | m/s | T | — | Note: `v_min 0.6 > max_speed 0.5` pins the profile at 0.6 (audit issue 1). | **High** |
| Ball tracking error | penalised only via `q_ball_lateral`; speed cut `1/(1+2.5·max(0,|e|−0.05))` in PUSH | `push_mpc`, `ball_control.py:535` | m | T | — | — | Medium |
| Contact-loss threshold (metric) | > 0.3 s without touch, after t > 2 s | `sim.run` | s | T | — | Metric definition only. | Low |
| Lost-ball threshold (controller) | not seen for `lost_time` 1.2 s and not held → SEARCH | `Config.lost_time` | s | T | — | — | Medium |
| Recovery | APPROACH (staged Hermite curve + line-Stanley, touch speed +0.15 m/s over ball), CHASE (path-Stanley ≤ 1.6 m/s), SEARCH (0.8 m/s) | `BallPusher.update`, `_plan_stage` | — | T | — | `stage_dist 0.6`, `touch_speed 0.15`, `final_range 1.6`, `stage_clear 0.05`. | Medium |

## D. MPC parameters (`push_mpc.MPCConfig`, built in `BallPusher.__init__`)

| Parameter | Current value | Units | Source | How to tune | Priority |
|---|---|---|---|---|---|
| Time step | `control_period` = 0.05 (class default 0.10 is overridden) | s | T | Coarser dt buys horizon length at the same QP size. | **High** |
| Prediction horizon | 20 steps = 1.0 s (`round(0.1·10/dt)`) | steps | T | Needs ≥ 2 s to see an obstacle early enough with a held ball (§audit issue 4). | **High** |
| Control horizon | = prediction horizon (no blocking) | steps | T | Move blocking would shrink the QP. | Low |
| State weights | `q_xy 14`, `q_yaw 10`, `q_speed 6`, `q_ball_lateral 28` | — | T | — | Medium |
| Control effort weights | `r_accel 0.10`, `r_steer 0.60` | — | T | — | Low |
| Steering-rate penalty | `rd_steer 5.0`; hard `|Δδ| ≤ 2.0·dt` | — | T | Smoothness vs. dodge agility. | Medium |
| Acceleration penalty / jerk | `r_accel` only; **no Δa penalty** (missing) | — | — | — | Low |
| Terminal cost | **missing** | — | — | — | Medium |
| Terminal constraints | **missing** | — | — | — | Low |
| Speed / accel bounds | `0 ≤ v ≤ 0.5`, `−0.55 ≤ a ≤ 0.45` | m/s, m/s² | T | Brake bound disagrees with ball budget (audit issue 2). | **High** |
| Solver | OSQP via CVXPY | — | T | — | — |
| Solver tolerance | `eps_abs = eps_rel = 1e-3` | — | T | — | Low |
| Max iterations | 2500 | — | T | — | Low |
| Warm start | `warm_start=False` (workspace rebuilt every tick); linearisation warm-starts from the previous plan shifted | — | T | — | Low |
| Replanning frequency | 20 Hz (every control tick) | Hz | T | — | Low |
| Linearisation speed floor | 0.12 | m/s | T | Keeps steering controllable at standstill. | Low |

## E. Obstacle avoidance parameters

Before this work **every parameter in this category was missing**: no obstacle representation, footprint model beyond a
sampled wall-collision outline, safety margin, prediction, or collision cost existed. §G lists the parameters introduced.

| Parameter | Before | After (see §G) |
|---|---|---|
| Obstacle clearance / safety margin | — missing | `avoid_margin`, `mpc_obs_margin` |
| Vehicle footprint | only `footprint_points` vs walls (4 cm outline sampling) | disc cover of body + scoop, exact polygon check in the sim |
| Obstacle inflation radius | — missing | footprint disc radius + margin |
| Obstacle prediction horizon | — missing | MPC horizon, constant-velocity prediction |
| Dynamic obstacle velocity | — missing | scenario field `vx, vy` |
| Collision / distance penalty | — missing | `mpc_w_slack`, planner proximity cost |
| Feasibility constraints | — missing | soft constraint + slack, infeasibility counters |

## F. Simulation parameters

| Parameter | Current value | File / location | Units | Source | Notes | Priority |
|---|---|---|---|---|---|---|
| Physics time step | 0.002 (standalone); gym 0.01 RK4; `ball_sim_node` per odom, ≤ `max_odom_gap` 0.025 | `sim.run(dt)`; `gym_bridge.py:389` | s | S | Ball contact needs small steps: at 0.5 m/s the ball moves 1 mm per 2 ms step | Medium |
| Controller period | 0.05 | `sim.run(control_period)`, node `control_period` | s | T | — | Medium |
| Sensor (camera) rate | 30 | `CameraParams.rate` | Hz | S | D435 colour stream | Low |
| Camera latency | 0.07 | `CameraParams.latency` | s | S | Measure image stamp vs. arrival on the car | Medium |
| Camera blind zone / FOV / range | 0.28 m, ±43.5°, 4 m | `CameraParams` | m, rad | S | D435 spec-ish | Medium |
| Detection probability | 0.97 | `CameraParams.p_detect` | — | S | Measure on the real detector per distance/lighting | Medium |
| Detection noise | bearing 0.008 rad, range 0.004 + 0.004 r² | `CameraParams` | rad, m | S | Static ball at known distances | Medium |
| Localisation noise | 0.01 m, 0.005 rad per pose; speed 0.02 m/s | `sim.run(pose_noise)` | m, rad | S | Compare PF pose to a static ground truth | Medium |
| Pose latency | 0.03 | `sim.run(pose_latency)` | s | S | PF timestamp vs. scan time | Low |
| Actuation delay | 0.06 (measured) | `CarParams.cmd_latency` | s | S | See A | High |
| Ball physics accuracy | constant-decel disc, restitution threshold, no spin/friction | `physics.ball_step` | — | S | Validate free roll against `calibrate_ball.py` data | Medium |
| Collision geometry | car: body rectangle + scoop polyline sampled at 4 cm vs. smoothed EDT; ball: disc vs. EDT | `footprint_points`, `wall_clearance` | m | S | EDT is Gaussian-smoothed (σ 0.7 px ≈ 3.5 cm), so walls read slightly soft | Medium |
| Map resolution | 0.05 | map YAMLs | m/px | S | — | Low |

## G. Parameters introduced by this work

All are `ball_control.Config` fields, hence ROS parameters of `ball_push_node`. Defaults reproduce the original controller;
the "final" column is `benchmark.IMPROVED` = `config/sim_obstacles_levine2nd.yaml` = `config/car_obstacles.yaml`.
"Evidence" names the experiment in EXPERIMENT_LOG.md; "not swept" means the value was chosen by reasoning / a single dev
check and no sensitivity study was run (systematic sweeps were cut by the project owner's decision to move on to the kick
phase).

| Parameter | Default | Final | Unit | What it does | Evidence / sensitivity | Priority on the real car |
|---|---|---|---|---|---|---|
| `obstacle_mode` | false | true | — | switches on everything below | E1 | — |
| `avoid_margin` | 0.05 | 0.05 | m | planner clearance beyond the car's half width | not swept | High (with perception noise) |
| `avoid_window` | 7.0 | 7.0 | m | planner look-ahead | must exceed the held-ball stopping distance + ~3 m (≈ 11 m at 2 m/s) | High at speed |
| `avoid_period` | 0.25 | 0.25 | s | replanning period | not swept | Low |
| `avoid_kappa` | 0.75 | 0.75 | 1/m | ball-path curvature cap | must fall with speed (yaw-rate limit √(0.26/x_b)/v) | Medium |
| `avoid_prox`, `avoid_wall_margin` | 40, 0.04 | same | —, m | proximity cost, footprint-wall margin | E7 | Low |
| `avoid_tight_scale`, `tight_speed` | 0.4, 0.3 | same | —, m/s | margin scale and speed of the "tight" fallback plan | E7d | Medium |
| `avoid_dp_order` | 1 | 1 | — | 2 = curvature-aware DP | E8 void (target-pull bug, fixed in E11); not better on the dev set | Low |
| `avoid_wall_heading`, `avoid_obs_heading` | false | false | — | footprint check with the planned path's own heading (needs dp_order 2) | E11c: fixes junction stalls, loses other runs → off | Low |
| `mpc_dt`, `mpc_horizon_s` | 0 (=0.05), 0 (=1.0) | 0.1, 2.0 | s | MPC step and horizon | E3–E5; horizon × speed should be ≥ 3–4 m | Medium |
| `mpc_n_obs` | 3 | 3 | — | obstacles constrained per solve | sparse real obstacles: enough | Low |
| `mpc_obs_margin`, `mpc_wall_margin` | 0.03 | 0.03 | m | footprint-disc clearance in the MPC (soft) | not swept | High |
| `mpc_walls`, `mpc_ball_hold` | true | true | — | wall rows; scoop-deceleration and yaw-rate limits | E7, E2 | — |
| `mpc_q_terminal`, `mpc_rd_accel` | 0 | 0 | — | terminal weight, Δa penalty | not used | Low |
| `mpc_solver` | OSQP | CLARABEL | — | QP solver with obstacle_mode | E3/E4: OSQP hit iteration limits on the slack-weighted QP | — |
| `mpc_tight_scale` | 1.0 | 1.0 | — | MPC margins × this while the plan is tight | E11b: no effect | Low |
| `mpc_max_speed`, `mpc_max_accel`, `mpc_max_brake` | 0 (=0.5, 0.45, 0.55) | 0 (=defaults) | m/s, m/s² | MPC caps (were hard-coded) | speed study: 1.0 / 1.0 / 1.0 with `max_speed` 1–2 m/s | High for speed |
| `search_unseen_speed` | 0 | 0.4 | m/s | creep along the path to find a ball never seen | E6 | Low |
| `safety_margin`, `safety_time` | 0, 0.8 | 0, 0.8 | m, s | safety filter margin / look-ahead | E7, E9 | Medium |
| `safety_margin_free` | 0 | 0.02 | m | margin floor outside MPC PUSH (Stanley modes) | E11d: fixed a 4 mm creep collision | Medium |
| `safety_governor` | false | true | — | cap speed so the car can stop (`chase_brake`) before a predicted contact | E11d: fixed a 0.8 m/s SEARCH collision | High |
| `unstick_time` | 0 | 2.0 | s | standstill while wanting to move → back up | E11a: +2 static successes on the dev set | Medium |
| `unstick_dist`, `unstick_speed`, `unstick_margin` | 0.7, 0.3, 0.03 | same | m, m/s, m | reverse manoeuvre | not swept | Medium (needs room behind the car) |
| `target_x`, `target_y`, `target_radius` | NaN, NaN, 0.35 | per scenario | m | stop the ball on a target | — | — |
| `lat_accel_limit` (existing) | 0 | 0 (3.0 in the speed study) | m/s² | car-only cornering limit in the speed profile | speed study | High for speed |

Kicking (`kick_mode`; SIMULATION ONLY, never in a car yaml). Older fields: `kick_margin`, `kick_plan_ahead`,
`kick_e_wall_lo/hi`, `kick_heading_tol`, `kick_pos_tol`, `kick_commit`, `kick_accel`, `kick_decel`, `kick_speed_drop`,
`kick_cooldown`, `kick_corner_kappa`, `kick_target`, `kick_roll_tol`, `kick_follow` (+ `_gap`, `_time`),
`kick_solenoid_dv` (EXPERIMENT_LOG E17-E19, E25, E34-E35). Added in E46 (defaults = the earlier behaviour; "simhybrid" =
`benchmark.SIMHYBRID`, which also sets `kick_follow` true, `kick_heading_tol` 0.05, `kick_margin` 0.5, `kick_plan_ahead` 50):

| Parameter | Default | simhybrid | Unit | What it does | Evidence |
|---|---|---|---|---|---|
| `kick_launch` | false | true | — | run-up on a straight launch line through the release point; MPC brakes / turns freely after the predicted release step; heading held until the ball leaves the scoop; release points only on straights | E46 §2.1: release heading errors 0.04-0.20 rad -> < 0.03 |
| `kick_lat_tol` | 0 | 0.03 | m | release samples also this far across the scoop | E46 (3 cm flipped outcomes) |
| `kick_v_options`, `kick_v_min` | 1, 1.5 | 5, 1.5 | —, m/s | release speeds considered (1 = the run-up's top speed only) | E46: the kicks that pay release at 1.6-2.5 m/s |
| `kick_screen` | 0 | 4 | — | rank candidates with one nominal roll, robust check on the best n | compute: ~0.2 s per robust candidate |
| `kick_offsets_far` | 0 | 20 | m | also release points up to this much further before the corner | E46 |
| `kick_catch_wall`, `kick_catch_angle`, `kick_catch_e` | 0, 0.4, 0.6 | 0.25, 0.4, 0.6 | m, rad, m | judge each sample where it is caught (clear of walls, moving along the path, near it), not at its rest point | E46 §2.2-2.3; 0.15 m / 0.2 rad: no kick qualifies |
| `kick_catch_clear` | 0 | 5 | m | caught >= this far before the next curve; re-seat starts that far before it | E46: 3 m loses 3 of 23 laps, 5 m none |
| `kick_fail_cost`, `kick_min_success` | 0, 0.75 | 15, 0.7 | s, — | samples as draws: an uncaught one costs dribbling + this; J_kick = mean; share that must be caught | E46 (0 = hard veto: almost nothing qualifies) |
| `kick_no_bounce` | false | true | — | a sample touching a wall before the catch failed (no bank shots) | E46: bounce kicks predicted +3.7 / +0.95 s, measured -1.1 / -0.45 s |
| `kick_follow_pred`, `kick_follow_horizon` | false, 1.5 | true, 1.5 | —, s | follow the ball's predicted progress; shadow a rolling ball ~10 cm behind along its course; soft re-seat; PUSH only once seated | E46 §2.4 |
| `kick_release_window` | 0 | 1.0 | m | committed kick releases at the first good tick within this before the point; calls off if the held ball can still make the corner | E46 |

Margin trade-off (E46): `kick_margin 0.2` + `kick_catch_clear 3` saves more where it works (70 s over 19 laps) but loses
the ball on 3 of 23 laps; the preset's 0.5 / 5 finishes all 23.

ROS-node and detector parameters added 2026-12-02 (after the first real-car test, EXPERIMENT_LOG E28):

| Parameter | Default | Real car | Where | Purpose |
|---|---|---|---|---|
| `allow_reverse` | true | true | ball_push_node | send the REVERSE manoeuvre's negative speed (was clipped to 0) |
| `steer_trim` | 0.0 | measure (identify_actuators) | ball_push_node | rad added to every steering command (servo centre offset) |
| `obstacle_ball_clear`, `obstacle_ball_rmax` | 0.10, 0.11 | same | ball_push_node | ignore ball-sized topic obstacles centred on the ball estimate |
| `wall_reject_per_m`, `min_width`, `ball_track_clear`, `ball_track_rmax`, `max_track_radius`, `move_tol` | 0 / off (old behaviour) | 0.02, 0.10, 0.12, 0.11, 0.5, 0 (off) | lidar_obstacle_node (`DetectorParams`) | see Tier 2 row 10 |
| `pose_interp`, `scan_time_offset`, `stats_period` | true, 0, 2 | same | lidar_obstacle_node | pose at the scan time; diagnostics log |
| `detector` | core | core | ball_detector_node | 'core' (inscribed circle + size check) or 'blob' (old rule) |
| `open_k`, `core_min_radius`, `core_min_fill`, `size_ratio_lo/hi`, `plane_ratio_lo/hi` | 3, 3 px, 0.75, 0.6/1.5, 0.33/3.0 | same | ball_detector_node | core detector (REAL_CAR_GUIDE §5d2) |

Ball parameters that the obstacle behaviour depends on most: `ball_roll_decel` (measure: `scripts/calibrate_ball.py`) sets
the braking budget, stopping distances and the planner's useful speed; wall restitution `BallParams.e_wall` (simulator,
kick predictor; measure: `scripts/calibrate_wall.py`) matters for the kick phase.

## Top 10 parameters to measure or tune first (original audit list — superseded by the ★ real-car section at the top)

Ordered by how much a wrong value hurts **obstacle-aware dribbling** on the real car.

1. **Ball rolling deceleration** (`ball_roll_decel`, now a placeholder 0.30). It sets the whole contact budget: braking with
   the ball, corner speed, the yaw-rate limit during a dodge, and how far a released ball rolls toward an obstacle.
   Measure with `scripts/calibrate_ball.py`.
2. **Ball position in the scoop `x_b`** (`scoop_apex_x` + `rider_x`). Enters the w²·x_b contact term, the ball clearance
   constraint and the reference conversion.
3. **Command latency and lags** (`cmd_delay`, `steer_tau`, `speed_tau`, `lead`). Wrong values make the predicted pose — and
   therefore every obstacle clearance prediction — wrong by `v · error`.
4. **Effective wheelbase / steering calibration.** Sets the curvature a given steering command produces: the MPC's notion of
   how sharply it can dodge.
5. **Obstacle safety margin** (new). Directly trades collisions against blocked passages in a 1.5 m corridor.
6. **Vehicle + scoop footprint** (length, width, scoop outline). The car body is wider than the ball path; a centre-point
   check is not enough.
7. **MPC horizon length (seconds) and time step.** Preview distance for avoidance with a curvature-limited, ball-carrying car.
8. **`hold_margin`.** Fraction of the rolling budget the controller may use; protects against an over-estimated
   `roll_decel`.
9. **Maximum PUSH speed.** Speed squared drives both the contact limit and stopping distance before an obstacle.
10. **Camera mount pitch** (`cam_pitch_deg`, marked GUESS). A degree of error shifts every ball position measurement by
    centimetres at 1 m, enough to misjudge ball–obstacle clearance.
