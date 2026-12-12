# Real car guide: calibrate, launch, run

Step-by-step instructions for running the ball-dribbling controller on the physical F1TENTH car, and for measuring the two
ball numbers (rolling deceleration, wall restitution). Which parameters matter most and how to tune them:
`PARAMETER_TUNING_GUIDE.md`, "★ Real car" section at the top.

> **Safety first.** Everything here was validated only in simulation. For every run, keep the joystick in hand with the
> deadman button. On the standard F1TENTH stack, `/drive` from our controller only reaches the motor while the
> autonomous deadman is held; let go to stop. Start at 0.5 m/s, with the space behind the car clear (it can reverse
> 0.7 m when wedged).

## 1. One-time setup

1. **Python dependencies for the MPC.** The controller needs `cvxpy`, `clarabel` and `scipy` in the Python that ROS uses
   on the car. Either `pip install cvxpy clarabel` for the system Python, or build the workspace with a venv active:
   ```bash
   cd ~/roboracer_ws && colcon build --packages-select ball_dribble --symlink-install && source install/setup.bash
   ```
   Re-run this `colcon build` after pulling new code, and whenever you add files to `config/` or `paths/`.
2. **Map and ball path must match.** The controller follows `waypoint_file` (in `config/ball.yaml`:
   `ball_path_levine2nd.csv` since 2026-12-02, the centred path the simulator uses), expressed in the frame of the map
   the particle filter localises in. Check it against YOUR map before driving (one minute, prints the wall clearance of
   the ball and of the car body along the path):
   ```bash
   python3 scripts/make_car_path.py check --map /path/to/your_map.yaml --path paths/ball_path_levine2nd.csv paths/levine_ball_path.csv
   ```
   The old `levine_ball_path.csv` keeps the ball only 0.30 m from the walls; on the Levine SLAM map that leaves the car
   body 3-6 cm in the corners and puts it 13 cm INTO the wall at s ~ 39 m: the corner clipping seen on 2026-12-01.
   - The check shows >= ~0.15 m for the car body everywhere: use it.
   - Otherwise (a different map / frame): build a centred path from your map and point `waypoint_file` at it:
     `python3 scripts/make_car_path.py build --map your_map.yaml --out paths/my_path.csv --clearance 0.45`
     (`--reverse` for clockwise; then `colcon build` so the new CSV is installed).
3. **Measure and set** the Tier 1 values in `config/ball.yaml` (tuning guide):
   - camera mount, especially `cam_pitch_deg`;
   - HSV thresholds;
   - `scoop_apex_x`;
   - `ball_roll_decel` (§4 below);
   - the actuator lags.

## 2. What to start, and in which order

Use one terminal each, and `source ~/roboracer_ws/install/setup.bash` in each.

| # | Terminal | Command (adapt to your stack) | Check |
|---|---|---|---|
| 1 | Car base: VESC driver, LiDAR, joystick/teleop, ackermann mux | `ros2 launch f1tenth_stack bringup_launch.py` | `/scan`, `/odom` publishing; joystick drives the car |
| 2 | Camera | `ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true` | `/camera/camera/color/image_raw` and `/camera/camera/aligned_depth_to_color/image_raw` |
| 3 | Map server + particle filter | your PF launch (map server publishing `/map`, PF publishing `/pf/pose/odom`) | the pose in Foxglove follows the car when you push it |
| 4 | Foxglove bridge | `ros2 run foxglove_bridge foxglove_bridge` (or `ros2 launch foxglove_bridge foxglove_bridge_launch.xml`) | connect at `ws://<car-ip>:8765` |
| 5 | **Our controller** (one launch, 2–3 nodes) | see §3 | logs `ball_push_node ready` and `map received` |

## 3. Launching the controller

There is only one launch file. It starts the ball detector, the controller and, optionally, the LiDAR obstacle detector.

```bash
# a) original controller, no obstacles (first sanity check, 0.5 m/s)
ros2 launch ball_dribble car.launch.py

# b) obstacle avoidance, obstacles found by the LiDAR (recommended)
ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true

# c) obstacle avoidance with obstacles you placed and wrote into a file (map frame; format: config/obstacles_example.yaml)
ros2 launch ball_dribble car.launch.py obstacles:=true obstacle_file:=/abs/path/obstacles.yaml

# d) faster than 0.5 m/s, static obstacles: add the FAST settings (edit max_speed in config/car_fast.yaml)
ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true params:=car_fast.yaml
```

| Node | Does | Main topics |
|---|---|---|
| `ball_detector_node` | finds the ball in the colour + depth images | → `/ball/position` (car frame), `/ball_detector_node/debug_image` |
| `lidar_obstacle_node` (with `lidar_obstacles:=true`) | obstacles = what the scan sees that is not a mapped wall | → `/lidar_obstacles` (MarkerArray) |
| `ball_push_node` | the controller | `/pf/pose/odom`, `/odom`, `/ball/position`, `/map`, obstacles → `/drive`; `~/mode`, `~/ball`, `~/plan` |

Optional: to stop the ball on a target, add `target_x` / `target_y` (map frame) to `config/car_obstacles.yaml`.

**What to watch in Foxglove (3D panel, map frame):**
- `/map` and the LiDAR scan;
- `/ball_push_node/ball` (estimated ball: green = in the scoop, yellow = rolling, red = lost);
- `/ball_push_node/plan` (the planned ball path around obstacles);
- `/lidar_obstacles` (detected obstacles).

As raw messages, `/ball_push_node/mode` shows `PUSH` / `APPROACH` / `CHASE` / `SEARCH` / `BLOCKED` / `REVERSE`. The
controller also logs `obstacles known: N … plan: yes/no` every 2 s.

**Run procedure:**
1. Put the ball in the scoop, or ahead of the car on the path.
2. Hold the deadman.
3. The car pushes the ball along the path and around obstacles.
4. Release the deadman to stop at any time.
5. Stop the launch with Ctrl-C.

**If something is wrong:**

| Symptom | Likely cause | Check / fix |
|---|---|---|
| Stays in SEARCH | ball not detected | `debug_image`; HSV thresholds; camera topics |
| Ball position jumps or is offset | camera mount | `cam_pitch_deg`, `cam_z` |
| "no fresh pose: stopped" | PF not publishing | particle filter running? |
| Obstacles appear on walls | localisation error | raise `wall_reject` |
| Real obstacles not detected | obstacle below the scan plane | taller obstacle |
| Loses the ball when braking or cornering | rolling deceleration set too high | measure `ball_roll_decel`; lower `hold_margin` |
| `/drive` rate well below 20 Hz | the computer is too slow for the MPC | tuning guide #11 |

## 4. Calibration 1: ball rolling deceleration (`scripts/calibrate_ball.py`)

This is the most important number. It limits how hard the car may brake or turn with the ball.

1. Park the car, motors off. Run only the camera (terminal 2) and the detector:
   ```bash
   ros2 run ball_dribble ball_detector_node --ros-args --params-file ~/roboracer_ws/src/F1tenth_FinalProject_Team7/ball_dribble/config/ball.yaml
   ```
   The car frame is then a fixed frame.
2. Record one roll per file:
   ```bash
   ros2 topic echo --csv /ball/position > roll1.csv      # start recording, roll, then Ctrl-C when the ball has stopped
   ```
3. Rolling: on the real track floor, roll the ball **by hand, away from the camera or across its view**:
   - start 0.5–1 m in front of the car, at a moderate speed (about 0.5–1.5 m/s);
   - let it roll freely until it stops, still in view (0.3–4 m away, within ±40° of straight ahead);
   - no touching, no walls.
4. Do 5–10 rolls (`roll1.csv` … `roll10.csv`).
5. Evaluate:
   ```bash
   cd ~/roboracer_ws/src/F1tenth_FinalProject_Team7/ball_dribble
   python3 scripts/calibrate_ball.py roll*.csv
   ```
   It prints the deceleration of each roll and `median … -> suggested ball_roll_decel …` (0.8 × median, as a safety
   margin).
6. Put the suggested value into `ball_roll_decel` in `config/ball.yaml`, then `colcon build` (§1).
   - Also send the **median** to the developer: it decides whether kicking could ever pay off, and the simulator should
     use it.

## 5. Calibration 2: wall restitution (`scripts/calibrate_wall.py`)

Only needed for the kicking feature (or a more accurate simulator).

1. Park the car **square to a straight wall** (camera looking straight at it), 1.2–2 m away, motors off. Camera and
   detector run as in §4.
2. Record one bounce per file: `ros2 topic echo --csv /ball/position > bounce1.csv`.
3. Rolling:
   - roll the ball into the wall at 0.8–1.5 m/s, **20–45° from straight-on**;
   - the bounce and about 1 m of the way back must stay in the camera view;
   - stop the recording once the ball has come back about 1 m.
4. Do 5–10 bounces.
5. Evaluate:
   ```bash
   python3 scripts/calibrate_wall.py --roll-decel <median from §4> bounce*.csv
   # car at an angle to the wall instead: add --normal nx ny (the wall normal in the car frame, pointing at the car)
   ```
   It prints `e_normal` per bounce and the median (`e_wall`), plus how much of the speed along the wall is kept. Use
   the min / max printed to set `kick_e_wall_lo` / `kick_e_wall_hi`.
6. Self-check of the method (no hardware): `python3 scripts/calibrate_wall.py --selftest`.

**Camera in Foxglove / RViz** ("Missing transform from camera_depth_optical_frame to map"): `car.launch.py` publishes
the static transform `base_link -> camera_link` from cam_x/y/z/pitch in `config/ball.yaml` (argument `camera_tf`,
default true; `color_offset_y` 0.015 = how far camera_link is left of the RGB lens on a D435). The transform also
needs `map -> base_link`, so the particle filter must be running and localised. Check: `ros2 run tf2_ros tf2_echo map
camera_color_optical_frame`.

## 5b. Where each mount value is measured to

All mount values are measured **from the rear axle centre** (x forward, y left, z up from the floor):

| Value | Measure to | Why |
|---|---|---|
| `lidar_offset_x` (0.275, measured) | the **middle of the LiDAR** (the spin axis of the scan head) | the particle filter reports the pose of the scan origin, which is the centre of the rotating head |
| `cam_x`, `cam_y`, `cam_z` | the **RGB (colour) lens** of the RealSense, not the middle of the camera housing | `ball_detector_node` uses the colour image, the depth image *aligned to colour* (`align_depth.enable:=true`) and the colour `camera_info`, so every 3D point is in the colour camera's optical frame. On a D435 the RGB lens is ~1.5–3 cm sideways from the housing centre: that offset goes into `cam_y` (an error there shifts every ball position sideways by the same amount). The lens front vs. the optical centre differ by a few mm: negligible. |
| `cam_pitch_deg` | tilt of the camera's optical axis below horizontal | 30° is too steep (sees only ~1 m): set ~19°, §5d |
| `scoop_apex_x` (0.52, measured) | the back wall of the scoop where the pushed ball touches it | ball centre = apex + ball radius ≈ 0.553 m |
| `wheelbase` (0.33, measured) | rear axle to front axle | see §5c: if the identified *effective* wheelbase differs by > 10 %, the servo gain is off |

**HSV thresholds** (`h_min/h_max/s_min/v_min`) only decide which pixels are "ball"; they can be changed at any time
without touching the control logic (they are `ball_detector_node` parameters; re-check `debug_image` after a change).

## 5c. Calibration 3: command delay and actuator lags (`scripts/identify_actuators.py`)

Identifies `cmd_delay`, `speed_tau`, `steer_tau` and the effective wheelbase from one ~16 s run. They matter mostly
above ~1 m/s (`mpc_lag_comp` leads the speed loop by `speed_tau`); the defaults (0.10 / 0.25 / 0.08) are reasonable, so
this is a check, not a blocker.

1. Car base, VESC, joystick, particle filter running (as for a normal run; our controller NOT running). ~8 m of clear,
   straight floor ahead; the car swerves ~0.3 m sideways during the steering steps.
2. `python3 scripts/identify_actuators.py record --out act1.csv` and **hold the deadman for the whole run**. Sequence:
   speed steps 0 → 1.0 → 0.5 m/s, steering steps ±0.15 rad at 0.6 m/s, stop. `--speed`, `--steer`, `--v-steer` scale it.
3. It fits and prints `cmd_delay`, `speed_tau`, `steer_tau`, `lead` and the effective wheelbase. Repeat 2–3 times;
   `python3 scripts/identify_actuators.py fit act*.csv` gives the medians. Put them into `config/ball.yaml`.
4. No hardware: `python3 scripts/identify_actuators.py selftest` checks the fit on a simulated car (recovers the delay to
   0.01 s, the lags to ~0.01 s, the wheelbase to ~3 %).
5. **Fixed 2026-12-02 (the E27 runs gave steer_tau 0.49 / wheelbase inf):** the steering fit used the whole 16 s run
   without a steering-offset term. A servo trim of only ~1° turns the car slowly during the 7 s of straight speed steps,
   and that heading ramp swamped the ±0.15 rad zigzag (reproduced exactly in the selftest: trim −0.02 rad gives
   0.49 / inf). The fit now uses only the steering part of the run and estimates the trim. It also prints two checks:
   the heading swing relative to the 0.33 m prediction, and the pose update rate. The recording loop now spins ROS in
   a background thread, so it no longer drops /odom and /pf/pose/odom messages. **Re-run it** (3 runs) and send the
   printed lines. If it reports |trim| > ~0.5°, centre the servo (VESC `steering_angle_to_servo_offset`), or set
   `steer_trim` (rad, added to every steering command) for ball_push_node in `config/ball.yaml`.

## 5d. Camera pitch: set ~19°, then check what the camera sees

**Why:** the detector uses depth aligned to the colour image, so the colour field of view applies (D435: ~69° × 42°).
With the lens 0.18 m above the floor:

| pitch | ball in the scoop visible | ball visible on the centre line (m ahead of the rear axle) |
|---|---|---|
| 30° (old) | yes | 0.46 – **1.0** |
| 25° | yes | 0.48 – 2.0 |
| 22° | yes | 0.50 – 4 (depth limit) |
| **19° (recommended)** | yes (4.8° margin) | 0.52 – 4 (depth limit) |
| 15° | just (0.8° margin) | 0.55 – 4 |
| ≤ 14° | no | 0.56 – 4 |

Anything between ~17° and ~21° works; 19° leaves a few degrees of mounting tolerance on both sides
(`python3 scripts/camera_pitch_study.py` reproduces the table; EXPERIMENT_LOG E22 has the closed-loop comparison).

**Steps:**
1. Tilt the camera to ~19° down. Measure it with a phone inclinometer on the camera's flat top (parallel to the
   optical axis). Put the value into `cam_pitch_deg` in `config/ball.yaml`.
2. Check the real vertical field of view at the resolution you stream (it depends on the colour resolution):
   `ros2 topic echo --once /camera/camera/color/camera_info`, then VFOV = 2·atan(height / (2·k[4])) in degrees
   (k[4] = fy), and HFOV = 2·atan(width / (2·k[0])). Measured at 640x480 (fx 612.20, fy 612.15): 55.2° x 42.8°, which
   the simulator now uses (`physics.CameraParams`, `ball_sim_node` camera_hfov_deg / camera_vfov_deg). If you change
   the resolution, rerun `python3 scripts/camera_pitch_study.py --vfov <v> --hfov <h>` and pick the pitch
   in the middle of the window where both "ball in scoop" is True and the far limit is the depth limit.
3. **Visibility and accuracy check** (car parked, motors off; camera + `ball_detector_node` running as in §4 step 1).
   Mark spots on the floor, measured from the rear axle, and for each one run
   `python3 scripts/check_ball_visibility.py <x> <y>` (or run it without arguments and type the spots one by one).
   Suggested spots:
   - in the scoop (x ≈ 0.55, y 0);
   - centre line: 0.75, 1.0, 1.5, 2.0, 3.0, 4.0 m;
   - sideways: (1.0, ±0.3), (2.0, ±0.6), (3.0, ±1.0).

   Expect a detection rate ≥ 80 % everywhere except at the very edges of the image. Expected errors are |dx|, |dy|
   ≲ 2 cm at 1 m and ≲ 5–8 cm at 3–4 m.
   - A constant `dx` growing with distance means the pitch is off: about 1° ≈ 2–3 cm at 1 m. Adjust `cam_pitch_deg`.
   - A constant `dy` means `cam_y` is off: measure to the RGB lens, §5b.
4. **False detections at the new range:** with the camera looking further, more of the room is in the image. Watch
   `/ball_detector_node/debug_image` while you walk around the track with the ball out of view: nothing may be
   detected. If something is, tighten `s_min` / `v_min` or raise `min_area`. (HSV changes do not affect the control
   logic.)
5. Send back the measured pitch, the VFOV and the table printed by `check_ball_visibility.py`.
6. **Pitch self-check (since 2026-12-02).** `ball_detector_node` logs every 5 s the median HEIGHT of the ball centre it
   measures (balls 0.4–2.5 m away). It must be ~0.034 m, the ball radius. It also logs the pitch that would make it so:
   `ball height median 0.102 m (true 0.034) -> pitch that fits 23.5 deg (configured 19.0)  CHECK ...`.
   Set `cam_pitch_deg` to that value. The owner's 2026-12-01 screenshot (overlay x=1.14 y=+0.23) gives a ball
   height of 0.10 m, i.e. an optical axis tilted ~23.5°, not 19°. The ground-plane size of the ball in three of
   the screenshots also matches 23.5°. The x/y the controller uses hardly change (< 1 cm). The pitch matters for
   the simulator's visibility model and for the detector's ground-plane check, which only applies when depth is
   missing. The camera's flat top is not necessarily parallel to the optical axis.

## 5d2. Ball detector (2026-12-02 .. 12-08): `detector: core` — replaced by `robust`, see §5g

The 2026-12-01 screenshots ("Ball Detection Issues") showed three failure types: (1) floor speckle or a dim yellowish
floor patch picked instead of the ball (the old rule took the LARGEST blob; `v_min` 23 accepts dark floor); (2) the
ball's mirror image on the glossy floor merged into the blob, so the circle was too large and too low, or the aspect
check rejected the ball; (3) a ball ~2 m+ away rejected by `min_area` 150 px (a 6.7 cm ball is ~330 px at 2 m when
fully segmented, ~150 at 3 m). The new default `detector: core` takes the inscribed circle of each blob (the round
core: reflections and speckle do not move it), requires the size a 6.7 cm ball has at the measured depth, and rejects
blobs at or above the horizon. On the four screenshots (640x480): core 4/4 within 6 px; old rule 0/4 (twice on the
ball but enlarged 40–140 % with the centre 8–19 px off, twice on other blobs) (test/test_ball_vision.py).
`detector: blob` restores the old behaviour.
* The node logs `ball found in N/M frames` every 5 s: use it to compare settings.
* HSV (measured in the screenshots, approximate: Mac screenshots are colour-managed): ball H 20–27, S 80–160, V 80–170;
  floor H 6–34, S 22–72, V 69–97. If floor patches still pass, raise `s_min` towards 75 and `v_min` towards 60 and
  watch the detection rate at 2–3 m. Fixed exposure / white balance on the RealSense helps against lighting changes
  (`rgb_camera.enable_auto_exposure:=false rgb_camera.exposure:=...`, `rgb_camera.enable_auto_white_balance:=false`).
* Offline tuning on a recorded bag: `scripts/ball_detect_tune.py` (§5e).

## 5e. Next car session (after the 2026-12-01 test): what changed, what to run, what to record

**What was found and changed (2026-12-02; EXPERIMENT_LOG E28):**
* *Car swerved from the ball / phantom obstacles (LiDAR mode).* The obstacle pipeline does NOT use the camera depth:
  obstacles come only from `lidar_obstacle_node` (the LiDAR scan minus the mapped walls). Two mechanisms explain the
  saved `/lidar_obstacles` output. (1) The real LiDAR sees the 6.7 cm ball, and the detector removed ball points only
  within 0.15 m of the ball *estimate*. When the camera lost the ball or its estimate was off, the ball became a
  "static obstacle" after 3 scans (75 ms), right in front of the car at the moment it reached the ball. The only
  obstacle in `obs.txt` (start of the lap) is ball-sized (r 0.12 m). (2) Wall points that miss the mapped wall by more
  than 0.12 m (pose heading error or timing, ~5 cm per 0.01 rad at 5 m; unmapped furniture; people) became
  obstacles and were remembered. `obs-after-some-time.txt` has 18 obstacles on an empty track, one of them 0.93 m
  across: the size of a smeared wall or person track.
  Fixes (real-car values in `config/ball.yaml`, `lidar_obstacles.CAR_DETECTOR`):
  * clusters narrower than 10 cm across are never obstacles (the ball can't be one, whatever its estimate);
  * the ball zone is wider (0.25 m), and ball-sized tracks on the ball estimate are dropped;
  * tracks that grow beyond 0.5 m radius are not static (people walking, smeared walls), and new tracks where one
    was just dropped are ignored for ~1 s;
  * wall rejection grows with range (+2 cm per m);
  * the pose is interpolated to the scan time;
  * ball_push_node ignores ball-sized obstacles on its ball estimate (`obstacle_ball_clear`).
* *Stalls with the wheels turning but no motion.* When wedged, the controller's REVERSE manoeuvre commanded −0.3 m/s,
  but `ball_push_node` clipped every speed to ≥ 0, so the car stood still and turned its wheels. Fixed: negative speed
  is sent in REVERSE mode (`allow_reverse: true`; at most `unstick_speed` 0.3 m/s, at most 0.7 m). **The car now
  really backs up when it is wedged: keep the space behind it clear.** Set `allow_reverse: false` to get the old
  behaviour.
* *Corner clipping:* the path (§1 step 2) and possibly a steering trim (§5c step 5).
* *Ball detection:* §5d2. *identify_actuators:* §5c step 5. *Camera pitch:* §5d step 6.

**Hardware check first: does the LiDAR see the ball in the scoop?** If the scan plane cuts the 6.7 cm ball, the held
ball (0.28 m in front of the LiDAR) casts a shadow of about ±7° straight ahead, so the car is BLIND right where it
drives. An obstacle 3 m ahead then shows up only at ~2 m, or as thin slivers at the shadow's edge. With the ball held,
the car can brake at only ~0.1 m/s², so that is too late at speed (simulation E29: on one of seven laps at 1.5 m/s
every detector setting collides with an obstacle hidden this way). Check: ball in the scoop, car still, Foxglove `/scan`. A cluster of
returns ~0.28 m straight ahead means the LiDAR sees the ball. Then raise the LiDAR (a spacer) until the scan plane is level and
above the top of the ball (> ~8 cm above the floor everywhere), and check `/scan` again. Avoid tilting it up: a 2°
tilt raises the plane ~3.5 cm per metre, so low obstacles disappear at range. Your obstacles must still cross the
plane. A LiDAR that tilts DOWN slightly (or a car that pitches forward) also explains a ball that appears only when
the car is close to it. Two of the three real-car symptoms (swerving from the ball, a ball-sized obstacle
at the lap start) fit a LiDAR that sees the ball.

**Order for the next session:**
1. `git pull`, then `cd ~/roboracer_ws && colcon build --packages-select ball_dribble --symlink-install && source install/setup.bash`.
2. Path check against your map (§1 step 2).
3. `identify_actuators.py record` × 3 (§5c), and send the printed lines.
4. Camera: run the detector, put the ball at 0.5 / 1 / 2 / 3 m, and read the `ball height ... pitch that fits` log
   line; set `cam_pitch_deg`. Record a 30–60 s camera bag (ball at 0.5–3.5 m, bright and dark spots, a few seconds
   without the ball) for `scripts/ball_detect_tune.py`:
   `ros2 bag record -s mcap -o cam_dbg /camera/camera/color/image_raw /camera/camera/aligned_depth_to_color/image_raw /camera/camera/color/camera_info`
5. **LiDAR check without driving:** start everything with `car.launch.py obstacles:=true lidar_obstacles:=true`, do NOT
   hold the deadman, and push the car by hand once around the loop with the ball rolling ahead of it. Watch:
   * the `lidar_obstacle_node` log every 2 s: `obstacles` should stay 0 on an empty track. `wall residual` should be
     a few cm (> ~0.08 m: the scan does not lie on the map, so localisation is off; check the PF). `pose age at
     scan` should be within ±0.05 s. `clusters rejected: narrow` counts the ball being ignored;
   * Foxglove: `/map`, `/scan`, `/lidar_obstacles`, `/lidar_obstacle_node/points` (magenta = scan points the detector
     does not explain as wall), `/ball_push_node/ball`, `/ball_push_node/plan`.
   Record it (small: no images):
   ```bash
   ros2 bag record -s mcap -o lidar_dbg_$(date +%m%d_%H%M) /scan /pf/pose/odom /odom /map /tf /tf_static \
       /lidar_obstacles /lidar_obstacle_node/points /ball/position /ball_push_node/ball /ball_push_node/mode \
       /ball_push_node/plan /drive /rosout
   ```
   Replay it offline (old settings vs new, a figure of where the non-wall points are):
   `PYTHONPATH=$PWD:$PYTHONPATH /usr/bin/python3 scripts/replay_lidar_bag.py lidar_dbg_... --compare --out replay.png`
   (add `--map your_map.yaml` if /map was not recorded).
6. Only then drive: first `car.launch.py` (no obstacles) at 0.5 m/s on the new path, then
   `obstacles:=true lidar_obstacles:=true`, recording the same bag. If it still swerves from the ball or stalls,
   send that bag. It contains everything needed to replay the detector and see the controller's mode at every moment.

## 5f. After the 2026-12-03 bag (`lidar_dbg_1203_1648`): what it showed, what changed, what to do next

**What the bag showed (EXPERIMENT_LOG E30):**
* **"Stalls" type 1: the motor ignored /drive (16.5 s of the 99 s).** `ball_push_node` sent 0.5 m/s, nothing was within
  1 m ahead, the car was 0.4–0.55 m from the walls, yet the VESC speed (`/odom`) dropped from 0.49 to exactly 0 within
  0.2 s (an active brake), stayed there 1–5 s, then the car took off again. With the deadman held, something between
  `/drive` and the motor holds the car: a higher-priority `ackermann_mux` input (joystick `/teleop`), the joystick link
  dropping (a wireless pad going to sleep), a safety / AEB node, or a VESC fault (under-voltage, over-current). The
  controller cannot cause or fix this. `ball_push_node` now logs a warning when it happens
  ("/drive asks ... but the VESC speed has been 0 ...").
* **"Stalls" type 2: the controller asked for less than the motor can do (fixed).** The VESC does not turn the wheels
  below ~0.2 m/s (0.2–0.3 m/s: only half the time). From standstill the MPC asks for one tick of acceleration
  (0.05–0.07 m/s), the car does not move, and it asks the same again forever (91–98 s: PUSH with the ball in the scoop,
  0.07 m/s). The final approach to a resting ball (0.15 m/s) creeps or stops the same way. Fixed: `min_drive_speed: 0.3`
  (a command meant to move the car is at least 0.3 m/s; stops are still stops).
* **"Avoids the ball" = phantom balls on the walls (filtered).** 16 % of the ball detections are *inside* the mapped
  walls, 2–4 m ahead on the right. Each one sends the car to CHASE / APPROACH a ball that is not there and stages it
  behind a "ball" at the wall, which may also explain the wall contacts. Fixed: `ball_wall_reject: 0.05`.
* **Camera pitch: the detector measures 23–24°, not 19°,** in every 5 s log line ("pitch that fits"), and the
  detected ball height grows with range exactly as a 4.5° error predicts. The size check of `detector: core` uses the
  ground plane from `cam_pitch_deg`, so with the wrong pitch it accepts and rejects the wrong blobs. This fits the
  "glitchy, does not surround the ball" impression.
* **Obstacle memory.** Localisation was fine (wall residual 1–3 cm). The detector remembers static obstacles (so an
  obstacle hidden behind the held ball or another obstacle is not forgotten) and dropped one only after 15 scans in
  which it was not detected. Any detection near it reset that count, and obstacles behind the car were never
  re-checked. Now (your suggestion): **a remembered obstacle whose place the scan sees through for 3 scans in a row is
  removed at once** (`clear_scans: 3`), and one not seen for 20 s that is more than 2 m away is dropped
  (`stale_time: 20`). On the bag: on average 1.2 obstacles reported instead of 3.5, 1 at the end instead of 6. A person
  walking beside the car (the bag has a trail of points along the upper wall that follows the car) is cleared as soon
  as the scan sees past where they stood.
* Walls: `wall_guard: true` (the safety filter now also runs without obstacle mode: nearest steering that keeps 5 cm of
  predicted footprint clearance, else slow down) and wider wall margins with obstacles (`mpc_wall_margin` 0.06,
  `safety_margin_free` 0.05). A CBF would do the same job as this filter, which is already a rollout-based safety
  filter on the footprint.

**Next session, in this order:**
1. `git pull`; `colcon build --packages-select ball_dribble --symlink-install`; `source install/setup.bash`.
2. **Camera mount:** fix the droop (or re-measure). Then put the ball at 1 / 2 / 3 m and read the detector's
   `pitch that fits` line. Set `cam_pitch_deg` in `config/ball.yaml` to that value if the mount stays as it is. Record
   the camera bag of §5e step 4 (30–60 s) so the detector can be tuned offline (`scripts/ball_detect_tune.py`).
3. **Motor stops (type 1):** before driving, find what else can command the motor:
   ```bash
   ros2 topic info /drive -v          # who publishes /drive (should be ball_push_node only)
   ros2 node list                     # any safety / AEB / teleop node?
   ros2 param dump /ackermann_mux     # (if the mux runs) topics, priorities, timeouts, locks
   ```
   Then drive as before and record, in addition to the §5e topics:
   ```bash
   ros2 bag record -s mcap -o drive_dbg_$(date +%m%d_%H%M) /drive /teleop /joy /ackermann_cmd \
       /commands/motor/speed /commands/motor/brake /commands/servo/position /sensors/core /odom /pf/pose/odom /scan \
       /ball/position /ball_push_node/mode /ball_push_node/ball /lidar_obstacles /rosout
   ```
   (`/sensors/core` has the VESC voltage, currents and fault code; `/commands/motor/*` is what actually reaches the
   VESC.) Watch the `ball_push_node` log for the new motor warning, and note the time when the car stops.
4. Drive `car.launch.py` (no obstacles), then `obstacles:=true lidar_obstacles:=true`, both at 0.5 m/s, recording the
   bag of step 3. In the `lidar_obstacle_node` log, `cleared (seen through / stale)` counts the removed obstacles.
5. Obstacle laps: `params:=car_lap.yaml` is now **0.8 m/s** (simulation: 7/7 laps; 1.0 m/s: 4/7), only after 0.5 m/s
   (car_obstacles.yaml) works.
6. Optional: `phantom_time: 0.5` in `config/ball.yaml` (a ball estimate in clear view of the camera that is not
   detected for 0.5 s counts as lost). It is off by default because it is not tested on the car yet.

## 5g. After the camera bags (`cam_bags/cam_dbg*`, 2026-12-09): robust detector, camera pose — what to run next

**What changed (EXPERIMENT_LOG E37).**
* `detector: robust` is the default (config/ball.yaml). It removes the ghost balls in walls / on doors / on the
  baseboard: 0 off-ball detections on your three bags, where the old detector was off the ball in 32 % of frames.
  It covers the whole ball when part of it is under the scoop or cut by the image border. `detector: core` brings back
  the old one.
* **Your camera is not at 19° to the floor**: the depth images give pitch **15.5°** (±1.5° frame to frame, no drift over
  the 6 minutes of bags), **roll 4.3°** (the camera's left side is higher) and lens height **0.189 m**. An inclinometer
  on the camera's top does not see the floor angle (car body / top face not parallel to the optical axis). The
  configs now hold 15.5 / 4.3 / 0.189, and the node **measures the pose itself** while it runs (`auto_floor: true`).
  You do not need to re-mount the camera; 15.5° still shows the ball in the scoop (seen in your bags).
* Every 5 s the node logs, e.g.
  `ball found in 141/150 frames (94 %), ..., 7.1 ms/frame | floor fit: pitch 15.6 roll 4.4 height 0.189 (configured
  15.5 / 4.3 / 0.189) | ball height median 0.036 m (true 0.034)`.
  If it says `MOUNT MOVED?`, copy the measured pitch / roll / height into `cam_pitch_deg` / `cam_roll_deg` / `cam_z`.
  `... fits rejected (last: ...)` now and then is fine (a wall fills the view); always rejected means the configured
  pose is > 10° / 5 cm off: copy the "last" values into the config.

**Camera launch.** Use the settings your camera bags were recorded with (they gave colour and depth at ~30 Hz):

    ros2 launch realsense2_camera rs_launch.py enable_color:=true enable_depth:=true align_depth.enable:=true \
        depth_module.depth_profile:=640x480x90 rgb_camera.color_profile:=640x480x60
    # second terminal, once the camera runs (resets with every camera start; rs_launch.py does not forward it):
    ros2 param set /camera/camera rgb_camera.auto_exposure_priority false

The car's VS Code task "RealSense Camera" (~/f1tenth_ws/src/.vscode/tasks.json, 12-09) does both: it starts the
launch and retries the `param set` every 2 s until the camera is up (prints `[tasks.json] ... set to false`).
Keep the resolution at 640x480 (the camera_info / K are for that). Asking for 30 fps on both was *worse* on 12-09
(colour 5 Hz / depth 16 Hz in `ros2 topic hz`).

**Do not judge the rate with `ros2 topic hz`.** It subscribes *best effort*, and on the Jetson a best-effort subscriber
loses about half of the 0.9 MB colour frames (one lost network fragment drops the whole image): 15 Hz colour /
28 Hz depth in `topic hz`, while `ros2 bag record` (reliable) got ~30 Hz of both with the same launch. The detector
used to subscribe best effort too, so it got only ~15 colour frames/s. It now subscribes **reliable** on the car
(`image_qos: "reliable"` in config/ball.yaml) and its 5 s log line starts with what it really receives:

    input colour 29.8 / depth 29.9 / pairs 29.5 Hz | ball found in ...

Pairs >= ~25 Hz is good (the controller runs at 20 Hz). Owner, 12-09 afternoon: colour 28-34 / depth 28-35 /
pairs 24-29 Hz, ball found 100 %, **29-37 ms/frame on the Jetson** (~7 ms on a PC): the detector is near one full
core, so it keeps at most `image_queue: 2` frames per topic and drops the oldest rather than fall behind (offline,
a detector slower than the camera: frames 58 ms old when processed instead of 161 ms with a queue of 5).
The same session's floor fits (16.4 / 1.4 / 0.183, 15.3 / 0.9 / 0.187, 15.4 / 0.8 / 0.188: the roll changed from
4.3) are now the configured pose: **cam_pitch_deg 15.4, cam_roll_deg 0.9, cam_z 0.187**. If the node instead warns `no image pairs after ... s`, the
camera is not running / not aligned, or it publishes best effort: start the detector with `image_qos:=best_effort`.
If pairs stay well below 25 Hz with reliable, raise the kernel's buffers for large messages (until reboot; to keep
them, put the three settings in /etc/sysctl.d/10-ros.conf) and check `top` for a camera node at ~100 % CPU
(`sudo jetson_clocks` helps):

    sudo sysctl -w net.ipv4.ipfrag_time=3
    sudo sysctl -w net.ipv4.ipfrag_high_thresh=134217728
    sudo sysctl -w net.core.rmem_max=2147483647

To count what the camera itself sends: `timeout 10 ros2 bag record -o /tmp/hzcheck <colour topic> <depth topic>`,
then `ros2 bag info /tmp/hzcheck` (~300 messages each = 30 Hz).

**Next session.**
1. Rebuild (`colcon build --packages-select ball_dribble`), start the camera (above), LiDAR, map, PF, VESC, then
   `ros2 launch ball_dribble car.launch.py` (+ your usual obstacle arguments).
2. In Foxglove open `/ball_detector_node/debug_image`: green circle = published ball (with x / y), red = a candidate
   without valid depth; the top-left line shows the floor pose in use (`(config)` until the first floor fits, ~1 s).
3. Car parked: move the ball around 0.5-3.5 m, also against the walls and the baseboard, and hold it in the scoop.
   Walk past the doors with the ball out of view: nothing may be detected.
4. Then drive as before. If it goes for something that is not the ball, take a screenshot of the debug image and
   note the time; ideally record a short bag of the camera topics while driving (same `ros2 bag record` as for
   cam_dbg, plus `/ball/position`), 20-30 s is enough. `scripts/ball_detect_tune.py <bag> --floor` replays it offline.
5. Send the log lines (detection rate, floor fit, ball height) and the LiDAR bags you planned.

## 5h. LiDAR obstacle-mode bags (2026-12-09): what to record

Two bags, so the heavy camera one can run only around the interesting moments. Free space first (`df -h ~`): the
camera bag is ~45 MB/s (~2.7 GB/min), the LiDAR bag a few MB/min.

**Bag 1, LiDAR + controller, the whole session.** Start it BEFORE the map server / PF / car.launch.py (latched /map,
start-up logs), stop it last:

    mkdir -p ~/bags && cd ~/bags
    ros2 bag record -s mcap -o lidar_dbg_$(date +%m%d_%H%M) \
        /scan /pf/pose/odom /odom /map /tf /tf_static \
        /lidar_obstacles /lidar_obstacle_node/points \
        /ball/position /ball_push_node/ball /ball_push_node/mode /ball_push_node/plan \
        /drive /teleop /joy /commands/motor/speed /commands/servo/position /sensors/core /rosout

**Bag 2, camera, only during the runs** (20-60 s each; one bag per run, stop with one Ctrl-C):

    cd ~/bags
    ros2 bag record -s mcap -o cam_dbg_$(date +%m%d_%H%M%S) \
        /camera/camera/color/image_raw /camera/camera/aligned_depth_to_color/image_raw \
        /camera/camera/color/camera_info /ball/position

The recorder is one more subscriber to the images: check that the detector's `pairs` stays >= ~25 Hz while it runs.
If it drops clearly, record bag 2 only around failures. No debug image (drawing it costs the detector time; the raw
images replay through the detector offline).

**Runs** (`car.launch.py obstacles:=true lidar_obstacles:=true`), bag 1 throughout:
1. Deadman NOT held: push the car by hand once round the loop, the ball rolling ahead, no obstacles. (Is the ball or a
   wall ever reported as an obstacle?)
2. Same, with your 2-4 obstacles in place.
3. Driving (deadman held), ball ahead, no obstacles; then with the obstacles. Bag 2 during each.
Note the wall-clock time (`date +%T`) of every swerve away from the ball, stall or phantom obstacle.

**Send:** both bag folders, the map YAML + image, the exact launch commands, where the obstacles stood (a phone photo
is fine) and the times noted. Offline: `scripts/replay_lidar_bag.py <lidar_dbg> --compare --out replay.png`,
`scripts/ball_detect_tune.py <cam_dbg> --floor`.

## 5i. After the obstacle-mode bags (`lidar_dbg_1209_*`, 2026-12-09 evening): what changed, what to run

**What the bags showed** (EXPERIMENT_LOG E39): the car froze 8 s beside a LiDAR track that overlapped its own body; a
ball beside or just ahead of the pusher counted as "held", so the car steered along the path past it; the approach
aimed at a 45 deg line it could not reach and drove past the ball; a 0.37 m particle-filter jump made the held ball look
"behind the scoop" (stop, hard steer, ball lost); the car turns only 0.70x as much as the controller assumed; hard
steering (> ~0.3 rad/s yaw) lifts the ball out of the V notch.

**What changed** (`config/ball.yaml`, used by every `car.launch.py` run): pusher model `notch` (V bottom 0.50 m); "held"
only with the ball in the notch; reachable approach lines within 20 deg of the path; the ball estimate follows the car
through localisation jumps; held-ball yaw limit 0.30 rad/s; safety filter lets the car move away from something it is
already too close to; **`wheelbase: 0.47`** = the measured *turning* of the car (the physical 0.33 is unchanged; the
servo turns the wheels less than commanded).

**Before driving:** pull `mpc_dribble`, then `colcon build --packages-select ball_dribble --symlink-install` (new config
file and scripts). ball_push_node's start line must say `scoop=notch`.

**Runs** (deadman / emergency stop as always; record bag 1 of §5h for the whole session and bag 2 during each run):
1. **A, new settings, 3 runs:** `ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true`, ball in
   the pusher at the start. First the empty loop, then with your obstacles.
2. **B, comparison, 2 runs, same course:** add `params:=car_wheelbase_033.yaml` (the old steering model, everything
   else new). If A weaves or oversteers, B tells whether the 0.47 is the reason.
3. **Slope check (no car, 1 min):** put the ball down at rest at 3-4 places along the corridor where it rolled on its
   own (the long straight after the start); note where it starts rolling and in which direction.

**Watch for and note the time (`date +%T`) of:** the car standing > 2 s with free space ahead; the car turning away
from a ball beside the pusher; the ball leaving the notch (and what the car did just before); weaving. The node logs
`localisation jump ... (pose_jump_follow)` whenever the particle filter jumps: copy those lines.

**Send:** both bag folders, the launch logs (`| tee`), which runs used which params, the noted times, the slope check.
Offline (developer): `scripts/bag_to_run.py <lidar_dbg> run.pkl`, then `scripts/replay_controller.py run.pkl --sync
--trace t0,t1`.

## 5j. After the 2026-12-09 night bags (`bags/Newer Run/`): what changed, what to run

**What the bags showed** (EXPERIMENT_LOG E40): obstacles disappeared from Foxglove as the car got close: the LiDAR
detector dropped a box whose circle had grown too big and then ignored it for 2 s as "moving", over and over (only half of
the real objects near the car were reported). In the corners the camera saw the ball sitting in the notch while the
controller's map estimate (pushed around by the particle filter's heading noise) said "not held", so it switched to
APPROACH and steered off the path. The corner speed floor (0.6 m/s) was above the held-ball yaw limit.

**What changed** (`config/ball.yaml`): `moving_zone_scans: 0` and `large_reseed: true` (lidar_obstacle_node: an object
stays reported up close); `seat_from_camera: 0.25` (an image of the ball in the notch keeps PUSH); `v_min: 0.3` (corners
slower); `profile_lat_tan: 0.64` (no braking deep into corners: the V notch holds the ball sideways only while it is
pressed in). `wheelbase: 0.47` stays (the new bags measure 0.47-0.54 again; 0.33 predicts the car's heading 2x worse). New
`config/car_fastest.yaml`: car_fast + 1.5 m/s on the straights (why not 2.0: see the file). At any speed, an obstacle
that comes into view only a few metres ahead (3.7 m at 1.0 m/s, 8.3 m at 1.5) cannot be dodged with the ball held: for
the fast runs put the obstacles on long straights, not just after a corner.

**Before driving:** pull `mpc_dribble`, `colcon build --packages-select ball_dribble --symlink-install` (new config file).

**Runs, in this order** (deadman / emergency stop; bag 1 of §5h for the whole session, bag 2 during each run, logs with
`| tee`; note which params each run used):
1. **0.5 m/s, 2 runs, with obstacles:** `ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true`.
   Watch Foxglove `/lidar_obstacles`: boxes should stay while the car drives up to and past them.
2. **car_fast, 2 runs:** `... params:=car_fast.yaml`. Same course. Corners: does the car keep pushing (PUSH) with the
   ball in the notch?
3. **car_fastest, empty loop first, then with obstacles (2-3 runs):** `... params:=car_fastest.yaml`. Stop if the ball
   leaves the notch on every straight-to-corner transition; then car_fast is the speed to keep.
4. Optional, if time: **wheelbase check** `params:=car_wheelbase_033.yaml` once (REAL_CAR_GUIDE §5i B), and on the bench
   the VESC steering mapping: command +-0.4189 rad and measure the wheel angle; if it is ~16 deg instead of 24 deg, the
   servo gain (`steering_angle_to_servo_gain`) is why the car turns wider than commanded.

**Watch for and note the time (`date +%T`) of:** an obstacle vanishing in Foxglove while it is in front of the car; the
ball leaving the notch (corner or straight, and the speed); the car standing > 2 s with free space ahead; weaving.

**Send:** both bag folders, logs, which runs used which params, the noted times.

## 5k. After round 5g (2026-12-10, simulation only): what changed, what to run

**What changed:** no change to ball.yaml / car_obstacles.yaml / car_lap / car_fast. New overlay **`config/car_notch.yaml`**
(0.5 m/s with obstacles; EXPERIMENT_LOG E41): slows to 0.3 m/s while an obstacle beside the path is < 3 m ahead of the
ball (`obs_zone_speed`), returns to the path gradually after a dodge instead of snapping back (`plan_rejoin`), and leads
the speed loop so the car really brakes for corners (`mpc_lag_comp`, already on in car_lap / car_fast). In the car-stack
sim with the V notch the obstacle laps went from 0/6 to 3/6 finished, 0 collisions. The sim's speed sweep (E40 §9): on
the empty loop car_fast 86.8 s with no ball losses, car_fastest 79.5 s but the ball left the notch 4 times (3 on straights
while braking for a corner from 1.1-1.4 m/s).

**Before driving:** pull `mpc_dribble`, `colcon build --packages-select ball_dribble --symlink-install` (new config file).

**Runs, in this order** (deadman / emergency stop; bag 1 of §5h for the whole session, bag 2 during each run, logs with
`| tee`; note which params each run used). Place obstacles on the straights, not within ~3 m before a corner (the sim
still loses the ball there: the held ball lets the car brake at only ~0.1 m/s²):
1. **0.5 m/s with obstacles, 2 runs:** `ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true`
   (as §5j step 1).
2. **Same course, 2 runs with the overlay:** `... params:=car_notch.yaml`. Expect the car to slow to 0.3 m/s ~3 m before
   each obstacle and speed up again 1 m past it, and to drift back to the path after a dodge (no sharp turn back).
   Compare with run 1: ball losses at the obstacles and in the corner after them.
3. **car_fast, empty loop, then with obstacles (2 runs):** `... params:=car_fast.yaml` (as §5j step 2).
4. **car_fastest, empty loop only (1-2 runs):** `... params:=car_fastest.yaml`. Stop if the ball leaves the notch on the
   straight-to-corner braking; car_fast is then the speed to keep.
5. Optional: wheelbase check / VESC steering gain (§5j step 4).

**Known limits (do not count as failures of the run):** a ball resting against a wall cannot be seated in the V notch
(the car drives past it; put the ball back by hand); an obstacle that appears from behind the ball only ~1.5 m ahead
cannot be dodged with the ball held. **Use obstacles narrower than ~0.8 m as the LiDAR sees them** (boxes, chairs, bags):
the LiDAR detector ignores anything wider (`max_size` 0.8 m, so unmapped walls and people are not obstacles), so a board
or a row of boxes across the corridor is invisible and the car drives into it (sim, EXPERIMENT_LOG E42 §3). If the course
needs one, add `max_size: 2.0` and `max_track_radius: 1.0` to lidar_obstacle_node in ball.yaml and watch Foxglove for
phantom obstacles on the walls first.

**Watch for and note the time (`date +%T`) of:** the ball leaving the notch (where: dodge, after a dodge, corner, straight;
speed); an obstacle vanishing in Foxglove in front of the car; the car standing > 2 s with free space ahead; weaving.

**Send:** both bag folders, logs, which runs used which params, the noted times.

## 5l. The final code (after the `bags/Final Run` bags, 2026-12-10): what changed, how to run it

**What the bags showed** (EXPERIMENT_LOG E44; 8 runs, 13 ball losses, no collision): (1) with car_fast / car_fastest the
ball slipped a few cm out of the notch and APPROACH chased it at ball speed + closing speed, 0.5 -> 1.0 m/s in half a
second, right before a corner; once re-seated the car could not brake with the ball held (3 losses). (2) In corners at
~0.5 m/s the steering sometimes swings from full left to full right of the held-ball limit (6 losses; not changed, see
E44 §3). (3) At 0.75-0.85 m/s the car drove on toward an obstacle it had seen ~4 m ahead and the safety stop threw the
ball out. (4) The car_notch.yaml A/B: near obstacles the car pushed at 0.34-0.38 m/s instead of 0.5, 2 losses in 99 m vs
3 in 90 m, no contact.

**What changed:** `config/ball.yaml`: `approach_hold_speed: true` (re-seat the ball no faster than the car may push it
there). `config/car_obstacles.yaml` now contains car_notch.yaml's values (slow to 0.3 m/s near obstacles, return to the
path gradually after a dodge, speed-loop lead); `params:=car_notch.yaml` still works but changes nothing any more.
`config/car_fast.yaml` / `car_fastest.yaml`: `obs_zone_brake: true` (start slowing for an obstacle early enough to be at
0.3 m/s when it is 3 m ahead of the ball, braking only as hard as the ball can follow). Checked: replay of all 8 runs,
unit tests, mock ROS, the node with the full yaml stack, and one-episode sims (E44 §6); the benchmarks run later.

**Before driving:** pull `mpc_dribble`; `colcon build --packages-select ball_dribble --symlink-install`.

**How to run** (deadman / emergency stop as always; bag 1 of §5h if you want a record):
* **0.5 m/s with obstacles (the default):** `ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true`
* **Faster:** add `params:=car_fast.yaml` (1.0 m/s on the straights; corners stay ~0.45-0.5). With obstacles, expect the car
  to slow down several metres before each one.
* **car_fastest.yaml** (1.5 m/s): empty loop only. On a straight at 1.45 m/s the notch lost the ball sideways on these bags.
* Place obstacles on the straights, not within ~3 m before a corner; obstacles narrower than ~0.8 m (§5k).

**Expected:** no more speed-ups to ~1 m/s when the car catches up with a loose ball; the slow-down near obstacles also at
car_fast. **Still possible:** a ball loss in a corner at 0.5 m/s with the steering swinging left-right (E44 §3), a particle-
filter jump (the car's pose leaps ~0.5 m; the ball estimate follows, the car may still lose it), an obstacle that appears
only ~1.5 m ahead at speed.

## 5m. Benchmarks of the final code (EXPERIMENT_LOG E45, simulation): nothing to change on the car

The final code of §5l went through every benchmark in the car-stack sim (V notch, the car's yaml stack, the real-car LiDAR
detector): ablation 4/7 laps with no collision, 115-scenario suite 48 % vs the original controller's 29 % (the same scenarios
as before the final fixes), empty laps 124.5 s / 86.8 s (car_fast, no ball loss) / 79.5 s (car_fastest, 4 losses), regression
presets identical. Obstacle laps now finish at every speed (3/6 at 0.5 m/s, 1/6 at car_lap / car_fast / car_fastest); the
round-5h options help at speed and break nothing. **Run the car exactly as §5l says.** The collisions in the sim at 0.8-1.5 m/s
are all an obstacle hidden behind the ball until ~1 m ahead: keep obstacles on the course well away from where the car
starts and from the corners, and use car_fast / car_fastest only with the deadman in hand.

**Optional, untested on the car — only if you want another session:** `mpc_ref_trailer: true` (one line under
`ball_push_node: ros__parameters:` in `config/ball.yaml`, or in a copy of car_fast.yaml given with `params:=`) makes the PUSH
MPC's reference start at the car's own pose instead of placing each point at the steady-turn offset. In the sim it removes
the ball losses at the corner after a dodge (0.5 m/s obstacle laps 4/7 -> 7/7, car_fast 2/7 -> 5/7, suite 48 -> 56 %; the car
keeps the 0.3 m/s zones more exactly, so obstacle laps take ~5 % longer). An open-loop replay of the corner-D swing of
basic_2 shows that on the car about half of those swings come from the MPC keeping the car's body off the **inner wall**
(the avoid plan had moved the path ~10 cm inward), which this option does not change. A/B it like §5k: same course, same
obstacles, 2 runs each, deadman held; send the bags. Revert = delete the line.

## 5n. Kicking (EXPERIMENT_LOG E46, simulation only): nothing to run on the car

The hybrid dribble / kick controller now saves time in simulation (preset `simhybrid`, F1 tracks at 3-5 m/s: 19 of 23 laps
faster, none slower), but **do not enable any `kick_*` parameter on the car**: none is in a car yaml, it needs speeds the car
does not dribble at (the kicks release at 1.6-2.5 m/s and the car shadows the rolling ball ~10 cm behind), a floor where
the ball rolls freely, a camera that keeps a rolling ball in view right in front of the notch, and it was never tested
with the V notch or LiDAR obstacles. If it is ever tried, the first measurements are the ball's rolling deceleration and
the wall restitution on the real floor (§4, §5), and the corner bench `scripts/kick_bench.py` with those values.

## 6. Values to send back to the developer

| Value | Source | Used for |
|---|---|---|
| ball rolling deceleration (median) | §4 | simulator, safe speeds, kick feasibility |
| wall restitution (median, range) | §5 | kick prediction |
| camera pitch actually used | Tier 1 #2 | ball positions |
| braking deceleration of the car | tuning guide #8 | `safety_hard_brake` |
| `ros2 topic hz /drive` while pushing | §3 | real-time margin of the MPC |
| short videos or bags of the first runs, especially failures | — | diagnosis |
