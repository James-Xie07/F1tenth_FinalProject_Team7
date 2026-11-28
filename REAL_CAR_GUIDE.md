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
   `levine_ball_path.csv`), expressed in the frame of the map the particle filter localises in.
   - Same Levine map as the PF: nothing to do.
   - New SLAM map of the test track: rebuild the path with `scripts/setup_levine2nd.py <map.pgm>`. That script has the
     Levine map origin hard-coded (`ORIGIN`): change it to your map's origin first. Then point `waypoint_file` at the
     new CSV.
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

## 6. Values to send back to the developer

| Value | Source | Used for |
|---|---|---|
| ball rolling deceleration (median) | §4 | simulator, safe speeds, kick feasibility |
| wall restitution (median, range) | §5 | kick prediction |
| camera pitch actually used | Tier 1 #2 | ball positions |
| braking deceleration of the car | tuning guide #8 | `safety_hard_brake` |
| `ros2 topic hz /drive` while pushing | §3 | real-time margin of the MPC |
| short videos or bags of the first runs, especially failures | — | diagnosis |
