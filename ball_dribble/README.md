# ball_dribble — stage 1: push a ball around the track (F1TENTH, ROS 2 Jazzy)

Layout
    ball_dribble/   ball_control.py (controller, ROS-free) physics.py sim.py track.py
                    ball_push_node.py ball_detector_node.py   (ROS nodes)
    scripts/        make_ball_path.py  calibrate_ball.py  experiments.py
    paths/          ball_path.csv (demo, race2 map)  race2_track.npz
    maps/ launch/ config/   (empty; filled in Parts B/C)
    test/           test_core.py (pytest, no ROS)   mock_ros_test.py (node wiring with stub ROS)

Simulation (Part B)
    1. start f1tenth_gym_ros with the map you want (its own launch file)
    2. ros2 launch ball_dribble sim.launch.py        (ball_sim_node + ball_push_node, config/sim.yaml)
    3. in rviz add Marker topics /ball_sim_node/marker (true ball) and /ball_push_node/ball (estimate); "Publish Point" moves the ball
    The ball path (waypoint_file) must be built from the same map: python3 scripts/make_ball_path.py  (see its header)
Real car (Part C):  ros2 launch ball_dribble car.launch.py   (ball_detector_node + ball_push_node, config/ball.yaml)

The supplied real-car and simulation launch profiles select `push_controller: mpc`.
MPC follows the ball waypoint file using the active scoop geometry and Frank's
speed profile. It uses the main-branch tracking weights, a one-second prediction
window (20 steps at the default 50 ms callback period), and a 0.50 m/s PUSH cap
or the active profile's lower speed limit. The node uses the existing topics
and the same APPROACH, CHASE and SEARCH routines. The `ball_vnarrow.yaml` profile
still requires explicitly loading it in place of `ball.yaml`.

The MPC profile requires CVXPY with OSQP available in the ROS Python environment.
For a comparison run, use `push_controller: stanley` in the loaded YAML.

Offline check (no ROS):   python3 -m pytest test/   &&   python3 test/mock_ros_test.py
Build on the car/VM:      cd ~/roboracer_ws && colcon build --packages-select ball_dribble --symlink-install && source install/setup.bash
Run:                      ros2 run ball_dribble ball_push_node --ros-args -p push_controller:=mpc -p waypoint_file:=ball_path.csv -p max_speed:=0.5

Work on a feature branch and open a PR; do not push to main.
Status (2026-12-11): runs on the real car (dribbling + LiDAR obstacles, final configuration: `../REAL_CAR_GUIDE.md` §5l);
the hybrid dribble / kick controller is simulation only. Parameters: ball_dribble/ball_control.py (Config).

## Obstacle-aware dribbling (stage 2)

Opt-in: `obstacle_mode: true` plus the settings in `config/sim_obstacles_levine2nd.yaml` (sim) / `config/car_obstacles.yaml`
(car) = `benchmark.IMPROVED`. With `obstacle_mode: false` (default) the controller is the original one. How it works,
results and limits: `../FINAL_ENGINEERING_REPORT.md`; parameters: `../PARAMETER_TUNING_GUIDE.md` §G; history:
`../EXPERIMENT_LOG.md`; state and next steps: `../HANDOFF.md`. Needs CVXPY + Clarabel in the Python that runs the node.

    New modules   obstacles.py (shapes, SDF, footprint)  avoid_planner.py (ball-path planner)  scenarios.py (seeded suites)
                  episode.py (instrumented runner)  benchmark.py / report.py / plotting.py  laps.py (lap scenarios)
                  lidar_obstacles.py + lidar_obstacle_node.py (LiDAR obstacle detector)  ball_vision.py (ball detector)
                  kick.py (released-ball prediction, kick planning)
    Benchmark     python3 -m ball_dribble.benchmark --controller improved --levels 0 1 2 3 4 --seeds 0-9 --out results/x --jobs 3
                  python3 -m ball_dribble.report compare results/baseline_v2 results/x
    ROS sim       ros2 launch $PWD/launch/sim_obstacles.launch.py scenario:=$PWD/results/l3.json    (HANDOFF.md §4)
    Real car      ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true [params:=car_fast.yaml]
                  (obstacles found by the LiDAR; or obstacle_file:=/abs/path/obstacles.yaml, see config/obstacles_example.yaml)
    Calibration   scripts/calibrate_ball.py (rolling deceleration)   scripts/calibrate_wall.py (wall restitution)

Simulation results (0.5 m/s, 95 static-obstacle scenarios, channel pusher, ideal perception): 85 successes, 0 collisions
(original: 29, 62 collision runs); held-out seeds 25/29, 0 collisions. With the real car's V notch and LiDAR detector:
115-scenario suite 48 % vs 29 % (`../EXPERIMENT_LOG.md` E42, E45). Real-car runs: E28-E44.

## Kicking (simulation only)

`kick_mode` plus the preset `simhybrid` (`benchmark.SIMHYBRID`): before a corner the car may release the ball, let it roll,
follow it ~10 cm behind and re-seat it, when a prediction says that saves time. On 23 F1 tracks at the car's limits it
finishes every lap, 19 of 23 faster than dribbling (0.9-6.0 s). Design: `../HYBRID_KICK_DESIGN.md`; results and why the
earlier versions failed: `../EXPERIMENT_LOG.md` E46. Tools: `scripts/kick_bench.py`, `scripts/make_kick_video.py`.
