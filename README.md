# F1TENTH Team 7 — obstacle-aware ball dribbling ("AnCARa Messi")

An F1TENTH car pushes a tennis ball with a front pusher (a V notch) round a track, avoiding static obstacles it finds
with its LiDAR, without collisions, as fast as the held ball allows. Everything is in the ROS 2 Jazzy package
[`ball_dribble/`](ball_dribble/); the control logic is ROS-free and also runs in an offline simulator used for all
benchmarks.

**Real car** (details: [REAL_CAR_GUIDE.md](REAL_CAR_GUIDE.md) §5l, the final configuration):

    ros2 launch ball_dribble car.launch.py                                              # dribbling only (config/ball.yaml)
    ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true        # + LiDAR obstacles (car_obstacles.yaml)
    ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true params:=car_fast.yaml   # faster

Start the vehicle drivers and the particle filter separately. **Simulation:** `ros2 launch ball_dribble
sim_levine2nd.launch.py` (ROS simulator), or offline: `cd ball_dribble && python3 -m ball_dribble.benchmark ...`
(presets `improved`, `fast`, `lap`, and simulation-only `simmax` / `simhybrid` at the car's limits).

**Documents**

| Read | For |
|---|---|
| [PROJECT_OVERVIEW.md](PROJECT_OVERVIEW.md) | the project in one place: problem, method, results, demos, ablations, challenges |
| [FINAL_ENGINEERING_REPORT.md](FINAL_ENGINEERING_REPORT.md) | how the controller works and the benchmark results (§6: kicking) |
| [REPOSITORY_ARCHITECTURE.md](REPOSITORY_ARCHITECTURE.md) | code structure, runtimes, data flow, files, configs |
| [PARAMETER_TUNING_GUIDE.md](PARAMETER_TUNING_GUIDE.md) | what to tune on the car, every parameter added |
| [REAL_CAR_GUIDE.md](REAL_CAR_GUIDE.md) | running and calibrating the real car |
| [HYBRID_KICK_DESIGN.md](HYBRID_KICK_DESIGN.md) | the dribble / kick controller (simulation only) |
| [EXPERIMENT_LOG.md](EXPERIMENT_LOG.md) | every experiment (E0-E47) with its numbers |
| [HANDOFF.md](HANDOFF.md), [TASK_CHECKLIST.md](TASK_CHECKLIST.md) | final state (project closed 2026-12-11); every item closed |
| [videos/README.md](videos/README.md), [presentation/README.md](presentation/README.md) | clips, the presentation deck |

The original controller (Frank's Stanley / MPC dribbler, `obstacle_mode=false`) is still the default of the code;
`config/ball_vnarrow.yaml` is the narrow-V pusher profile. See the [package README](ball_dribble/README.md) for the
original project notes.
