# AnCARa Messi: dribbling a ball around a race track with an F1TENTH car (Team 7)

An autonomous 1:10 F1TENTH car pushes a tennis ball with a passive, 3-D printed V-shaped pusher around a track. It avoids
obstacles that it finds with its own LiDAR, never collides, and drives as fast as the held ball allows. Everything is in
the ROS 2 Jazzy package [`ball_dribble/`](ball_dribble/). The control logic is plain Python with no ROS dependency, so the
same code runs in an offline simulator (used for all benchmarks), in the ROS simulator and on the car.

**[Final report (PDF, 10 pages)](report/Team7_Final_Report.pdf)** · [simulation clips](videos/README.md) ·
[presentation](presentation/README.md) · [experiment log](EXPERIMENT_LOG.md)

## Demo

| The whole method: closed lap, 14 obstacles found by the LiDAR | The stage-1 controller on the same layout |
|---|---|
| ![whole method, LiDAR lap](videos/40_whole_method_car_config_lidar_lap_80s.gif) | ![baseline drives into obstacles](videos/41_baseline_same_layout_drives_into_obstacles.gif) |
| The car's configuration (0.8 m/s) with the real-car LiDAR detector in the loop, on a layout never used in development: **80.2 s, 0 collisions, 0 ball losses** (simulation, 4× speed, 20 s clip). | The original controller pushes the ball along the fixed path and hits the first obstacle after about 8 s (2× speed). |

How to read the clips: the car's outline colour shows its mode (green PUSH, orange APPROACH/CHASE, red SEARCH, purple
BLOCKED, brown REVERSE, blue KICK); the ball is yellow-green, obstacles are red, and the target is a green circle. All 69
clips are listed in [videos/README.md](videos/README.md).

### Videos

<!-- To add a video: replace VIDEO_ID_n with the YouTube video id (the part after "watch?v=") and the title.
     Thumbnail form, if wanted:
     [![Video n](https://img.youtube.com/vi/VIDEO_ID_n/hqdefault.jpg)](https://www.youtube.com/watch?v=VIDEO_ID_n) -->

| # | Video | Link |
|---|---|---|
| 1 | *Title to be added* | [YouTube](https://www.youtube.com/watch?v=VIDEO_ID_1) (link coming soon) |
| 2 | *Title to be added* | [YouTube](https://www.youtube.com/watch?v=VIDEO_ID_2) (link coming soon) |
| 3 | *Title to be added* | [YouTube](https://www.youtube.com/watch?v=VIDEO_ID_3) (link coming soon) |
| 4 | *Title to be added* | [YouTube](https://www.youtube.com/watch?v=VIDEO_ID_4) (link coming soon) |

## Team

| | Full name | GitHub | LinkedIn / website / email (optional) |
|---|---|---|---|
| Teammate 1 | *to be added* | *@username* | *optional* |
| Teammate 2 | *to be added* | *@username* | *optional* |
| Teammate 3 | *to be added* | *@username* | *optional* |
| Teammate 4 | *to be added* | *@username* | *optional* |

## The problem, why it matters, and our contribution

F1TENTH racing usually asks how fast a car can go around a track. We add a second body: the car must bring a ball from
the start to the finish as fast as possible, through corners and past obstacles, while keeping it under control. Real
autonomous systems must handle objects physically, not only avoid them, and dribbling is a compact, measurable instance
of that. It is hard for four reasons:
- the car moves the ball only through **contact**;
- a passive pusher can push the ball but **never pull it back**, so the car may brake and turn only as hard as rolling
  friction slows the ball (about 0.14 m/s² on our floor, against 0.9 m/s² of car braking);
- the ball is too small and low for the LiDAR, so a camera with a 55° field of view must find it;
- delays, a motor deadband, localisation jumps and a LiDAR that also sees the ball open **sim-to-real gaps**.

**Main contribution.** A **held-ball model** for a passive V pusher, validated on real-car data and enforced in three
places: the speed profile, the model predictive controller (MPC) and the safety filter. Around it we built:
- an obstacle-aware dribbling controller;
- real-car perception (an RGB-D ball detector and a LiDAR obstacle detector);
- a measured-physics simulator with a 115-scenario benchmark;
- a hybrid dribble/kick planner.

## Technical approach

![architecture](report/figures/fig_architecture.svg)

- **Held-ball constraint.** The ball's centre sits $x_b \approx 0.56$ m ahead of the rear axle, between two faces at
  $\alpha = 33^\circ$. With speed $v$, acceleration $a$ and yaw rate $\omega$, the ball stays seated only if

  $$-a + x_b\,\omega^2 + \tan\alpha\,|v\,\omega| \le \eta\,a_r = \mu,$$

  - $-a$: braking;
  - $x_b\omega^2$: a turn pulls the pusher back from the ball;
  - $\tan\alpha\,|v\omega|$: steering the ball sideways also costs forward push.

  Here $a_r$ is the ball's rolling deceleration and $\eta$ a safety factor. The held-ball stopping distance $v^2/2\mu$ is
  3.7 m from 1 m/s, against 0.56 m for the car alone.
- **Speed profile.** A forward/backward pass over the planned ball path enforces the constraint at every point, with a
  reserve so the MPC can still correct errors in a corner.
- **Ball-path planner.** Plans the path of the *ball* in the Frenet frame of a base path. A dynamic program picks a side
  of each obstacle while keeping the car body clear of obstacles and walls. A QP (CVXPY + Clarabel) then smooths the path
  inside the free corridor, no sharper than the held ball allows. It re-plans every 0.25 s in its own thread.
- **Held-ball MPC.** A linear time-varying MPC with a 2 s horizon on a kinematic bicycle model. It uses the hold
  constraint as a braking floor plus a yaw-rate limit, and keeps the footprint discs clear of obstacles and walls through
  linearised signed-distance constraints. Compensating the speed-loop lag ($v_{cmd} = \hat v + \tau_v a^\star$) was needed
  to actually brake as planned.
- **Safety filter.** Checks the MPC's predicted footprint every tick. It brakes at the ball's pace when the ball still
  allows a stop, and stops hard otherwise.
- **Perception.**
  - Ball: Lab colour (yellow minus red), a RANSAC circle fit, 3-D size and height checks, and a camera pose
    self-calibrated from the floor.
  - Tracking: a Kalman filter that predicts with the ball–pusher contact physics and rewinds for camera latency.
  - Obstacles: a scan-minus-map LiDAR detector with tracking.
- **Recovery modes.** APPROACH, CHASE, SEARCH, REVERSE and BLOCKED handle a lost or blocked ball.
- **Kicking (simulation).** Before each corner, a planner compares the expected time of dribbling with sampled releases
  and re-catches.

The report derives every equation (held-ball constraint, speed profile, planner DP/QP, MPC, safety filter, Kalman
filter, kick planner) and gives the parameters.

## Results

The large benchmarks are simulation results; the real-car results come from eight final runs and their logs.

| Result | Stage-1 controller | Final |
|---|---|---|
| Levine suite, 95 static-obstacle scenarios: success | 29 (31 %) | **85 (89 %)** |
| … runs with an obstacle collision | 62 | **0** |
| Held-out seeds: success / collision runs | 9/29 / 18 | 25/29 / 0 |
| Closed laps, 10 layouts × 14 LiDAR-detected obstacles + empty lap | 1/11 finished | **11/11**, median 79.8 s, 0 collisions |
| MPC solve time (mean / p95, laptop) | 12.6 / 19.9 ms | 12.9 / 17.4 ms |

![trajectories](report/figures/fig_traj.svg)

**Ablation (11 closed laps, 0.8 m/s, LiDAR detector).** Each row removes one component.

| Removed component | Laps finished | Ball losses |
|---|---|---|
| none (full method) | 11/11 | 6 |
| held-ball limits in the MPC | 1/11 | 26 |
| MPC tracking (Stanley instead) | 5/11 | 61 |
| ball-path planner | 8/11 | 13 |
| safety filter | 9/11 (1 obstacle, 2 wall collisions) | 4 |

The held-ball limit matters most, and the MPC matters more than the path.

**The ball, not the car, sets the lap time.** On the 63 m Levine loop a held-ball lap takes 54 s with a parallel-wall
pusher and 80 s with the real V notch, against 18.6 s for the car alone.

![speed profile](report/figures/fig_profile.svg)

**Real car.**
- **Runs.** In the final eight runs (26–55 m each, 0.5–1.5 m/s, obstacles on the course) the car had **no collision**
  and slowed to 0.34–0.38 m/s near obstacles as designed. It lost the ball 13 times, mostly in corners.
- **Hold-model check.** Of 5,085 logged ticks with the ball seated, the ball left the pusher within 1 s in under 1 % of
  ticks inside the budget, against 24 % of ticks beyond 1.7× it. The model explains the real losses.
- **Ball detector.** It made no off-ball detection on 2,305 recorded frames; the first HSV detector had 32 % off-ball.

![hold-model check](report/figures/fig_holdcheck.svg)

**Kicking (simulation, 23 Formula 1 circuits at 1:10, 5 m/s cap).**
- **Final hybrid.** All 23 laps finish; 19 are faster than dribbling, by 0.9–6.0 s (0.5–2.6 %), and none is slower.
- **First kick planner.** Only 2 of 23 laps finished, and a simulated solenoid kicker did not change that (2 of 23).
- **Main lesson.** Re-catching the ball, not the kick itself, decides whether kicking pays.

![kick gains](report/figures/fig_kick.svg)

## Main challenges and how we addressed them

- **The held ball limits everything.** Measuring the real ball's rolling deceleration (0.187 m/s², not the 0.35 m/s²
  first assumed) made every lap about 40 % slower. We made the limit explicit and enforced it in every layer, with
  reserves and an 8 m LiDAR look-ahead.
- **Sim-to-real gaps.** Each gap was found in ROS bags, reproduced and fixed in simulation, and replayed through the
  controller before the next car session:
  - the camera's colour field of view (55°, not the 87° of depth);
  - the mount sitting at 15.5° instead of 19°;
  - the VESC deadband and a steering gain of only 0.7;
  - a LiDAR that also sees the ball;
  - a V notch instead of the parallel-wall pusher we had modelled.
- **Seeing the ball.** Ghost detections on doors and baseboards, and a ball out of view right in front of the car, led to
  the new detector, the contact-aware tracker and reverse-to-look recovery.
- **Real time in ROS.** Callback starvation dropped `/drive` to 9.7 Hz; an events executor and a planner thread restored
  20 Hz.
- **Trusting results.** Results that looked too good exposed three bugs in our own evaluation tools; each was fixed and
  the affected runs repeated.

## Future work

- **An active roller dribbler** (as in RoboCup) that can pull the ball back would raise the hold budget $\mu$ far above
  0.14 m/s², so every corner and stop would get faster.
- **A real solenoid kicker** combined with our shadowing re-catch could replace the run-up of straight kicks. Bank shots
  off walls promise 5–12 s per corner but need a better re-catch.
- **On the car:**
  - an A/B test of the trailer-style MPC reference (7/7 laps in simulation);
  - a full recorded obstacle lap;
  - velocity estimates for LiDAR tracks, for crossing obstacles.
- **Learning:**
  - a residual ball–pusher contact model fitted to bags;
  - a learned value function for the kick decision.

## Build and run

**Requirements.** Ubuntu 24.04, ROS 2 Jazzy, and Python 3.12 with NumPy, SciPy, OpenCV, CVXPY and Clarabel
(`pip install cvxpy clarabel`). The ROS simulator also needs `f1tenth_gym_ros`. The car needs the F1TENTH driver stack, a
particle filter and the RealSense driver.

```bash
cd ~/roboracer_ws/src && git clone <this repo> F1tenth_FinalProject_Team7
cd ~/roboracer_ws && colcon build --packages-select ball_dribble --symlink-install && source install/setup.bash
```

**Tests** (offline, from `ball_dribble/`):

```bash
python3 -m pytest test/ && python3 test/mock_ros_test.py
```

**Offline simulator and benchmarks** (from `ball_dribble/`; every folder in `results/` has a `run_*.sh` that regenerates it):

```bash
# Levine suite: final controller vs stage 1, then compare
python3 -m ball_dribble.benchmark --controller improved --levels 0 1 2 3 4 5 --seeds 0-9 --families all --family-seeds 0-4 --legacy --out results/mine
python3 -m ball_dribble.benchmark --controller baseline --levels 0 1 2 3 4 5 --seeds 0-9 --families all --family-seeds 0-4 --legacy --out results/mine_base
python3 -m ball_dribble.report compare results/mine_base results/mine
# closed laps with the LiDAR detector, ablation, F1 circuits, kicking
results/run_e36_ablation.sh;  results/run_e34_racetracks.sh;  results/run_e46_laps.sh
# render a clip from a run saved with --traces
python3 scripts/make_video.py <results dir> <scenario name> ../videos/<name>.gif --t0 0 --t1 60
```

**ROS simulator:**

```bash
ros2 launch ball_dribble sim_levine2nd.launch.py          # f1tenth_gym + simulated ball and camera + controller
ros2 launch ball_dribble sim_obstacles.launch.py scenario:=$PWD/ball_dribble/results/r3_final/scenarios/levine2nd_level3_s0.json
```

**Real car.** Start the vehicle drivers, the RealSense and the particle filter first. Then:

```bash
ros2 launch ball_dribble car.launch.py                                              # dribbling only (config/ball.yaml)
ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true        # + LiDAR obstacles (car_obstacles.yaml)
ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true params:=car_fast.yaml   # faster
```

Keep the deadman button in hand and start at 0.5 m/s. Calibration (camera pose, ball rolling deceleration, actuator lags)
and the full start-up order are in [REAL_CAR_GUIDE.md](REAL_CAR_GUIDE.md). Recorded bags can be replayed through the
current controller with `scripts/bag_to_run.py` and `scripts/replay_controller.py`.

**Report.** Run `python3 report/figures/make_figures.py --traces DIR && python3 report/build_report.py` from the repo
root. [report/README.md](report/README.md) has the details.

## Repository guide

| Read | For |
|---|---|
| [report/Team7_Final_Report.pdf](report/Team7_Final_Report.pdf) | the final report: approach, equations, results, limitations, reproduction |
| [Team7_Project_Proposal.pdf](Team7_Project_Proposal.pdf) | the original project proposal |
| [PROJECT_OVERVIEW.md](PROJECT_OVERVIEW.md) | the project in one place: problem, method, results, demos, ablations, challenges |
| [FINAL_ENGINEERING_REPORT.md](FINAL_ENGINEERING_REPORT.md) | how the controller works and the benchmark results (§6: kicking) |
| [REPOSITORY_ARCHITECTURE.md](REPOSITORY_ARCHITECTURE.md) | code structure, runtimes, data flow, files, configs |
| [PARAMETER_TUNING_GUIDE.md](PARAMETER_TUNING_GUIDE.md) | what to tune on the car, every parameter added |
| [REAL_CAR_GUIDE.md](REAL_CAR_GUIDE.md) | running and calibrating the real car |
| [HYBRID_KICK_DESIGN.md](HYBRID_KICK_DESIGN.md) | the dribble / kick controller (simulation only) |
| [EXPERIMENT_LOG.md](EXPERIMENT_LOG.md) | every experiment (E0–E47) with its numbers |
| [HANDOFF.md](HANDOFF.md), [TASK_CHECKLIST.md](TASK_CHECKLIST.md) | final state (project closed 2026-12-11); every item closed |
| [videos/README.md](videos/README.md), [presentation/README.md](presentation/README.md) | clips, the presentation deck |

The original controller (Frank's Stanley / MPC dribbler, `obstacle_mode=false`) is still the default of the code;
`config/ball_vnarrow.yaml` is the narrow-V pusher profile. See the [package README](ball_dribble/README.md) for the
original project notes.
