# Project overview — obstacle-aware ball dribbling with an F1TENTH car (Team 7)

For the presentation and the report. The numbers below come from runs saved in the repo, and the folder for each one is
named. More detail is in `EXPERIMENT_LOG.md` (entries E0–E47), `FINAL_ENGINEERING_REPORT.md` (the Levine suite),
`REAL_CAR_GUIDE.md` (the car) and `videos/README.md` (all clips).

---

## 1. The problem

An F1TENTH car (1:10, Ackermann steering) has a passive V-shaped **scoop** on its nose. It must **dribble a ball**
(radius 3.3 cm) around a closed track as fast as possible:

* **Task.** Bring the ball to a finish target (~1.5 m before the start, after one lap; success = the ball centre within
  0.35 m of the target).
* **Constraints.**
  * There must be **no collisions** of the car with walls or obstacles.
  * Static obstacles are placed on the track (sparse: at most 5 per long side and 2 per short side) and must be
    **detected by the car itself** with the LiDAR.
  * Brief ball losses are allowed if the car recovers the ball.
* **Figure of merit:** the time until the ball reaches the target.

**Why it is hard:**

* **The scoop can push the ball but cannot pull it.** The car can only brake, or turn, as hard as the ball's own rolling
  friction slows the ball down. Otherwise the ball rolls out of the scoop.
  * For a held ball at x_b ahead of the rear axle: `x_b·ω² + deceleration ≤ hold_margin × ball rolling deceleration`.
  * With the measured ball (0.187 m/s²) that is ~0.14 m/s² on the car. The car itself can brake at 5 m/s².
* **This one limit sets almost everything:**
  * the corner speeds;
  * how late an obstacle can be seen and still be dodged;
  * whether a stop is possible at all.
* **The ball is only seen by a forward camera** (RealSense D435 colour, 55° × 43° field of view, depth up to ~4 m).
  A ball lost beside the nose is out of view.
* **Real-car effects:**
  * actuator delays (0.06 s command delay, 0.19 s speed lag);
  * a VESC deadband (no motion below ~0.2 m/s);
  * localisation lag (particle filter at 11 Hz);
  * the LiDAR seeing the ball itself;
  * phantom ball detections in walls.

## 2. Methodology

### 2.1 System

Everything that decides is plain Python (`ball_dribble/ball_dribble/`), so the same code runs in three places:
* the offline simulator (all benchmarks);
* the ROS simulator (f1tenth_gym);
* the real car.

ROS nodes:

| Node | Role |
|---|---|
| `ball_detector_node` | Finds the ball: camera, HSV and depth, "core" detector |
| `lidar_obstacle_node` | Finds the obstacles: scan minus the map → clusters → tracked circles |
| `ball_push_node` | The controller, at 20 Hz |

Localisation: the particle filter on the Levine map.

### 2.2 Controller (`ball_control.BallPusher`), per 50 ms tick

1. **Ball tracker** (Kalman filter):
   * a rolling-ball model with camera latency;
   * scoop contact, and optional wall bounces;
   * rejects detections inside mapped walls.
2. **Mode machine:**
   * **PUSH** (ball in the scoop);
   * **APPROACH** (curve to a staging point 0.6 m behind the ball, aimed along the path);
   * **CHASE** (ball far ahead);
   * **SEARCH** (ball not seen);
   * **REVERSE** (backs up when wedged or when the ball is lost close by);
   * **BLOCKED** (stop before an impassable gap);
   * **KICK** (optional).
3. **Layer 1 — ball-path planner** (`avoid_planner.py`, every 0.25 s). It re-plans the **ball's** path around
   obstacles in path coordinates (s, e) over a 7 m window:
   * a grid search: dynamic programming over lateral offsets every 4 cm;
     * it forbids offsets where the car body would come too close to a wall, or would sweep through an obstacle;
     * its cost covers centring, smoothness, clearance, the target, and consistency with the last plan;
   * then a QP smoothing step (Clarabel) with a curvature limit;
   * fallbacks: smaller margins with a creep speed, or BLOCKED.
4. **Speed profile** along the planned path:
   * a steady-turn limit and braking at the held-ball limit;
   * a reserve for corrections (`profile_brake_scale`, `profile_turn_scale`).
5. **Layer 2 — MPC** (`push_mpc.py`, 2 s horizon, 0.1 s steps, OSQP/Clarabel). It tracks the ball path with:
   * the **ball-hold constraint** (braking and yaw rate limited, as above);
   * clearance to the 3 nearest obstacles and to the walls, as soft constraints;
   * stop points (the target, a blocked gap);
   * compensation for the speed-loop lag (`mpc_lag_comp`).
6. **Layer 3 — safety filter**, every tick:
   * in PUSH it checks the MPC's own predicted footprint over the stopping horizon. If that penetrates an obstacle,
     the car brakes at the ball's pace if there is room, otherwise it stops hard (it loses the ball rather than hitting
     the obstacle);
   * in the other modes, a constant-steering rollout picks the nearest safe steering angle, or stops. This is a
     discrete control-barrier-style filter;
   * `wall_guard` also runs it without obstacles.
7. **Kicking (optional, `kick_mode`).** The car releases the ball before a corner when a prediction says it saves time
   (`kick.py`):
   * the free roll is predicted with wall bounces and is required to be robust to heading and restitution;
   * the re-catch time is modelled;
   * a commit point is set where the run-up can still be called off;
   * since E46 (preset `simhybrid`, simulation only): the release speed is chosen too, every release sample is judged
     where the car catches it (expected time with a failure penalty), the car releases on a straight launch line,
     follows ("shadows") the free ball ~10 cm behind and re-seats it softly before the next curve.

### 2.3 Evaluation method

* **Simulator** (`episode.py`, 500 Hz physics):
  * a kinematic car with the measured delays and lags;
  * a rolling ball with scoop, wall and obstacle contact, using the measured roll deceleration and wall restitution;
  * the D435 camera model (field of view, 19° pitch, blind zone, noise, 70 ms latency, line of sight);
  * noisy, delayed pose;
  * either ideal obstacle perception or a ray-cast LiDAR with the real detector (`--perception lidar`).
* **Seeded scenario suites**, saved as JSON:
  * Levine: 115 scenarios (levels 0–5 and 11 families);
  * a closed Levine loop with sparse obstacle laps (`lap5x2`);
  * 23 f1tenth_racetracks circuits.
* **Held-out seeds** that were never used during development.
* **Live ROS simulator runs** of the real nodes at 20 Hz.
* **Method:** one controlled change at a time, measured on the same seeds, then kept or reverted (EXPERIMENT_LOG).
  New behaviour is opt-in, and the original controller stays the default.
* **Real-car values were measured on the car and used everywhere:**
  * wheelbase 0.33 m, scoop apex 0.52 m;
  * ball roll deceleration 0.187 m/s², wall restitution 0.56;
  * command delay 0.06 s, speed lag 0.19 s;
  * camera mount and pitch.

## 3. Results

### 3.1 Obstacle avoidance on the Levine suite (0.5 m/s; `results/baseline_v2` vs `results/r3_final`)

| | Original controller (baseline) | Ours |
|---|---|---|
| Success, all 115 scenarios | 26 % | **80 %** |
| Static obstacles (95) | 29 success, 62 runs with a collision | **85 success (89 %), 0 runs with a collision** |
| Car–obstacle collisions (total) | 249 | 45 (all with moving obstacles, an optional extension) |
| Ball–obstacle contacts | 86 | 4 |
| Held-out seeds (29, never tuned on) | 9/29, 18 collision runs | **25/29, 0 collision runs** |
| Time to target (successes) | 29.4 s | 32.1 s (+9 %: the dodges) |

Every remaining static failure is a stall or a lost ball, never a collision.

### 3.2 Closed Levine lap with LiDAR obstacle detection (the configuration for the real car)

`config/car_lap.yaml` = `benchmark.LAP` at 0.8 m/s, with the real-car LiDAR detector in the loop.

| Run | Result |
|---|---|
| Offline: empty lap + 6 obstacle laps (E31, `e31_lap_v0.8`) | **7/7, 0 collisions**; 78–80 s (one lap 109 s after recovering 5 ball losses; one 165 s) |
| Same at 1.0 m/s / 1.5 m/s | 4/7 / 2–3/7: the ball escapes in a corner and rests beside the nose, out of view |
| Live ROS simulator, real nodes at 20 Hz (`ros_live4`) | **3/3 laps**: 81.4 / 80.7 / 85.6 s, 0 collisions |
| E36 set: empty lap + 10 layouts with 14 obstacles (s6–s9 never used in development) | **11/11, 0 collisions**, median 79.8 s (baseline: 1/11, 10 runs collide); full table in §6.1 |

The lap got faster in stages, all on the closed loop:

| Stage | Lap time |
|---|---|
| Original plant parameters, 0.5 m/s | ~125 s |
| 2 m/s empty lap, after the MPC lag fix (E15) | 38.2 s |
| Measured (slower-rolling) ball | 52.8 s empty; 50.8–56 s with obstacles at 1.5 m/s (ideal perception) |

The real-car detector and timing make the higher speeds unreliable, which is why the car config uses 0.8 m/s.

### 3.3 Other tracks at the car's limits (simulation only, E34; 23 F1 circuits at 1:10, 172–554 m)

| Run | Result |
|---|---|
| Empty laps, 5 m/s cap (`simmax`) | **23/23, 0 collisions**, losses on only 2 tracks |
| Speeds on the road courses | mean 1.5–2.4 m/s, top 3.4–5 m/s: the held ball, not the cap, limits them |
| IMS oval | 61 s at 4.8 m/s mean |
| Obstacle laps (20–52 obstacles, some crossing the track), 5 m/s | 2/16: too fast to stop or turn with the ball within the 8 m it sees |
| Same, capped at 1.5 m/s | 13/16 clean |

### 3.4 Kicking (E25–E35, and E46: the version that pays)

* **E46 (simulation only, 23 F1 tracks at the car's limits, `results/e46_lap_simhybrid3` vs `e46_lap_simmax`): with the
  `simhybrid` preset all 23 laps finish, 19 faster than dribbling by 0.9–6.0 s (0.4–2.6 %), none slower.** The kicks are
  short "straight kicks" before corners: the free ball slows at its own 0.187 m/s², faster than the held-ball profile may
  brake (0.107 m/s²), and is re-seated before the corner. Every executed kick saved more than the planner predicted
  (clips 64–69). Kicks banked off a corner wall are still not re-catchable and are rejected. With obstacles (E47) kicking
  does not help: no kick pays at 2 m/s, and at 3 m/s dribbling past obstacles already fails. Why the earlier versions
  failed (release state, vetoes at a random rest point, an optimistic catch model, a re-catch that knocked the ball on):
  EXPERIMENT_LOG E46 §2.
* Before E46: the planner, release and safety parts worked and kicking never caused an obstacle collision, but in no
  setting did a kick save time on a full lap:
  * **On the Levine loop** (0.8–2 m/s) the planner correctly never chooses one: the corners are too tight, and a
    released ball hits the outer wall or rests in a corner pocket.
  * **On the F1 tracks at 5 m/s** kicks are chosen and released (22 kicks), but the ball, sent 20–50 m ahead round
    corners, is found again only 3 times in 22, and loses 7–8 s each time (predicted saving: +11–14 s).
* E35 tested a solenoid kicker, a wider / longer-range camera and a "follow the kicked ball" behaviour (§6.3): none made
  kicking pay over a lap. The real problem is the re-catch: at speed the car overtakes the ball after it bounces off a
  wall, then drives away from it. Following the ball almost triples the re-catches, but kicks still lose time.

## 4. Comparison with the baseline

The baseline is the **original controller** (commit `b3a06b2`):
* an MPC pushes the ball along a fixed ball path at 0.5 m/s;
* it has no obstacle perception, planning or safety filter;
* it has no recovery manoeuvres.

| | Baseline | Ours |
|---|---|---|
| Levine suite, static obstacles | 31 % success, 62/95 runs collide | 89 % success, 0 runs collide (§3.1) |
| Held-out seeds | 31 % | 86 %, 0 collisions |
| Closed Levine lap, 14 obstacles, LiDAR detection (E36: empty lap + 10 layouts) | 1/11 (only the empty lap, 124 s at its 0.5 m/s); 10 runs collide, 171 car-obstacle contacts, 29 ball-obstacle contacts | **11/11, 0 collisions**; 78–80 s (two laps 114 / 165 s after recovering lost balls) |
| No obstacles | 29.2 s (level 0) | 29.2 s: no cost when there is nothing to avoid |

## 5. Demos

### Simulation (all in `videos/`; index in `videos/README.md`)

| Clip | What it shows |
|---|---|
| **The whole method:** `40_whole_method_car_config_lidar_lap_80s.gif` (E36) | Closed Levine lap with the real-car config (0.8 m/s, LiDAR detector) on a layout never used in development: obstacles detected and avoided, 80.2 s, 0 collisions, 0 ball losses |
| `17_fast_preset_lidar_1ms.gif` | Closed lap, 14 obstacles found by the LiDAR, 1 m/s, no ball losses |
| `20_measured_plant_obstacle_lap_53.7s.gif` | Measured ball, 1.5 m/s, 14 obstacles, 53.7 s |
| `03_static_slalom_level4.gif`, `04_static_narrow_gate.gif` | Dense static layouts, narrow gates |
| `06_reverse_when_wedged.gif` | Recovery by reversing |
| `31`, `32`, `34`, `36`, `38` | Other tracks at speed, with static and crossing obstacles |
| `42`, `43` (best cases), `44` (typical failure) | The solenoid kicker (E35, §6.3) |
| `64`–`69` (E46) | **Kicks that pay:** one corner each (Monza, Austin, Mexico City, Hockenheim, Melbourne, Sepang), kick run vs the dribble run as a grey ghost; predicted saving 0.7–1.4 s, measured 1.2–1.9 s; the car never stops or searches |
| `41_baseline_same_layout_drives_into_obstacles.gif` (E36) | The baseline on the same layout as clip 40: drives into the first obstacle at 8.4 s |

The car's live ROS-simulator runs (§3.2) can be replayed in RViz/Foxglove with `scripts/run_ros_scenario.sh`.

### Real car — what the car sessions showed (2026-12-01 to 12-09) and what was fixed

The owner drives the car; every round below started from their bags (`bags/`, untracked) and logs, and every fix was
checked by replaying the recorded inputs through the current controller (`scripts/replay_controller.py`,
`scripts/replay_detector.py`) before it went back on the car.

| Round | What the car / bags showed | What changed |
|---|---|---|
| 12-01, 12-03 (E28-E31) | LiDAR saw the ball as an obstacle; stale obstacles stayed in memory; the node clipped reverse to 0; commands below the VESC deadband (~0.2 m/s); phantom balls inside walls; the motor ignored /drive for 1-5 s (outside the controller) | ball exclusion in the detector, obstacle clearing (`clear_scans`, `stale_time`), reverse allowed, `min_drive_speed` 0.3, `ball_wall_reject` |
| 12-08/09 (E37) | ghost balls in walls / on objects; the camera was at ~15.5° not 19°; half the colour frames lost (best-effort QoS) | `detector: robust` (0 detections off the ball on the bags), the node measures its own camera pose from the floor, reliable image QoS (24-29 Hz on the Jetson) |
| 12-09 evening (E39) | froze 8 s beside a LiDAR track overlapping its own footprint; "avoids the ball": the pusher is a **V notch**, not the channel modelled so far, and a ball beside it was counted as held; unreachable approach line; particle-filter jumps; the car turns only ~0.7x the commanded steering | safety filter ignores the current pose, notch model + tight held box, reachable approach, pose-jump follow, held-ball yaw limit 0.30 rad/s, **effective wheelbase 0.47** |
| 12-09 night (E40) | obstacles vanished from the map up close (collisions / lost balls); losses in corners; car_fast (1.0 m/s) "performed better" | detector `moving_zone_scans: 0` + `large_reseed` (real objects near the car covered 51 % -> 93 %), `seat_from_camera` (PUSH while the camera sees the ball seated 62-96 % -> 92-100 %), `v_min` 0.3, `profile_lat_tan` (the notch's lateral hold) |

**Measured on the car:** camera pose (floor fits), detector rates and ball detection (100 % of frames in the logs), the
V-notch geometry (camera bags), the effective wheelbase (0.47-0.54 from heading vs commanded steering), yaw rates at
which the ball left the notch (0.28-0.49 rad/s), braking (~0.9 m/s²), ball rolling deceleration (0.187 m/s², median).
**Assumed / simulation only:** that the fixes of E39-E40 behave on the car as in the replays (the replays are open loop:
the car moves as recorded); everything about obstacle laps at speed (the sweep below).

**The V notch in simulation (E40 §9-E42, car's own parameter stack, `scripts/sim_car_config.py`):** on the empty loop
car_fast (1.0 m/s) does 86.8 s without losing the ball and car_fastest (1.5) 79.5 s with 4 losses, so car_fast is the
fast setting. With obstacles every lap failed at first (0/6 at every speed; the old channel pusher had 11/11 in E36): the
notch lets the ball go at yaw rates and braking the channel tolerated. `config/car_notch.yaml` (slow to 0.3 m/s near
obstacles, return to the path gradually after a dodge, lead the speed loop) finishes 3/6 at 0.5 m/s with 0 collisions
(clips `videos/51-53`). On the 115-scenario suite with the notch and the LiDAR detector: 48 % vs the original
controller's 29 %, static-obstacle collision runs 7 vs 59 (E42); 5 of those 7 are obstacles wider than 0.8 m, which the
LiDAR detector ignores by design. A ball resting against a wall cannot be seated in the notch at all.

**The final car runs (E44, `bags/Final Run`, 2026-12-10):** 8 runs at 0.5 / 1.0 / 1.5 m/s with obstacles, 26-55 m each, no
collision, 13 ball losses. The car_notch A/B confirmed the obstacle slow-down on the car (0.34-0.38 m/s near obstacles, fewer
losses), so car_obstacles.yaml now includes it. Fixed for the final code: re-seating a loose ball no faster than the car may
push it (`approach_hold_speed`; 3 losses at car_fast / car_fastest) and an earlier slow-down for obstacles at speed
(`obs_zone_brake`). Open: corners at ~0.5 m/s where the steering swings between the held-ball yaw limits (6 losses).

**Benchmarks on the final code (E45, simulation):** the same numbers as before the final fixes where they should be the
same (ablation 4/7 laps with no collision, suite 48 % vs 29 %, empty laps 86.8 s at car_fast with no loss), obstacle laps
now finished at every speed (3/6 at 0.5 m/s, 1/6 at 0.8-1.5 m/s), no regression anywhere. An opt-in MPC reference that
starts at the car's own pose (`mpc_ref_trailer`, simulation only) finishes 7/7 obstacle laps at 0.5 m/s and raises the
suite to 56 % (clips `videos/61-63`); it has not run on the car.

**Still to record:** a full obstacle lap on video with the final settings (REAL_CAR_GUIDE §5l).

## 6. Ablation studies

### 6.1 E36 — one component removed at a time

Setup:
* the real-car configuration (LAP, 0.8 m/s) with the real-car LiDAR detector;
* the empty lap + 10 obstacle laps with 14 obstacles each (`lap5x2` s0–s9; s6–s9 never used in development);
* `results/run_e36_ablation.sh`.

| Removed / changed | Laps finished | Runs with obstacle collision (contacts) | Wall collisions | Ball–obstacle contacts | Ball losses (all laps) | Median lap [s] |
|---|---|---|---|---|---|---|
| **Nothing (full method)** | **11/11** | **0** | 0 | 0 | 6 | 79.8 |
| Everything: the original controller (baseline, its own 0.5 m/s) | 1/11 | 10 (171) | 0 | 29 | 19 | 124.2 (empty lap) |
| Obstacle-avoiding **path planner** (always the base path) | 8/11 | 0 | 0 | 0 | 13 | 81.7 |
| **Safety filter** | 9/11 | 1 (1) | 2 | 0 | 4 | 79.5 |
| **Held-ball limits in the MPC** (`mpc_ball_hold`) | 1/11 | 0 | 0 | 1 | 26 | 78.4 |
| **MPC → Stanley** path tracker in PUSH | 5/11 | 0 | 0 | 0 | 61 | 79.6 |
| MPC speed-lag compensation | 10/11 | 0 | 0 | 0 | 10 | 79.7 |
| Speed-profile reserve (`profile_brake_scale` 1, `hold_margin` 1) | 10/11 | 0 | 0 | 0 | 10 | 79.9 |
| LiDAR detection range 8 → 4 m | 10/11 | 0 | 0 | 0 | 3 | 79.2 |
| Reverse when wedged (`unstick_time` 0) | 11/11 | 0 | 0 | 0 | 4 | 79.8 |

(`python3 results/ablsum.py results/e36_*`; one lap = one 200 s run; every failure is either a collision or a ball
lost and not found again in the time left.)

What each row shows:
* **Held-ball limits in the MPC are the most important part.** Without them the MPC brakes and steers as hard as the
  car can, the ball rolls off (26 losses) and 10 of 11 laps end searching for it.
* **The MPC matters more than the path.** With Stanley tracking the same planned path, the ball is lost 61 times and 6
  laps fail: Stanley steers from the path geometry alone, with no prediction of the car, the ball or the obstacles.
* **The planner and the safety filter split the work.** Without the planner, the MPC's own obstacle constraints still
  dodge obstacles close to the path, so successful laps are only ~2 s slower. But on 3 layouts an obstacle needs a
  wider detour: the safety filter stops the car in front of it (2,900–3,800 interventions per run), the ball is lost
  and the lap fails. There are no collisions, because the safety filter holds the car. Without the safety filter, the
  planner and MPC finish 9 laps, but nothing catches their mistakes: 1 obstacle collision and 2 wall collisions.
* **Lag compensation, the speed reserve, the 8 m range and the unstick reverse make no clear difference at 0.8 m/s.**
  Each of the three 10/11 rows fails on a different single lap (one ball loss, then 130–160 s of search). The full
  method also loses the ball 6 times but finds it every time. With 11 laps, a one-lap difference is within run-to-run
  noise. These parts were added for higher speeds, and the earlier ablations (§6.2) show their effect there:
  * lag compensation: the ball is lost at the first corner at 2 m/s without it (E15);
  * the 8 m range: at 1.5 m/s, 4 m costs 3–5 losses per lap (E24);
  * the reserve: 11/23 → 23/23 laps on the F1 tracks at 5 m/s (E34).

  At 0.8 m/s a stop with the ball held needs 2–3 m, which fits within 4 m. The unstick reverse ran on one lap (7 s), and that
  lap also finishes without it.

### 6.2 Earlier ablations (each measured on the same seeds before it was kept or dropped)

| Component (experiment) | With vs without | Decision |
|---|---|---|
| Safety filter checks the **MPC's own prediction** in PUSH instead of a constant-steering rollout (E9, 9 scenarios) | 3 stalls → successes; safety interventions per successful run 14–1000 → 0–35 | kept |
| **MPC speed-lag compensation** (E15, 2 m/s empty lap) | without: ball lost at the first corner (braking ~1/5 of the plan); with: 38.2 s, ball held 100 % | kept |
| **8 m obstacle look-ahead** + **hold_margin 0.9** (E24, 1.5 m/s, 14 obstacles) | 4 m, 0.75: 137–144 s, 3–5 losses per lap; either change alone: no better; both: 53.7–55.4 s, 0 losses | kept (both) |
| **Camera pitch** (E22, 12 recovery-heavy scenarios) | 15° / 19°: 7/12, 281 s in SEARCH; 25°: 7/12, 381 s; 30° (old mount): 5/12, 543 s | 19° |
| **Recovery reverse** + speed-aware safety stop (E23, 24 scenarios) | base 19/24, 45 losses → 20/24 → 22/24, 12 losses | kept (opt-in) |
| **Minimum drive speed** against the VESC deadband (E30, deadband 0.2 m/s) | obstacle laps 0/2 (stalled at the start, as in the bag) → 2/2 | kept (car) |
| LiDAR detector: keep **occlusion-edge slivers** (E29, 7 laps) | 3 collisions → 1 (the remaining one hidden in the ball's LiDAR shadow) | kept |
| LiDAR **free-space clearing** of remembered obstacles (E30, replay of the real bag) | obstacles reported, mean 3.5 → 1.2; simulation results unchanged | kept |
| Second-order (curvature-aware) planner DP (E8) | same outcomes on 6 problem scenarios; planner 12 → 29 ms | off |
| "No-stop band" for moving obstacles (E10b) | level 5: 4/10 → 2/10; dynamic: 5/5 → 4/5 | reverted |
| **Speed-profile reserve** (60 % of the hold budget for steady turns and corner braking; E34, 23 F1 tracks at 5 m/s) | 11/23 → 23/23 empty laps (the MPC had no budget left to correct in corners) | kept (sim preset) |
| Reverse stop profile (E34) | 10 of 12 failed laps reversed into a wall → 0 collisions | kept (sim preset) |
| Hard stop only after 3 confirming ticks (E34) | removes false stops at > 2 m/s; obstacle collisions unchanged (4 vs 3 of 4) | kept (sim preset) |

### 6.3 What would make kicking pay (E35)

Setup:
* the 23 F1 tracks, empty laps at the car's limits (`simmaxkick`);
* the control is the same preset without kicking (`e34_empty_simmax`, 23/23 laps);
* `results/run_e35_kick_aids.sh`.

Two aids were tested, separately and together:
* **Solenoid** (`kick_solenoid_dv=3`): adds up to 3 m/s to the ball at the release, so the car needs no run-up and keeps
  the ball-hold speed profile until the kick. The simulator applies it only when the ball is seated in the scoop, with 5 %
  speed and 0.03 rad direction scatter.
* **Wider / longer-range camera:** 90° / 8 m, and an all-round 360° / 10 m sensor (stock: 55° / 4 m).

Then a third change, aimed at the re-catch (E35b): **`kick_follow`** (opt-in). After a release the car stays behind
the ball, never closer than 1 m, braking to the ball's speed, and waits if it overtook it.

| Variant | Laps | Kicks released | Kicked ball caught again | Note |
|---|---|---|---|---|
| Kick stack, stock camera (E34) | 2/23 | 22 on 18 tracks | 3 | measured −7 to −8 s per kick |
| + solenoid 3 m/s | 2/23 | 27 on 22 tracks | 6 (after 6–139 s) | measured −5 to −150 s; planner's predicted saving falls to 1–7 s per lap |
| + 90° / 8 m camera | 2/23 | 20 on 18 tracks | 4 | one wall collision (reverse bug, below) |
| + 360° / 10 m sensor (after the deadlock fix, E35c) | 3/23 | 21 on 18 tracks | 4 (after 9.6–219 s) | best −4.3 s |
| **+ kick_follow** | 3/23 | 24 on 18 tracks | **8** (7 within 9.9–20.3 s) | 2 kicks ahead of dribbling at 100 m (Sepang +7.8 s, Budapest +0.8 s); Budapest lap with 3 kicks 208.4 s vs 199.2 s |
| + kick_follow + solenoid | 1/23 | 28 on 22 tracks | 8 (4 within 12–16 s) | none ahead of dribbling |
| + kick_follow + 360° sensor (E35c) | 3/23 | 21 on 18 tracks | 4 (6.4–12.6 s) | Sepang +6.9 s at 60 m |
| Dribbling only, 90° or 360° camera | 23/23 | – | – | identical to the stock camera (the camera does not matter while the ball is held) |

Findings:
* **No aid made kicking pay over a lap.** Over all the runs, only 3 kicks put the ball ahead of the dribbling run for a
  while (Sepang twice, Budapest), all with kick_follow. The one lap that finished faster with a kick (Melbourne, 360°
  sensor: 224.9–225.7 s vs 232.0 s) was already 11.7 s ahead before the kick; the kick itself cost 5.4 s.
* **The solenoid makes kicks easier to take but also less worth taking** (clips 42–44). The release is clean and needs
  no run-up, so no more balls are lost when a run-up is called off. But the ball rolls out at the same 0.187 m/s² the
  held-ball profile already brakes at, so a kick gains little per corner. The planner's predicted saving drops from
  5–17 s to 1–7 s.
* **The main problem is the re-catch, and the car's behaviour matters more than the camera.** Diagnosis (clip 39):
  after a 5 m/s release the ball hits the outer wall of the next corner and slows from 4.7 to 2.6 m/s in 0.5 s. The car,
  still at 5 m/s, overtakes it. CHASE measures the ball's distance along the path: for a ball behind the car that is
  still rolling forward, it neither stops nor backs up, but drives on at full speed, which in effect is a whole lap
  round to the ball. Fixing that behaviour (kick_follow) almost tripled the re-catches with the stock camera (3 → 8);
  the 360° sensor alone added only 1 (3 → 4).
* **Bug found with the 360° sensor:** the first 360° runs caught **0** balls again. A ball resting behind the car started
  a "back up until the camera sees it" manoeuvre. An all-round sensor sees it at once, so the manoeuvre ended
  immediately and CHASE restarted it every tick: the car stood still for the rest of the run (19–22 of 23 tracks).
  Fixed: the manoeuvre also needs the ball ahead of the camera, which is always true for a forward camera (stock-camera
  runs are identical). With the fix, the 360° sensor still does not beat the stock camera with kick_follow (4 vs 8). It
  now often stops 0.3–0.6 m from a ball resting against a wall with no room to back up: the corner-pocket problem
  (E26), which a forward camera that loses the ball there handles by searching instead.
* **Bug found in passing:** the reverse manoeuvre checked whether it could stop using the measured speed while the car
  was still accelerating towards its command, and rolled into a wall (Moscow, Zandvoort). Fixed (`_stop_is_clear` uses
  the commanded speed too); this affects only the recovery reverse, not the LAP preset.
* **What would still be needed for kicks to pay** (as concluded in E35): a re-catch that works at walls (approach a resting
  ball from the open side), and a planner that counts the re-catch time it can actually achieve (it predicts +5–17 s;
  measured, even with kick_follow, at best +7.8 s for one kick and negative for most). **E46 did the second part** (the
  catch is modelled where the ball really is, and the car shadows it so the model holds) and dropped the kicks that need
  the first (anything that bounces off a wall): §3.4.

## 7. Challenges

1. **The held ball limits everything.** A pushed ball can be braked and turned only as hard as it rolls out
   (~0.14 m/s² on the car, against 5 m/s² for the car alone):
   * corners and dodges are slow;
   * a stop from 2 m/s needs ~15 m;
   * an obstacle seen 4 m ahead at speed forces a hard stop that loses the ball.

   Measuring the real ball (0.187 m/s², assumed 0.35 before) made every lap ~40 % slower and forced a re-tune: an 8 m
   look-ahead, hold_margin, and a speed-profile reserve.
2. **Sim-to-real gaps found only on the car or in its data:**
   * the camera's colour field of view (55°, not 69° or 87°) and a drooped mount (23.5° instead of 19°);
   * the LiDAR sees the ball and treated it as an obstacle (the car "avoided the ball");
   * remembered phantom obstacles;
   * a VESC deadband that stalled the MPC's gentle starts;
   * the motor ignoring /drive for seconds;
   * an actuator-identification script that gave nonsense for the steering;
   * a planned ball path too close to the walls for the real map.

   Each was diagnosed from bags and logs, reproduced in the simulator where possible, then fixed.
3. **Perception of the ball:**
   * HSV detection fails at distance and in some lighting;
   * there are phantom detections in walls;
   * a ball that stops beside the nose is outside the camera's view, so the car needs reverse-to-look recovery.

   Recovery is also where kicking failed: a kicked ball that comes to rest round a corner or against a wall is slow to
   reach again (§6.3); the kicks that pay (E46) never let it get there.
4. **Real time in ROS.** Under load, the node's callbacks starved the obstacle subscription (collisions only in live
   runs). Fixed with an events executor and a planner thread; /drive went from 9.7 to 20 Hz.
5. **Chaotic sensitivity at speed.** At 1.5 m/s a 5 mm camera-mount change turned a 50.8 s lap into 131.7 s, because one
   ball loss in a corner costs a long recovery. This is why the car config was validated at 0.8 m/s rather than pushed
   higher.
6. **Bugs in our own measuring tools:**
   * the wall-collision metric could not see collisions;
   * the simulated car stopped dead when reversing;
   * benchmark workers ran stale code.

   Each was found by checking results that looked too good, and fixed before comparing.
7. **Kicking.** The outcome of a release depends on ±0.1 rad of heading and on chaotic wall bounces. The planner's
   re-catch model was optimistic: it predicted +11–14 s and the actual result was −7 to −8 s. E46 made the release
   state controlled (straight launch line), moved the planner's judgement to the catch, and made the car able to take a
   rolling ball back without knocking it on; then predictions held (measured savings above the predicted ones), but only
   for straight kicks: the gain is ~1–2.5 % of a lap. A bookkeeping bug (the "seated" timer never reset) had silently
   disabled the soft re-seat on full laps and was found only because three fixes gave bit-identical traces.
   Testing new hardware in simulation also exposed hidden assumptions: the 360° sensor first caught 0 kicked balls
   again because a recovery manoeuvre assumed a forward-facing camera (§6.3).
8. **Limited car time.** Every change had to be tested in simulation first (the "simulation only" rule), so findings
   from the car arrive in batches. Each session needs a precise list of what to record (REAL_CAR_GUIDE §5e/§5f).
