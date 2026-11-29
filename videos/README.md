# Simulation clips

Animated GIFs (open in a browser or image viewer) rendered from the offline simulator's recorded runs with
`ball_dribble/scripts/make_video.py`. The camera follows the car and the clips play at 3× speed.

How to read them:
- **Car outline colour = controller mode.** Green PUSH (ball in the scoop), orange APPROACH/CHASE (going to the ball), red
  SEARCH, purple BLOCKED (waiting), brown REVERSE, blue KICK.
- **Ball:** yellow-green, drawn 2× its real size to be visible, with a 4 s trail.
- **Obstacles:** red.
- **Target:** green circle.
- **Ball path:** grey dashed line.
- **Text box:** time, mode, car speed and ball-to-scoop distance.

**Perception:** clips 01–12 use the *ideal* obstacle perception: the simulator tells the controller about every obstacle
within 4 m and in line of sight. Clips 13–15 use the **LiDAR**: a simulated scan plus the obstacle detector, as on the
real car.

Clips 01–08 are successful runs of the final obstacle configuration (`benchmark.IMPROVED`, 0.5 m/s, open Levine map) from
`ball_dribble/results/r3_final`. Clips 09–15 are on the **closed** loop (`levineclosed`), with the MPC speed-lag fix
(`mpc_lag_comp`), from `results/lapc_*` and `results/lidar_dev_v0.5`.

| Clip | What it shows |
|---|---|
| `01_no_obstacles_0.5ms.gif` | No obstacles: continuous dribbling along the path (level 0). |
| `02_static_gates_level3.gif` | Two 0.55–0.75 m gates and one more obstacle (level 3). |
| `03_static_slalom_level4.gif` | Five-obstacle slalom (level 4). |
| `04_static_narrow_gate.gif` | A 0.55–0.65 m gate plus wall-attached obstacles through a junction (`narrow` s1). |
| `05_ball_hidden_behind_obstacle.gif` | The ball starts 2 m ahead, hidden behind an obstacle: search, approach around the obstacle, push. |
| `06_reverse_when_wedged.gif` | The car wedges at a junction corner, backs up (brown), re-approaches the ball and goes on (level 4 s5). |
| `07_moving_obstacles_crossing.gif` | Obstacles crossing the corridor (`dynamic` s0). Moving obstacles are the optional extension. |
| `08_moving_obstacles_level5.gif` | Static slalom plus a patrolling obstacle (level 5 s1). One of the 2 successes in 10 runs; level 5 is the weak spot. |

### Faster speeds and LiDAR: successes and failures

| Clip | What it shows |
|---|---|
| `09_fast_lap_no_obstacles_2ms.gif` | Full closed lap without obstacles at 2 m/s: 38.2 s with the ball held all the way (0.5 m/s takes 123 s). |
| `10_fast_lap_obstacles_1ms.gif` | Closed lap with 14 obstacles at 1 m/s: success. The whole lap takes 63.5 s; the clip shows the first 40 s. |
| `11_FAIL_2ms_collision.gif` | **Failure.** 2 m/s with obstacles: the car accelerates with the ball towards an obstacle 2.4 m past the start, swerves too late and touches it at ~0.8 m/s. The obstacle so close to the start is an artifact of the lap generator, but the controller should have braked instead (soft MPC obstacle constraint; the safety filter trusts the MPC in PUSH). |
| `12_FAIL_2ms_ball_lost.gif` | **Failure.** 2 m/s: a dodge just before a corner; the ball leaves the scoop, rolls into the corner and is not re-caught. |
| `13_lidar_lap_obstacles_0.5ms.gif` | **LiDAR.** Closed lap with 14 obstacles found by the LiDAR, 0.5 m/s: success. The whole lap takes 126 s; the clip shows the first 70 s at 5× speed. |
| `14_FAIL_lidar_1ms_ball_lost.gif` | **Failure, LiDAR, 1 m/s.** Ball lost in the S-bend between two obstacles on a short side. The same layout succeeds with ideal perception. Not yet diagnosed: late detection (the bend blocks the view) or the LiDAR circles being drawn larger than the obstacles. |
| `15_FAIL_lidar_gate_looks_blocked.gif` | **Failure, LiDAR, 0.5 m/s.** The LiDAR circles are deliberately ~8 cm larger than the obstacles, so a 0.55–0.75 m gate looks shut. The car stops safely before it (purple BLOCKED). Not expected with sparse single obstacles. |

### After the high-speed fixes (`FAST` preset)

The fixes (EXPERIMENT_LOG E15b–E16b):
- the MPC speed command anticipates the speed-loop lag;
- a hard stop is triggered when the plan would really hit something;
- dodges are no sharper than the car can follow at its speed with the ball held;
- the LiDAR runs use smaller planning margins (the detection circles already include a margin) and an 8 m range.

| Clip | What it shows |
|---|---|
| `16_fast_preset_1.5ms_obstacles.gif` | Closed lap, 14 obstacles, 1.5 m/s, ideal perception: 44.9 s, no ball losses. |
| `17_fast_preset_lidar_1ms.gif` | Closed lap, 14 obstacles found by the LiDAR, 1 m/s: 64.2 s, no ball losses (this layout failed before the fixes). |

### Kicking (`kick_mode`)

| Clip | What it shows |
|---|---|
| `18_kick_finish_release_2ms.gif` | **Successful kick, real time.** At 2 m/s the car brakes the held ball to ≈ 1.2 m/s, releases it (car turns blue = KICK) ≈ 1.5 m before the target and stops; the ball rolls into the target circle. 10.42 s vs 10.61 s dribbling only (`results/kick_demo_v2.0`, level 1 s0). |
| `19_kick_corner_FAIL_rolls_back.gif` | **Why corner kicks don't pay here, real time.** An early version released the ball before a 90° corner; it hit the outer wall almost head-on and rolled back behind the car. The current controller re-predicts at the release point and cancels such kicks. |
| `20_measured_plant_obstacle_lap_53.7s.gif` | measured ball (E21–E24): FAST 1.5 m/s, 8 m obstacle look-ahead, hold_margin 0.9: closed lap with 14 obstacles in 53.7 s, 0 losses |
| `21_measured_plant_FAIL_hardstop_before_dodge.gif` | FAILURE (E24): measured ball, obstacles reported only 4 m ahead: the car cannot slow down with the ball held, hard stop before the dodge, ball lost |
| `22_measured_plant_empty_lap_52.8s.gif` | measured ball (E24/E25): dribble only, 5 m/s cap, hold_margin 0.9: empty closed lap in 52.8 s (the held-ball limits keep it at ~2-3 m/s) |
| `23_kick_corner_FAIL_ball_in_corner_pocket.gif` | **FAILURE (E25/E26)**: a committed corner kick; the actual release is 0.2 m / 0.09 rad off the prediction and the ball comes to rest in the corner pocket, where the car cannot get behind it. Why kicks on this loop need a precisely controlled release. No successful corner kick with the measured ball yet |

With the `FAST` preset, 24 laps (`results/lapf_*`) had 0 collisions. Ideal perception: 4/4 laps at 1.0, 1.5 and
2.0 m/s. LiDAR: 4/4 at 1.0, 2/4 at 1.5 and 3/4 at 2.0 m/s.

Summary of the closed-loop laps BEFORE the `FAST` fixes (4 layouts each, dribble only; clips 09–15):

| | 0.5 m/s | 1.0 m/s | 2.0 m/s |
|---|---|---|---|
| no obstacles | success (123 s) | success (63 s) | success (38 s) |
| 14 obstacles, ideal perception | 3/3 | 3/3 | 0/3 (1 collision, 2 balls lost) |
| 14 obstacles, LiDAR | 3/3 | 0/3 (balls lost) | (pending) |

Make more:

    cd ball_dribble
    python3 scripts/make_video.py <results dir> <scenario name> ../videos/<name>.gif --t0 <s> --t1 <s> --title "..."
