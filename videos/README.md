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


### E34 (2026-12-04): f1tenth_racetracks, SIMULATION ONLY, presets at the car's limits (SIMMAX / SIMMAXKICK)

Tracks from `f1tenth_racetracks-main` (1:10 F1 / DTM circuits, 2.2 m wide, 170-550 m), `--car max_accel=5 --car
max_brake=5`, 8 m obstacle look-ahead. Long laps are sped up (the speed factor is printed in each frame); the inset is
the whole track with the car (blue) and the ball. These presets are NOT for the real car (it stays on Levine with
config/car_lap.yaml).

| Clip | What it shows |
|---|---|
| `24_FAIL_simmax_false_hard_stop_then_reverse_into_wall.gif` | **FAILURE, before fixes 5 / 6 of E34.** Sepang at 4.2 m/s: a one-tick penetration of the MPC plan triggers a hard stop (the car cannot stop at the ball's pace from that speed), the ball rolls away; the 1 m/s look-reverse then rolls past its planned stop into the wall |
| `25_FAIL_simmax_monza_misses_target_by_11cm.gif` | **FAILURE, before fix 7.** Monza: the car enters the last corner faster than the profile, cannot brake while turning with the ball held, and the ball passes 0.46 m from the target (radius 0.35): a second lap (297.8 s instead of ~150 s) |
| `26_FAIL_simmax_austin_lateral_oscillation_at_yaw_limit.gif` | **FAILURE, fix 7 half done** (turn reserve only). Austin at 3.4 m/s: the steering is pinned at the held-ball yaw-rate limit (+-0.055 rad), the swing around the path grows to 0.75 m, the safety stop near the wall drops the ball |
| `27_simmax_spielberg_empty_lap_157s.gif` | Spielberg, empty lap, final SIMMAX: 157.3 s, ball held all the way (0 losses), top 3.9 m/s, x5 |
| `28_simmaxkick_budapest_kick_5ms_bounce_back_recatch.gif` | **Kick at 5 m/s, re-caught.** Budapest: release (blue), the ball hits the wall and rolls back past the car; the car backs up to it (brown, `chase_back`) and re-catches it 13 s after the kick (the planner predicted a 13.7 s saving: none in reality). Real time |
| `29_FAIL_simmaxkick_brandshatch_kick_ball_lost_off_line.gif` | **FAILURE: kick at 5 m/s.** Brands Hatch: the ball bounces off the outer wall and stops 0.9 m off the racing line behind the car; the look-reverse does not bring it into view and the car searches a whole lap. Real time |
| `30_FAIL_simmaxkick_spielberg_passes_unseen_ball_then_phantom_push.gif` | **FAILURE after a kick.** Spielberg, 170 s after the kick: coming round a curve the car passes the resting ball 0.5 m to the side, always outside the 55° camera view; then its scoop reaches the stale estimate and it "pushes" a ball that is not there (green, ball-scoop 4 m). Real time |
| `31_simmax_ims_oval_empty_lap_61s_5ms.gif` | IMS oval, empty lap: at the 5 m/s cap the whole way (mean 4.8 m/s), 61.0 s, 0 losses, x2 |
| `32_simmax_monza_empty_lap_184s.gif` | Monza, empty lap, final SIMMAX: 183.5 s (one lap; compare clip 25), 0 losses, top 4.7 m/s, x6 |
| `33_FAIL_simmaxkick_hockenheim_runup_then_kick_called_off.gif` | **FAILURE: a called-off kick.** Hockenheim: the run-up takes the held ball from 2.5 to 4.9 m/s (faster than dribbling allows), the release check then fails and the kick is called off; the car is now too fast for the corner with the ball still held, and loses it. Real time |
| `34_simmax_ims_moving_obstacles_61s.gif` | IMS oval, 8 obstacles, 4 of them crossing the track at 0.2-0.4 m/s: 61.3 s at up to 5 m/s (mean 4.8), 0 losses, 0 collisions (closest pass 2 cm), x2 |
| `35_FAIL_simmax_spielberg_too_fast_to_dodge_with_ball.gif` | **FAILURE: too fast for the obstacles.** Spielberg, 24 static obstacles, 2.4 m/s with the ball held: the car can brake only at the ball's pace (16 m to stop) and turn only gently, within the 8 m it sees obstacles; it hits the first one. Why the obstacle laps are capped at 1.5 m/s (clips 36-38). Real time |
| `36_simmax_v1.5_budapest_48_obstacles_296s.gif` | Budapest, 48 static obstacles, SIMMAX capped at 1.5 m/s: 295.9 s, 0 losses, 0 collisions (closest pass 2 cm), x7 |
| `37_simmax_v1.5_monza_moving_obstacles_314s.gif` | Monza, 22 obstacles, 4 crossing the track at 0.3-0.4 m/s, capped at 1.5 m/s: 314.3 s, 0 losses, 0 collisions, x8 |
| `38_simmax_v1.5_zandvoort_dodges_crossing_obstacle.gif` | Zandvoort, capped at 1.5 m/s: real-time close-up of dribbling past an obstacle while it crosses the track (lap 279.2 s, 0 losses, 0 collisions) |
| `39_FAIL_kick_car_overtakes_ball_then_drives_away.gif` | **FAILURE: re-catching a kicked ball (E35).** Brands Hatch, kick stack with an all-round 10 m sensor: after a 5 m/s release the ball bounces off the outer wall of the next corner (4.7 -> 2.6 m/s in 0.5 s), the car overtakes it, and CHASE then drives on away from a ball it can see (it treats a ball behind it that still rolls forward as one to reach by driving round). The reason for `kick_follow` (E35b, clip 45). Real time |
| `40_whole_method_car_config_lidar_lap_80s.gif` | **The whole method (E36 demo).** The configuration for the real car (`config/car_lap.yaml`: LAP at 0.8 m/s) with the real-car LiDAR obstacle detector in the loop, closed Levine loop with 14 obstacles (`lap5x2_s7`, a layout never used in development): 80.2 s, 0 collisions, 0 ball losses; minimap inset, x4 |
| `41_baseline_same_layout_drives_into_obstacles.gif` | **Baseline for comparison (E36).** The original controller (no obstacle perception or planning) on the same layout as clip 40 (`lap5x2_s7`), same LiDAR scenario: it pushes the ball straight along the path at its own 0.5 m/s and hits the first obstacle at 8.4 s (22 car-obstacle contacts by the 200 s limit; never finishes). First 40 s, x2 |
| `42_solenoid_kick_best_case_spielberg_recaught.gif` | **Solenoid kicker, best case (E35, `e35_kick_sol3_cam360`).** Spielberg: the car pushes at 1.6 m/s, the solenoid adds up to 3 m/s at the release (no run-up), the ball runs ~4 m ahead; the car catches it again after 6.7 s and pushes on at 3.1 m/s. Net effect -0.4 s against dribbling the same stretch (break-even); the lap later stalls. Real time |
| `43_solenoid_kick_spa_recaught_lap_finished.gif` | **Solenoid kicker, Spa (E35, `e35_kick_sol3`).** Kick at 80.9 s; the ball rests round the next bend, the car searches, finds it and catches it again after 12 s; the lap finishes in 238.0 s against 233.2 s for dribbling (-4.8 s). ~x1.5 |
| `44_FAIL_solenoid_kick_sakhir_ball_not_found.gif` | **FAILURE: solenoid kick, typical case (E35, `e35_kick_sol3`).** Sakhir: the released ball stops by the wall beside the bend, ~2 m from the car but outside the camera's view; the car searches, drives past it and is 15 m away 19 s later; the lap stalls. With the stock camera only 1 of 27 solenoid kicks came within 5 s of dribbling (Spa, clip 43); none gained time. ~x1.5 |
| `45_kick_follow_sepang_kick_recaught_gains_ground.gif` | **A kick that gains ground (E35b, `e35b_kick_follow`).** Sepang, kick stack + `kick_follow` (no solenoid): 5 m/s release; instead of racing past, the car follows the ball at a distance, backs up the last metre when it rolls back off the wall, and pushes on after 10.9 s. 100 m past the release the ball is 7.8 s ahead of the dribbling run (2.8 s behind at 60 m); the lap later loses the ball elsewhere. Real time |
| `46_football_whole_method_dribbles_past_5_defenders.gif` | **Football view of clip 40** (presentation cover / "reel" slide): the same run (`e36_full`, `lap5x2_s7`, t 3-22 s) drawn as football, top-down and to scale: the car (true footprint, steered wheels, scoop) wears a sky-blue/white striped number-10 livery; every obstacle is a defender's jersey (team kit, random number) inside its true footprint (tinted patch); the ball is a football (drawn 0.09 m across, real 0.066 m). Past 5 defenders, 0 contacts. x2 |
| `47_football_baseline_runs_into_defender.gif` | **Football view of clip 41**: the original controller on the same layout (`e36_baseline`, t 2-14 s) runs into the first defender ("FOUL!" is shown on every car-obstacle contact in the trace). x1.5 |
| `48_football_zandvoort_1.5ms_past_6_defenders.gif` | Football view, Zandvoort capped at 1.5 m/s (`e34_obs_simmax_v1.5`, `lap4x2d4_s0`, t 97-118 s): past 6 defenders. x2 |
| `49_football_zandvoort_dodges_running_defender.gif` | Football view, same run, t 185-192 s: a moving obstacle (a running defender) crosses the track and the car goes round it. Real time |
| `50_football_full_levine_lap_static_and_moving_defenders.gif` | **Full Levine lap, football view (E38):** `e38_levine_dyn_ideal`, `levineclosed_lap5x2d3_s7`: 14 static + 3 moving obstacles (trails show the movers), car config at 0.8 m/s, **ideal obstacle perception** (with the LiDAR detector, which has no velocity estimate, all 8 such laps had contacts with movers): 81.8 s, 0 contacts, ball within 2 cm of the scoop throughout. Minimap of the whole loop; ends in a goal (posts, crossbar, net; goal line at the near edge of the target circle) with "GOAL!". x4 |
| `51_football_v_notch_0.5ms_slows_past_12_defenders.gif` | **The real pusher (V notch), the car's own parameter stack + `config/car_notch.yaml` (E41)**: `results/e41_dev/v05_ozrjlc`, `levineclosed_lap5x2_s4`, t 0-150 s (12 of the 14 obstacles), real-car LiDAR detector (ball in the scan), plant wheelbase 0.47 + VESC deadband. The car slows to 0.3 m/s ~3 m before each defender and speeds up 1 m past it; no contact, ball in the notch for the whole clip (that lap later lost the ball twice near the end and still finished, 172 s). Minimap. x6 |
| `52_FAIL_football_v_notch_corner_after_defender_ball_rolls_out.gif` | **FAIL, the main remaining loss with the V notch (E41):** `v05_ozrjlc`, `lap5x2_s5`, t 69-80 s: past the defender the car speeds back up to 0.5 m/s, then cannot brake to the corner speed with the ball held (~0.1 m/s²), swings on entry and the ball rolls out of the notch. x1.5 |
| `53_FAIL_football_v_notch_ball_against_wall_cannot_be_seated.gif` | **FAIL, physical limit of the V notch (E41):** a ball resting against the wall (`results/e41_dev/wall`, `wall_s20_L`; 0/12 such scenarios): the notch's tips are 6.6 cm off the centre line and the car is 14 cm wide, so it cannot get the ball into the notch and drives past. x1.5 |
| `54_football_v_notch_ideal_perception_crossing_defenders.gif` | **Moving obstacles with the V notch (E43), obstacle velocities known** (ideal 8 m perception): `results/e43_dyn/ideal`, `levine2nd_dynamic_s1`, t 0-37 s: 1 static + 2 defenders crossing the corridor; 35.3 s to the goal, no contact (3 ball losses, each recovered). x2 |
| `55_FAIL_football_v_notch_lidar_no_velocity_hits_crossing_defender.gif` | **FAIL (E43), the same scenario with the real-car LiDAR detector** (no obstacle velocity): `results/e43_dyn/lidar`, `levine2nd_dynamic_s1`, t 0-15 s: the car keeps pushing at 0.3 m/s and the crossing defender walks into its path at 7.5 s. Pair with 54. x1.5 |
| `56_football_v_notch_ideal_full_lap_14_static_3_moving.gif` | **Full Levine lap, 14 static + 3 moving defenders, V notch, velocities known (E43):** `results/e43_dyn/ideal`, `levineclosed_lap5x2d3_s6`: 169.4 s, no contact (4 ball losses, each recovered). Minimap. x6 |
| `57_football_v_notch_ideal_f1aut_track_lap_with_movers.gif` | **Another track (F1Aut, 95 m), 13 static + 3 moving, V notch, velocities known (E43):** `results/e43_dyn/ideal`, `stf1aut_lap3x1d3_s0`: 238.6 s, no contact (8 ball losses, each recovered). Minimap. x8 |
| `58_FAIL_football_v_notch_brakes_for_crossing_defender_ball_out_then_hit_standing.gif` | **FAIL (E43, velocities known):** `results/e43_dyn/ideal`, `levineclosed_lap5x2d3_s4`, t 3-16 s: the car brakes for a crossing defender (BLOCKED), the ball rolls out of the notch, and while the car stands the defender, which patrols blindly, walks into it ("FOUL!"). x1.5 |
| `59_FAIL_football_v_notch_ball_rolls_out_passing_crossing_defender.gif` | **FAIL (E43, velocities known):** `results/e43_dyn/ideal`, `levine2nd_dynamic_s0`, t 2-13 s: swerving to pass a crossing defender, the ball leaves the notch sideways and the car drives on past it (ball 1.4 m away). x1.5 |
| `60_FAIL_football_v_notch_lidar_standing_in_search_defender_walks_into_car.gif` | **FAIL (E43), LiDAR detector:** `results/e43_dyn/lidar`, `levineclosed_lap5x2d3_s7`, t 104-135 s: searching for the lost ball the car stops in front of a patrolling defender, which walks through the car again and again (the standstill trap of E42 §1; simulated defenders do not stop for the car). x3 |
| `61_FAIL_football_final_config_corner_after_defender_reference_swing.gif` | **Final car config (round 5h), E45:** `results/e45_abl/full`, `levineclosed_lap5x2_s3`, t 58-76 s, 0.5 m/s, V notch, real-car LiDAR detector. After the dodge past two defenders the avoid plan is re-anchored at the ball every 0.25 s and the MPC's rear-axle reference starts beside the car pointing the other way: the car holds 17 deg off the path for 6 s, the ball drifts 0.58 m to the inside, the plan then pulls it back across the path at 30 deg, the car ends 33 deg to the outside of the left corner and the ball rolls out (the lap fails here, as s1 and s5 do). x2 |
| `62_football_trailer_reference_same_corner_ball_kept.gif` | **Same lap and corner with `mpc_ref_trailer` (opt-in, NOT on the car), E45 §5:** `results/e45_opt/v05_trailer`, t 58-80 s: the reference starts at the car's own pose and trails the plan like a trailer towed at the ball; ball within 0.22 m of the path, heading error <= 15 deg, no loss; the lap finishes (173.0 s, 0 losses). x2 |
| `63_football_trailer_reference_full_obstacle_lap_no_loss.gif` | **Full obstacle lap with `mpc_ref_trailer` (opt-in), E45 §5:** `results/e45_opt/v05_trailer`, `levineclosed_lap5x2_s1` (fails with the final config at the corner of clip 61): 14 defenders, 0.5 m/s with the 0.3 m/s obstacle zones, 175.6 s, 0 ball losses, no contact. Minimap. x8 |

Summary (EXPERIMENT_LOG E34): empty laps SIMMAX 23/23, 0 collisions; SIMMAXKICK 2/23 (kicks are chosen and released
on 18 tracks, but the kicked ball is re-caught only 3 times in 22); obstacle laps at 5 m/s 2/16, capped at 1.5 m/s
13/16 clean + 2 finished with a 0-1 mm graze.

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

Football view (clips 46-63; same arguments, `--scoop notch` draws the real V-notch pusher (51-63), default the old channel; the camera follows the track direction; `--seed` changes the defenders'
kits and numbers):

    python3 scripts/make_football_video.py results/e36_full levineclosed_lap5x2_s7 ../videos/46_....gif --t0 3 --t1 22 --title "..."

### E46 (2026-12-11): the hybrid dribble / kick controller that pays, SIMULATION ONLY (preset `simhybrid`)

Each clip is one corner segment (ball held 60 m before the corner, target 40 m after it) run twice: the kick run in
colour, the dribble-only run (`simmax`) as a grey ghost car + ball. Top box: the planner's predicted saving from the
moment it decided to kick, and the saving measured at the same comparison point; bottom: how far the kicked ball is ahead
of the dribbled one, then both finish times. Modes: KICK (blue, the release), SHADOW (orange: following the free ball ~10 cm
behind), PUSH (green). In every clip the car never stops, searches or reverses between release and re-seat (min speed
1.57 m/s). Made with:

    cd ball_dribble
    python3 scripts/make_kick_video.py ../videos/<name>.gif --map rtmonza --corner 0 --speedup 2 [--t1 58]

| Clip | What it shows |
|---|---|
| `64_kick_monza_predicted_1.4s_measured_1.9s.gif` | Monza, corner 0 (after the 197 m main straight): the ball is released on a straight launch line ~18 m before the corner, rolls free while the car shadows it, is re-seated before the corner and pushed through. Predicted 1.36 s, measured 1.85 s; segment 49.9 s vs 51.8 s. x2 |
| `65_kick_austin_predicted_1.3s_measured_1.9s.gif` | Austin, corner 0: predicted 1.29 s, measured 1.85 s; segment 71.2 s vs 72.8 s. x2 |
| `66_kick_mexicocity_predicted_1.2s_measured_1.7s.gif` | Mexico City, corner 0: predicted 1.16 s, measured 1.65 s; segment 54.9 s vs 56.6 s. x2 |
| `67_kick_hockenheim_predicted_0.7s_measured_1.3s.gif` | Hockenheim, corner 0: predicted 0.72 s, measured 1.30 s; segment 54.4 s vs 55.9 s. x2 |
| `68_kick_melbourne_predicted_0.7s_measured_1.2s.gif` | Melbourne, corner 0: predicted 0.74 s, measured 1.20 s; segment 43.4 s vs 44.3 s. x2 |
| `69_kick_sepang_dribble_only_stalls_kick_finishes.gif` | Sepang, corner 1: predicted 1.27 s, measured 1.90 s; the kick run finishes the segment in 53.7 s, the dribble-only run stalls on it (first 58 s shown). x2 |
