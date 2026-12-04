# results/ — what is here (cleaned 2026-11-29)

Every folder is a `benchmark.py` output (`runs.jsonl`, `runs.csv`, `summary.md`, `scenarios/`; `traces/` are git-ignored
and only on the machine that ran them) or a live ROS run (`ros_*`). EXPERIMENT_LOG.md has the context of each.

**Plant:** runs before E21 (2026-11-29) used the *legacy* plant (ball roll 0.35, e_wall 0.45, wheelbase 0.46, scoop apex
0.475, 87° camera without pitch). Reproduce them with `benchmark --legacy`. Everything from E21 on uses the measured
real-car values.

| Folder | Plant | What |
|---|---|---|
| `baseline_v2`, `r3_final`, `r3_final_rev`, `heldout_*`, `speed_v*`, `speed_fix_v*`, `figures/` | legacy | the tables and figures of FINAL_ENGINEERING_REPORT.md |
| `ros_live2/` | legacy | E18 live runs (summaries only) |
| `ros_rt/` | measured ball, old camera | E20: /drive rate before / after (executor, async planner) |
| `rt_check_sync` | legacy | E20: the MPC parameter fast path reproduces r3_final |
| `e21_legacy_check` | legacy | `--legacy` reproduces r3_final |
| `pitch_p*` | measured | E22: camera pitch 15 / 19 / 25 / 30° (69.4° HFOV); `pitch_p19_fov55`: E22b, the real 55.2° x 42.8° |
| `e23_dev_*` | measured | E23: recover_reverse / safety_speed_aware on a 24-scenario dev set |
| `lapv_*`, `e24_*` | measured | E24: closed-loop lap time vs speed cap; levers (8 m range, hold_margin 0.9) |
| `e25_*` | measured | E25: kicking on the empty loop (the e25_kick_* runs had a since-fixed controller error) |
| `kick_clips_*` | measured | E26: finish-release and corner-kick variants (clip 23) |
| `lidar_offline_check` | measured | E26: levels 3/4 with `--perception lidar` offline (also fail: dense pairs) |
| `act_check_*` | measured + measured actuators | E27: cmd_delay 0.06 / speed_tau 0.19 checks |
| `ros_live3/` | measured | live ROS runs after E20–E25 (IMPROVED, LiDAR in the loop, FAST 1 m/s lap) |

Removed on 2026-11-29 (superseded; their summaries remain in git history, e.g. commit `8d4abc2`): `baseline` (replaced by
`baseline_v2`), `iter0_improved`, `r2_improved_e10`, `r4_fast_v0.5`, `dev_*`, `iso_*`, `lidar_dev*`, `fast_dev_v0.5`,
`lapc_*`, `lapk_*`, `lapf_*`, `v5*`, `kick_demo_v2.0`, `ros_live`, `old/`. The `run_*.sh` scripts that made them still
work (they now run on the measured plant unless `--legacy` is added).

### E28 (2026-12-02): LiDAR detector after the first real-car test
| Folder | What |
|---|---|
| `e28_noball_old` | reference: IMPROVED, `--perception lidar`, old detector, scan does not see the ball (12 runs: `e28_scenarios.txt`) |
| `e28_ball_old` | same, scan hits the ball (`--lidar-ball`) |
| `e28_ball_car` | same, real-car detector settings (`--lidar-det car`, final: confirm 3, move_tol off) |
| `e28_badcam_old`, `e28_badcam_car` | 5 runs with a degraded camera (`--cam p_detect=0.5 --cam range_sigma2=0.03`) |
| `e29_lap_car_ball`, `e29_lap_car_noball`, `e29_lap_old_ball`, `e29_A_oldnoball`, `e29_C_ideal8` | E29: LAP preset, 7 laps, LiDAR detector variants / ideal 8 m |

### E30-E32 (2026-12-04): real-car bag, LAP speed, SpatialTrajoptRacing tracks
| Folder | What |
|---|---|
| `e30_clear`, `e30_db02`, `e30_db02_floor`, `e30_carcfg` | E30: E28 set with detector clearing, VESC deadband 0.2 (`--car speed_deadband=0.2`), min_drive_speed floor, full car config |
| `e30_base_*`, `e30_trim_*` | E30: original controller (no obstacles) with deadband / floor / wall_guard / 0.05 rad servo trim |
| `e31_lap_v0.8`, `e31_lap_v0.8b`, `e31_lap_v1.0` | E31: LAP preset at 0.8 / 1.0 m/s, real-car LiDAR detector, 7 laps (`run_e31_speed.sh`, `lapsum.py`) |
| `e31_look_v0.8`, `e31_look_v1.0` | E31: + recover_reverse, track_walls, unseen_roll_max 0.5, recover_look |
| `e32_maps_simfast`, `e32_maps_simkick` | E32: SpatialTrajoptRacing tracks at the car's limits, dribble vs kick (`run_e32_maps.sh`) |
| `e33_kick_v0.8` | E33: Levine lap set at 0.8 m/s + kick stack / finish release (`run_e33_kick.sh`) |
| `ros_live4/` | live ROS runs (gym + LiDAR detector in the loop with the real-car settings `lidar_params:=config/ball.yaml`, `lap08.yaml` = config/car_lap.yaml): lap5x2_s0/s1/s2 |

### E34 (2026-12-04): f1tenth_racetracks, SIMULATION ONLY (SIMMAX / SIMMAXKICK presets, `run_e34_racetracks.sh`)
| Folder | What |
|---|---|
| `e34_empty_simmax`, `e34_empty_simmaxkick` | all 23 tracks (`rt<name>_lap0x0_s0`), empty lap, dribble vs + relaxed kick planner |
| `e34_obs_simmax`, `e34_obs_simmaxkick` | 8 tracks x 2 layouts: `lap6x2` (cluttered: up to 6 static obstacles per straight >= 8 m, 2 per 3-8 m straight) and `lap4x2d4` (up to 4 / 2 static + 4 obstacles crossing the track at 0.2-0.5 m/s) |
| `e34_turn06`, `e34_turn06_brake06` | E34 fix 7: profile_turn_scale 0.6 alone (8 tracks) / + profile_brake_scale 0.6 (the 11 still failing) |
| `e34_kick_phantom` | E34: SIMMAXKICK + phantom_time 0.5 on 6 kick tracks (no change: 0/6) |
| `e34_obs_simmax_v1.5` | the same 16 obstacle laps, SIMMAX with the held-ball speed capped at 1.5 m/s |
| `e34_conf1`, `e34_conf3` | E34: safety_confirm 1 vs 3 on the 4 early obstacle collisions (40 s) |
