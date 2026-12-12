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

### E35 (2026-12-04): kick aids, SIMULATION ONLY (23 f1tenth_racetracks empty laps, SIMMAXKICK; `run_e35_kick_aids.sh`)
| Folder | What |
|---|---|
| `e35_kick_sol3` | + solenoid kicker, up to 3 m/s (`kick_solenoid_dv=3`) |
| `e35_kick_cam90`, `e35_kick_cam360` | + camera 90 deg / 8 m, all-round / 10 m (`--cam fov_deg=45|180 --cam max_range=8|10`); the 360 deg runs hit the look-reverse deadlock (E35c) |
| `e35_kick_sol3_cam360` | both (deadlock as above) |
| `e35_drib_cam90`, `e35_drib_cam360` | SIMMAX (no kicks) with the two cameras: identical to `e34_empty_simmax` |

### E35b (2026-12-04): `kick_follow` re-catch, SIMULATION ONLY (`run_e35b_kick_follow.sh`)
| Folder | What |
|---|---|
| `e35b_drib` | SIMMAX again after the `_stop_is_clear` fix (control) |
| `e35b_kick_follow`, `e35b_kick_follow_sol3`, `e35b_kick_follow_cam360` | SIMMAXKICK + kick_follow; + solenoid 3 m/s; + all-round camera | (the cam360 one hit the look-reverse deadlock: superseded by E35c) |

### E35c (2026-12-04): 360 deg sensor re-runs after the look-reverse fix, SIMULATION ONLY (`run_e35c_cam360_fix.sh`)
| Folder | What |
|---|---|
| `e35c_kick_cam360`, `e35c_kick_follow_cam360` | as `e35_kick_cam360` / `e35b_kick_follow_cam360`, with the fix |

### E36 (2026-12-04): ablation of the car configuration (`run_e36_ablation.sh`; table: `python3 results/ablsum.py results/e36_*`)
LAP at 0.8 m/s with the real-car LiDAR detector (`--perception lidar --lidar-det car`), Levine closed loop: empty lap + `lap5x2` s0-s9.
| Folder | Removed / changed |
|---|---|
| `e36_full` | nothing (the method as deployed) |
| `e36_baseline` | the original controller (`--controller baseline`); it drives at its own 0.5 m/s (the max_speed override does not reach its speed setting) |
| `e36_no_planner` | `ablate_planner`: no obstacle-avoiding path (always the base path) |
| `e36_no_safety` | `ablate_safety_filter`: no safety filter (no stops / no command overrides) |
| `e36_no_ballhold` | `mpc_ball_hold=false`: MPC without the held-ball acceleration / yaw-rate limit |
| `e36_no_lagcomp` | `mpc_lag_comp=false`: no speed-lag compensation |
| `e36_stanley` | Stanley path tracker instead of the MPC in PUSH |
| `e36_lidar4m` | LiDAR obstacle detection range 4 m (instead of 8 m) |
| `e36_no_unstick` | `unstick_time=0`: no reverse when wedged |
| `e36_no_reserve` | `profile_brake_scale=1, hold_margin=1`: speed profile uses the whole ball-hold budget |

### E40-E42 (2026-12-10): the real pusher (V notch) and the car's own parameter stack, SIMULATION ONLY
`scripts/sim_car_config.py`: config/ball.yaml + car_obstacles.yaml + an extra yaml / key=value (`BASELINE` = the original
controller), V-notch pusher, plant wheelbase 0.47 + VESC deadband 0.2, real-car LiDAR detector with the ball in the scan.
Output: one JSON line per episode (with `losses`: time, speed, yaw rate, nearest obstacle, cause), traces in `<name>/`
(git-ignored). Tables: `python3 results/e42sum.py <folder> [--per-run]`.
| Folder | What |
|---|---|
| `e40_speed/` | E40 §9 speed sweep (`run_e40_speed.sh`): empty lap + lap5x2 s0-s5 per config: `v05` (car_obstacles), `car_lap`, `car_fast`, `car_fastest`, `top20` (car_fastest at 2.0 m/s), `*_nolat` (profile_lat_tan 0) |
| `e41_dev/` | E41 dev chain at 0.5 m/s on lap5x2 s0-s5: `v05_oz` (obs_zone_speed 0.3), `v05_ozrj` (+ plan_rejoin 0.10), `v05_ozrjlc` (+ mpc_lag_comp = config/car_notch.yaml), `v05_ozrjlcsf` (+ shadow_fill), `v05_rj`, `v05_us` (unstick_search); `wall/`: ball-against-the-wall pickups (`scripts/make_wall_scenarios.py`, 0/12) |
| `e41_reg_new/`, `e41_reg_old/` | E42 §1 regression (`run_e41_regression.sh`): this code vs 3f02930 (before E39): improved + ideal perception levine2nd levels 0-3 seeds 0-2 (`ideal_l03`); LAP 0.8 m/s with the LiDAR car detector on the E31 lap set (`e31set`) and the E38 moving set (`e38set`) |
| `e42_abl/` | E42 ablation at 0.5 m/s (`run_e42_notch.sh` A): empty lap + lap5x2 s0-s5; `full` = car_notch.yaml, `baseline`, `no_planner`, `no_safety`, `no_ballhold`, `no_lattan`, `yaw_from_hold` |
| `e42_suite/` | E42 115-scenario Levine suite at 0.5 m/s (`run_e42_notch.sh` B): `ours` (car_notch.yaml) vs `baseline` |
| `e43_dyn/` | E43 moving obstacles with the V notch (`run_e43_dyn.sh`): car_notch.yaml at 0.5 m/s, 27 scenarios (Levine laps lap5x2d3 s0-7, levine2nd dynamic / level5 s0-4, race2 / stf1aut / stwall1 / stspielberg laps with movers); `lidar` (real-car detector) and `ideal` (8 m, with obstacle velocities) |

### E45 (2026-12-10/11): the benchmarks on the FINAL CODE (round 5h, what runs on the car), SIMULATION ONLY
Same tool and layout as E40-E42 (`scripts/sim_car_config.py`; deterministic: `avoid_async 0`). `car_obstacles.yaml` = the
full 0.5 m/s car config (= E42's `full` + `approach_hold_speed`). Tables: `python3 results/e42sum.py <folder> --per-run`.
| Folder | What |
|---|---|
| `e45_abl/` | E42 ablation again (`run_e45_final.sh` A): `full` (car_obstacles.yaml) 4/7 laps, 0 collisions (= E42); `no_appr_hold` = E42's full, every run identical |
| `e45_suite/` | 115-scenario Levine suite at 0.5 m/s (`run_e45_final.sh` B): `ours` 55/115 (the same 55 as E42), `baseline` 33/115 (identical) |
| `e45_speed/` | E40 §9 speed sweep (`run_e45_final.sh` C): `v05`, `car_lap`, `car_fast`, `car_fastest`; `*_pre5h` (`run_e45_pre5h.sh`): the same with the round-5h options off |
| `e45_reg/` | regression presets of `run_e41_regression.sh` (`run_e45_final.sh` D): all 27 runs identical to `e41_reg_new/` |
| `e45_opt/` | opt-in options, NOT in the car yamls (`run_e45_options.sh`, `run_e45_more.sh`): `*_trailer` (`mpc_ref_trailer`: the PUSH MPC reference trails the ball path from the car's own pose), `suite_trailer`, `*_ease05` (+ `mpc_ref_ease 0.5`), `*_wall10` (`avoid_wall_margin 0.10`), `*_lt_turn08` / `*_lt_soft` (`mpc_lat_tan 0.64` with `profile_turn_scale 0.8` / `mpc_brake_soft 1.0`) |
| `e45_swing/` | first check of `mpc_ref_trailer` on the laps that fail at the corner after an obstacle (s1, s3, s5) + the empty lap |
| `e45_logs/` | run logs of the E45 scripts |

### E46 (2026-12-11): the "Bonus" — a hybrid dribble / kick controller that pays, SIMULATION ONLY
Preset `simhybrid` (benchmark.py) vs `simmax`; plant `--car max_accel=5 --car max_brake=5 --obs-range 8` (as E34/E35).
| Folder | What |
|---|---|
| `e46_lap_simmax/` | 23 f1tenth_racetracks empty laps, dribble only (`run_e46_laps.sh`): 23/23, identical to E34 |
| `e46_lap_simhybrid3/` | **the result**: same laps with `simhybrid`: 23/23, 19 faster (0.9-6.0 s), none slower, 53.7 s saved in total |
| `e46_lap_simhybrid/`, `e46_lap_simhybrid2/` | intermediate versions (before the catch clearance: 14/23; with it but the seated-time bug: 17/23) |
| `e46_lap_simhybrid_aggr/` | `simhybrid` + `kick_margin 0.2`, `kick_catch_clear 3`: 20/23, 19 faster (70.2 s), 3 lose the ball |
| `e46_bench/` | `scripts/kick_bench.py` corner bench text outputs + `summary.txt`: `baseline/` (SIMMAXKICK + kick_follow, 24 corners), `bounce/` (kicks banked off the corner wall), `straight_e7/` (straight kicks, margin 0.2), `final/` (`simhybrid`), `bounce_final/` (`simhybrid` with bounces allowed: 2 extra plans, both slower) |

### E47 (2026-12-11): project close, SIMULATION ONLY
| Folder | What |
|---|---|
| `e47_final_check/` | final regression (`run_e47_final_check.sh`): `full` (car_obstacles.yaml) and `car_fast` in the car-stack sim, `reg/` = E45 part D: all 41 runs identical to E45 |
| `e47_obs_simmax_v{2.0,3.0}/`, `e47_obs_simhybrid_v{2.0,3.0}/` | `simhybrid` vs `simmax` on 8 F1-track obstacle laps (`lap3x1`, `run_e47_obstacle_laps.sh`): 2.0 m/s identical (no kick pays), 3.0 m/s 1/8 both |

Trace files (`*/traces/*.npz`) of every folder were deleted at the close to save disk space; re-run a folder's script with
`--traces` to get them back (all runs are deterministic).
