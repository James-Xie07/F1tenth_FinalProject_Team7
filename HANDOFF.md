# Handoff — obstacle-aware ball dribbling (project closed 2026-12-11)

Branch `mpc_dribble`, on top of `b3a06b2` (the original code). The project is finished: §0-------- below is the final
state. This file is the entry point for anyone who picks it up again; then `TASK_CHECKLIST.md` (every item closed) and
`EXPERIMENT_LOG.md`. The working prompts (`prompt.txt`, the original task spec, the owner's first-test notes) were removed
at the close; `prompt.txt` is in the git history, and the owner's notes are summarised in §0d and EXPERIMENT_LOG E28.

**Final report (2026-12-14):** `report/Team7_Final_Report.pdf` (10 pages; source, figures and build steps in
`report/README.md`). The top-level `README.md` is the public summary: demo GIFs, results, build and run, with placeholders
for the team list and four YouTube videos.

**Cleanup (2026-12-14):**
- The raw car bags (`bags/`), the owner's ball-detection screenshots, and the HEIC originals in `Mounts/` were removed
  from the working tree. They were never committed. Everything derived from them is in the repo: the E44 numbers, the
  test frames in `ball_dribble/test/data/`, and the photos in `presentation/media/mounts/`.
- The proposal is now `Team7_Project_Proposal.pdf`.
- The two third-party track sources moved to a separate repo, `~/F1Tenth-Race-Optimization`:
  - `racetracks/`: f1tenth_racetracks, GPL-3.0;
  - `spatial-trajopt-racing/`: SpatialTrajoptRacing, MIT.
- `scripts/setup_racetracks.py` and `scripts/setup_trajopt_maps.py` now default to that repo. They are needed only to
  regenerate the committed `maps/rt_*`, `maps/st_*` files.

## 0. Priorities from the project owner (read first)

1. **Static obstacles are the goal.** Moving obstacles (level 5 and the `dynamic` family) are a nice-to-have extension, not
   the focus. Report them separately; do not spend most effort there.
2. **The car must eventually dribble much faster, ~2 m/s in the real world.** Everything so far ran at **0.5 m/s** (see §5).
   Speed is not the top priority yet, but nothing should be built that only works at 0.5 m/s, and the remaining work should
   include a speed study. Real car limits: 5 m/s, 5 m/s² longitudinal, 3 m/s² lateral — not expected to be reached here.
3. Simulation only. No deployment to the physical car without separate review and an emergency stop.
4. **Do not hyper-optimise for continuous contact.** Short contact losses are acceptable when the ball is recovered
   (it usually is, see §7). The figure of merit is the time for the ball to reach the target / finish without collisions,
   not the contact share. The next phase (§9) deliberately gives up contact by kicking the ball at sharp corners.

## 0--------. Project closed (2026-12-11, EXPERIMENT_LOG E47) — the final state

* **What runs on the car:** the final code of round 5h (REAL_CAR_GUIDE §5l): `car.launch.py obstacles:=true
  lidar_obstacles:=true` with `config/car_obstacles.yaml` (0.5 m/s), `car_fast.yaml` / `car_fastest.yaml` for speed.
  Checked once more after all later work: the car stack and the benchmark presets give results identical to E45 (41 runs).
* **Simulation-only results to cite:** obstacle avoidance on the Levine suite (FINAL_ENGINEERING_REPORT §3), 23 F1 tracks
  at the car's limits (E34), the V-notch car stack (E40-E45), kicking that pays on empty laps (E46: 19 of 23 faster, none
  slower), and no kick gain with obstacles (E47).
* **Open, by decision** (TASK_CHECKLIST, all closed): real-car video and team names in the deck (team); `mpc_ref_trailer`
  car A/B (optional, not run); moving obstacles with the LiDAR, late-revealed obstacles at speed, wide obstacles (limits,
  documented). Nothing is half-built.
* **To reproduce anything:** the `results/run_*.sh` scripts re-create every result folder (traces were deleted to save
  space; they come back with `--traces`). Clips: `scripts/make_video.py`, `make_football_video.py`, `make_kick_video.py`.

## 0-------. Bonus (2026-12-11): the kicking controller (EXPERIMENT_LOG E46) — SIMULATION ONLY, read first for kicks

* Owner: why does the kick controller never take over; go through the cost functions; make it predict better and win;
  videos where it predicts a gain and gets it. **Nothing on the car changed**: every new field is opt-in, default off.
* **Why it did not take over** (E46 §2, measured with the new corner bench `scripts/kick_bench.py`): the release state was
  not the planned one (the MPC turned in early: 0.04-0.20 rad, up to 0.4 m off); the vetoes judged the rest point a 40-60 m
  multi-bounce roll would reach 20 s later (chaotic) although the catch model takes the ball back much earlier; the catch
  model "caught" balls zig-zagging across the track after a wall bounce; the re-catch knocked the rolling ball on (PUSH
  before contact, braking limited to the hold budget near the ball, balls caught faster than the profile); the run-up
  could not brake on gentle bends. The ball prediction itself was right.
* **What works: straight kicks** (preset `simhybrid`): the planner picks release point and SPEED, follows every release
  sample to its catch (moving along the path, near it, clear of walls, slowed to the held-ball profile >= 5 m before the
  next curve) and decides on the expected time with a 15 s failure penalty; the car releases on a straight launch line
  (MPC brakes freely after the release step), shadows the free ball ~10 cm behind and re-seats it softly.
  **23 f1tenth_racetracks laps: 23/23 finish, 19 faster than dribbling (0.9-6.0 s), none slower** (E34's kick preset: 2/23).
  Every executed kick measured more saving than predicted. Kicks banked off a corner wall (predicted 5-12 s per corner)
  are **not feasible** with this car / camera / ball (after a bounce the ball cannot be re-caught): `kick_no_bounce`.
* New: `kick.predict_roll_batch`, `LaunchPath`, `TrackingMPC.free_from`, Config `kick_launch`, `kick_lat_tol`,
  `kick_v_options`, `kick_v_min`, `kick_screen`, `kick_offsets_far`, `kick_catch_*`, `kick_fail_cost`, `kick_min_success`,
  `kick_no_bounce`, `kick_follow_pred`, `kick_follow_horizon`, `kick_release_window`; scripts `kick_bench.py`,
  `make_kick_video.py`; `test/test_e46_kick.py` (83 tests pass); clips 64-69; `results/e46_*`, `run_e46_laps.sh`.
* Open (only if wanted): the gain is modest (~1-2.5 % of a lap) because it only exploits the free ball's deceleration vs
  the held-ball profile's reserve; obstacle laps with `simhybrid` were not run; the real car would need a free-rolling
  floor and 3-5 m/s.

## 0------. Round 5i (2026-12-10/11): benchmarks on the final code; the corner swing in the sim (EXPERIMENT_LOG E45) — read first

* Simulation only; nothing deployed; **no car yaml changed**. The final code is still 4c438b7's controller + config.
* **Benchmarks of the final code** (`results/run_e45_final.sh` -> `results/e45_{abl,suite,speed,reg}`): ablation 4/7 laps,
  0 collisions (= E42); 115 suite 55/115 = 48 % (the same 55 as E42; original 29 %); speed sweep empty laps 124.5 / 95.0 /
  86.8 / 79.5 s (= E40), obstacle laps 3/6 at 0.5 m/s and 1/6 at 0.8 / 1.0 / 1.5 (E40: 0/6); regression presets 27/27
  identical to `e41_reg_new`. Round-5h options off at speed (`run_e45_pre5h.sh`): car_fast 1/7 laps (final 2/7), car_fastest
  3 collision runs (final 1). **No regression.** Collisions at 0.8-1.5 m/s: obstacles 4 m after the start hidden behind the
  ball until ~1 m ahead (late-reveal limit, pre-existing).
* **Corner after a dodge (sim):** the PUSH MPC's steady-turn rear-axle reference, after a plan re-anchored at the ball, put
  its first points beside the car pointing the other way (car held 17 deg off the path, ball out at the next corner; clip
  61). New opt-in **`mpc_ref_trailer`** (reference trails the ball path from the car's own pose): 0.5 m/s obstacle laps
  4/7 -> 7/7, car_lap / car_fast / car_fastest 2/7 -> 5 / 5 / 4 of 7, suite 48 -> 56 % (clips 62-63). `mpc_ref_ease`
  (towing point eases onto the path) not better at speed. **On the car's corner swings** (open-loop replay of the Final Run
  pickles): the MPC's wall rows near the inner wall in 3 of 6, which the trailer does not change (E45 §6).
* `mpc_lat_tan 0.64` + `profile_turn_scale 0.8` worse; + new opt-in `mpc_brake_soft` finishes the empty laps again but
  obstacle laps no better: stays off (E45 §7).
* New: `scripts/diag_car_episode.py` (per-tick plan / reference / heading in the car-stack sim), `test/test_e45_options.py`
  (77 unit tests pass, mock ROS, LiDAR node smoke). REAL_CAR_GUIDE §5m (verdict + an optional future trailer A/B).
* Pickles of the Final Run bags were in an old session scratchpad (`/tmp/claude-1000/s/190845678832/scratchpad/final/`);
  regenerate with `scripts/bag_to_run.py` if gone.

## 0-----. Round 5h (2026-12-10): the final car bags and the FINAL CODE (EXPERIMENT_LOG E44) — read first

* Data: `bags/Final Run/lidar_dbg_{basic,notch,fast,fastest}_{1,2}` + logs (untracked; folder name = config: basic =
  0.5 m/s car_obstacles, notch = + car_notch.yaml, fast / fastest = + car_fast / car_fastest.yaml, obstacles on the
  course). Owner: "this is the final bag collection; what you provide is the final code"; basic testing only, benchmarks
  and sims later (prompt.txt).
* 8 runs, 26-55 m each with the deadman held, no full lap, no collision, 13 ball losses: 3 APPROACH re-seating a loose
  ball at ~1 m/s right before a corner (car_fast / car_fastest); 6 corners at ~0.5 m/s with the steering swinging between
  the held-ball yaw limits; 2 safety stops for an obstacle ahead at 0.75-0.85 m/s; 1 sideways loss on a straight at
  1.45 m/s; 1 particle-filter failure. The car_notch A/B: near obstacles 0.34-0.38 m/s instead of 0.5 (obs_zone_speed
  works on the car), 2 losses in 99 m vs 3 in 90 m.
* **Final code changes:** `approach_hold_speed` (new Config field; ball.yaml true): the final approach is capped at the
  held-ball profile. `obs_zone_brake` (new; car_fast / car_fastest true): the obstacle slow-down ramps down from further
  out at speed. **car_obstacles.yaml now contains car_notch.yaml's values** (car_notch.yaml kept, redundant).
  `mpc_lat_tan 0.64` was tried in ball.yaml and **reverted**: the car-stack sim lost the ball in corner C on car_fast /
  car_fastest empty laps (its hard braking floor reaches 0 in corners planned at the full budget).
* Checks: replay old vs final yaml stack on all 8 runs (mode agreement unchanged 91-97 %, no controller errors; APPROACH
  at the ball 0.43-0.61 m/s where the car went 0.71-0.99); 72 unit tests (+2 `test/test_real_car_fixes3.py`), mock ROS,
  LiDAR node smoke; the push node starts with the full car_fastest stack; one-episode car-stack sims reproduce E40 / E42 exactly (0.5 m/s empty 124.45 s and obstacle laps s0 / s2 / s4
  170-172 s, 0 collisions; car_fast 86.84 s / 0 losses; car_fastest 79.5 s / 4), so nothing regressed there.
* Not changed, open: the corner swing (E44 §3: the PUSH MPC's reference near the car changes shape between replans in
  corners; next session in the sim), particle-filter jumps (localisation, not the controller), late obstacles at speed.
* Next session (prompt.txt): benchmarks on the final code (E42 ablation + suite, E40 speed sweep, regression), then sims
  for the corner swing / mpc_lat_tan with a corner reserve. `scripts/eval_detector_bags.py` takes `RUNS=name,...` now.

## 0----. Round 5g (2026-12-10): speed sweep, V-notch obstacle laps in the car-stack sim (EXPERIMENT_LOG E40 §8-9, E41, E42)

* No new bags (newest 12-09 21:05). Simulation only; nothing was deployed.
* **Speed sweep** (E40 §9, `results/e40_speed/`, car stack + V notch): empty lap car_obstacles 123.4 s, car_lap 95.0 s,
  **car_fast 86.8 s with 0 ball losses**, car_fastest 79.5 s with 4 losses (3 on straights braking from 1.1-1.4 m/s), 2.0 m/s
  top 78.7 s / 4 losses; `profile_lat_tan` is needed (car_fast without it does not finish). car_fast stays the fast config;
  car_fastest.yaml unchanged (comment updated).
* **Every obstacle lap failed in the car-stack sim at every speed** (E36's 11/11 was with the old channel pusher). E41
  traced why: dodges at 0.5 m/s throw the ball out of the notch, the plan snapped back to the base path at a corner after
  a dodge, without lag compensation the car did not brake for corners. New opt-in set in **`config/car_notch.yaml`**
  (`obs_zone_speed 0.3`, `plan_rejoin 0.10`, `mpc_lag_comp`): 0/6 -> **3/6 laps, 0 collisions** at 0.5 m/s. Not in ball.yaml
  (no car evidence): REAL_CAR_GUIDE §5k has the A/B and the run order. Still lost: a corner 2-3 m after an obstacle, obstacles revealed late
  behind the ball's LiDAR shadow (`DetectorParams.shadow_fill`, opt-in, no clear closed-loop gain), a ball resting
  against a wall (the notch cannot seat it: physical limit).
* E39 open item (scan-edge tracks beside a standing car): checked on the six 12-09 bags, every stand was the owner
  releasing the deadman; no change (E40 §8, `scripts/edge_tracks_bags.py`).
* **Regression** (E42 §1, `results/e41_reg_{new,old}`, this code vs 3f02930): ideal levels 0-3 12/12 (was 11/12; not
  bit-identical because of E39's always-on safety-filter fix, everything else is opt-in), E31 LiDAR lap set 7/7 in both,
  0 collisions. E38 moving set: static-obstacle contacts 6 -> 1; contacts with walking movers remain (65 -> 95, a
  pre-existing standstill trap: the car stands in SEARCH while a patrolling mover walks through it; `unstick_search`
  reduces it). No velocity estimate for LiDAR tracks: the open item for moving obstacles.
* **Notch benchmarks** (E42 §2-3): ablation at 0.5 m/s, car_notch 4/7 laps 0 collisions vs original controller 1/7 with
  6 collision runs; the held-ball limits, the planner and the safety filter keep their E36 roles. 115-scenario suite:
  48 % vs 29 % (static: 55 vs 31 of 100, collision runs 7 vs 59). **5 of the 7 static collisions: an obstacle wider than
  the LiDAR detector's `max_size` 0.8 m is never reported** (REAL_CAR_GUIDE §5k: use narrower obstacles, or raise it).
* Videos 51-53 (V notch, football view), deck slide "notch".
* **Moving obstacles with the V notch** (E43, test only, owner request): 27 scenarios on Levine, race2, stf1aut, stwall1,
  stspielberg. LiDAR detector 0/27 (the car drives into crossing movers: no velocity), ideal perception with velocities
  5/27 (mostly movers walking into the stopped car; dodging a mover throws the ball out of the notch). Static obstacles:
  5 / 2 contact episodes in 54 runs. Clips 54-60.
* Tools: `scripts/sim_car_config.py` (OUT traces, PERC, DET, SCOOP, WB, BALLSCAN, saved .json scenarios, loss causes),
  `results/e42sum.py` (table + `--per-run` loss list), `--scoop notch` in the video scripts.

## 0---. Round 5f (2026-12-09 night): obstacles vanish up close, corner losses, speed configs (EXPERIMENT_LOG E40)

* Data: `bags/Newer Run/lidar_dbg_1209_{2044,2046,2047,2052}` (0.5 m/s), `_2102` (car_fast, 1.0), `_2104` (car_lap,
  0.8), camera bags, logs (untracked). Owner: "mostly fine, hitches in the corners", "no longer avoids the ball",
  "obstacles disappear when the car gets close", "car_fast performed better". The wheelbase-0.33 comparison was not run.
* Fixed (all opt-in, on in `config/ball.yaml`): LiDAR detector moving-zone cascade (`moving_zone_scans: 0`,
  `large_reseed: true`; real objects near the car covered 51 % -> 93 % in the replay); `seat_from_camera: 0.25` (the
  camera seeing the ball in the notch keeps PUSH through particle-filter heading noise; PUSH while seated 62-96 % ->
  92-100 %, no new false holds); `v_min: 0.3` (the 0.6 floor overrode the corner yaw limit). Tests:
  `test/test_real_car_fixes2.py` (5), walking-person detector test updated; 68 unit tests + mock ROS + LiDAR node smoke pass.
* Answers for the owner: keep `wheelbase: 0.47` (0.47-0.54 measured again; 0.33 predicts the heading 2x worse; check the
  VESC servo gain); car_fast is better because it covers ~1.6x the distance and the ball rides seated at 1 m/s on the
  straights, its losses are the corner issue fixed here; the speed is limited by the corners (yaw limit) and the
  held-ball braking (0.11-0.135 m/s^2), not by top speed (numbers: next bullet).
* Sim with the car's yaml stack (E40 §7): the V notch holds the ball sideways only while it is pressed in, so the
  profile must not brake deep into corners: new `profile_lat_tan: 0.64` in ball.yaml (car_fast empty lap: 2 losses ->
  0). Obstacles that come into view late at speed (< v^2 / 0.27 m ahead) cannot be dodged with the ball held: a physical
  limit, not changed. `config/car_fastest.yaml` = car_fast + 1.5 m/s top, hold_margin 0.9, profile_brake_scale 0.8:
  planned lap 78 s vs 88 s (car_fast); 2.0 m/s would gain 1 s and is never reached on the car's path.
* Open (next session, prompt.txt): benchmark suites with the notch pusher + the car's yaml stack
  (`scripts/sim_car_config.py`); controller tick 8-17 Hz on the Jetson (E40 §6, not changed); LiDAR tracks at the scan
  edge beside a standing car (E39, not re-checked); knowledge docs.

## 0--. Round 5e (2026-12-09 evening): obstacle-mode car runs — "avoids the ball", freezes (EXPERIMENT_LOG E39) — read first

* Data: `bags/lidar_dbg_1209_{1742,1748,1750}` + `bags/cam_dbg_1209_*` (untracked). Tools: `scripts/bag_to_run.py`
  (bag -> pickle), `scripts/replay_controller.py` (current controller on the recorded inputs; 92-96 % mode agreement
  with what the car did on the old code; `--trace t0,t1`, `--set`, `--params`).
* Causes found: (1) safety filter froze the car 8 s next to a LiDAR track overlapping its own footprint (the current
  pose counted as a violation); (2) the real pusher is a V notch, not the modelled channel, and the held box (0.25 m
  ahead, +-0.20 m) called a ball beside / ahead of it "held", so PUSH steered along the path past it; (3) the final
  approach asked for a 45 deg push line the car could not reach and drove past the ball; (4) a 0.37 m particle-filter
  jump put the held ball "behind the scoop"; (5) the car turns only 0.70x as much as `v tan(steer)/0.33`; (6) yaw rates
  above ~0.3 rad/s (start of PUSH, evasive steering) lift the ball out of the notch; (7) one corridor slopes (a free
  ball kept 0.48 m/s for 4.7 s).
* Fixed in `ball_control.py` (safety threshold, held box + hysteresis, reachable approach, pose-jump follow, yaw limit;
  all opt-in `Config` fields) and `config/ball.yaml` (notch 0.50, the new fields, **wheelbase 0.47 effective**;
  `params:=car_wheelbase_033.yaml` puts 0.33 back). Checked with replays at every failure moment, 6 new unit tests,
  the mock ROS test, a node start and 5 sim episodes. **No benchmark suites (owner: car first).**
* Next: the owner drives the car with these settings and records bags (REAL_CAR_GUIDE §5i); then decide from those
  bags. Open: LiDAR tracks at the scan edge beside a standing car; sim near_ball / L3 s1 with the notch.

## 0-. Round 5d (2026-12-09): robust ball detector, camera pose from the floor (EXPERIMENT_LOG E37) — read first

* Owner's biggest blocker: ghost balls in walls / on objects, the car going for them instead of the ball in front of it,
  circles that do not cover the ball. Data: `Ball Detection Issues/` (screenshots) and `cam_bags/cam_dbg{,_2,_3}`
  (camera bags, untracked, 2.7 GB each; the metadata.yaml names cam_dbg_0.mcap but the files are *-001.mcap:
  `read_bag` handles that).
* **New default `detector: robust`** (`ball_vision.detect_robust`): Lab colour y = b* - a* with hysteresis, RANSAC
  circle on the outline that borders known background (scoop / border hidden parts excluded), isolation ring, size vs
  depth, 3-D height. On the bags 0 detections off the ball (old 'core': 32 % off the ball), ~7 ms per frame.
* **The camera was not at 19 deg**: floor fit gives pitch 15.5 (13-17 per frame), roll 4.3, height 0.189 m. The node now
  measures this itself (`auto_floor`, `fit_floor` every 5th frame, median of 15) and logs it every 5 s; configs set to
  15.5 / 4.3 / 0.189 (`cam_roll_deg` new, also in car.launch.py's camera tf).
* Camera stream: ~30 Hz effective (60 / 90 fps requested); 3-4 % of colour frames have no same-stamp depth.
* **Image QoS (12-09, owner's `ros2 topic hz` on the car):** best-effort subscribers on the Jetson lose ~half the
  colour frames (15 Hz colour / 28 Hz depth with the bag's launch; 5 / 16 Hz at 30 fps requested) while the bag
  recorder (reliable) got 30 Hz. ball_detector_node has `image_qos` (default best_effort; config/ball.yaml + car.yaml:
  reliable), logs `input colour / depth / pairs Hz` every 5 s and warns when no pairs arrive (QoS mismatch).
  REAL_CAR_GUIDE §5g. **Confirmed on the car:** pairs 24-29 Hz, ball 100 %, 29-37 ms/frame (Jetson) -> `image_queue`
  2 (drop old frames instead of queueing them). Camera pose re-measured by the node: configs now pitch 15.4 / roll 0.9
  / height 0.187 (was 15.5 / 4.3 / 0.189; ball height 0.036-0.039 m). The car's VS Code camera task sets
  auto_exposure_priority false itself.
* Tests: test_ball_vision.py (8 labelled bag frames in test/data/cam_frames), ros_detector_smoke.py (auto calibration on a
  real frame). Tools: `scripts/ball_detect_tune.py <bag> --floor` (core vs robust, jumps, floor pose).
* Next: the owner re-runs on the car (REAL_CAR_GUIDE §5g), then sends LiDAR bags (obstacle detector next).
* **Presentation** (10 min, 25 slides incl. a football-view "reel" after the demo, speaker notes): https://claude.ai/artifact/R2rLesXtp8MZBR63cSrEk5 — sources and
  generated media in `presentation/` (README there). Placeholders: team names, the real-car video slide.
* Football-view clips 46-50 (`scripts/make_football_video.py`); clip 50 = full Levine lap with static + moving
  obstacles (E38: ideal perception 4/8 clean; the LiDAR detector 0/8 with movers, no velocity estimate).

## 0a. Round 5c (2026-12-04): kick aids, presentation overview, ablations (EXPERIMENT_LOG E35, E35b / E35c, E36)

* **For the presentation / report: `PROJECT_OVERVIEW.md`** (repo root): problem, method, results, baseline comparison,
  demos (sim clips 40 / 41; the real-car run is still to be recorded), ablations, challenges.
* **E36 ablation** (`results/run_e36_ablation.sh`, table `python3 results/ablsum.py results/e36_*`): the car config
  (LAP 0.8 m/s, real-car LiDAR detector) on the closed loop, empty + 10 layouts with 14 obstacles: full method
  **11/11, 0 collisions**; baseline 1/11 (10 runs collide).
  Removing the MPC's held-ball limits (1/11), the MPC itself (Stanley, 5/11), the planner (8/11) or the safety filter
  (9/11, with collisions) hurts; lag compensation / reserve / 8 m range / unstick show no clear effect at 0.8 m/s
  (they matter at higher speeds: E15, E24, E34).
* **E35 kick aids (sim only):** solenoid kicker (`kick_solenoid_dv`), 90 deg / 8 m and 360 deg / 10 m cameras: no kick
  paid over a lap. The re-catch fails because the car overtakes the wall-bounced ball and CHASE drives on (clip 39).
  `kick_follow` (opt-in, E35b) keeps the car behind the kicked ball: re-caught 3 -> 8 of ~23 kicks, 2 kicks ahead of
  dribbling, still no lap gain. The 360 deg sensor exposed a look-reverse deadlock (fixed, E35c: the reverse now also
  needs the ball ahead of the camera; no change for a forward camera); open: the car stalls beside a ball resting
  against a wall (corner pocket, E26).
* `_stop_is_clear` now uses max(measured, commanded) speed (recovery reverse rolled into walls while accelerating);
  only `recover_reverse` uses it, which the car config does not enable.
* Videos 39-45: kick re-catch failure (39), whole method / baseline demos (40 / 41), solenoid kicks (42-44), a
  kick_follow re-catch (45).

## 0b. Round 5b (2026-12-04): f1tenth_racetracks at the car's limits — SIMULATION ONLY (EXPERIMENT_LOG E34)

The real car stays on the Levine map with config/car_lap.yaml (0.8 m/s); nothing here changes its config.
* **Tracks:** `scripts/setup_racetracks.py` -> 23 tracks (`maps/rt_*`, `paths/rt_*`), scenarios
  `rt<name>_lap<n>x<m>[d<k>]_s<seed>` (`d<k>`: k obstacles crossing the track). `results/run_e34_racetracks.sh`.
* **Presets `simmax` / `simmaxkick`** (benchmark.py; `--car max_accel=5 --car max_brake=5 --obs-range 8`): 5 m/s, the
  sim ball's own rolling deceleration, plus the fixes E34 needed (all opt-in Config fields; defaults unchanged).
  Empty laps **23/23, 0 collisions** (mean 1.5-2.4 m/s, IMS oval 4.8: the held ball, not the cap, limits the laps).
* **Obstacles:** at 5 m/s 2/16 (the held ball cannot stop or turn within the 8 m it sees); with `--set max_speed=1.5
  --set mpc_max_speed=1.5` 13/16 clean + 2 finished with a 0-1 mm graze.
* **Kicking:** now chosen and released, but the ball, sent 20-50 m ahead round corners, is rarely found again with the
  4 m / 55 deg camera (3 of 22 re-caught; actual saving -7 to -8 s where predicted +11 to +14 s). Open if kicking is
  ever wanted: keep the ball in view after a release, and a run-up that cannot leave the car too fast to keep the ball.
* Videos 24-38 in videos/ (index: videos/README.md).

## 0c. Round 5 (2026-12-04): real-car bag lidar_dbg_1203_1648, LAP speed, trajopt tracks, kicking — read this first

Owner's second car session (bag, deadman held throughout) and questions. Details: EXPERIMENT_LOG E30-E33,
REAL_CAR_GUIDE §5f (what the owner does next).
* **Stalls, type 1 (16.5 s of 99 s): the motor ignored /drive.** 0.5 m/s commanded, free road, VESC speed exactly 0
  for 1-5 s. Downstream of the controller (mux priority / joystick link / safety node / VESC fault). ball_push_node now
  warns when it happens; REAL_CAR_GUIDE §5f lists what to record.
* **Stalls, type 2: commands below the VESC deadband** (~0.2 m/s; MPC from standstill asks 0.05 m/s). Fixed:
  `min_drive_speed: 0.3` (ball.yaml). Simulator: `--car speed_deadband=0.2` reproduces the stall.
* **"Avoids the ball": phantom balls inside walls** (16 % of detections). Fixed: `ball_wall_reject`. Camera pitch
  measures 23-24° (configured 19°, camera drooped): owner to fix the mount or set cam_pitch_deg.
* **Obstacle memory (owner's question):** remembered obstacles are now removed as soon as the scan sees through their
  place for 3 scans (`clear_scans`), or after 20 s unseen when > 2 m away (`stale_time`). Bag replay: 3.5 -> 1.2
  obstacles on average.
* **Walls:** `wall_guard` runs the footprint safety filter (a discrete CBF-style filter) also without obstacle mode;
  wider margins in car_obstacles.yaml. Servo offset / wheelbase unchanged (owner).
* **LAP speed (task 1):** 0.8 m/s 7/7, 1.0 m/s 4/7 (ball escapes in a corner, rests beside the nose, out of the
  camera's view). config/car_lap.yaml is now 0.8 m/s. Opt-in estimator / recovery options for that case
  (`unseen_roll_max`, `recover_look`) find the ball again but do not get it out of the corner: off.
* **Kicking / finish release (tasks 2, 3):** at 0.8 m/s never predicted to save time; on the trajopt tracks only on
  Spielberg / wall1. No lap gain exists to tune for at the current ball (roll decel 0.15) and held-ball braking.
* **Live ROS (task 4):** car_lap.yaml + LiDAR detector with the real-car settings in the loop: 3/3 laps, 0 collisions,
  20 Hz (results/ros_live4). New launch argument `lidar_params:=` (sim_obstacles.launch.py).
* **SpatialTrajoptRacing tracks:** `scripts/setup_trajopt_maps.py` -> maps/st_*.yaml + paths/st_*.csv, scenario names
  `st<name>_lap<n>x<m>_s<seed>`; presets `simfast` / `simkick` (`--car max_accel=5 --car max_brake=5`). Empty laps 6/7,
  sparse obstacle laps 2-3/7, 0 collisions; mean speed 0.6-1.1 m/s (2.1 on Spielberg): the held-ball braking budget,
  not the 3 m/s cap, limits the lap.
* **Bug fixed:** a reverse manoeuvre started at speed turned to full lock while braking and drove into the wall
  (recover_reverse at > 1 m/s; E32).
* Next: owner's car session (REAL_CAR_GUIDE §5f); then, if faster laps matter, getting a ball out of a corner when it
  rests against the wall beside the nose (the >= 1 m/s failure), and the held-ball braking budget (hold_margin,
  scoop shape) which limits every track.

## 0d. Round 4 (2026-12-02): first real-car test findings (owner_findings.txt)

The owner ran the car on 2026-12-01. Results and what was done (details: EXPERIMENT_LOG E28, REAL_CAR_GUIDE §5e):
* **`car.launch.py` without obstacles works well** on the car: it detects, recovers and dribbles the ball for most of
  the lap. It loses the ball only very close to a wall.
* **LiDAR obstacle mode failed on the car** (swerved away from the ball at the last moment, stalled, phantom obstacles
  on an empty track). Causes found: (1) the real LiDAR sees the ball, which the simulator never modelled; the detector
  removed ball points only near the ball *estimate*. (2) Wall points off the map from pose and timing errors became
  remembered obstacles. (3) `ball_push_node` clipped the REVERSE speed to 0, so the "stall with only the wheels
  turning" was the unstick manoeuvre that could not reverse. Fixed: ball-proof and person-proof detector settings
  (`CAR_DETECTOR` in config/ball.yaml), pose interpolation, diagnostics (`~/points`, stats log), node-side ball
  filter, reverse allowed in REVERSE mode. NOT reproduced offline: `benchmark --perception lidar --lidar-ball` (the
  simulated scan now hits the ball) succeeds with the old detector too, even with a degraded camera, because the sim's
  ball estimate stays within the 0.15 m exclusion. (1) and (2) are hypotheses backed by the owner's /lidar_obstacles
  logs; (3) is certain. The new settings were checked for regressions: 0 collisions, same success as the reference
  (E28). The next car session's hand-push bag (REAL_CAR_GUIDE §5e, `scripts/replay_lidar_bag.py`) will settle it.
* **Corner clipping:** the real-car path `levine_ball_path.csv` keeps the ball only 0.30 m from the walls. On the
  Levine SLAM map that puts the car body 3–6 cm from the walls in corners and 13 cm into one wall. ball.yaml now uses
  the centred `ball_path_levine2nd.csv`; `scripts/make_car_path.py check|build` checks or builds a path for any map.
* **identify_actuators bug:** the whole-run heading fit without a trim term returned steer_tau 0.49 / wheelbase inf for
  ~1° of servo trim (reproduced exactly). Fixed (steering window, trim estimate, swing / pose-rate checks,
  background-thread recording). The owner should re-run it.
* **Ball detection:** new default `detector: core` (inscribed circle + size check vs depth / ground plane), 4/4 on
  the owner's screenshots vs 0/4 for the old rule. Pitch self-check log. The screenshots suggest the optical axis is
  at ~23.5°, not 19° (x/y barely affected).
* **Camera mount** cam_x 0.295, cam_y 0.035, cam_z 0.175 everywhere (configs, detector default, simulator camera,
  ball_sim_node, pitch study). `--legacy` keeps z 0.18.
* New tools: `scripts/replay_lidar_bag.py` (detector replay on a real bag, old vs new), `scripts/ball_detect_tune.py`
  (detector settings on a camera bag or images), `scripts/make_car_path.py`, `test/ros_detector_smoke.py`.
* E29: LAP preset (1.5 m/s) with the real-car detector: only 2–3/7 obstacle laps succeed (ball losses dominate,
  also with ideal perception), so `car_lap.yaml` is marked NOT VALIDATED. The detector's min_width was rejecting the
  slivers of partly hidden obstacles (fixed: occlusion edges and confirmed tracks are kept). **The held ball shadows
  ±7° straight ahead if the LiDAR sees it**: hardware check in REAL_CAR_GUIDE §5e.
* Next (in order): owner's car session (REAL_CAR_GUIDE §5e) and analysis of its bags; ball-loss robustness at
  1.5 m/s on lap5x2 (prompt task 1); then prompt tasks 2–5; SpatialTrajoptRacing maps (owner: later).

## 1. What is running / latest state (2026-11-29)

* Owner's direction (2026-11-29): **lap time on the closed loop with sparse static obstacles, and making kicking pay
  off.** Moving obstacles, dense / slalom layouts: not needed (owner places sparse static obstacles).
* **Real time (E20):** ball_push_node uses rclpy's EventsExecutor (`executor` parameter), faster MPC parameter
  updates, and the planner in a background thread (`avoid_async: 1` in the ROS configs). Live /drive 9.7 → 20.0 Hz,
  tick p95 16 ms. The node logs tick timing every 5 s.
* **Measured real-car values everywhere (E21):** wheelbase 0.33, scoop apex 0.52, LiDAR offset 0.275, ball rolling decel
  0.187 (controller 0.15), e_wall 0.563 (0.547–0.609), along-wall speed kept 0.598. `benchmark --legacy` reproduces
  every result before E21 (verified against r3_final). Scenario generation keeps its old geometry;
  `scenarios.start_pose` puts the ball in the real scoop.
* **Camera (E22):** the colour FOV and the mount are modelled. 30° pitch saw the ball only up to ~1 m; **19°
  recommended** and now the default everywhere (REAL_CAR_GUIDE §5d). Owner to re-mount and check.
* **Consequence of the measured ball:** held-ball braking budget 0.75 × 0.15 = 0.11 m/s² (was 0.26). Dribbling is much
  slower: empty closed lap ~60 s at 1.5–2 m/s caps (was 44.5 / 39 s). With 14 obstacles at 1.5 m/s: 137–144 s, 3–5 losses
  (hard stops before dodges the held ball cannot make; obstacles reported 4 m ahead). E24 in progress.
* **Kicking (E25, in progress):** with the measured ball the planning model gives ~9 s robust saving per lap
  (±0.1 rad heading, e_wall range), 24 s with an exact heading (`scripts/kick_potential.py`). `kick_commit` (opt-in)
  fixes E17d: commit point where the run-up can still be called off, then a release without late cancellation.
* Recovery (E23, opt-in): `recover_reverse` backs up when the ball is lost close by and out of view, and sweeps the camera
  when the ball was never seen. `safety_latch` (opt-in). Not in a preset yet.
* New tools: `scripts/profile_tick.py`, `identify_actuators.py` (owner: cmd_delay / lags), `camera_pitch_study.py`,
  `check_ball_visibility.py`, `kick_potential.py`, `map_with_obstacles.py`. Foxglove: `/ball_sim_node/scene` (car, scoop,
  ball). `sim_obstacles.launch.py`: the gym's LiDAR now sees the obstacles; `lidar_obstacles:=true` runs
  lidar_obstacle_node in the loop.
* E24 result: best dribble-only = FAST + 8 m obstacle look-ahead + hold_margin 0.9: 53.7–56.5 s laps with obstacles, 0
  losses, but one 1 mm graze (E27, measured actuators cmd_delay 0.06 / speed_tau 0.19: graze gone, s2 now one ball loss
  133.6 s; s0/s1 50.8 / 52.5 s; steer_tau not measured yet). E25: kicking is safe now (commit point, wall-aware tracker, position tolerance) but gives
  no gain yet: the kicked ball's outcome is very sensitive to the release state on this narrow loop.
* **Live (E26, results/ros_live3):** IMPROVED 5/5 live successes (levels 0–4, 0 contacts, ~20 Hz). Closed lap with 14
  obstacles, FAST 1 m/s: with the LiDAR in the loop success 67.3 s, 0 contacts; with ground-truth obstacles 67.2 s but 1
  obstacle contact (the E24 curve graze). `lidar_obstacles:=true` works (runs the node as a module).
* Results cleaned up 2026-11-29: see `ball_dribble/results/README.md`. Clips 20–23 (videos/README.md).
* **Next (in order):** (1) kick gain: centre the ball and hold the heading before the release, re-test the corner-61
  release; (2) fix the dribble graze, validate with `--perception lidar`, make a preset; (3) live ROS runs with the new
  settings, incl. `lidar_obstacles:=true`; (4) owner: re-mount the camera at ~19°, run identify_actuators.py.

## 2. State of the code

The original controller is unchanged when `obstacle_mode` is false (default). Obstacle-aware behaviour is opt-in through new
`Config` fields in `ball_control.py`, which are automatically ROS parameters of `ball_push_node`. The tuned preset is
`benchmark.IMPROVED` (same values in `config/sim_obstacles_levine2nd.yaml`).

| File (under `ball_dribble/`) | Status |
|---|---|
| `ball_dribble/obstacles.py` | new — circle/box obstacles, static/moving (patrol), SDF + gradient (vectorised), `World` wall+obstacle field, ball–obstacle contact, exact car-outline clearance, footprint disc cover |
| `scenarios.py` | new — seeded generator, levels 0–5, 11 families, spawn exclusion, disc-bottleneck + Hybrid-A\* kinematic feasibility, JSON save/load |
| `episode.py` | new — instrumented closed-loop runner (same plant/sensor model as `sim.run`), all spec metrics, events, traces, debug `hook` |
| `benchmark.py`, `report.py`, `plotting.py` | new — parallel seeded benchmark CLI, tables/comparisons, trajectory figures |
| `avoid_planner.py` | new — Frenet DP (+ optional curvature-aware DP, `avoid_dp_order=2`) + Clarabel QP replanning of the ball path; footprint wall check; tight-margin fallback; moving-obstacle prediction with wall reflection |
| `push_mpc.py` | extended — optional footprint-disc obstacle and wall rows with separate per-step slack, ball-hold constraint, terminal/Δa terms, solver choice, solve stats. Default `MPCConfig` builds the original QP |
| `ball_control.py` | extended — `obstacle_mode` integration, target stop, blocked stop, safety filter (trusts the MPC prediction in PUSH), obstacle-aware approach staging, unseen-ball search; `PathRef(data=...)`; profile loops ~5× faster (bit-identical) |
| `physics.py`, `track.py`, `mapwalls.py` | **metric bug fix**: signed wall distance `sdist`; `wall_clearance` uses it (the unsigned field is 0 inside walls, so wall hits were never counted, also in the original `sim.run`) |
| `ball_push_node.py`, `ball_sim_node.py`, `ros_obstacles.py` | obstacles via `obstacle_file` / MarkerArray `obstacle_topic`; `~/plan`; sim node: obstacle physics, camera occlusion, `~/obstacles`, `~/car_collision`, `ball_x/ball_y` |
| `launch/sim_obstacles.launch.py`, `config/sim_obstacles_levine2nd.yaml` | ROS sim launch from a scenario JSON (start pose, ball, target, obstacles) |
| `scripts/run_ros_scenario.sh`, `scripts/ros_episode_monitor.py` | one scored live ROS run |
| `test/test_obstacles.py`, `test_scenarios.py`, `test_avoid_mpc.py`, `test_ros_obstacles.py` | new tests |

Last verification: `python3 -m pytest test/` passed (24) + `test/test_ros_obstacles.py` (3) + `test/mock_ros_test.py`
(PASSED). Only launch/config/script files were added afterwards; the suite was not re-run after them.

## 3. Results (`ball_dribble/results/`)

**Final results: FINAL_ENGINEERING_REPORT.md §3** (`r3_final`, `baseline_v2`, `heldout_*`, `speed_v*`). The E10 table below
is kept for history. E10 controller, full suite (`r2_improved_e10/`, 115 scenarios, 0.5 m/s):

| | runs | success | runs with a car collision | other failures |
|---|---|---|---|---|
| Static obstacles (levels 0–4, all families except `dynamic`, `blocked`) | 95 | **84 (88 %)** | **0** | 10 stalls, 1 ball lost behind the car |
| Moving obstacles (level 5, `dynamic`) | 15 | 9 | 6 (all level 5) | — |
| `blocked` (infeasible on purpose) | 5 | — | 0 | 4 controlled stops holding the ball, 1 ball lost |

Overall 93/115 (81 %); 0 wall collisions; 0 MPC failures; MPC 12.9 ms mean. Stalls by group: level 4 (3), `near_target` (3),
level 2, `direct`, `near_ball`, `sudden` (1 each). Per group: `python3 -m ball_dribble.report table results/r2_improved_e10`.

| Folder | What | Trust |
|---|---|---|
| `baseline/` | E0, original controller, 115 scenarios: 26 % success, 252 car–obstacle collisions | Obstacle collisions, contact, time, MPC valid. **Wall-collision column invalid** (bug above; post-hoc 1/115 runs touched a wall). `ball_obs_impacts` over-counted. Scenario set predates the `blocked`/kinematic generator fixes (only `blocked` s0–4 and level 4 s4 differ) |
| `r2_improved_e10/` | current controller, full suite | valid; same scenario set the next baseline run will use |
| `iter0_improved/` | E1, first obstacle-aware version | superseded (77 % reported, 61 % with walls counted) |
| `dev_e7d/` | 41-run dev sample after E7d | historical |
| `ros_live/` | one live ROS-simulator run (f1tenth_gym dynamics), level 2 s0 | success, 29.8 s, 0 collisions. The `ball_sim_node` traceback in the log is an `ExternalShutdownException` at SIGINT after the run |
| `figures/baseline_examples.png` | baseline trajectories | |

`*/traces/` (per-run `.npz`, ~40 MB) are git-ignored but on disk; `report.py plot` needs them. A fair baseline-vs-improved
comparison still needs `baseline_v2` (same scenarios, fixed metrics).

## 4. How to watch the simulations

All commands from `ball_dribble/` with the workspace venv active (`source ~/roboracer_ws/.venv/bin/activate`).

**A. Offline simulator + trajectory figure (fast, deterministic, no ROS).** Same scenario, original vs improved:

```bash
S="levine2nd_level0_s0 levine2nd_level3_s0 levine2nd_level4_s0 levine2nd_narrow_s1"   # level0 = no obstacles
python3 -m ball_dribble.benchmark --controller baseline --scenarios $S --out results/view_base --traces
python3 -m ball_dribble.benchmark --controller improved --scenarios $S --out results/view_impr --traces
python3 -m ball_dribble.report plot results/view_base results/view_impr --labels original improved --scenarios $S --out results/view.png
```
Figures can also be drawn straight from the existing runs, e.g.
`python3 -m ball_dribble.report plot results/baseline results/r2_improved_e10 --labels original improved --scenarios levine2nd_level4_s0 --out results/l4.png`.

**B. Live ROS simulator (real time, f1tenth_gym car dynamics).**

```bash
source /opt/ros/jazzy/setup.bash && source ~/roboracer_ws/install/setup.bash
python3 -c "from ball_dribble.scenarios import generate; generate(0,0).save('results/l0.json'); generate(3,0).save('results/l3.json')"
ros2 run foxglove_bridge foxglove_bridge                                                        # terminal 1 (viewer)
ros2 launch $PWD/launch/sim_obstacles.launch.py scenario:=$PWD/results/l3.json                   # terminal 2: improved
ros2 launch $PWD/launch/sim_obstacles.launch.py scenario:=$PWD/results/l3.json obstacle_mode:=false   # original controller
ros2 launch $PWD/launch/sim_obstacles.launch.py scenario:=$PWD/results/l0.json                   # no obstacles
```
In Foxglove (https://app.foxglove.dev, connection `ws://localhost:8765`) add a 3D panel with `/map`, `/ball_sim_node/marker`
(ball), `/ball_sim_node/obstacles`, `/ball_push_node/plan` and `/tf`; `/ball_push_node/mode` shows the mode. The real ball is
6.6 cm; `ros2 run ball_dribble ball_viz_node` publishes an enlarged one. The launch runs the Python nodes with
`$VIRTUAL_ENV/bin/python3` (see §6) and starts the gym bridge headless. Scored, non-interactive run:
`scripts/run_ros_scenario.sh results/l3.json results/ros_l3 90`.

Verified: the scored run (`run_ros_scenario.sh`) on level 2 s0. **Not yet verified:** the Foxglove viewing setup above and
`obstacle_mode:=false` through this launch file.

## 5. Speed: where 0.5 m/s comes from and what has to change for ~2 m/s

Verified facts:
* Every obstacle run used `max_speed = 0.5`. More importantly, `push_mpc.MPCConfig.max_speed = 0.50` and `max_accel = 0.45`
  are **hard caps**: `BallPusher` builds the MPC with `min(cfg.max_speed, MPCConfig().max_speed)`, so raising `max_speed`
  alone does nothing in PUSH with MPC. They need to become `Config` fields (e.g. `mpc_max_speed`, `mpc_max_accel`).
* Without obstacles the original Stanley push mode reached 2.5 m/s on the race2 track (lap 25.1 s, 91 % contact, seed 1);
  MPC mode at the same setting stayed at 0.5 m/s (lap 64.3 s). Nothing faster has been tried with obstacles.

The binding limit is the ball, not the car. The scoop can push the ball but never pull it back, so the car may only
decelerate (including the `w²·x_b` turning term) as hard as rolling friction slows the ball:
`decel + x_b·w² ≤ hold_margin · ball_roll_decel` = 0.75 × 0.35 = **0.26 m/s²** with the current (unmeasured) values.

| Consequence at the current ball parameters | 0.5 m/s | 1 m/s | 2 m/s |
|---|---|---|---|
| stopping distance with the ball held, `v²/(2·0.26)` | 0.5 m | 1.9 m | **7.7 m** |
| max ball-path curvature from the yaw-rate limit `w ≤ √(0.26/x_b)` = 0.72 rad/s | 1.4 1/m | 0.72 1/m | 0.36 1/m (R ≥ 2.8 m) |
| car lateral limit 3 m/s² for comparison | — | 3 1/m | 0.75 1/m |

Dodging a 0.3 m obstacle in the 1.5 m Levine corridor needs ~0.5–0.75 1/m, so at the current `ball_roll_decel` dodges
cap the speed at ~1–1.4 m/s and stops/targets need several metres. The real value of `ball_roll_decel` (placeholder 0.30
in the real-car YAMLs) decides how fast this can go: measure it first (`scripts/calibrate_ball.py`).

To try higher speeds (in this order):
1. Measure `ball_roll_decel`; set `hold_margin` (0.75) for the margin wanted.
2. Expose and raise the MPC caps (`MPCConfig.max_speed`, `max_accel`, `max_brake`) through `Config`; raise `max_speed`.
3. Fix the speed-profile floor: `PathRef._profile` applies `v_min` (0.6) after the cap; at high speed it must not override
   the corner limits. Use `lat_accel_limit` (≤ 3 m/s²) for the car's own cornering limit.
4. Scale look-ahead with speed: `avoid_window` (7 m) ≥ stopping distance + ~3 m; `mpc_horizon_s` × v ≥ ~3–4 m;
   obstacle perception range (`episode.ObstaclePerception`, 4 m; camera `max_range` 4 m); `safety_time`; `tight_speed`.
5. Planner curvature cap `avoid_kappa` (0.75) must fall with speed (yaw-rate limit above), or the planner should get a
   speed-dependent cap / the speed profile must slow down for planned dodges (it does via `PathRef` curvature, check it).
6. Benchmark with `--set max_speed=1.0` etc. on the static suite; report success, contact and time vs speed.

## 6. Environment notes

* The workspace entry points were built with `/usr/bin/python3`, which lacks CVXPY/Clarabel/f1tenth_gym, so the stock
  `ros2 launch` of the MPC profiles (`sim_levine2nd.launch.py`) fails at import here. Putting the venv on `PYTHONPATH`
  breaks SciPy's compiled extensions. `sim_obstacles.launch.py` uses `python:=$VIRTUAL_ENV/bin/python3` (default). The
  clean fix is rebuilding the workspace with the venv active (`colcon build --symlink-install`), which writes outside this
  repo, so it was not done.
* Benchmarks: 4 cores, `--jobs 3`, a full suite takes ~25 min; the simulator is deterministic regardless of load, only
  the measured solve times depend on it.

## 7. Key findings so far

* Baseline: good without obstacles (100 % contact, 0 MPC failures in 67 568 solves), obstacle-blind with them.
* The original MPC predicted only the car, and the ball-hold braking limit lived outside it (MPC planned 0.55 m/s²,
  execution allowed 0.26). Both are now in the MPC.
* Fixed along the way: wall-blind avoidance (E7), planner curvature linearisation and side flip-flopping (E7c), OSQP
  iteration limits (E3/E4 → Clarabel), safety filter fighting the MPC (E9), hidden ball never searched (E6).
* **Ball recovery works well; contact loss is not the main failure.** In the 95 static runs of `r2_improved_e10` there were
  72 contact-loss events (> 0.3 s without touching) in 43 runs; 69 were recovered, and 35 of those runs still succeeded.
  Recovery also handles a ball that starts away from the car: `approach_angle` 5/5 (ball off the path, car at an angle),
  `between` 5/5 (ball hidden behind an obstacle, found by searching), `separation` 4/5 (ball knocked away twice).
* How recovery works (original design, made obstacle-aware): the Kalman tracker predicts the free ball with the rolling
  model and the camera latency; APPROACH plans a Hermite curve to a staging point 0.6 m behind the ball, pointing along the
  path, then closes in on a line at ball speed + 0.15 m/s; CHASE follows the path to a ball that is far ahead; SEARCH
  drives along the path (with `search_unseen_speed` also before the ball has ever been seen).
* Recovery limits: the car only drives forward, so a ball that ends up **behind** it is reached by going round the loop
  (63 m) — the one unrecovered `separation` run. The camera sees ±43.5° and 0.28–4 m, and obstacles occlude it. A known,
  unfixed estimator weakness: when the ball sticks against something while the car moves on unseen, the contact-aware
  prediction can keep a "phantom" ball in the scoop (seen once in E1 with a wall-penetrating car); a missing-detection check
  (ball predicted inside the visible zone but not detected for ~0.5 s → lost) would fix it.
* **10 of the 11 static failures are stalls** (the 11th is the ball knocked behind the car, `separation` s3): the car stops
  at a tight junction corner (planner reports "blocked", or plans a path the car cannot follow) and cannot continue
  forward. 7 stalls had a contact loss beforehand (in 5 the ball had already been recovered), 3 had none (`near_target` s2,
  s3, `near_ball` s4). Part of the cause is that the controller insists on
  keeping the ball held (ball-hold constraint, ball-aware speed profile, car-plus-ball footprint): the kick mode of §9 is a
  natural answer for exactly these corners.

## 8. Next steps (in order) — items 1–5 and 7 done 2026-11-28 (sweeps cut short by decision, see FINAL_ENGINEERING_REPORT §3.8)

1. Run `baseline_v2` (done 2026-11-28, `results/baseline_v2`) for a fair comparison and as the regression check that
   `obstacle_mode=false` reproduces `baseline/` apart from the corrected metrics; commit `r2_improved_e10` and it.
2. Fix the static-obstacle stalls (§7); E8 (`avoid_dp_order=2`) is one candidate (`r3_improved_dp2` run in the queue file).
3. Held-out validation (levels with seeds 10–19, families 5–9), baseline and final.
4. Parameter sweeps on a static dev subset (`avoid_margin`, `mpc_obs_margin`, `mpc_horizon_s`, `hold_margin`).
5. Speed study (§5).
6. A few more live ROS runs per level; verify the viewing commands in §4.
7. Write `FINAL_ENGINEERING_REPORT.md` (comparison tables, per-level results, plots), fill `PARAMETER_TUNING_GUIDE.md` §G
   (new parameters, incl. the speed-related ones), update the package README.
8. Lower priority: catch `ExternalShutdownException` in the nodes' `main()`; phantom-ball check (§7); moving obstacles.
9. **Then the next phase: the hybrid dribble/kick controller (§9).** Do not spend the obstacle-avoidance phase squeezing out
   the last contact losses; fix stalls and collisions, then move on.

## 9. Next phase: hybrid controller — continuous dribbling or an intentional kick

Project owner's intent (in their words, condensed): instead of always dribbling, the car may intentionally push or
launch the ball forward when that is better, especially at sharp corners where keeping constant contact is hard. It uses
the contact-free time to reposition and orient itself for the next section, then re-acquires the ball and regains
control. Goal: a hybrid controller that chooses between the two strategies to **minimise the total time for the ball to
reach the finish**. The choice will likely depend on the upcoming curvature (higher curvature → kicking more attractive).
The MPC predicting where the kicked ball will end up is considered important for robustness. Suggested starting point:
cost terms `J_constant_dribble` and `J_active_kick`, `J = min(J_constant_dribble, J_active_kick)` — or a better formulation.

Why it fits the physics found so far: while dribbling, the car may decelerate (incl. the `x_b·w²` turning term) only by
`hold_margin · ball_roll_decel` ≈ 0.26 m/s², which caps corner speed (yaw rate ≤ ~0.72 rad/s) and makes stops long (§5).
A free ball has none of these limits on the car: it rolls on with constant deceleration (rolls `v²/(2·roll_decel)`, 5.7 m
from 2 m/s at 0.35 m/s²) while the car takes its own line through the corner and comes back in behind it.

What already exists to build on:
* Ball prediction: `physics.ball_step` (rolling, wall and scoop contact) and `obstacles.ball_obstacle_contact`; the same
  model runs inside `BallTracker`. Kicked-ball prediction = roll it forward from the release state, with walls/obstacles.
* Contact is one-sided: the scoop pushes, cannot pull. A "kick" is the car decelerating faster than the ball (the ball
  leaves at the car's speed) or accelerating into it (restitution `e_scoop` 0.35 above 0.25 m/s impact speed). The kick
  model in `physics.py` is simulator-assumed; calibrate it on the real ball before trusting it.
* Re-acquisition: APPROACH / CHASE (§7), obstacle-aware staging, `episode.py` metrics (loss events, recoveries).
* Evaluation: score time-to-target / lap time first; the closed track (`ball_path_levine2nd.csv`, 63 m) and `sim.run`
  give lap times; corner curvature is in the path CSV.

Design points for whoever implements it (suggestions, not decided):
* Decide per corner (or per receding window), with hysteresis so it does not flip between modes.
* `J_active_kick` should include: kick + roll time of the ball, the car's repositioning path and time, re-acquisition time
  (approach curve), a risk term for the predicted ball path (walls, obstacles, rolling out of the corridor or stopping
  in a bad spot, leaving the camera's view), and the deviation of the ball's resting point from the path.
  `J_constant_dribble`: time along the path under the ball-hold speed profile plus avoidance cost.
* Kicking needs a predicted ball trajectory that stays clear of obstacles and walls (obstacle-aware kick direction).
* Contact share becomes a diagnostic, not an objective; keep the collision metrics as hard requirements.
