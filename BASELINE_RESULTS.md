# Baseline results — original controller

Measured before any controller change. Everything here was produced by running the code; nothing is estimated.

> **Correction (2026-11-28).** The vehicle–wall collision column below is invalid: the wall metric used an unsigned
> distance field that reads 0 inside walls, so wall hits were never counted (EXPERIMENT_LOG E0b). The corrected re-run
> `ball_dribble/results/baseline_v2` matches these results in 114 of 115 scenarios. The exception is level 4 s4, the
> one scenario changed by a later generator fix. Its figures: 30/115 success, 249 car–obstacle collisions, and **1 run
> touching a wall**. The baseline-vs-improved comparison is in FINAL_ENGINEERING_REPORT.md §3.

## Setup

| Item | Value |
|---|---|
| Controller | `BallPusher` as committed at `b3a06b2`, configured like the launch profiles (`config/sim*.yaml`): `push_controller=mpc`, `max_speed=0.5`, channel scoop, wheelbase 0.46 |
| Simulator | `ball_dribble/episode.py` — the same plant/sensor model as the repo's `sim.run` (kinematic car with 0.1 s command latency, 0.08 s servo lag, 0.25 s speed lag; rolling ball vs. scoop and walls at 500 Hz; D435-like camera 30 Hz, 70 ms latency, blind zone, noise; pose 30 ms old with 1 cm / 0.3° noise; controller 20 Hz), plus obstacles and a target |
| Map | Levine 2nd floor (`maps/levine_2nd.yaml`), ball path `paths/ball_path_levine2nd.csv` |
| Task | Push the ball from the start to a target 11–16 m further along the path; success = ball centre within 0.35 m of the target with **zero** vehicle–obstacle and vehicle–wall collisions |
| Scenarios | `scenarios.generate(level, seed)` for levels 0–5 × seeds 0–9, and 11 families × seeds 0–4: 115 scenarios. Every scenario is saved as JSON in `ball_dribble/results/baseline/scenarios/` |
| Reproduce | `cd ball_dribble && python3 -m ball_dribble.benchmark --controller baseline --levels 0 1 2 3 4 5 --seeds 0-9 --families all --family-seeds 0-4 --out results/baseline --traces` |
| Raw data | `ball_dribble/results/baseline/runs.jsonl`, `runs.csv`, `summary.json`, `traces/*.npz` |

The baseline controller has no notion of obstacles; it is evaluated on the same obstacle scenarios as the improved
controller because those are the task. Level 0 (no obstacles) is the obstacle-free reference.

How the simulator handles a collision: the kinematic car does not stop when it touches an obstacle (there is no contact
model for the car), so a run continues and every new contact is counted. The ball does bounce off obstacles.

## Headline

| | Level 0 (no obstacles) | Levels 1–5 | All 115 |
|---|---|---|---|
| Success | 10/10 | 10/50 | 30/115 (26 %) |
| Vehicle–obstacle collisions | 0 | 165 | 252 |
| Ball contact (time share) | 100 % | 46 % | 57 % |
| Time to target (reached runs) | 29.4 s | 29.6 s | 29.4 s |
| MPC solve time mean / p95 | 10.7 / 16.1 ms | 10.8 / 14.9 ms | 11.4 / 16.4 ms |
| MPC failures / infeasible | 0 / 0 | 0 / 0 | 0 / 0 |

## Per level and family

| metric | level0 | level1 | level2 | level3 | level4 | level5 | approach_angle | between | blocked | direct | dynamic | narrow | near_ball | near_target | near_vehicle | separation | sudden | all |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| success rate | 100% | 100% | 0% | 0% | 0% | 0% | 100% | 0% | 0% | 0% | 20% | 0% | 0% | 0% | 80% | 0% | 0% | 26% |
| target reached | 100% | 100% | 40% | 60% | 0% | 0% | 100% | 20% | 0% | 60% | 80% | 60% | 40% | 80% | 100% | 0% | 60% | 52% |
| ball contact (time share) | 100.0% | 100.0% | 47.6% | 72.7% | 7.4% | 4.2% | 87.6% | 17.0% | 15.3% | 62.7% | 81.8% | 72.9% | 44.9% | 86.9% | 100.0% | 7.9% | 62.7% | 56.7% |
| lost-contact events / run | 0.00 | 0.00 | 0.70 | 0.40 | 1.20 | 1.80 | 0.20 | 0.00 | 1.00 | 0.60 | 0.20 | 0.40 | 0.80 | 0.20 | 0.00 | 1.40 | 0.60 | 0.59 |
| vehicle-obstacle collisions (total) | 0 | 0 | 40 | 14 | 55 | 56 | 0 | 1 | 5 | 18 | 6 | 8 | 8 | 5 | 1 | 17 | 18 | 252 |
| vehicle-wall collisions (total) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| ball-obstacle contacts (total) | 0 | 0 | 14 | 7 | 14 | 16 | 0 | 0 | 5 | 7 | 2 | 3 | 6 | 1 | 0 | 4 | 7 | 86 |
| time to target [s] (reached runs) | 29.4 | 29.4 | 29.4 | 30.2 | — | — | 29.4 | 30.7 | — | 27.9 | 30.2 | 29.1 | 29.0 | 29.1 | 29.4 | — | 27.9 | 29.4 |
| progress toward target | 97% | 97% | 56% | 93% | 12% | 14% | 97% | 19% | 35% | 62% | 81% | 93% | 49% | 96% | 97% | 30% | 62% | 64% |
| ball tracking error RMS [m] | 0.024 | 0.024 | 0.039 | 0.024 | 0.028 | 0.077 | 0.064 | 0.019 | 0.047 | 0.033 | 0.059 | 0.027 | 0.039 | 0.027 | 0.027 | 0.088 | 0.033 | 0.040 |
| ball speed tracking error RMS [m/s] | 0.129 | 0.129 | 0.257 | 0.129 | 0.395 | 0.235 | 0.098 | 0.090 | 0.303 | 0.231 | 0.199 | 0.129 | 0.236 | 0.129 | 0.129 | 0.348 | 0.231 | 0.207 |
| vehicle tracking error RMS [m] | 0.013 | 0.013 | 0.016 | 0.013 | 0.017 | 0.048 | 0.043 | 0.009 | 0.015 | 0.020 | 0.015 | 0.015 | 0.022 | 0.015 | 0.015 | 0.039 | 0.020 | 0.021 |
| control effort: ∫ accel_cmd² | 0.40 | 0.40 | 1.93 | 1.51 | 3.35 | 4.75 | 2.04 | 0.60 | 3.05 | 2.30 | 0.58 | 1.50 | 3.23 | 0.56 | 0.38 | 3.74 | 2.30 | 1.96 |
| control effort: ∫ steer_rate_cmd² | 49.4 | 49.4 | 77.7 | 57.0 | 95.5 | 144.5 | 52.6 | 56.9 | 85.9 | 68.7 | 66.3 | 56.9 | 49.8 | 68.7 | 49.1 | 72.7 | 68.7 | 71.4 |
| max \|steering\| [rad] | 0.306 | 0.306 | 0.419 | 0.302 | 0.406 | 0.419 | 0.419 | 0.358 | 0.316 | 0.408 | 0.332 | 0.302 | 0.419 | 0.318 | 0.306 | 0.419 | 0.408 | 0.419 |
| max \|acceleration\| [m/s²] | 0.22 | 0.22 | 1.55 | 1.55 | 1.56 | 1.55 | 1.25 | 1.51 | 1.55 | 1.55 | 0.30 | 1.55 | 1.59 | 0.29 | 0.22 | 1.55 | 1.55 | 1.59 |
| min vehicle-obstacle clearance [m] | — | +0.076 | -0.193 | -0.146 | -0.197 | -0.198 | +0.098 | -0.097 | -0.150 | -0.193 | -0.148 | -0.146 | -0.117 | -0.094 | -0.020 | -0.193 | -0.193 | -0.198 |
| min vehicle-wall clearance [m] | +0.236 | +0.236 | +0.214 | +0.218 | +0.199 | +0.212 | +0.235 | +0.229 | +0.229 | +0.220 | +0.236 | +0.221 | +0.193 | +0.236 | +0.236 | +0.014 | +0.220 | +0.014 |
| MPC time, mean [ms] | 10.7 | 10.4 | 10.8 | 10.4 | 11.1 | 11.3 | 13.1 | 10.2 | 12.6 | 11.0 | 12.0 | 12.9 | 11.5 | 11.1 | 11.1 | 13.3 | 12.4 | 11.4 |
| MPC time, p95 [ms] | 16.1 | 14.6 | 14.7 | 14.2 | 15.6 | 15.3 | 19.3 | 16.0 | 20.5 | 16.1 | 16.5 | 21.3 | 17.0 | 16.0 | 16.8 | 17.6 | 18.4 | 16.4 |
| MPC time, max [ms] | 96.9 | 47.2 | 69.5 | 41.8 | 301.7 | 37.9 | 75.9 | 24.4 | 60.2 | 87.7 | 50.5 | 155.6 | 145.6 | 225.7 | 66.2 | 56.3 | 198.9 | 301.7 |
| MPC solver failures / infeasible | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| runs | 10 | 10 | 10 | 10 | 10 | 10 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 115 |

Failure modes (`failure` field): `success` 30, `vehicle_collision` 81, `ball_lost` 4.

Metric definitions (all in `episode.run`):
* *ball contact* — share of the episode during which the ball is within 4 mm of the scoop (true physics, not the estimate).
* *lost-contact event* — after the first touch, more than 0.3 s without touching.
* *ball tracking error* — lateral distance of the ball from the controller's active path, during PUSH.
* *ball speed tracking error* — ball speed minus the reference speed, during PUSH, excluding the last 2 m before the target.
* *vehicle tracking error* — lateral distance of the scoop point (where the ball should sit) from the active path, during PUSH.
* *collisions* — counted once per entry into contact. Vehicle–obstacle contact uses the exact car outline (body rectangle
  + scoop polyline) against each obstacle, verified against 1 mm dense sampling on 3000 random cases with no
  misclassification.
* *MPC time* — wall time of `TrackingMPC.solve` (linearisation + CVXPY + OSQP), measured with 3 benchmark processes
  sharing 4 cores; the occasional > 100 ms maximum is scheduling noise under that load, not solver iterations.

Known metric defect in this run: `ball_obs_impacts` (not shown above) counted physics steps instead of contact events.
It is fixed in `episode.py`; the re-run used for the final comparison (`results/baseline_v2/`) has the corrected count.

## What fails, and why (verified on the traces)

![Baseline examples](ball_dribble/results/figures/baseline_examples.png)

1. **The controller is obstacle-blind** (levels 2–5, most families). It follows the fixed ball path through every obstacle
   on it. The ball hits the first obstacle and is lost; the car (which the kinematic simulator lets pass through obstacles)
   then chases the ball around the loop. Level 4 seed 0: 5 car–obstacle collisions in the first 6 m.
2. **Obstacles at the corridor edge are harmless** (level 1, `near_vehicle`, `approach_angle`): the base path already
   clears them, hence 100 % success where obstacles do not intrude on the path.
3. **Hidden ball** (`between`): an obstacle between the car and the ball blocks the camera. The tracker never sees the
   ball, and SEARCH commands 0 m/s while no ball has ever been seen (`ball_control.py`: `search_speed if tr.has else 0.0`),
   so the car never moves. 4 of 5 runs end this way.
4. **Blocked corridor**: drives into the barrier (expected; no notion of blockage).
5. **Without obstacles the baseline is good**: 100 % contact, 0 losses, 2.4 cm RMS ball tracking error, 29.4 s for
   ~14 m (it holds 0.5 m/s, the MPC cap). The MPC never failed in 67 568 solves.

These are the numbers the improved controller is compared against in `FINAL_ENGINEERING_REPORT.md`.
