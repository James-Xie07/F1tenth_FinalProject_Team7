# Hybrid dribble / kick controller — design and results (HANDOFF.md §9)

> **Status (2026-12-11, EXPERIMENT_LOG E46, simulation only): kicking now pays on laps, as "straight kicks".** The
> reasons it never took over (release state not the planned one, vetoes judged at a random rest point 20 s later, a catch
> model that "caught" balls zig-zagging across the track, a re-catch that knocked the ball on, a run-up that could not
> brake) and the fixes are in E46. Preset `simhybrid` (benchmark.py): the planner chooses release point AND speed,
> predicts every release sample up to its catch, and decides on the expected time with a failure penalty; the car
> releases on a straight launch line, shadows the free ball ~10 cm behind and re-seats it softly before the next curve.
> Kicks banked off a corner wall (§4.1) predict 5-12 s per corner but are not re-catchable with this car / camera /
> ball: they are treated as failed samples (`kick_no_bounce`). On obstacle laps (E47) kicking brings no gain. The text below is the original design, kept as written.

> **Status (2026-11-28): implemented and evaluated; it does not pay off on this track.** `kick.py` holds the
> released-ball prediction and the J_dribble / J_kick decision (`plan_release`). The controller's `kick_mode` adds
> per-corner plans robust over wall restitution and release heading, a final check with the actual ball state at the
> release point, and a finish release onto the target. On closed laps at 1.5–2 m/s (EXPERIMENT_LOG E17c) it was never
> faster than dribbling, but it never caused a collision. The planner declines almost every corner, because on this
> rectangle a released ball hits the outer wall nearly head-on. The design below is kept as written; the evaluation and
> the reasons are in EXPERIMENT_LOG E17–E17c.

Status: design only, nothing implemented yet. Physics numbers are the simulator's (`physics.BallParams`). They are
unmeasured on the real ball and floor and must be calibrated before any real-world conclusion.

## 1. Goal

Minimise the time for the ball to reach the finish (target), without collisions. Continuous contact is no longer an
objective. At each decision point the controller chooses between:

* **DRIBBLE:** keep the ball in the scoop, as now.
* **KICK:** release or propel the ball forward. The car uses the contact-free time to take its own line through the
  next section, then re-acquires the ball and continues.

Decision rule: `J = min(J_dribble, J_kick)`. Both are predicted **times to the finish**, with a risk term added to the
kick.

## 2. Why kicking can be faster (current physics)

* **Dribbling is limited by the ball, not the car.** The scoop can push but not pull, so the car may decelerate only
  as fast as rolling friction slows the ball, including the turning term:
  `decel + x_b·ω² ≤ hold_margin · roll_decel ≈ 0.26 m/s²`.
  * Yaw rate is capped at ≈ 0.72 rad/s: a 1.4 m radius corner at 1 m/s.
  * Stopping distances are long: 1.9 m from 1 m/s, 7.7 m from 2 m/s.
  * The car's own limits are far higher: 3 m/s² lateral, 5 m/s² longitudinal.
* **A free ball rolls straight** and slows at `roll_decel` (0.35 m/s²). It rolls `v²/(2·0.35)` from release: 0.36 m
  from 0.5 m/s, 1.4 m from 1 m/s, 5.7 m from 2 m/s.
* **So a kick wins when the ball's straight roll covers ground the dribbling car would cover slowly:**
  * the corner exit of a sharp turn;
  * the approach to the target;
  * a gap the car-plus-ball cannot take at speed but the ball alone can.

  Meanwhile the car takes the corner at its own limits and comes back in behind the ball.

### Upper bound on the gain (computed, not simulated)

Obstacle-free 63 m Levine loop, speed profiles from `PathRef`, 3 m/s² lateral limit. "Car only" is the car's own limit
(`chase_*` set to the cap, 2 m/s² braking). It bounds what kicks at every corner could save in the best case, with
instant re-acquisition.

| speed cap | dribble lap (ball-hold profile) | car-only lap | max saving |
|---|---|---|---|
| 0.5 m/s | 126.2 s | 126.2 s | 0 % |
| 1.0 m/s | 63.1 s | 63.1 s | 0 % |
| 1.5 m/s | 43.3 s | 42.1 s | 2.8 % |
| 2.0 m/s | 37.2 s | 31.5 s | 15.3 % |

On this map's corners the ball-hold limit binds only above ≈ 1.1 m/s, so **kicking at corners is pointless at today's
0.5 m/s** and becomes worthwhile only around 2 m/s, together with the speed work in HANDOFF.md §5. The second gain is
**the target**: stopping with the ball held needs `v²/(2·0.26)` (0.5 m from 0.5 m/s, 7.7 m from 2 m/s), while a release
lets the ball roll to rest on the target. Obstacles change the picture: dodges force curvature, and so lower speeds,
much earlier. This has to be measured, not computed.

## 3. Kick mechanisms (what the scoop can physically do)

1. **Release.** The car decelerates faster than the ball can follow. The ball leaves at the car's speed and heading at
   the release moment. Speed ≤ current speed; direction = the car's heading. This is the cheapest and most predictable
   option.
2. **Strike.** The car backs off a few cm, then accelerates into the ball. Above 0.25 m/s relative impact speed the
   scoop restitution (`e_scoop` 0.35) adds `(1 + e)·v_rel`. This can launch the ball faster than the car. It is less
   predictable and depends on the simulator's assumed restitution.

Start with **release**; add strike later if release is too weak to matter.

## 4. Predicting the kicked ball

* Roll the ball forward from the release state with the same model the simulator and the tracker use:
  * `physics.ball_step`: rolling deceleration and wall bounces with `e_wall`;
  * `obstacles.ball_obstacle_contact` for obstacles.
* Output: the trajectory, the resting point, the time to rest, and whether it passes through the target circle (and
  when).
* **Risk features** from the prediction:
  * hits a wall or obstacle (a bounce makes the outcome uncertain);
  * rests far from the path, or in a spot the car cannot reach behind;
  * leaves the camera's view for long;
  * rests against a wall, where it can't be re-acquired cleanly.
* **Robustness:** evaluate a small set of perturbed releases (release speed ±10 %, heading ±3°, `roll_decel` ±20 %). Use
  the worst case for collision risk and the mean for time.

### 4.1 Choosing the release angle (bank shots off the walls)

The owner's point: a kick released straight along the car's heading at a corner can roll into the outer wall, bounce
backwards down the map and leave the camera's view. So the controller chooses **where and at what heading** to
release, using the predicted roll including bounces:

* **Reflection model.** At a wall the velocity component along the wall normal is reversed and scaled by the
  restitution: `v' = v − (1 + e)(v·n)n`. The tangential part is kept. That is the angle of incidence = angle of
  reflection rule, with energy loss only in the normal direction. `physics.ball_step` already does exactly this, so
  `kick.predict_roll` follows bounces.
* **Restitution.** The real walls are hard and lose little momentum. The simulator currently assumes `e_wall = 0.45` and
  needs a measured value. Until then, plan with a range (e.g. 0.45–0.85) and prefer kicks that are good across it.
* **Search.**
  * Candidates: release points every ~0.25 m along the planned path through the corner entry, × release headings within
    what the car can reach by then (current heading ± what the steering allows over the run-up).
  * Release speed is the car's speed at that point.
  * For each candidate, roll the ball forward, bounces included.
* **Score.**
  * The ball must end **ahead** on the track (progress along the path increases; it never comes back past the corner).
  * It must stop in a reachable spot, not jammed against a wall.
  * It should stay visible or well predicted: the ball's predicted position stays inside the camera cone of the car's
    planned repositioning path for most of the roll.
  * Among those: the progress gained per second, which goes into `J_kick`.
  * A one-bank shot that rolls along the exit straight is often the best corner kick: reflection off the outer wall
    turns the ball round the corner without the car having to.
* **Simple geometry is enough.** On a straight wall, the reflection is the mirror image: aim at the ball's mirrored
  target point behind the wall. That gives a closed-form release heading, which can seed the search. The simulated roll
  then checks it, catching the corner geometry, a second bounce and the speed loss. The roll itself is cheap: a few ms
  per candidate.

## 5. Cost terms

### `J_dribble(s)`

Time to the finish (or to the end of the decision window) along the current obstacle-aware ball path, under the
ball-hold speed profile: the `PathRef._profile` forward/backward pass on the planned path. Add the planner's "tight" and
"blocked" penalties so a squeeze looks as slow as it is.

### `J_kick(s, release state)`

`J_kick = t_roll + t_reacquire + t_rest + w_risk · risk`, where:

* `t_roll`: time the ball takes to reach its rest point (or the target, if it rolls through the target circle).
* `t_reacquire`: time for the car to reach the staging point behind the rested ball, on its own fastest line:
  * car-only limits (`chase_speed`, `chase_lat_accel`, and later the real 3 m/s² lateral limit);
  * obstacle-aware: a footprint-checked staging curve, like APPROACH;
  * plus the final aligned approach.
  * Computed while the ball is still rolling: the car moves in parallel, so the cost is the later of the two finishes.
* `t_rest`: dribble time from the re-acquisition point to the finish (the same profile as `J_dribble`).
* `risk`: as in §4. Any predicted collision of the ball with an obstacle makes the kick ineligible (hard rule), not just
  expensive.

**Candidates.** Release points along the next few metres of the planned path (every ~0.25 m), at the speed the car
would have there. Optionally, a pre-kick speed-up when the straight before a corner allows it.

**Decision.** Kick at the candidate with the smallest `J_kick` if `J_kick < J_dribble − Δ`.
* `Δ` is a margin (e.g. 0.5 s or 10 %): hysteresis, so the controller does not dither.
* Once committed, a kick is not cancelled unless the release becomes unsafe.
* Re-evaluated every planner cycle (0.25 s), and per corner rather than per tick.

## 6. Where kicks are expected to win (hypotheses to test)

* **Sharp corners after a straight:** release at the corner entry, aimed at the exit straight. The car takes the
  corner fast and inside.
* **The final approach to the target:** release so the ball rolls to rest inside the target circle. This removes the
  long held-ball stop (0.5 m at 0.5 m/s, 1.9 m at 1 m/s). It may also solve the `near_target` failures, where the car
  body cannot get the ball onto a target just behind an obstacle.
* **At higher speed (1–2 m/s)** the ball-hold limit dominates even more, so the benefit should grow with speed.
* **Expected losers:**
  * slaloms with obstacles closer than the roll distance;
  * corners where the ball's straight roll hits a wall: a wall bounce wastes energy and is unpredictable.

## 7. How it plugs into the current controller

* **New mode `KICK`**, entered from PUSH. The MPC tracks a short release manoeuvre: align the heading with the planned
  release direction, then decelerate past the ball-hold limit (the ball-hold constraint is relaxed for this mode only).
* **New mode `REPOSITION`** while the ball rolls. The car drives a car-only path to the predicted staging point.
  Obstacle and wall clearance stay hard requirements (footprint discs, safety filter with the speed governor).
* **Hand-back.** Existing APPROACH re-acquires the ball. The tracker already predicts a free ball; the controller
  switches to it after release.
* **Configuration.** Everything opt-in through `Config` (`kick_mode`, `kick_margin_s`, `kick_risk_weight`, ...); the
  default stays dribble-only.

## 8. Evaluation plan

Owner's scope (2026-11-28):
* **The main metric is the lap.** Go round the track at a decent speed with a good lap time, staying in control of the
  ball: dribble on the straights (where the obstacle avoidance works) and kick at the corners when the controller
  decides it pays.
* **Obstacles are sparse:** at most 5 per long side and 2 per short side of the rectangular Levine loop, and never right
  after a corner. A kick at a corner therefore does not need to dodge obstacles. The predictor still checks the ones it
  knows about.
* A basic, reliable version is preferred over a hard test suite.

Planned tests:

1. **Kick predictor alone:** release a ball in the simulator from known states; compare the predicted and simulated
   rest point and time.
2. **Fixed-rule kick at one corner** (no optimisation) to prove the mechanics: release, reposition, re-acquire.
3. **Full hybrid on obstacle-free laps** (63 m Levine loop and the race2 track via `sim.run`) at 0.5 / 1 / 1.5 / 2 m/s.
   Metric: lap time, plus how many kicks and how many re-acquisitions failed.
4. **Hybrid on the static obstacle dev subset.** Metric: time to target, success, collisions (must stay 0).
5. **Contact share** is reported only as a diagnostic.

## 9. Open risks

* The kick physics (`roll_decel`, `e_scoop`, `e_wall`) is assumed, not measured. The benefit depends almost entirely
  on `roll_decel`: measure it first (`scripts/calibrate_ball.py`).
* Re-acquisition costs time (the staging approach takes several seconds today); if that is not made faster, kicks only
  pay off on long, sharp sections.
* The camera sees ±43.5° and 0.28–4 m: a released ball must stay in view or be predicted well enough to be found.
