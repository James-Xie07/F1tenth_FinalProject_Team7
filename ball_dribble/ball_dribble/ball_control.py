"""Ball-pushing controller (ROS-free core).

The car pushes a small ball around the track with a V-shaped scoop on its front.  Three pieces:

  PathRef     the path the BALL should follow (ball_path.csv) plus a speed profile that never brakes harder
              than a pushed ball can follow (a free ball only slows at its rolling decel, so a harder-braking car
              drives away from it).
  BallTracker a Kalman filter on the ball in the WORLD frame.  Its motion model is rolling friction plus contact with
              the scoop, so while the ball sits in the depth camera's blind zone (inside the scoop) the estimate keeps
              riding with the car instead of vanishing.  Handles camera latency by rewinding to the image time.
  BallPusher  the state machine. PUSH: MPC or Stanley tracks the ball path and follows the speed profile.
              APPROACH: line-Stanley onto the line "behind the ball, pointing along the path", speed matched to the
              ball.  CHASE: follow the path to a ball that rolled away (a ball behind the car is reached by going round
              the loop).  SEARCH: follow the path slowly until the ball is seen again.

Frames: car frame = rear axle origin, x forward, y left (same convention as the Frenet MPC node).
"""
import collections
import copy
import math
from dataclasses import dataclass, fields, replace

import numpy as np
from scipy.spatial import cKDTree

from .obstacles import World, footprint_discs
from .physics import (BODY_FRONT, SCOOP_APEX_X, BallParams, ball_step, car_to_world, car_velocity_field, make_scoop, rider_x,
                      scoop_apex, world_to_car, wrap)
from .push_mpc import MPCConfig, TrackingMPC, bicycle_step, push_reference


@dataclass
class Config:
    # ---- path and speed profile ----
    path_file: str = 'ball_path.csv'
    push_controller: str = 'stanley'   # launch profiles opt into 'mpc'; standalone experiments retain their baseline
    max_speed: float = 2.5             # [m/s]
    v_min: float = 0.6
    speed_up: float = 1.0              # speed ramp while pushing [m/s^2]
    hold_margin: float = 0.75          # fraction of the ball's rolling decel the pusher may use (see PathRef._profile)
    profile_brake_scale: float = 1.0   # the speed profile brakes at this fraction of the ball-hold budget, so the car (which
                                       # lags the profile and may not brake harder with the ball held) can catch up; 1 = original
    profile_turn_scale: float = 1.0    # steady turns may use this fraction of the ball-hold budget (the rest stays available
                                       # for braking in the curve; 1 = original)
    profile_lat_tan: float = 0.0       # > 0: a V-notch pusher (walls at angle a to the car's axis) holds the ball SIDEWAYS only
                                       # with the force that presses it into the V: lateral v^2 kappa <= (ball decel - car
                                       # decel) / tan(a).  The profile then also charges tan(a) * v^2 * kappa to the ball-hold
                                       # budget (steady turns and braking into them).  Real notch: tan(a) = 0.066 / 0.103 =
                                       # 0.64.  0 = off (channel scoop: its side walls hold laterally; E40)
    lat_accel_limit: float = 0.0       # [m/s^2] lateral acceleration cap in turns, v <= sqrt(limit / curvature): slows the corners so max_speed can be
                                       # raised for the straights.  0 = off (only the ball-hold limit of PathRef._profile applies)
    # ---- car ----
    wheelbase: float = 0.33            # measured on the real car (0.46 before: an older 'effective' value)
    max_steer: float = 0.4189
    scoop_kind: str = 'channel'        # 'channel' (simulation default), 'notch' (the real car's pusher, measured 2026-12-09),
                                       # 'v', 'claw', 'flat'
    scoop_apex_x: float = SCOOP_APEX_X    # measured 0.52; back of the scoop (where a pushed ball touches it) ahead of the rear axle [m]; ball centre = this + ball_radius
    # ---- steering ----
    k_cross: float = 2.0               # Stanley cross-track gain (push)
    k_line: float = 2.5                # Stanley gain onto the approach line
    k_soft: float = 0.4
    steer_rate_limit: float = 5.0      # [rad/s]
    lead: float = 0.14                 # command-to-motion delay the pose is extrapolated over [s] (cmd_delay + servo lag)
    cmd_delay: float = 0.06            # drive command -> actuator [s]  measured (identify_actuators, 5 runs, 2026-11-30)
    steer_tau: float = 0.08            # steering servo lag [s]  NOT yet measured (2026-11-30 steering fit invalid)
    speed_tau: float = 0.19            # speed-loop lag [s]  measured (identify_actuators, 5 runs: 0.14-0.21)
    # ---- approach / chase / search ----
    aim_dist: float = 0.6              # point on the path this far ahead of the ball gives the push direction [m]
    approach_speed: float = 0.7
    touch_speed: float = 0.15          # speed over the ball's own speed at the moment of contact (a soft scoop can take more)
    search_speed: float = 0.8          # speed while the ball is not seen
    approach_decel: float = 1.5
    chase_speed: float = 1.6           # speed while driving to a ball that is not in the scoop (car-only limits apply)
    chase_lat_accel: float = 1.5
    chase_brake: float = 1.0
    chase_brake_profile: bool = False  # CHASE: slow down toward the final approach along sqrt(v_arr^2 + 2 chase_brake d) (fixed
                                       # 0.6 /s ramp in the last 2 m otherwise: overshoots at > 2 m/s, E34)
    chase_back: float = 0.0            # > 0: a ball this little behind the scoop (along the path, slower than 1 m/s): stop
                                       # and back up to it instead of chasing it round the whole track [m] (E34)
    final_range: float = 1.6           # along the path, the last stretch before the ball that uses the aligned approach [m]
    stage_dist: float = 0.60           # staging point: this far behind the ball, pointing along the push direction [m]
    stage_clear: float = 0.05          # the approach curve must keep this distance from walls [m]
    stage_kappa: float = 1.0           # ... and not bend sharper than this (front-point curvature) [1/m]
    stage_speed: float = 0.7
    # ---- ball model used by the estimator ----
    ball_radius: float = 0.033
    ball_roll_decel: float = 0.15      # measured median 0.187 on the real floor, x 0.8 (scripts/calibrate_ball.py); everything below scales with it
    ball_e_wall: float = 0.563         # measured wall restitution (median) used by the tracker's ball model
    ball_wall_tangential: float = 0.598   # measured: share of the along-wall speed a bouncing ball keeps (kick prediction)
    meas_sigma: float = 0.015
    accel_sigma: float = 0.5
    gate: float = 25.0
    track_walls: bool = False          # the tracker's free-ball prediction bounces off the map walls (needs the map)
    lost_time: float = 1.2             # not seen for this long and not in contact -> lost [s]
    unseen_roll_max: float = 0.0       # > 0: a ball estimate not seen for > 0.2 s moves at most this far from where it was
                                       # last seen (in the scoop: where it was last seen being pushed), then stays [m].  A ball that left the scoop in a corner rubs along the
                                       # wall and stops within ~0.4 m; the estimate rolled on ~4 m at the push speed and the
                                       # car searched in the wrong place (E31).  0 = off
    phantom_time: float = 0.0          # > 0: the estimate is where the camera clearly sees (phantom_r_min..max from the camera,
                                       # |bearing| < phantom_fov, line of sight free of known obstacles) but nothing was
                                       # detected for this long -> lost, also when the prediction says 'held' (the contact-
                                       # aware prediction can keep a ball that stuck on something in the scoop: HANDOFF §7)
    phantom_r_min: float = 0.4         # clearly visible range from the camera [m]
    phantom_r_max: float = 2.0
    phantom_fov: float = 0.4           # [rad] half angle (the real colour FOV is +-27.6 deg)
    cam_x: float = 0.295               # camera ahead of the rear axle [m] (phantom check)
    # ---- the real pusher (2026-12-09, EXPERIMENT_LOG E39).  The defaults keep the original behaviour. ----
    held_x_ahead: float = 0.25         # a ball estimate counts as held (PUSH) up to this far ahead of the scoop apex ...
    held_half_width: float = 0.20      # ... and this far to either side of the centre line [m].  The real pusher holds the
                                       # ball only in its V notch (|y| < ~0.04 m): with the original 0.25 / 0.20 a ball
                                       # beside or ahead of the pusher was "held", and PUSH steered along the path past it
    held_keep_x_ahead: float = 0.0     # hysteresis: once in PUSH, keep it while within this far ahead (0 = held_x_ahead) ...
    held_keep_half_width: float = 0.0  # ... and this far to the side (0 = held_half_width) [m]
    held_box_only: bool = False        # held = inside the box only; the tracker's predicted scoop contact does not count
                                       # (with 'notch' a ball touching the bumper beside the pusher is in contact, not held)
    approach_max_angle: float = 0.0    # > 0: the final approach pushes the ball at most this far from the path direction
                                       # [rad].  The off-path correction could ask for 45 deg: unreachable from close by,
                                       # and at the hand-over to PUSH the MPC swung the steering back hard (ball unseated)
    approach_reachable: bool = False   # final approach without a staging curve and not aligned: push along the candidate
                                       # direction (wanted, path, toward the path at approach_max_angle, line of sight)
                                       # that the car can reach best, instead of Stanley onto an unreachable line (the car
                                       # drove past the ball: real car lidar_dbg_1209_1748, 21-24 s)
    mpc_yaw_rate_max: float = 0.0      # > 0: the MPC's held-ball yaw-rate limit [rad/s] (else sqrt(hold budget / x_b), 0.45
                                       # on the car); the speed profile keeps corners below 0.9 x this.  The notch lost the
                                       # ball at 0.28-0.49 rad/s on the car, kept it below 0.19 rad/s 90 % of the time
    mpc_lat_tan: float = 0.0           # > 0: the MPC's ball-hold rows charge the V notch's lateral hold tan(a)|v w| to the budget
                                       # (yaw limit per step from the speed, smaller braking floor); with avoid_kappa_speed
                                       # the planner's dodge curvature cap falls with speed the same way.  0.64 = tan 33 deg,
                                       # = profile_lat_tan (E41).  NOT on the car: with corners planned at the full budget the
                                       # hard braking floor reaches 0 there and car_fast lost the ball in the sim (E44 §5)
    mpc_ref_trailer: bool = False      # PUSH MPC reference: the rear axle trails the (planned) ball path from the car's own pose,
                                       # like a trailer towed at the ball point x_b ahead (push_mpc.push_reference rear0), instead
                                       # of each path point's steady-turn offset; in transients (plan re-anchored at the ball,
                                       # heading not yet the steady one) that put the first reference points beside the car
                                       # pointing the other way: the corner swing of the car bags (E44 §3, E45)
    mpc_ref_ease: float = 0.0          # with mpc_ref_trailer: the towing point eases from the car's own ball point onto the planned
                                       # path, its offset decaying over this length [m] (0 = on the path at once); a ball a few cm
                                       # off the plan otherwise asked for full steering lock at once in corners (car basic_2, E45)
    mpc_brake_soft: float = 0.0        # > 0: the MPC's held-ball braking floor is soft (slack cost per m/s^2, MPCConfig.brake_soft):
                                       # with mpc_lat_tan the hard floor reaches 0 in corners planned at the full budget and
                                       # the car could not brake at all there (E44 §5); 0 = hard floor (original)
    ball_rel_now: bool = False         # the ball's position relative to the car (held box, MPC ball offset) from the car pose
                                       # at the same time as the ball estimate, not the pose predicted `lead` s ahead (in a
                                       # turn that put a seated ball ~5 cm to the side: out of a tight held box)
    pose_jump_follow: float = 0.0      # > 0: a localisation update this far [m] (or 2x this in rad) from the odometry-
                                       # predicted pose shifts the ball estimate with the car.  The ball is measured relative
                                       # to the car; a particle-filter jump (0.37 m in 50 ms on the car) otherwise moved the
                                       # held ball "behind the scoop" -> safety stop + CHASE, and the ball was lost
    seat_from_camera: float = 0.0      # > 0: a camera image at most this old [s] that shows the ball between the notch walls
                                       # (car frame, the PUSH keep box) makes it held, gives the MPC its measured lateral
                                       # offset, and is accepted by the tracker even when the estimate disagrees.  Particle-
                                       # filter heading noise (3-13 deg per update in corners) dragged the map-frame estimate
                                       # out of the box while the camera saw the ball seated: APPROACH steering at 1 m/s
                                       # through the corner, then a real loss (car, 2026-12-09 evening, E40)
    approach_hold_speed: bool = False  # final approach (the ball just ahead, about to be seated): no faster than the held-
                                       # ball speed profile at the car's position.  A ball slipping a few cm out of the notch
                                       # at speed made APPROACH chase it at ball speed + closing speed (0.5 -> 1.0 m/s in
                                       # 0.5 s); re-seated there, PUSH could not brake for the next corner with the ball held
                                       # (car, 2026-12-10, car_fast / car_fastest: 3 corner losses, E44)
    # ---- obstacle-aware dribbling.  obstacle_mode = False (default) is the original controller, bit for bit. ----
    obstacle_mode: bool = False        # replan the ball path around obstacles, MPC clearance + ball-hold constraints,
                                       # obstacle-aware approach staging, safety filter, stop at the target / before a block
    avoid_margin: float = 0.05         # planner: clearance beyond the car's half width (0.17 m) [m]
    avoid_window: float = 7.0          # planner look-ahead along the path [m]
    avoid_period: float = 0.25         # replanning period [s]
    plan_rejoin: float = 0.0           # > 0: once no obstacle is in range, keep planning (with no obstacles: a smooth way
                                       # back) while the ball is more than this off the base path [m]; else the reference jumps
                                       # to the base path and the car makes an S-turn at the yaw limit that throws the ball out
                                       # of the notch (E41)
    avoid_async: int = 0               # 0 = replan inside the control tick (original); 1 = in a background thread, the
                                       # tick keeps the last plan until the new one is ready (ROS node, real time);
                                       # 2 = computed in the tick but installed one tick later (offline model of 1)
    avoid_kappa: float = 0.75          # planner: ball-path curvature cap [1/m] (steering limit is ~0.87 at wheelbase 0.46)
    avoid_prox: float = 40.0           # planner: weight of passing closer than margin + 0.10 m to an obstacle
    avoid_wall_margin: float = 0.04    # planner: clearance between the car footprint and the walls [m]
    avoid_tight_scale: float = 0.4     # planner: margin scale tried before declaring a passage blocked
    tight_speed: float = 0.3           # speed cap while the plan only fits with the reduced margins [m/s]
    obs_zone_speed: float = 0.0        # > 0: PUSH speed cap while an obstacle within 1.5 m of the base path is less than
    obs_zone_dist: float = 3.0         # obs_zone_dist ahead of the ball (until 1 m behind it) [m/s, m] (E41: V notch)
    obs_zone_brake: bool = False       # with obs_zone_speed: before the zone, the cap falls as the held ball can brake,
                                       # sqrt(obs_zone_speed^2 + 2 mu (d - obs_zone_dist)), so a fast car reaches the zone
                                       # speed at the zone.  Without it, at 0.85 m/s the car drove on to an obstacle seen
                                       # 3.9 m ahead and the safety stop threw the ball out (car, 2026-12-10, car_fast, E44)
    avoid_kappa_speed: bool = False    # planner: near the car, dodges may only curve as much as the ball-held yaw-rate limit
                                       # allows at the current speed (avoid_kappa alone is tuned for 0.5 m/s)
    avoid_dp_order: int = 1            # planner DP: 1 = lateral slope only, 2 = curvature-aware (coarse stations)
    avoid_wall_heading: bool = False   # planner (avoid_dp_order=2): footprint-wall check with the planned path's own heading
    avoid_obs_heading: bool = False    # planner (with avoid_wall_heading): static obstacles checked with the footprint too
    mpc_dt: float = 0.0                # MPC step [s]; 0 = the control period (original)
    mpc_horizon_s: float = 0.0         # MPC horizon [s]; 0 = 1.0 s (original)
    mpc_n_obs: int = 3                 # obstacles in the MPC clearance constraints
    mpc_obs_margin: float = 0.03       # MPC: clearance between footprint discs and obstacles [m]
    mpc_walls: bool = True             # MPC: footprint clearance to the map walls too (with obstacle_mode)
    mpc_wall_margin: float = 0.03      # MPC: clearance between footprint discs and walls [m]
    mpc_tight_scale: float = 1.0       # MPC obstacle/wall margins x this while the planner only found a 'tight' path (its
                                       # margins x avoid_tight_scale); 1 = unchanged (the MPC may refuse the tight path)
    mpc_ball_hold: bool = True         # MPC: scoop-deceleration (contact) and yaw-rate limits (with obstacle_mode)
    mpc_q_terminal: float = 0.0        # MPC: terminal weight (multiple of the stage weights)
    mpc_rd_accel: float = 0.0          # MPC: acceleration-change penalty
    mpc_max_speed: float = 0.0         # MPC speed cap [m/s] (obstacle_mode); 0 = MPCConfig default 0.5 (hard cap of the original)
    mpc_max_accel: float = 0.0         # MPC acceleration cap [m/s^2] (obstacle_mode); 0 = MPCConfig default 0.45
    mpc_relinearize: bool = False      # (obstacle_mode) when the shifted previous plan is a poor linearisation point (its nominal
                                       # hits a wall / needs slack), solve again around the reference's steering and keep the
                                       # cheaper plan.  Above ~3 m/s caps the MPC otherwise locked the steering from standstill (E34)
    mpc_max_brake: float = 0.0         # MPC braking cap [m/s^2] (obstacle_mode); 0 = MPCConfig default 0.55
    mpc_lag_comp: bool = False         # when the MPC brakes: speed command = predicted speed + a0 * speed_tau; leads the
                                       # car's first-order speed loop, which otherwise realises only ~1/5 of the planned braking
    mpc_solver: str = 'OSQP'           # MPC QP solver with obstacle_mode: 'OSQP' or 'CLARABEL'
    search_unseen_speed: float = 0.0   # (obstacle_mode) SEARCH speed while the ball has never been seen; 0 = wait (original)
    safety_margin: float = 0.0         # safety filter: predicted footprint clearance that triggers a steer / stop [m]
    safety_time: float = 0.8           # safety filter look-ahead [s]
    safety_confirm: int = 1            # PUSH + safety_speed_aware: hard stop only after the MPC plan's penetration was seen
                                       # in this many consecutive control ticks (1 = at once).  At > 2 m/s a stop at the
                                       # ball's pace never fits, so a one-tick prediction glitch threw the ball away (E34)
    safety_speed_aware: bool = False   # PUSH: look ahead as far as a hard stop needs; brake hard (ball let go) when braking at
                                       # the ball's pace would not stop before the MPC plan's first penetration
    safety_hard_brake: float = 1.5     # deceleration assumed for a hard stop (car-only) [m/s^2]
    safety_stop_slack: float = 0.05    # (safety_speed_aware) hard stop when the ball-pace stopping distance reaches the first
                                       # predicted penetration minus this [m]; negative = stop that far before it
    safety_latch: bool = False         # (safety_speed_aware) after a hard stop, stay stopped while the MPC plan still penetrates
    safety_penetration: float = 0.03   # a predicted penetration deeper than this (not a graze) can trigger the hard stop [m]
    safety_margin_free: float = 0.0    # safety filter margin floor outside MPC PUSH (Stanley-driven APPROACH/CHASE/SEARCH) [m]
    safety_governor: bool = False      # safety filter outside MPC PUSH: cap the speed so the car can stop (chase_brake) before
                                       # a predicted contact, instead of relying on an evasive steer the servo has not made yet
    target_x: float = math.nan         # target point (map frame); NaN = no target (endless loop, original behaviour)
    target_y: float = math.nan
    target_radius: float = 0.35        # the ball is "at the target" inside this radius [m]
    unstick_time: float = 0.0          # (obstacle_mode) car held at standstill this long while it wants to move -> back up
                                       # and re-approach the ball [s]; 0 = off (forward only, original)
    unstick_search: bool = False       # unstick also from SEARCH: a ball lost beside the notch (out of the camera's view)
                                       # left the car in SEARCH held by the safety filter at a wall forever (E41)
    unstick_dist: float = 0.7          # how far to back up [m]
    unstick_speed: float = 0.3         # reverse speed [m/s]
    unstick_margin: float = 0.03       # footprint clearance kept while reversing [m]
    unstick_stop_profile: bool = False # reverse: limit the speed so the car stops at the planned distance (needed when
                                       # unstick_speed is well above 0.3 m/s; E34)
    wall_guard: bool = False           # run the safety filter (map walls; with obstacle_mode also obstacles) when obstacle_mode
                                       # is off too: the original controller has no wall check at all (real car 2026-12-03:
                                       # 'the car still went into the wall at times').  Margins: safety_margin(_free)
    ball_wall_reject: float = 0.0      # > 0: ignore ball detections whose centre is deeper than this (+ 0.02 m per metre of
                                       # range) inside a mapped wall [m] (bag lidar_dbg_1203_1648: 16 % of the detections,
                                       # 2-4 m ahead on the wall, sent the car after phantom balls).  Real car: 0.05
    min_drive_speed: float = 0.0       # real-car motor deadband (0 = off): a forward command below this that is meant to MOVE
                                       # the car (not to stop it) is raised to this.  The real VESC does not turn below
                                       # ~0.2 m/s; from standstill the MPC asks for ~0.07 m/s (one tick of acceleration),
                                       # the car stays put, and the controller asks for 0.07 again: the 'PUSH stall' and
                                       # the creeping final approach of bag lidar_dbg_1203_1648.  Real car: 0.3
    recover_reverse: bool = False      # (obstacle_mode, unstick_* settings) a ball lost from view while its estimate is close
                                       # (beside the scoop, out of the camera's view) -> back up to see it again instead of
                                       # SEARCHing forward along the path (a forward-only car then needs a lap)
    recover_dist: float = 1.5          # estimate within this of the scoop [m]
    recover_window: float = 10.0       # last seen at most this long ago [s]
    recover_look: bool = False         # recovery reverse: back up along the arc that brings the ball estimate into the camera's
    recover_back_max: float = 1.5      # view soonest (_should_see), at most this far [m]; stops when the ball is seen.  The
                                       # fixed 0.7 m reverse left a ball beside the nose outside the camera's view (E31)
    recover_max: int = 2               # reverse attempts per loss (reset when the ball is seen again)
    # ---- hybrid dribble / kick (HYBRID_KICK_DESIGN.md; needs obstacle_mode).  kick_mode = False: dribble only ----
    kick_mode: bool = False            # plan a release before corners when it saves time (J = min(J_dribble, J_kick))
    kick_margin: float = 0.5           # kick only if it is predicted to save more than this [s]
    kick_e_wall_lo: float = 0.547      # measured wall restitution range (median 0.563) the kicked ball is predicted over (worst case is used)
    kick_e_wall_hi: float = 0.609
    kick_plan_ahead: float = 14.0      # corners starting within this distance ahead are considered [m]
    kick_decel: float = 2.0            # braking that lets the ball go (car-only limit) [m/s^2]
    kick_speed_drop: float = 0.8       # the car slows by this much below the release speed while the ball leaves [m/s]
    kick_cooldown: float = 2.0         # no new plan until the ball has been back in the scoop this long [s]
    kick_corner_kappa: float = 0.25    # base-path curvature that marks a corner [1/m]
    kick_target: bool = True           # (with kick_mode) finish with a release that rolls the ball onto the target
    kick_roll_tol: float = 0.15        # the target release must land for a rolling deceleration +- this fraction
    kick_commit: bool = False          # E17d fix: re-check the release with the predicted release state at the commit point
                                       # (last point where the run-up is still slow enough to brake for the corner with the
                                       # ball held); cancel there if needed, otherwise release at the release point for sure
    kick_pos_tol: float = 0.0          # the plan must also work for a release this far earlier / later along the heading [m]
    kick_heading_tol: float = 0.25     # the plan must work for release headings +- this (the car may already be turning) [rad]
    kick_accel: float = 1.0            # car acceleration the kick planner assumes for the run-up and the chase after the release
                                       # [m/s^2] (1.0 = the real car's MPC limit; simulation presets at the car's limits: more)
    ablate_planner: bool = False       # ABLATION ONLY (E36): never re-plan the ball path; the MPC's obstacle constraints and
                                       # the safety filter must avoid the obstacles on the base path alone
    ablate_safety_filter: bool = False # ABLATION ONLY (E36): the safety filter passes every command through
    kick_follow: bool = False          # E35b: after a release, keep the scoop >= kick_follow_gap behind the free ball along the
                                       # path (braking at chase_brake), and stop for a ball that got behind the car instead of
                                       # chasing it round the loop; until the ball is held again or kick_follow_time
    kick_follow_gap: float = 1.0       # [m]
    kick_follow_time: float = 30.0     # [s]
    kick_solenoid_dv: float = 0.0      # E35, SIMULATION model of a solenoid kicker: > 0 = the release is a plunger impulse of
                                       # up to this many m/s added to the ball (the planner picks 1/4 .. 4/4), with no run-up
                                       # (the car dribbles under the held-ball profile) and no braking to let the ball go.
                                       # The controller asks for it in self.kick_impulse; the simulator applies it. 0 = off
    # ---- E46 (Bonus, SIMULATION): making the release state what the planner predicted ----
    kick_launch: bool = False          # run-up: the MPC reference beyond the release point is a straight line along the planned
                                       # release heading (without it the MPC sees the corner in its horizon and turns in early:
                                       # balls left 0.15-0.18 rad off the plan and stopped in the corner pocket)
    kick_lat_tol: float = 0.0          # the plan must also work for the ball this far left / right of the scoop centre [m]
    kick_v_options: int = 1            # release speeds considered per release point: 1 = the run-up's top speed only (as
                                       # before); n > 1 = n speeds from kick_v_min up to it (a slower release rolls a shorter,
                                       # more predictable way and is caught sooner)
    kick_v_min: float = 1.5            # [m/s]
    kick_screen: int = 0               # > 0: rank the candidates with the nominal prediction first (one roll each) and check
                                       # only the best kick_screen robustly (the full set is too slow with kick_v_options)
    kick_offsets_far: float = 0.0      # > 0: also release points this far before the corner (in 2 m steps beyond -5 m) [m]
    kick_follow_pred: bool = False     # kick_follow keeps its gap to the ball's PREDICTED progress over the next
                                       # kick_follow_horizon (wall bounces included): it slows before a bounce sends the ball
                                       # across the track instead of overtaking it (Sepang, E46)
    kick_follow_horizon: float = 1.5   # [s]
    kick_catch_angle: float = 0.4      # (kick_catch_wall) a rolling ball is catchable when it moves within this of the path's
                                       # heading [rad] ...
    kick_catch_e: float = 0.6          # ... and is at most this far off the path [m]
    kick_fail_cost: float = 0.0        # (kick_catch_wall) > 0: the release predictions are samples; one not caught costs this on
                                       # top of dribbling [s] and the kick is chosen on the expected time; 0 = all must be caught
    kick_min_success: float = 0.75     # (kick_fail_cost > 0) share of the samples that must be caught
    kick_release_window: float = 0.0   # > 0 (with kick_commit): a committed kick releases at the first tick within this many m
                                       # before the planned point whose actual state passes the release check, at +half of it
                                       # after the point regardless [m]; 0 = exactly at the planned point
    kick_no_bounce: bool = False       # (kick_catch_wall) a sample whose ball touches a wall before it is caught counts as failed
    kick_catch_clear: float = 0.0      # (kick_catch_wall) > 0: the ball must be caught at least this far before the next curve
                                       # of the path (|kappa| > kick_corner_kappa / 2) [m]; the re-seat then starts this far
                                       # before it too
    kick_catch_wall: float = 0.0       # > 0: judge a kick where the ball is caught (it must be this far from a wall there and
                                       # must not have rolled back), not at the rest point it would reach uncaught [m]

    def __post_init__(self):
        if self.push_controller not in ('mpc', 'stanley'):
            raise ValueError("push_controller must be 'mpc' or 'stanley'")
        if not (0.2 <= self.hold_margin <= 1.0) or self.max_speed <= 0 or self.ball_roll_decel <= 0:
            raise ValueError('hold_margin must be in 0.2..1, speeds and ball_roll_decel must be positive')
        if self.avoid_margin < 0 or self.mpc_obs_margin < 0 or self.mpc_dt < 0 or self.mpc_horizon_s < 0:
            raise ValueError('margins and MPC timing must not be negative')


def advance_pose(pose, v, steer, dt, wheelbase, steps=4):
    x, y, yaw = pose
    h = dt / steps
    for _ in range(steps):
        yaw_mid = yaw + 0.5 * h * v * math.tan(steer) / wheelbase
        x += h * v * math.cos(yaw_mid)
        y += h * v * math.sin(yaw_mid)
        yaw += h * v * math.tan(steer) / wheelbase
    return (x, y, yaw)


class ActuatorModel:
    """Remembers the commands that were sent and predicts the car pose over the dead time between pose stamp and the moment
    a new command acts. This is what stops the steering from chattering: the prediction uses the commands that are still
    in flight, not the newest one."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.cmds = collections.deque(maxlen=200)   # (t, v_cmd, steer_cmd)

    def add(self, t, v_cmd, steer_cmd):
        self.cmds.append((t, v_cmd, steer_cmd))

    def _cmd_at(self, t):
        """Command that is active at time t (a command sent at t_c acts from t_c + cmd_delay)."""
        tc = t - self.cfg.cmd_delay
        out = (0.0, 0.0)
        for (t0, vc, sc) in self.cmds:
            if t0 <= tc:
                out = (vc, sc)
            else:
                break
        return out

    def predict(self, pose, v, t_pose, t_target, last_cmd):
        cfg = self.cfg
        # steering servo state at t_pose from the command history, then roll the car forward to t_target
        delta, t = 0.0, t_pose - 0.6
        h = 0.01
        while t < t_pose - 1e-9:
            delta += (self._cmd_at(t)[1] - delta) / cfg.steer_tau * h
            t += h
        x, y, yaw = pose
        t = t_pose
        while t < t_target - 1e-9:
            hh = min(h, t_target - t)
            vc, sc = self._cmd_at(t)
            if t > (self.cmds[-1][0] + cfg.cmd_delay if self.cmds else t):
                vc, sc = last_cmd
            delta += (float(np.clip(sc, -cfg.max_steer, cfg.max_steer)) - delta) / cfg.steer_tau * hh
            v += float(np.clip((vc - v) / cfg.speed_tau, -2.0, 4.0)) * hh
            ym = yaw + 0.5 * hh * v * math.tan(delta) / cfg.wheelbase
            x += hh * v * math.cos(ym)
            y += hh * v * math.sin(ym)
            yaw += hh * v * math.tan(delta) / cfg.wheelbase
            t += hh
        return (x, y, yaw), v


def hermite(p0, t0, p1, t1, n=26):
    """Cubic Hermite curve from p0 (tangent t0) to p1 (tangent t1); returns points and curvature."""
    u = np.linspace(0.0, 1.0, n)[:, None]
    h00, h10, h01, h11 = 2 * u ** 3 - 3 * u ** 2 + 1, u ** 3 - 2 * u ** 2 + u, -2 * u ** 3 + 3 * u ** 2, u ** 3 - u ** 2
    P = h00 * p0 + h10 * t0 + h01 * p1 + h11 * t1
    d1 = (6 * u ** 2 - 6 * u) * p0 + (3 * u ** 2 - 4 * u + 1) * t0 + (-6 * u ** 2 + 6 * u) * p1 + (3 * u ** 2 - 2 * u) * t1
    d2 = (12 * u - 6) * p0 + (6 * u - 4) * t0 + (-12 * u + 6) * p1 + (6 * u - 2) * t1
    kappa = (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / np.maximum((d1 ** 2).sum(1) ** 1.5, 1e-9)
    return P, kappa[:], d1


def poly_stanley(point, yaw, v, poly, k, k_soft):
    """Stanley steering for a short polyline. Returns (steer, e_left, index of the closest vertex)."""
    d = np.hypot(poly[:, 0] - point[0], poly[:, 1] - point[1])
    i = int(np.argmin(d))
    i = min(i, len(poly) - 2)
    seg = poly[i + 1] - poly[i]
    L = max(float(np.hypot(*seg)), 1e-9)
    t = float(np.clip(np.dot(point - poly[i], seg) / (L * L), 0, 1))
    q = poly[i] + t * seg
    e = float(seg[0] * (point[1] - q[1]) - seg[1] * (point[0] - q[0])) / L
    theta = wrap(math.atan2(seg[1], seg[0]) - yaw)
    return theta - math.atan2(k * e, max(abs(v), 0.3) + k_soft), e, i


# =============================================================================================
# Path
# =============================================================================================
class PathRef:
    def __init__(self, cfg, data=None):
        """data: optional (N, >=4) array x, y, yaw, curvature used instead of cfg.path_file (a replanned path)."""
        d = np.genfromtxt(cfg.path_file, delimiter=',', skip_header=1) if data is None else np.asarray(data, float)
        self.xy = d[:, :2]
        n = len(self.xy)
        nxt = np.roll(self.xy, -1, 0)
        self.seg = np.hypot(*(nxt - self.xy).T)
        self.s = np.concatenate([[0.0], np.cumsum(self.seg)[:-1]])
        self.length = float(self.seg.sum())
        self.yaw = d[:, 2]
        k = d[:, 3]
        kern = np.ones(9) / 9
        self.kappa = np.convolve(np.r_[k[-4:], k, k[:4]], kern, mode='valid')
        self.tree = cKDTree(self.xy)
        self.cfg = cfg
        self.x_b = rider_x(make_scoop(cfg.scoop_kind, apex_x=cfg.scoop_apex_x), cfg.ball_radius)    # ball centre ahead of the rear axle
        self.v_ref = self._profile(cfg)
        self.v_free = self._free_profile(cfg)

    def budget(self):
        """Deceleration budget [m/s^2] a pushed ball can follow: only its own rolling resistance slows it."""
        return self.cfg.hold_margin * self.cfg.ball_roll_decel

    def rear_curvature(self, kappa):
        """Curvature of the rear-axle path when the ball (ahead by x_b) follows a path of curvature kappa."""
        return kappa / np.sqrt(np.maximum(1.0 - (kappa * self.x_b) ** 2, 0.25))

    def _profile(self, cfg):
        """Speed along the path such that the ball stays in the scoop.

        In a turn with yaw rate w, the ball (x_b ahead of the rear axle) has to be pulled BACKWARD relative to the car's
        forward direction by w^2 * x_b, and the only thing that slows a ball is its rolling resistance.  So at every point
              w^2 * x_b + (deceleration of the car) <= hold_margin * ball_roll_decel,      w = v * kappa_rear.
        The pass below applies exactly this, backward for braking and forward for acceleration."""
        mu = self.budget()
        kr = np.abs(self.rear_curvature(self.kappa))
        n = len(kr)
        v = np.full(n, cfg.max_speed)
        v = np.minimum(v, np.sqrt(mu * cfg.profile_turn_scale / self.x_b) / np.maximum(kr, 1e-6))   # steady turn: w^2 x_b <= mu (x scale)
        lt = float(cfg.profile_lat_tan)
        if lt > 0:                                                                     # V notch: lateral hold costs budget
            v = np.minimum(v, np.sqrt(mu * cfg.profile_turn_scale / np.maximum(kr ** 2 * self.x_b + lt * kr, 1e-9)))
        if cfg.mpc_yaw_rate_max > 0:
            v = np.minimum(v, 0.9 * cfg.mpc_yaw_rate_max / np.maximum(kr, 1e-6))      # within the MPC's held-ball yaw limit
        if cfg.lat_accel_limit > 0:
            v = np.minimum(v, np.sqrt(cfg.lat_accel_limit / np.maximum(kr, 1e-6)))
        v = np.maximum(v, cfg.v_min)
        # plain-float lists: the same IEEE operations as on the numpy arrays, ~5x faster (the path is re-profiled on every
        # obstacle replan)
        v, seg, kr, x_b, up = v.tolist(), self.seg.tolist(), kr.tolist(), float(self.x_b), cfg.speed_up
        mu_b = mu * cfg.profile_brake_scale
        # budget per v^2 used by the turn: w^2 x_b (+ tan(a) v^2 kappa for a V notch); written so lt = 0 is the original
        cv = [k ** 2 * x_b for k in kr] if lt <= 0 else [k ** 2 * x_b + lt * k for k in kr]
        for _ in range(3):
            for i in range(n - 1, -2, -1):
                j, i = (i + 1) % n, i % n
                ds = seg[i]
                if lt <= 0:
                    v[i] = min(v[i], math.sqrt((v[j] ** 2 + 2 * ds * mu_b) / (1 + 2 * ds * kr[i] ** 2 * x_b)))
                else:
                    v[i] = min(v[i], math.sqrt((v[j] ** 2 + 2 * ds * mu_b) / (1 + 2 * ds * cv[i])))
            for i in range(0, n + 1):
                j, i = (i - 1) % n, i % n
                v[i] = min(v[i], math.sqrt(v[j] ** 2 + 2 * up * seg[j]))
        return np.array(v)

    def _free_profile(self, cfg):
        """Car-only speed (no ball in the scoop): used to drive to a ball that has rolled away."""
        kr = np.abs(self.rear_curvature(self.kappa))
        v = np.clip(np.sqrt(cfg.chase_lat_accel / np.maximum(kr, 1e-6)), cfg.v_min, cfg.chase_speed)
        n = len(v)
        v, seg, brake = v.tolist(), self.seg.tolist(), cfg.chase_brake
        for _ in range(3):
            for i in range(n - 1, -2, -1):
                v[i % n] = min(v[i % n], math.sqrt(v[(i + 1) % n] ** 2 + 2 * brake * seg[i % n]))
            for i in range(0, n + 1):
                v[i % n] = min(v[i % n], math.sqrt(v[(i - 1) % n] ** 2 + 2 * 1.0 * seg[(i - 1) % n]))
        return np.array(v)

    def free_speed(self, s):
        return float(np.interp(s % self.length, self.s, self.v_free, period=self.length))

    def at(self, s):
        s = s % self.length
        i = int(np.searchsorted(self.s, s, side='right') - 1)
        j = (i + 1) % len(self.xy)
        t = (s - self.s[i]) / max(self.seg[i], 1e-9)
        xy = self.xy[i] + t * (self.xy[j] - self.xy[i])
        yaw = math.atan2((1 - t) * math.sin(self.yaw[i]) + t * math.sin(self.yaw[j]),
                         (1 - t) * math.cos(self.yaw[i]) + t * math.cos(self.yaw[j]))
        return xy, yaw, (1 - t) * self.kappa[i] + t * self.kappa[j], (1 - t) * self.v_ref[i] + t * self.v_ref[j]

    def project(self, p):
        """-> (s, e_left, yaw, kappa, v_ref) of the closest path point; e_left > 0 when p is left of the path."""
        _, i0 = self.tree.query(p)
        best = None
        n = len(self.xy)
        for i in (i0 - 1, i0):
            i %= n
            j = (i + 1) % n
            ab = self.xy[j] - self.xy[i]
            t = float(np.clip(np.dot(p - self.xy[i], ab) / max(np.dot(ab, ab), 1e-12), 0, 1))
            q = self.xy[i] + t * ab
            d = float(np.hypot(*(p - q)))
            if best is None or d < best[0]:
                best = (d, i, j, t, q, ab)
        _, i, j, t, q, ab = best
        e = float(ab[0] * (p[1] - q[1]) - ab[1] * (p[0] - q[0])) / max(float(np.hypot(*ab)), 1e-9)
        s = self.s[i] + t * self.seg[i]
        yaw = math.atan2(ab[1], ab[0])
        return s, e, yaw, (1 - t) * self.kappa[i] + t * self.kappa[j], (1 - t) * self.v_ref[i] + t * self.v_ref[j]


class LaunchPath:
    """Run-up reference for a planned release (Config.kick_launch, E46): the wrapped path up to the release point s_r, then
    the straight line through the release point along the release heading.  Everything else is the wrapped path's."""

    def __init__(self, path, s_r, xy_r, yaw_r, brake=0.0):
        self._path, self.s_r, self.brake = path, float(s_r), float(brake)
        self.xy_r, self.yaw_r = np.asarray(xy_r, float), float(yaw_r)
        self.u = np.array([math.cos(self.yaw_r), math.sin(self.yaw_r)])

    def __getattr__(self, name):
        return getattr(self._path, name)

    def at(self, s):
        L = self._path.length
        d = (s - self.s_r) % L
        if d > L / 2 or d <= 0.0:
            return self._path.at(s)
        v = self._path.at(s)[3]
        if self.brake > 0:                                              # the car brakes once the ball is released
            v = math.sqrt(max(self._path.at(self.s_r)[3] ** 2 - 2.0 * self.brake * d, 0.0))
        return self.xy_r + d * self.u, self.yaw_r, 0.0, v


# =============================================================================================
# Ball estimator
# =============================================================================================
class BallTracker:
    def __init__(self, cfg):
        self.cfg = cfg
        self.prm = BallParams(radius=cfg.ball_radius, e_wall=cfg.ball_e_wall, wall_tangential=cfg.ball_wall_tangential, roll_decel=cfg.ball_roll_decel)
        self.scoop = make_scoop(cfg.scoop_kind, apex_x=cfg.scoop_apex_x)
        self.hist = collections.deque(maxlen=800)
        self.reset()

    def reset(self):
        self.has = False
        self.t = 0.0
        self.p = np.zeros(2)
        self.p_seen = None
        self.v = np.zeros(2)
        self.P = np.diag([1.0, 1.0, 1.0, 1.0])
        self.snaps = collections.deque(maxlen=80)
        self.last_seen = -1e9
        self.touch_t = -1e9
        self.rejected = 0
        self.rej_buf = collections.deque(maxlen=8)       # consecutive rejected images: (time, world position)

    # ---- car pose history ----
    def add_pose(self, t, pose, v, w):
        self.hist.append((t, pose[0], pose[1], pose[2], v, w))

    def pose_at(self, t):
        h = self.hist
        if not h:
            return (0.0, 0.0, 0.0, 0.0, 0.0)
        if t >= h[-1][0]:
            t0, x, y, yaw, v, w = h[-1]
            dt = t - t0
            ym = yaw + 0.5 * w * dt
            return (x + v * math.cos(ym) * dt, y + v * math.sin(ym) * dt, yaw + w * dt, v, w)
        if t <= h[0][0]:
            return h[0][1:]
        lo, hi = 0, len(h) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if h[mid][0] <= t:
                lo = mid
            else:
                hi = mid
        a, b = h[lo], h[hi]
        f = (t - a[0]) / max(b[0] - a[0], 1e-9)
        yaw = a[3] + f * wrap(b[3] - a[3])
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), yaw, a[4] + f * (b[4] - a[4]), a[5] + f * (b[5] - a[5]))

    # ---- filter ----
    def _propagate(self, t_to):
        q = self.cfg.accel_sigma ** 2
        while self.t < t_to - 1e-9:
            dt = min(0.01, t_to - self.t)
            ta = self.t + dt
            px, py, pyaw, pv, pw = self.pose_at(ta)
            scoop_w = car_to_world((px, py, pyaw), self.scoop)
            vel_at = car_velocity_field((px, py, pyaw), pv, pw)
            self.p, self.v, touching = ball_step(self.p, self.v, dt, self.prm, scoop_w, vel_at,
                                                 getattr(self, 'walls', None) if self.cfg.track_walls else None)
            F = np.eye(4)
            F[0, 2] = F[1, 3] = dt
            Q = np.diag([1e-6, 1e-6, q * dt, q * dt])
            self.P = F @ self.P @ F.T + Q
            if touching:
                self.touch_t = ta
                self.P[2, 2] += 0.03 ** 2 * dt * 20
                self.P[3, 3] += 0.03 ** 2 * dt * 20
                if ta - self.last_seen <= 0.2:
                    self.p_seen = self.p.copy()                # seen in the scoop: the prediction follows the car
            cap = self.cfg.unseen_roll_max
            if cap > 0 and ta - self.last_seen > 0.2 and getattr(self, 'p_seen', None) is not None:
                d = self.p - self.p_seen
                n = float(np.hypot(*d))
                if n > cap:                                    # do not believe an unobserved roll farther than this
                    self.p = self.p_seen + d * (cap / n)
                    self.v = np.zeros(2)
            self.t = ta
        self.snaps.append((self.t, self.p.copy(), self.v.copy(), self.P.copy()))

    def predict_to(self, t):
        if self.has and t > self.t:
            self._propagate(t)

    def _restart(self, t, zw, sig):
        """Start (or restart) the estimate from one image.  The snapshots of the old estimate are dropped: rewinding to one of
        them for the next image would pull the estimate back onto the wrong track and reject every image again."""
        self.p, self.v, self.t = zw.copy(), np.zeros(2), t
        self.P = np.diag([sig ** 2, sig ** 2, 0.5 ** 2, 0.5 ** 2])
        self.snaps.clear()
        self.snaps.append((t, self.p.copy(), self.v.copy(), self.P.copy()))
        self.rej_buf.clear()
        self.p_seen = self.p.copy()

    def update(self, t_meas, z_car, force=False):
        """z_car: ball centre in the car frame (x forward, y left) as seen at time t_meas.  force: accept the image even when
        it disagrees with the estimate (the ball seen in the notch: the estimate is the one that is wrong)."""
        if not self.hist:                                 # no car pose yet: the image cannot be placed in the world
            return
        z_car = np.asarray(z_car, float)
        pose = self.pose_at(t_meas)
        zw = car_to_world(pose[:3], z_car)[0]
        r = float(np.hypot(*z_car))
        sig = self.cfg.meas_sigma + 0.01 * r * r
        R = np.eye(2) * sig ** 2
        if not self.has:
            self._restart(t_meas, zw, sig)
            self.last_seen, self.has = t_meas, True
            return
        t_now = self.t
        if t_meas < self.t - 1e-6:                       # old image: rewind to the nearest earlier snapshot, then replay
            snap = None
            for s in self.snaps:
                if s[0] <= t_meas:
                    snap = s
            if snap is None:
                snap = self.snaps[0] if self.snaps else (self.t, self.p, self.v, self.P)
            self.t, self.p, self.v, self.P = snap[0], snap[1].copy(), snap[2].copy(), snap[3].copy()
            while self.snaps and self.snaps[-1][0] > snap[0] + 1e-9:     # the timeline after the snapshot is being redone
                self.snaps.pop()
        self._propagate(max(t_meas, self.t))
        S = self.P[:2, :2] + R
        innov = zw - self.p
        maha = float(innov @ np.linalg.solve(S, innov))
        gone = (t_meas - self.last_seen) > self.cfg.lost_time
        reacquire = gone or (force and maha > self.cfg.gate)
        if maha > self.cfg.gate and not reacquire:
            self.rejected += 1
            self.rej_buf.append((t_meas, zw))
            if len(self.rej_buf) == self.rej_buf.maxlen and (t_meas - self.rej_buf[0][0]) > 0.2:
                pts = np.array([q for _, q in self.rej_buf])
                # the images disagree with the estimate but agree with each other: the estimate is the one that is wrong
                reacquire = float(np.max(np.hypot(*(pts - pts.mean(0)).T))) < 0.12
            if not reacquire:
                self._propagate(t_now)
                return
        if reacquire:                                     # re-acquire: trust the image, widen the velocity uncertainty
            self._restart(self.t, zw, sig)
        else:
            K = self.P[:, :2] @ np.linalg.inv(S)
            x = np.r_[self.p, self.v] + K @ innov
            self.p, self.v = x[:2], x[2:]
            self.P = (np.eye(4) - K @ np.eye(4)[:2]) @ self.P
            self.rej_buf.clear()
        self.last_seen = max(self.last_seen, t_meas)
        self.p_seen = self.p.copy()
        self._propagate(t_now)

    def shift_frame(self, old_pose, new_pose):
        """The car's map pose was corrected from old_pose to new_pose (a localisation jump): move everything this tracker
        holds in map coordinates (estimate, snapshots, pose history, rejected images) by the same rigid motion, so the ball
        keeps its position RELATIVE TO THE CAR, which is what the camera measured."""
        dth = wrap(new_pose[2] - old_pose[2])
        c, s_ = math.cos(dth), math.sin(dth)
        R = np.array([[c, -s_], [s_, c]])
        R4 = np.zeros((4, 4))
        R4[:2, :2] = R4[2:, 2:] = R

        def pt(q):
            return car_to_world(new_pose, world_to_car(old_pose, np.asarray(q, float)))[0]

        if self.has:
            self.p, self.v = pt(self.p), R @ self.v
            self.P = R4 @ self.P @ R4.T
            if self.p_seen is not None:
                self.p_seen = pt(self.p_seen)
            self.snaps = collections.deque(((ts, pt(p), R @ v, R4 @ P @ R4.T) for ts, p, v, P in self.snaps),
                                           maxlen=self.snaps.maxlen)
            self.rej_buf = collections.deque(((ts, pt(q)) for ts, q in self.rej_buf), maxlen=self.rej_buf.maxlen)
        hist = []
        for ts, x, y, yaw, v, w in self.hist:
            q = pt((x, y))
            hist.append((ts, float(q[0]), float(q[1]), yaw + dth, v, w))
        self.hist = collections.deque(hist, maxlen=self.hist.maxlen)

    # ---- outputs ----
    def contact(self, t):
        return self.has and (t - self.touch_t) < 0.25

    def pos_std(self):
        return float(math.sqrt(max(self.P[0, 0], self.P[1, 1])))


# =============================================================================================
# Controller
# =============================================================================================
class BallPusher:
    def __init__(self, cfg=None, walls=None, control_period=0.05):
        """walls: optional object with dist(x, y) = distance to the nearest wall [m] (from the map); enables the staged approach."""
        self.cfg = cfg or Config()
        self.walls = walls
        self.path = PathRef(self.cfg)
        self.tracker = BallTracker(self.cfg)
        self.scoop = make_scoop(self.cfg.scoop_kind, apex_x=self.cfg.scoop_apex_x)
        self.apex = scoop_apex(self.scoop)                                       # back of the scoop on the centre line
        self.rider = rider_x(self.scoop, self.cfg.ball_radius)                   # where a pushed ball's centre sits
        self.push_mpc = None
        self.discs = footprint_discs(self.scoop)
        self.control_period = control_period
        if self.cfg.push_controller == 'mpc':
            if not math.isfinite(control_period) or control_period <= 0:
                raise ValueError('control_period must be positive and finite')
            defaults = MPCConfig()
            if not self.cfg.obstacle_mode:
                mcfg = MPCConfig(
                    dt=control_period,
                    horizon=max(2, round(defaults.dt * defaults.horizon / control_period)),
                    wheelbase=self.cfg.wheelbase,
                    max_speed=min(self.cfg.max_speed, defaults.max_speed),
                    max_steer=min(self.cfg.max_steer, defaults.max_steer),
                )
            else:
                dt_m = self.cfg.mpc_dt if self.cfg.mpc_dt > 0 else control_period
                hor = self.cfg.mpc_horizon_s if self.cfg.mpc_horizon_s > 0 else defaults.dt * defaults.horizon
                mcfg = MPCConfig(
                    dt=dt_m, horizon=max(2, round(hor / dt_m)), wheelbase=self.cfg.wheelbase,
                    max_speed=min(self.cfg.max_speed, self.cfg.mpc_max_speed or defaults.max_speed),
                    max_accel=self.cfg.mpc_max_accel or defaults.max_accel, max_brake=self.cfg.mpc_max_brake or defaults.max_brake,
                    max_steer=min(self.cfg.max_steer, defaults.max_steer), first_step=control_period, n_obs=max(0, int(self.cfg.mpc_n_obs)),
                    disc_x=tuple(float(v) for v in self.discs[0]), disc_r=tuple(float(v) for v in self.discs[1]),
                    obs_margin=self.cfg.mpc_obs_margin, ball_hold=bool(self.cfg.mpc_ball_hold), x_b=self.rider,
                    hold_decel=self.cfg.hold_margin * self.cfg.ball_roll_decel, q_terminal=self.cfg.mpc_q_terminal,
                    rd_accel=self.cfg.mpc_rd_accel, solver=self.cfg.mpc_solver, walls=bool(self.cfg.mpc_walls),
                    wall_margin=self.cfg.mpc_wall_margin, relinearize=bool(self.cfg.mpc_relinearize),
                    yaw_rate_max=self.cfg.mpc_yaw_rate_max, lat_tan=self.cfg.mpc_lat_tan,
                    brake_soft=self.cfg.mpc_brake_soft,
                )
            self.push_mpc = TrackingMPC(mcfg)
        # ---- obstacle-aware state (used only with cfg.obstacle_mode) ----
        self.base_path = self.path
        self.obstacles = []
        self.obs_world = None
        self.planner = None
        self.plan = None
        self.plan_t = -1e9
        self.plan_key = None
        self._plan_pool = None             # avoid_async = 1: worker thread
        self._plan_job = None
        self._plan_pending = None          # avoid_async = 2: plan to install at the next tick
        self.blocked_s = None              # base-path position the ball must stop before, or None
        self.target = None                 # (xy, radius)
        self.target_s = None               # target position on the base path
        if math.isfinite(self.cfg.target_x) and math.isfinite(self.cfg.target_y):
            self.set_target((self.cfg.target_x, self.cfg.target_y), self.cfg.target_radius)
        self.safety_events = 0
        self.v_cmd = 0.0
        self.steer_cmd = 0.0
        self.mode = 'SEARCH'
        self.last_t = None
        self.act = ActuatorModel(self.cfg)
        self._psi_prev = None
        self.info = {}
        self.stuck_t = None                # (time, position) when the car started standing still while wanting to move
        self.unstick = None                # active reverse manoeuvre: dict(steer, start, t0, dist)
        self.unstick_count = 0
        self.kick_plan = None              # committed kick: dict(s_release, v_release, corner, saving)
        self.kick = None                   # active release: dict(t0, v_release)
        self.kick_count = 0
        self.kick_impulse = 0.0
        self._kick_follow_t = None         # kick_follow: time of the last release while it is active            # solenoid model (kick_solenoid_dv): speed the simulator adds to the ball, then clears
        self.kick_done_corners = set()     # corners already decided on this approach (evaluated once)
        self.push_since = None             # time the ball was last (re)captured
        self._corners = None
        self.kick_log = []                 # (t, decision dict) for analysis
        self._last_seat_obs = None         # (t, car-frame position) of the newest image if it shows the ball in the notch
        self._last_obs_t = -1e9            # time of the newest image

    def observe(self, t_meas, z_car):
        if self.cfg.ball_wall_reject > 0 and self.walls is not None and self.tracker.hist:
            # a detection whose centre lies inside a mapped wall cannot be the ball (false positive on the wall, its
            # floor reflection): ignored.  Tolerance grows with range (depth / pose error).
            zc = np.asarray(z_car, float)
            zw = car_to_world(self.tracker.pose_at(t_meas)[:3], zc)[0]
            wf = self.walls.sdist if hasattr(self.walls, 'sdist') else self.walls.dist
            tol = self.cfg.ball_wall_reject + 0.02 * float(np.hypot(*zc))
            if float(wf(np.array([zw[0]]), np.array([zw[1]]))[0]) < -tol:
                self.wall_rejected = getattr(self, 'wall_rejected', 0) + 1
                return
        seated = False
        if self.cfg.seat_from_camera > 0:
            zc = np.asarray(z_car, float)
            seated = self._in_notch(zc)
            if t_meas >= self._last_obs_t:                    # the newest image decides (a later one may show it leaving)
                self._last_obs_t = float(t_meas)
                self._last_seat_obs = (float(t_meas), zc.copy()) if seated else None
        self.tracker.update(t_meas, z_car, force=seated)

    def _in_notch(self, zc):
        """The ball seen at zc (car frame) is between the notch walls: the PUSH keep box (held_keep_*, else held_*)."""
        cfg = self.cfg
        ax = cfg.held_keep_x_ahead or cfg.held_x_ahead
        hw = cfg.held_keep_half_width or cfg.held_half_width
        return bool(self.apex - 0.04 < zc[0] < self.apex + ax and abs(zc[1]) < hw)

    # ---- obstacles and target (obstacle_mode) ----
    def set_obstacles(self, obstacles, t=0.0):
        """Obstacles the car knows about (list of obstacles.Obstacle, map frame; a moving one is extrapolated from its state
        at time t with constant velocity).  Ignored unless cfg.obstacle_mode."""
        self.obstacles = list(obstacles) if self.cfg.obstacle_mode else []
        self.obs_world = World(self.walls, self.obstacles, t) if (self.obstacles and self.walls is not None) else None

    def set_target(self, xy, radius=None):
        """Target point for the ball (map frame).  With obstacle_mode the car slows so the ball stops on it."""
        self.target = (np.asarray(xy, float), float(self.cfg.target_radius if radius is None else radius))
        self.target_s = self.base_path.project(self.target[0])[0]

    def _should_see(self, pose, p, t):
        """True if the camera would clearly see a ball at p (phantom check): range / bearing and no known obstacle on the
        line of sight."""
        cfg = self.cfg
        c, s = math.cos(pose[2]), math.sin(pose[2])
        cam = np.array([pose[0] + cfg.cam_x * c, pose[1] + cfg.cam_x * s])
        d = np.asarray(p, float) - cam
        r = float(np.hypot(*d))
        if not (cfg.phantom_r_min <= r <= cfg.phantom_r_max):
            return False
        if abs(wrap(math.atan2(d[1], d[0]) - pose[2])) > cfg.phantom_fov:
            return False
        if self.obstacles:
            q = cam + np.outer(np.linspace(0.1, 0.95, 10), d)
            for o in self.obstacles:
                if float(np.min(o.sdf(q[:, 0], q[:, 1], t))) < 0.0:
                    return False
        return True

    def _discs_world(self, pose):
        xs, rs = self.discs
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return np.column_stack([pose[0] + c * xs, pose[1] + s * xs]), rs

    def _footprint_clearance(self, poses, t, dt=0.0, walls=False):
        """Smallest (disc distance - disc radius) to any known obstacle (and the map walls if walls=True) over a list of
        poses (pose k at time t + k dt)."""
        best = math.inf
        wf = None
        if walls and self.walls is not None:
            wf = self.walls.sdist if hasattr(self.walls, 'sdist') else self.walls.dist
        for k, p in enumerate(poses):
            cw, rs = self._discs_world(p)
            for o in self.obstacles:
                best = min(best, float(np.min(o.sdf(cw[:, 0], cw[:, 1], t + k * dt) - rs)))
            if wf is not None:
                best = min(best, float(np.min(wf(cw[:, 0], cw[:, 1]) - rs)))
        return best

    def _ensure_planner(self):
        if self.planner is None:
            from .avoid_planner import AvoidPlanner
            self.planner = AvoidPlanner(self.base_path, self.walls, x_b=self.rider, scoop_front=float(self.scoop[:, 0].max()),
                                        car_half=max(0.155, float(np.abs(self.scoop[:, 1]).max())), margin=self.cfg.avoid_margin,
                                        window=self.cfg.avoid_window, kappa_max=self.cfg.avoid_kappa, w_prox=self.cfg.avoid_prox,
                                        discs=self.discs, wall_margin=self.cfg.avoid_wall_margin,
                                        tight_scale=self.cfg.avoid_tight_scale, dp_order=int(self.cfg.avoid_dp_order),
                                        wall_heading=bool(self.cfg.avoid_wall_heading),
                                        obs_heading=bool(self.cfg.avoid_obs_heading),
                                        yaw_rate_max=(0.9 * min(math.sqrt(self.base_path.budget() / self.rider),
                                                                self.cfg.mpc_yaw_rate_max or math.inf)
                                                      if self.cfg.avoid_kappa_speed else 0.0),
                                        lat_tan=self.cfg.mpc_lat_tan, hold_decel=self.base_path.budget())
        return self.planner

    def _replan(self, t, pc, v, anchor_xy):
        """Replan the ball path around the known obstacles from anchor_xy (the ball, or the scoop when the ball is far)."""
        cfg = self.cfg
        if cfg.ablate_planner:
            self._plan_pending = None
            self.path, self.plan, self.blocked_s = self.base_path, None, None
            return
        self._install_plan()
        relevant = []
        if self.obstacles:
            s_a = self.base_path.project(anchor_xy)[0]
            for o in self.obstacles:
                c = o.center(t)
                s_o = self.base_path.project(c)[0]
                d = (s_o - s_a) % self.base_path.length
                if d < cfg.avoid_window + 1.0 or d > self.base_path.length - 1.5 or o.dynamic:
                    relevant.append(o)
        key = (len(relevant), tuple(round(float(o.center(t)[0]), 2) for o in relevant if not o.dynamic))
        due = (t - self.plan_t) >= cfg.avoid_period or key != self.plan_key
        if not due:
            return
        if cfg.avoid_async == 1 and self._plan_job is not None and not self._plan_job.done():
            return                                                  # previous plan still computing: keep the last one
        if not relevant and cfg.plan_rejoin > 0 and self.plan is not None:
            e_r = self.base_path.project(np.asarray(anchor_xy, float))[1]
            if abs(float(e_r)) > cfg.plan_rejoin:
                key = (-1, ())                                      # still on a detour: plan the way back
                if not ((t - self.plan_t) >= cfg.avoid_period or key != self.plan_key):
                    return
        self.plan_t, self.plan_key = t, key
        if not relevant and key[0] == 0:
            self._plan_pending = None
            self.path, self.plan, self.blocked_s = self.base_path, None, None
            return
        pl = self._ensure_planner()
        s_a, e_a = pl.base.to_frenet(anchor_xy)
        s_a, e_a = float(s_a[0]), float(e_a[0])
        hdg = wrap(pc[2] - float(pl.base.at(s_a)[1]))
        args = (pl, s_a, e_a, hdg, list(relevant), t, max(v, 0.3), self.target_s)
        if cfg.avoid_async == 1:
            if self._plan_pool is None:
                from concurrent.futures import ThreadPoolExecutor
                self._plan_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='avoid_plan')
            self._plan_job = self._plan_pool.submit(self._compute_plan, *args)
        elif cfg.avoid_async == 2:
            self._plan_pending = self._compute_plan(*args)          # installed at the next tick
        else:
            self._set_plan(self._compute_plan(*args))

    def _compute_plan(self, pl, s_a, e_a, hdg, relevant, t, v, s_target):
        plan = pl.plan(s_a, e_a, hdg, relevant, t, v=v, s_target=s_target)
        path = PathRef(self.cfg, data=pl.build_path(plan))
        path.x_b = self.base_path.x_b
        return pl, plan, path

    def _set_plan(self, res):
        pl, plan, path = res
        if pl is not self.planner:                                  # the planner was rebuilt (new map) meanwhile: drop it
            return
        self.plan = plan
        self.blocked_s = plan['blocked_s']
        self.path = path

    def _install_plan(self):
        """avoid_async: install a plan computed since the last tick."""
        if self._plan_pending is not None:
            res, self._plan_pending = self._plan_pending, None
            if self.plan_key is not None and self.plan_key[0] != 0:
                self._set_plan(res)
        job = self._plan_job
        if job is not None and job.done():
            self._plan_job = None
            try:
                res = job.result()
            except Exception:
                self.plan_t = -1e9                                  # failed: retry next tick
                raise
            if self.plan_key is not None and self.plan_key[0] != 0:
                self._set_plan(res)

    def _dist_ahead(self, s_from, s_to):
        """Forward distance along the base path from s_from to s_to (negative if s_to is just behind)."""
        L = self.base_path.length
        d = (s_to - s_from) % L
        return d - L if d > L / 2 else d

    def _mpc_prediction_clear(self, t):
        """PUSH with the MPC: the plan being executed is the MPC prediction.  Its smallest footprint clearance (exact
        obstacle distances, signed wall distance) over the first safety_time seconds after the current pose, or None if
        there is no prediction."""
        mpc = self.push_mpc
        if mpc is None or mpc.predicted is None:
            return None
        X = mpc.predicted
        k = min(X.shape[1], 1 + int(round(self.cfg.safety_time / mpc.cfg.dt)))
        poses = [(X[0, i], X[1, i], X[3, i]) for i in range(1, k)]
        if not poses:
            return None
        return self._footprint_clearance(poses, t + self.cfg.lead + mpc.cfg.dt, mpc.cfg.dt, walls=True)

    def _mpc_first_penetration(self, t, horizon, margin):
        """(distance travelled, time) along the MPC prediction to the first pose closer than `margin` to an obstacle or
        wall within `horizon` seconds, or None.  Beyond the MPC horizon the last predicted pose is extrapolated straight
        at the last predicted speed."""
        mpc = self.push_mpc
        if mpc is None or mpc.predicted is None:
            return None
        X, dt = mpc.predicted, mpc.cfg.dt
        poses = [(X[0, i], X[1, i], X[3, i], X[2, i]) for i in range(X.shape[1])]
        while (len(poses) - 1) * dt < horizon:
            x, y, yaw, vv = poses[-1]
            poses.append((x + vv * dt * math.cos(yaw), y + vv * dt * math.sin(yaw), yaw, vv))
        # already closer than `margin` now (e.g. a LiDAR track that overlaps the car itself): only a pose that gets
        # closer still counts.  Counting the start pose made every plan "penetrate at 0 m", so the car never moved again
        # (real car, lidar_dbg_1209_1750: 8 s stopped beside a remembered obstacle).
        here = self._footprint_clearance([poses[0][:3]], t + self.cfg.lead, walls=True)
        thr = self._safety_threshold(margin, here)
        d = 0.0
        for k, (x, y, yaw, _) in enumerate(poses):
            if k * dt > horizon:
                break
            if not k:
                continue
            d += math.hypot(x - poses[k - 1][0], y - poses[k - 1][1])
            if self._footprint_clearance([(x, y, yaw)], t + self.cfg.lead + k * dt, walls=True) < thr:
                return d, k * dt
        return None

    @staticmethod
    def _safety_threshold(margin, here, eps=0.005):
        """Clearance below which a predicted pose counts as a violation: the margin, or, when the car is already inside
        the margin (here < margin), anything closer than it is now.  Moving parallel to or away from what is already
        too close is then allowed; with the margin alone no motion at all was ever clear there."""
        return min(margin, here - eps)

    def _safety_filter(self, pc, v, v_cmd, steer_cmd, t, mode=None, mpc_ok=False):
        """Keep the car clear of obstacles and walls.

        PUSH driven by a successful MPC solve: trust the MPC's own predicted trajectory unless it penetrates something
        within safety_time (soft constraints can give way); then brake, at the ball's pace if there is still room.
        Other modes (Stanley): if driving on at (v_cmd, steer_cmd) for safety_time would bring a footprint disc within
        safety_margin of an obstacle or wall, take the nearest steering angle that does not, or stop."""
        cfg = self.cfg
        if cfg.ablate_safety_filter or (not self.obstacles and self.walls is None):
            return v_cmd, steer_cmd, False
        if mode == 'PUSH' and mpc_ok and cfg.safety_speed_aware:
            # look as far ahead as a hard stop needs; if the MPC plan penetrates within that, brake at the ball's pace
            # only when that still stops before the first penetration, otherwise brake hard now (lose the ball, not
            # hit the obstacle)
            mpc = self.push_mpc
            v0 = max(v, 0.0)
            delay = cfg.cmd_delay + cfg.speed_tau
            horizon = max(cfg.safety_time, v0 / cfg.safety_hard_brake + delay + 0.4)
            budget = self.path.budget()
            hit = self._mpc_first_penetration(t, horizon, -cfg.safety_penetration)
            if hit is None:
                self._hard_stop = False
            too_close = hit is not None and (v0 * delay + v0 * v0 / (2.0 * budget) >= hit[0] - cfg.safety_stop_slack
                                             or (cfg.safety_latch and getattr(self, '_hard_stop', False)))
            self._hit_ticks = getattr(self, '_hit_ticks', 0) + 1 if too_close else 0
            if too_close and self._hit_ticks < cfg.safety_confirm:
                too_close = False                                      # (one-tick MPC prediction glitch: brake at the
                                                                       # ball's pace below until it is confirmed)
            if too_close:
                self._hard_stop = True                                 # (safety_latch: stay stopped while it persists)
                return 0.0, steer_cmd, True                            # real penetration ahead, too close for the ball's pace
            graze = self._mpc_first_penetration(t, min(horizon, cfg.safety_time), cfg.safety_margin + 0.01)
            if hit is None and graze is None:
                return v_cmd, steer_cmd, False
            return min(v_cmd, max(0.0, v - budget * self.control_period)), steer_cmd, True
        if mode == 'PUSH' and mpc_ok:
            c = self._mpc_prediction_clear(t)
            here = self._footprint_clearance([pc], t + cfg.lead, walls=True)
            if c is None or c >= self._safety_threshold(cfg.safety_margin + 0.01, here):
                return v_cmd, steer_cmd, False
            if here > 0.05:                                       # still room: brake at the ball's pace, keep the MPC steering
                return min(v_cmd, max(0.0, v - self.path.budget() * self.control_period)), steer_cmd, True
            return 0.0, steer_cmd, True
        m = max(cfg.safety_margin, cfg.safety_margin_free)            # Stanley-driven modes (APPROACH/CHASE/SEARCH...)
        v_eval = max(v, v_cmd)
        if v_eval < 0.05:
            # creeping: check the next 0.15 m of the commanded arc (the soft MPC constraints can leak a few mm/s of
            # motion into an obstacle when nothing feasible is left)
            if v_cmd <= 1e-4:
                return v_cmd, steer_cmd, False
            state, poses = np.array([pc[0], pc[1], 0.15, pc[2]]), []
            for _ in range(3):
                state = bicycle_step(state, (0.0, steer_cmd), 0.333, cfg.wheelbase)
                poses.append((state[0], state[1], state[3]))
            ahead = self._footprint_clearance(poses, t + cfg.lead, walls=True)
            here = self._footprint_clearance([pc], t + cfg.lead, walls=True)
            if ahead < m + 0.01 and ahead < here:
                return 0.0, steer_cmd, True
            return v_cmd, steer_cmd, False
        n = max(2, int(round(cfg.safety_time / 0.1)))
        delay = cfg.cmd_delay + cfg.speed_tau
        if cfg.safety_governor:                                    # look at least as far as the car needs to stop
            n = max(n, int(math.ceil((v_eval / max(cfg.chase_brake, 0.1) + delay + 0.2) / 0.1)))

        def rollout(steer):
            """The poses 0.1, 0.2, ... n*0.1 s ahead (not the current one: see _safety_threshold)."""
            state, poses = np.array([pc[0], pc[1], v_eval, pc[2]]), []
            for _ in range(n):
                state = bicycle_step(state, (0.0, steer), 0.1, cfg.wheelbase)
                poses.append((state[0], state[1], state[3]))
            return poses

        here = self._footprint_clearance([pc], t + cfg.lead, walls=True)
        thr = self._safety_threshold(m, here)       # the margin, or (already inside it) no closer than now

        def clearance(steer):
            return self._footprint_clearance(rollout(steer), t + cfg.lead + 0.1, 0.1, walls=True)

        def governed(v_out, steer):
            """Speed governor: whatever steering is chosen, the servo needs time to get there, so keep a speed from which
            the car can stop (chase_brake, after the command/speed-loop delay) before the first predicted contact of the
            worse of the current and the chosen steering."""
            if not cfg.safety_governor:
                return v_out
            d_hit = math.inf
            for st in {float(self.steer_cmd), float(steer)}:
                for k, p in enumerate(rollout(st), start=1):
                    if self._footprint_clearance([p], t + cfg.lead + 0.1 * k, walls=True) < thr:
                        d_hit = min(d_hit, v_eval * 0.1 * k)
                        break
            if not math.isfinite(d_hit):
                return v_out
            room = max(0.0, d_hit - v_eval * delay)
            return min(v_out, math.sqrt(2.0 * cfg.chase_brake * room))

        c0 = clearance(steer_cmd)
        if c0 >= thr:                                              # clear, or not getting any closer than now
            v_g = governed(v_cmd, steer_cmd)
            return v_g, steer_cmd, v_g < v_cmd - 1e-6
        best = (c0, steer_cmd)
        for d in (0.06, -0.06, 0.12, -0.12, 0.2, -0.2, 0.3, -0.3, 0.42, -0.42):
            s = float(np.clip(steer_cmd + d, -cfg.max_steer, cfg.max_steer))
            c = clearance(s)
            if c >= thr:
                return governed(v_cmd, s), s, True
            if c > best[0]:
                best = (c, s)
        # no steering keeps the margin: slow down.  If braking at the ball's pace still stops the car before the predicted
        # contact, do that (the ball stays in the scoop); otherwise stop now (losing the ball beats hitting something).
        state, travelled, t_hit = np.array([pc[0], pc[1], v_eval, pc[2]]), 0.0, None
        for k in range(1, n + 1):
            state = bicycle_step(state, (0.0, best[1]), 0.1, cfg.wheelbase)
            if self._footprint_clearance([(state[0], state[1], state[3])], t + cfg.lead + 0.1 * k, walls=True) < thr:
                t_hit = 0.1 * k
                break
        budget = self.path.budget()
        if t_hit is not None and v_eval * v_eval / (2.0 * budget) + v_eval * cfg.cmd_delay < v_eval * t_hit:
            return max(0.0, v - budget * self.control_period), best[1], True
        return 0.0, best[1], True

    # ---- unstick: back up when the car cannot move forward (obstacle_mode, cfg.unstick_time > 0) ----
    def _check_stuck(self, t, pc, v, F, mode, want):
        cfg, tr = self.cfg, self.tracker
        at_target = (self.target is not None and tr.has
                     and float(np.hypot(*(tr.p - self.target[0]))) < self.target[1] + 0.2)
        modes = ('PUSH', 'APPROACH', 'CHASE', 'SEARCH') if cfg.unstick_search else ('PUSH', 'APPROACH', 'CHASE')
        stuck = mode in modes and self.v_cmd < 0.05 and want > 0.1 and not at_target
        if stuck and self.stuck_t is not None and float(np.hypot(pc[0] - self.stuck_t[1][0], pc[1] - self.stuck_t[1][1])) > 0.05:
            stuck = False                                              # it is moving after all (the speed signal is noisy)
        if not stuck:
            self.stuck_t = None
            return
        if self.stuck_t is None:
            self.stuck_t = (t, (pc[0], pc[1]))
        if t - self.stuck_t[0] < cfg.unstick_time:
            return
        steer = self._choose_reverse(t, pc, F)
        self.stuck_t = None
        if steer is None:
            return                                                     # no room behind either: keep waiting
        self.unstick = dict(steer=steer, start=(pc[0], pc[1]), t0=t)
        self.unstick_count += 1
        if self.push_mpc is not None:
            self.push_mpc.reset()

    def _stop_is_clear(self, t, pc, v):
        """The reverse manoeuvre first stops the car (1 m/s^2, no safety filter): only start one when the stopping arc
        keeps the footprint clear (E32: started from CHASE at 1.8 m/s, the car rolled 1.6 m on into the wall)."""
        v = max(v, self.v_cmd, 0.0)       # E35: the speed loop is still heading for the command (it accelerated on after the
                                          # check: 1.1 -> 1.7 / 2.1 -> 2.6 m/s, then rolled into a wall)
        d_stop = v ** 2 / 2.0 + v * (self.cfg.cmd_delay + self.cfg.speed_tau)
        if d_stop < 0.05:
            return True
        poses = [advance_pose((pc[0], pc[1], pc[2]), d, self.steer_cmd, 1.0, self.cfg.wheelbase)
                 for d in np.linspace(0.05, d_stop, max(2, int(d_stop / 0.1) + 1))]
        return self._footprint_clearance(poses, t, walls=True) >= self.cfg.unstick_margin

    def _check_recover(self, t, pc, F, mode):
        """recover_reverse: the ball was lost from view but its estimate is close -> back up so the camera sees it."""
        cfg, tr = self.cfg, self.tracker
        if tr.last_seen != getattr(self, '_recover_seen', None):
            self._recover_seen, self._recover_tries = tr.last_seen, 0       # seen again: new loss, new attempts
        if not tr.has:
            # never seen (e.g. outside the camera's field of view at the start): sweep the camera by backing up on a
            # full-lock arc, one side then the other (reversing with steer -max turns the nose left)
            t0 = getattr(self, '_t_start', None)
            if t0 is None:
                self._t_start = t0 = t
            n = getattr(self, '_look_tries', 0)
            if self.unstick is None and n < 2 and t - t0 > 1.0 + 4.0 * n:
                steer = -cfg.max_steer if n == 0 else cfg.max_steer
                d, _ = self._reverse_rollout(pc, steer, t)
                self._look_tries = n + 1
                if d >= 0.2:
                    self.recover_count = getattr(self, 'recover_count', 0) + 1
                    self.unstick = dict(steer=steer, start=(pc[0], pc[1]), t0=t)
            return
        if (mode != 'SEARCH' or self.unstick is not None or not tr.has or t - tr.last_seen > cfg.recover_window
                or self._recover_tries >= cfg.recover_max or float(np.hypot(*(tr.p - F))) > cfg.recover_dist):
            return
        dist = None
        if cfg.recover_look:                       # back up along the arc that brings the estimate into view soonest
            best = None
            for steer in np.linspace(-cfg.max_steer, cfg.max_steer, 9):
                d, _ = self._reverse_rollout(pc, float(steer), t, max_d=cfg.recover_back_max, look=tr.p)
                if d >= 0.2 and (best is None or (self._rollout_seen, -d) > (best[0], -best[1])):
                    best = (self._rollout_seen, d, float(steer))
            steer, dist = (None, None) if best is None else (best[2], best[1] + 0.1)
        else:
            steer = self._choose_reverse(t, pc, F)
        if steer is None:
            return
        self._recover_tries += 1
        self.recover_count = getattr(self, 'recover_count', 0) + 1
        self.unstick = dict(steer=steer, start=(pc[0], pc[1]), t0=t)
        if dist is not None:
            self.unstick.update(dist=dist, look=tr.p.copy(), max_d=cfg.recover_back_max)
        if self.push_mpc is not None:
            self.push_mpc.reset()

    def _start_look_reverse(self, t, pc, p, max_d):
        """Back up along the arc that brings the point p into the camera's view soonest (at most max_d)."""
        best = None
        for steer in np.linspace(-self.cfg.max_steer, self.cfg.max_steer, 9):
            d, _ = self._reverse_rollout(pc, float(steer), t, max_d=max_d, look=p)
            if d >= 0.2 and (best is None or (self._rollout_seen, -d) > (best[0], -best[1])):
                best = (self._rollout_seen, d, float(steer))
        if best is None:
            return False
        self.unstick = dict(steer=best[2], start=(pc[0], pc[1]), t0=t, dist=best[1] + 0.1, look=np.asarray(p, float).copy(),
                            max_d=max_d)
        self.recover_count = getattr(self, 'recover_count', 0) + 1
        if self.push_mpc is not None:
            self.push_mpc.reset()
        return True

    def _reverse_rollout(self, pc, steer, t, max_d=None, look=None):
        """Back up along a constant-steering arc; returns (distance reached before the clearance margin, end pose).
        look = a world point: stop at the first pose from which the camera would see it (then `seen` is set True)."""
        cfg = self.cfg
        max_d = cfg.unstick_dist if max_d is None else max_d
        pose, d, step = (pc[0], pc[1], pc[2]), 0.0, 0.05
        c = self._footprint_clearance([pose], t, walls=True)
        self._rollout_seen = False
        while d < max_d - 1e-9:
            nxt = advance_pose(pose, -step, steer, 1.0, cfg.wheelbase)
            c_n = self._footprint_clearance([nxt], t, walls=True)
            if c_n < cfg.unstick_margin and c_n < c + 1e-3:           # (a nose already touching may back away)
                break
            pose, d, c = nxt, d + step, c_n
            if look is not None and d >= 0.2 and self._should_see(pose, look, t):
                self._rollout_seen = True
                break
        return d, pose

    def _choose_reverse(self, t, pc, F):
        """Reverse steering whose end pose points the scoop best at the path ahead of the ball (None: cannot back up)."""
        cfg, tr = self.cfg, self.tracker
        B = tr.p if tr.has else F
        s_b = self.path.project(B)[0]
        A = self.path.at(s_b + cfg.aim_dist + 0.4)[0]
        best = None
        for steer in np.linspace(-cfg.max_steer, cfg.max_steer, 9):
            d, pose = self._reverse_rollout(pc, float(steer), t)
            if d < 0.2:
                continue
            Fe = car_to_world(np.array(pose), np.array([[self.apex, 0.0]]))[0]
            err = abs(wrap(pose[2] - math.atan2(A[1] - Fe[1], A[0] - Fe[0])))
            score = err + 0.5 * (cfg.unstick_dist - d)
            if best is None or score < best[0]:
                best = (score, float(steer))
        return None if best is None else best[1]

    def _unstick_step(self, t, pc, v, dt, mode):
        """One tick of the reverse manoeuvre; None when it is over (normal control resumes this tick)."""
        cfg, u = self.cfg, self.unstick
        if not u.get('backing') and v <= 0.1:
            u['backing'] = True                    # stopped (or never moving): the reverse starts here
            if 'look' in u and math.hypot(pc[0] - u['start'][0], pc[1] - u['start'][1]) > 0.3:
                # it rolled on while stopping: the arc was chosen for another pose, choose again from here
                best = None
                for st in np.linspace(-cfg.max_steer, cfg.max_steer, 9):
                    d, _ = self._reverse_rollout(pc, float(st), t, max_d=u['max_d'], look=u['look'])
                    if d >= 0.2 and (best is None or (self._rollout_seen, -d) > (best[0], -best[1])):
                        best = (self._rollout_seen, d, float(st))
                if best is None:
                    self.unstick = None
                    return None
                u['steer'], u['dist'] = best[2], best[1] + 0.1
            u['start'], u['t0'] = (pc[0], pc[1]), t
        travelled = float(np.hypot(pc[0] - u['start'][0], pc[1] - u['start'][1])) if u.get('backing') else 0.0
        dist = u.get('dist', cfg.unstick_dist)
        steer_ready = abs(self.steer_cmd - u['steer']) < 0.05 and t - u['t0'] > cfg.cmd_delay + 0.1
        d_look = max(0.15, v * v / 2.0 + abs(v) * (cfg.cmd_delay + cfg.speed_tau))   # what stopping from this speed needs
        ahead = advance_pose((pc[0], pc[1], pc[2]), -d_look, u['steer'], 1.0, cfg.wheelbase)
        c_ahead = self._footprint_clearance([ahead], t, walls=True)
        blocked = c_ahead < cfg.unstick_margin and c_ahead < self._footprint_clearance([pc], t, walls=True) + 1e-3
        if travelled >= dist or (blocked and steer_ready) or t - u['t0'] > 4.0 + dist / cfg.unstick_speed \
                or ('dist' in u and t - self.tracker.last_seen < 0.1      # (look-reverse: the ball is in view again
                    and float((self.tracker.p - np.asarray(pc[:2], float)) @ np.array([math.cos(pc[2]), math.sin(pc[2])]))
                    > cfg.cam_x):                              # and ahead of the camera; always true for a forward camera,
                                                               # not for an all-round sensor that sees it behind: E35b)
            if abs(v) > 0.03:                                          # stop first, then hand back
                target = 0.0
            else:
                self.unstick = None
                return None
        else:
            target = -cfg.unstick_speed if steer_ready else 0.0
            if cfg.unstick_stop_profile and steer_ready:
                # stop AT the planned distance (the rollout's safe distance, without its 0.1 m allowance), braking at the
                # 1 m/s^2 ramp below after the command / speed-loop delay; otherwise at unstick_speed > ~0.5 the car rolls
                # v^2/2 + delay v past it into the wall (E34)
                room = dist - (0.1 if 'look' in u else 0.0) - travelled
                if u.get('backing'):                   # and never past the arc's free length from here (the plain
                    d_safe, _ = self._reverse_rollout(pc, u['steer'], t, max_d=max(0.0, room) + 0.05)   # reverse's
                    room = min(room, d_safe - 0.05)    # fixed unstick_dist may be longer than the room behind)
                room -= abs(v) * (cfg.cmd_delay + cfg.speed_tau)
                target = -min(cfg.unstick_speed, math.sqrt(2.0 * 1.0 * max(0.0, room)))
                if room <= 0.0:
                    target = 0.0
                    if abs(v) <= 0.03:
                        self.unstick = None
                        return None
        a = 1.0 * dt
        self.v_cmd = float(np.clip(target, self.v_cmd - a, self.v_cmd + a))
        step = cfg.steer_rate_limit * dt
        if u.get('backing'):                       # still rolling forward: keep the steering until stopped (E32: full
                                                   # reverse lock while braking from 1.7 m/s turned the car into the wall)
            self.steer_cmd = float(np.clip(u['steer'], self.steer_cmd - step, self.steer_cmd + step))
        self.act.add(t, self.v_cmd, self.steer_cmd)
        self.mode = 'REVERSE'
        self.info = dict(mode='REVERSE', contact=self.tracker.contact(t), ball=self.tracker.p.copy(),
                         ball_std=self.tracker.pos_std(), age=t - self.tracker.last_seen, safety=False,
                         blocked=self.blocked_s is not None, n_obstacles=len(self.obstacles), replanned=self.plan is not None)
        return self.v_cmd, self.steer_cmd

    # ---- hybrid dribble / kick (cfg.kick_mode) ----
    def _corner_starts(self):
        """Base-path positions where a corner starts (|kappa| > kick_corner_kappa over at least 0.5 m)."""
        if self._corners is None:
            bp = self.base_path
            k = np.abs(np.asarray(bp.kappa)) > self.cfg.kick_corner_kappa
            starts, n = [], len(k)
            for i in range(n):
                if k[i] and not k[i - 1]:
                    j = i
                    while k[j % n] and j - i < n:
                        j += 1
                    if bp.s[j % n] - bp.s[i] > 0.5 or j % n < i:
                        starts.append(float(bp.s[i]))
            self._corners = starts
        return self._corners

    def _kick_consider(self, t, s_bb, v):
        """Evaluate the next corner once when it comes within kick_plan_ahead; commit to the best release if it saves
        more than kick_margin (worst case over the wall restitution range)."""
        cfg = self.cfg
        if self.kick_plan is not None or self.push_since is None or t - self.push_since < cfg.kick_cooldown:
            return
        if v < 0.6 or self.tracker.p is None:
            return
        if self._kick_consider_target(t, s_bb, v):
            return
        ahead = [(self._dist_ahead(s_bb, a), a) for a in self._corner_starts()]
        ahead = [(d, a) for d, a in ahead if d > 0.5]
        if not ahead:
            return
        d_c, a = min(ahead)                                            # only the NEXT corner (never across one)
        if d_c > cfg.kick_plan_ahead or a in self.kick_done_corners:
            return
        self.kick_done_corners.add(a)
        if len(self.kick_done_corners) > 8:
            self.kick_done_corners = {a}
        from .kick import plan_release
        prm = BallParams(radius=cfg.ball_radius, e_wall=cfg.ball_e_wall, wall_tangential=cfg.ball_wall_tangential, roll_decel=cfg.ball_roll_decel)
        v_cap = min(cfg.max_speed, self.push_mpc.cfg.max_speed if self.push_mpc is not None else cfg.max_speed)
        target = self.target if self.target is not None else None
        best = None
        offsets = [-5.0, -4.0, -3.0, -2.0, -1.0, 0.0, 1.0, 2.0]
        if cfg.kick_offsets_far > 0:
            offsets = [float(o) for o in np.arange(-5.0 - cfg.kick_offsets_far, -5.0, 2.0)] + offsets
        speeds = [v_cap] if cfg.kick_v_options <= 1 else \
            [float(x) for x in np.linspace(min(cfg.kick_v_min, v_cap), v_cap, cfg.kick_v_options)]
        bp_ = self.base_path
        if cfg.kick_launch:                     # E46: the launch line needs a straight run-up (no release inside a curve)
            def straight_at(s_r):
                ss = (s_r - np.arange(0.0, 3.01, 0.25)) % bp_.length
                return float(np.max(np.abs(np.interp(ss, bp_.s, bp_.kappa, period=bp_.length)))) < 0.5 * cfg.kick_corner_kappa
            offsets = [o for o in offsets if straight_at((a + o) % bp_.length)]
        cands = [(off, vc) for off in offsets for vc in speeds if self._dist_ahead(s_bb, (a + off) % self.base_path.length) >= 1.0]
        full = dict(e_walls=(cfg.kick_e_wall_lo, cfg.kick_e_wall_hi), heading_tol=cfg.kick_heading_tol, pos_tol=cfg.kick_pos_tol,
                    lat_tol=cfg.kick_lat_tol, catch_wall=cfg.kick_catch_wall,
                    catch_angle=cfg.kick_catch_angle, catch_e=cfg.kick_catch_e,
                    fail_cost=cfg.kick_fail_cost, min_success=cfg.kick_min_success, no_bounce=cfg.kick_no_bounce,
                    catch_clear=cfg.kick_catch_clear, curve_kappa=0.5 * cfg.kick_corner_kappa)
        if cfg.kick_screen > 0 and len(cands) > cfg.kick_screen:
            # E46: one nominal roll per candidate (median restitution, exact release), then the robust check on the best few
            nom = dict(e_walls=(0.5 * (cfg.kick_e_wall_lo + cfg.kick_e_wall_hi),), heading_tol=0.0, pos_tol=0.0, lat_tol=0.0,
                       catch_wall=cfg.kick_catch_wall, catch_angle=cfg.kick_catch_angle, catch_e=cfg.kick_catch_e,
                    fail_cost=cfg.kick_fail_cost, min_success=cfg.kick_min_success, no_bounce=cfg.kick_no_bounce,
                    catch_clear=cfg.kick_catch_clear, curve_kappa=0.5 * cfg.kick_corner_kappa)
            ranked = []
            for off, vc in cands:
                d = plan_release(self.base_path, s_bb, v, (a + off) % self.base_path.length, walls=self.walls,
                                 obstacles=self.obstacles, prm=prm, max_speed=v_cap, v_release_cap=vc,
                                 release_mu=self._release_mu(), margin=cfg.kick_margin, target=target,
                                 target_s=self.target_s, accel=cfg.kick_accel, solenoid_dv=cfg.kick_solenoid_dv, **nom)
                if 'J_kick_total' in d and d['J_dribble_total'] - d['J_kick_total'] > cfg.kick_margin:
                    ranked.append((d['J_dribble_total'] - d['J_kick_total'], off, vc))
            cands = [(off, vc) for _, off, vc in sorted(ranked, reverse=True)[:cfg.kick_screen]]
        for off, vc in cands:
            s_r = (a + off) % self.base_path.length
            d = plan_release(self.base_path, s_bb, v, s_r, walls=self.walls, obstacles=self.obstacles, prm=prm,
                             max_speed=v_cap, v_release_cap=None if vc >= v_cap else vc, release_mu=self._release_mu(),
                             margin=cfg.kick_margin, target=target, target_s=self.target_s,
                             accel=cfg.kick_accel, solenoid_dv=cfg.kick_solenoid_dv, **full)
            if 'J_kick_total' not in d:
                continue
            saving = d['J_dribble_total'] - d['J_kick_total']
            if best is None or saving > best[0]:
                best = (saving, s_r, d)
        rec = dict(t=t, corner=a, s_from=s_bb, v=v, saving=None if best is None else best[0])
        self.kick_log.append(rec)
        if best is not None and best[0] > cfg.kick_margin:
            self.kick_plan = dict(s_release=best[1], v_release=float(best[2]['v_release']), corner=a, saving=best[0])
            if 'runup_profile' in best[2]:                             # E46: the run-up speed limits the plan assumed
                rd, rv = best[2]['runup_profile']
                self.kick_plan['runup_s'] = (s_bb + np.asarray(rd)) % self.base_path.length
                self.kick_plan['runup_v'] = np.asarray(rv)
            rec['s_release'] = best[1]
            if cfg.kick_solenoid_dv > 0:                               # no run-up: nothing to call off before the release
                self.kick_plan['dv'] = float(best[2]['dv'])
                rec['dv'] = self.kick_plan['dv']
            elif cfg.kick_commit:
                self.kick_plan['s_commit'] = self._kick_commit_point(s_bb, v, best[1], float(best[2]['v_release']))
                rec['s_commit'] = self.kick_plan['s_commit']

    def _release_mu(self):
        """Braking with the ball held toward a planned release speed (kick_v_options, E46): the profile's corner braking."""
        return self.base_path.budget() * self.cfg.profile_brake_scale

    def _kick_commit_point(self, s_bb, v, s_release, v_release):
        """Last base-path position before s_release where the run-up (accelerating towards v_release, no ball-hold
        braking) is still at or below the held-ball profile, i.e. where the kick can still be called off."""
        bp = self.base_path
        acc = self.push_mpc.cfg.max_accel if self.push_mpc is not None else self.cfg.speed_up
        d_rel = self._dist_ahead(s_bb, s_release)
        s_c = s_bb
        for d in np.arange(0.0, max(d_rel, 0.0), 0.1):
            v_run = min(v_release, math.sqrt(max(v, 0.0) ** 2 + 2.0 * acc * d))
            if self.cfg.kick_v_options > 1:                                # E46: the run-up brakes to v_release only late
                v_cap = min(self.cfg.max_speed, self.push_mpc.cfg.max_speed if self.push_mpc is not None else self.cfg.max_speed)
                v_run = min(v_cap, math.sqrt(max(v, 0.0) ** 2 + 2.0 * acc * d),
                            math.sqrt(v_release ** 2 + 2.0 * self._release_mu() * max(0.0, d_rel - d)))
            s_d = (s_bb + d) % bp.length
            if v_run > float(np.interp(s_d, bp.s, bp.v_ref, period=bp.length)) + 0.05:
                break
            s_c = s_d
        return s_c

    def _kick_commit_ok(self, t, pc, v):
        """At the commit point: predict the release with the ball's current lateral offset and the car's heading error
        carried to the release point (speed v_release, heading tolerance kick_heading_tol)."""
        from .kick import kick_decision
        cfg, tr, kp, bp = self.cfg, self.tracker, self.kick_plan, self.base_path
        if not tr.has:
            return False
        e_b = float(bp.project(tr.p)[1])
        s_car = bp.project(np.array(pc[:2]))[0]
        herr = wrap(pc[2] - float(bp.at(s_car)[1]))
        xy, yaw = bp.at(kp['s_release'])[:2]
        p_rel = np.asarray(xy) + e_b * np.array([-math.sin(yaw), math.cos(yaw)])     # same lateral offset (left +)
        hd = float(yaw) + herr
        vb = kp['v_release'] * np.array([math.cos(hd), math.sin(hd)])
        prm = BallParams(radius=cfg.ball_radius, e_wall=cfg.ball_e_wall, wall_tangential=cfg.ball_wall_tangential,
                         roll_decel=cfg.ball_roll_decel)
        d = kick_decision(bp, p_rel, vb, (kp['s_release'] - 0.5) % bp.length, kp['v_release'], walls=self.walls,
                          obstacles=self.obstacles, prm=prm, e_walls=(cfg.kick_e_wall_lo, cfg.kick_e_wall_hi),
                          target=self.target, target_s=self.target_s, margin=-1e9, heading_tol=cfg.kick_heading_tol, pos_tol=cfg.kick_pos_tol,
                          lat_tol=cfg.kick_lat_tol, catch_wall=cfg.kick_catch_wall,
                          catch_angle=cfg.kick_catch_angle, catch_e=cfg.kick_catch_e,
                    fail_cost=cfg.kick_fail_cost, min_success=cfg.kick_min_success, no_bounce=cfg.kick_no_bounce,
                    catch_clear=cfg.kick_catch_clear, curve_kappa=0.5 * cfg.kick_corner_kappa, accel=cfg.kick_accel)
        self.kick_log.append(dict(t=t, commit_check=d['reason'], herr=herr, e_ball=e_b, p=p_rel.round(3).tolist(), hd=hd,
                                  v=kp['v_release'], rest=[r['rest'].round(2).tolist() for r in d['preds']]))
        return bool(d['kick'])

    def _kick_consider_target(self, t, s_bb, v):
        """Finish with a release: arrive at v_r and let the ball roll v_r^2 / (2 roll_decel) onto the target, instead of
        braking it to rest in the scoop at the (smaller) ball-hold budget.  Only releases whose roll ends inside the target
        for a rolling deceleration +-kick_roll_tol are allowed.  True if a plan was committed (or the target is handled)."""
        cfg = self.cfg
        if not cfg.kick_target or self.target_s is None or 'target' in self.kick_done_corners:
            return False
        if t - getattr(self, '_target_eval_t', -1e9) < 1.0:              # re-evaluated every second while approaching
            return True
        d_t = self._dist_ahead(s_bb, self.target_s)
        if not (1.0 < d_t <= cfg.kick_plan_ahead):
            return False
        if any(0.0 < self._dist_ahead(s_bb, a) < d_t for a in self._corner_starts()):
            return False                                               # a corner in between: not a straight finish
        self._target_eval_t = t
        from .kick import travel_time
        mu, rd, L = self.base_path.budget(), cfg.ball_roll_decel, self.base_path.length
        r_ok = self.target[1] * 0.8
        best = None
        v_cap = min(cfg.max_speed, self.push_mpc.cfg.max_speed if self.push_mpc is not None else cfg.max_speed)
        # dribbling: brake the held ball to rest on the target
        t_drib = self._time_with_stop(s_bb, d_t, v, 0.0, mu)
        for v_r in np.arange(0.4, v_cap + 1e-6, 0.1):
            d_r = v_r * v_r / (2.0 * rd)
            if d_r * cfg.kick_roll_tol > r_ok or d_r > d_t - 0.3:
                continue                                               # roll too uncertain to land in the target
            t_k = self._time_with_stop(s_bb, d_t - d_r, v, v_r, mu) + v_r / rd
            if best is None or t_k < best[0]:
                best = (t_k, v_r, d_r)
        rec = dict(t=t, corner='target', s_from=s_bb, v=v, saving=None if best is None else t_drib - best[0])
        self.kick_log.append(rec)
        if best is not None and t_drib - best[0] > cfg.kick_margin:
            self.kick_done_corners.add('target')                     # committed: not re-planned
            self.kick_plan = dict(kind='target', s_release=(self.target_s - best[2]) % L, v_release=float(best[1]),
                                  corner='target', saving=t_drib - best[0])
            rec['s_release'] = self.kick_plan['s_release']
        return True

    def _time_with_stop(self, s_from, d, v0, v_end, mu):
        """Time to cover d along the base path from speed v0 to arrive at v_end, under the ball-held profile and braking
        at mu (budget) at the end."""
        n = max(2, int(math.ceil(d / 0.1)))
        h = d / n
        s = (s_from + h * np.arange(n + 1)) % self.base_path.length
        vmax = np.interp(s, self.base_path.s, self.base_path.v_ref, period=self.base_path.length)
        vmax = np.minimum(vmax, np.sqrt(v_end * v_end + 2.0 * mu * (d - h * np.arange(n + 1))))
        vv, t = max(v0, 0.05), 0.0
        for i in range(n):
            nxt = max(min(vmax[i + 1], math.sqrt(vv * vv + 2 * self.cfg.speed_up * h)), 0.05)
            t += 2 * h / (vv + nxt)
            vv = nxt
        return t

    def _kick_release_ok(self, t, pc, v):
        """Final check at the release point with the ball's actual state (tracker position, velocity of the scoop
        point): the released ball must not roll back, hit an obstacle or stop against a wall."""
        from .kick import kick_decision, predict_roll
        cfg, tr = self.cfg, self.tracker
        if not tr.has:
            return False
        if self.kick_plan is not None and self.kick_plan.get('kind') == 'target':
            vb = np.array([v * math.cos(pc[2]), v * math.sin(pc[2])])
            ok = True
            for f in (1.0 - cfg.kick_roll_tol, 1.0 + cfg.kick_roll_tol):
                prm = BallParams(radius=cfg.ball_radius, e_wall=cfg.ball_e_wall, wall_tangential=cfg.ball_wall_tangential, roll_decel=cfg.ball_roll_decel * f)
                r = predict_roll(tr.p, vb, self.walls, self.obstacles, prm, target=self.target, dt=0.01)
                ok &= bool(r['rest_in_target']) and not r['obstacle_hits']
            self.kick_log.append(dict(t=t, release_check='target ok' if ok else 'would miss the target'))
            return ok
        w = self.info.get('yaw_rate', 0.0) if isinstance(self.info, dict) else 0.0
        hd = pc[2]
        dv = self.kick_plan.get('dv', 0.0) if self.kick_plan is not None else 0.0
        vb = np.array([(v + dv) * math.cos(hd), (v + dv) * math.sin(hd)])
        prm = BallParams(radius=cfg.ball_radius, e_wall=cfg.ball_e_wall, wall_tangential=cfg.ball_wall_tangential, roll_decel=cfg.ball_roll_decel)
        s_car = self.base_path.project(np.array(pc[:2]))[0]
        d = kick_decision(self.base_path, tr.p, vb, s_car, v, walls=self.walls, obstacles=self.obstacles, prm=prm,
                          e_walls=(cfg.kick_e_wall_lo, cfg.kick_e_wall_hi), target=self.target, target_s=self.target_s,
                          margin=-1e9, heading_tol=0.5 * cfg.kick_heading_tol, lat_tol=0.5 * cfg.kick_lat_tol,
                          catch_wall=cfg.kick_catch_wall, catch_angle=cfg.kick_catch_angle, catch_e=cfg.kick_catch_e,
                    fail_cost=cfg.kick_fail_cost, min_success=cfg.kick_min_success, no_bounce=cfg.kick_no_bounce,
                    catch_clear=cfg.kick_catch_clear, curve_kappa=0.5 * cfg.kick_corner_kappa,
                          accel=cfg.kick_accel)
        self.kick_log.append(dict(t=t, release_check=d['reason'], gain=d.get('gain'), p=np.round(tr.p, 3).tolist(), hd=hd, v=v,
                                  rest=[r['rest'].round(2).tolist() for r in d['preds']]))
        return bool(d['kick'])

    def _kick_step(self, t, pc, v, dt, F):
        """Release: brake (car-only) to kick_speed_drop below the release speed, steer along the path, until the ball
        is clear of the scoop; then normal control (APPROACH / CHASE) re-catches it.  None when the release is over."""
        cfg, k = self.cfg, self.kick
        bc = world_to_car(pc, self.tracker.p)[0] if self.tracker.has else np.array([self.apex + 1.0, 0.0])
        clear = bc[0] > self.apex + (0.08 if cfg.kick_follow_pred else 0.30) or abs(bc[1]) > 0.25   # E46: shadow it at once
        if k.get('kind') == 'target':                                  # finish: stop and let the ball roll onto the target
            clear = t - k['t0'] > 1.0 and float(np.hypot(*self.tracker.v)) < 0.03
            k['v_release'] = 0.0 + cfg.kick_speed_drop                 # -> brake to standstill
        if clear or t - k['t0'] > (12.0 if k.get('kind') == 'target' else 2.5):
            self.kick = None
            self.push_since = None
            return None
        target = max(0.0, k['v_release'] - cfg.kick_speed_drop)
        self.v_cmd = float(max(target, self.v_cmd - cfg.kick_decel * dt)) if self.v_cmd > target else target
        steer, _ = self._stanley(F, pc[2], v)
        if cfg.kick_launch and k.get('kind') == 'corner' and 'yaw_r' in k and bc[0] < self.apex + 0.15 and abs(bc[1]) < 0.15:
            # E46: hold the release heading until the ball has left the scoop (turning in while it is still in contact
            # rotated its velocity by up to 0.14 rad: Sepang, straight into the outer wall)
            steer = float(np.clip(math.atan(cfg.wheelbase * 2.0 * wrap(k['yaw_r'] - pc[2]) / max(abs(v), 0.5)), -0.1, 0.1))
        steer = float(np.clip(steer, -cfg.max_steer, cfg.max_steer))
        v_safe, steer_safe, fired = self._safety_filter(pc, v, self.v_cmd, steer, t, mode='KICK')
        if fired:
            self.safety_events += 1
            steer, self.v_cmd = steer_safe, min(self.v_cmd, v_safe)
        step = cfg.steer_rate_limit * dt
        self.steer_cmd = float(np.clip(steer, self.steer_cmd - step, self.steer_cmd + step))
        self.act.add(t, self.v_cmd, self.steer_cmd)
        self.mode = 'KICK'
        self.info = dict(mode='KICK', contact=self.tracker.contact(t), ball=self.tracker.p.copy(),
                         ball_std=self.tracker.pos_std(), age=t - self.tracker.last_seen, safety=fired,
                         blocked=self.blocked_s is not None, n_obstacles=len(self.obstacles), replanned=self.plan is not None)
        return self.v_cmd, self.steer_cmd

    # ---- helpers ----
    def _stanley(self, point, yaw, v, s_proj=None):
        s, e, psi, kap, vref = self.path.project(point) if s_proj is None else s_proj
        theta = wrap(psi - yaw)
        e = max(-0.35, min(0.35, e))
        return theta - math.atan2(self.cfg.k_cross * e, max(abs(v), 0.3) + self.cfg.k_soft), (s, e, psi, kap, vref)

    def _plan_stage(self, F, yaw, B, u0):
        """Curve from the scoop apex F (heading yaw) to a staging point behind the ball B, arriving along a push direction u.

        u is the wanted direction u0 or, when that is blocked (ball resting against a wall: there is no room behind it), the
        nearest direction that is possible: the ball is then pushed along the wall until it is free.  Tries several
        directions, staging distances and tangent lengths; keeps the cheapest curve that clears the walls and is drivable.
        Returns (points, staging point, u) or None."""
        cfg = self.cfg
        best = None
        walls = self.obs_world if self.obs_world is not None else self.walls   # obstacle_mode: obstacles count as walls
        h0 = np.array([math.cos(yaw), math.sin(yaw)])
        psi0 = math.atan2(u0[1], u0[0])
        for dpsi in (0.0, 0.4, -0.4, 0.8, -0.8, 1.2, -1.2, 1.6, -1.6):
            psi = psi0 + dpsi
            u = np.array([math.cos(psi), math.sin(psi)])
            if walls is not None:                                           # the ball needs room to roll along u
                ahead = B[None, :] + np.outer([0.15, 0.4, 0.8], u)
                if float(np.min(walls.dist(ahead[:, 0], ahead[:, 1]))) < cfg.ball_radius + 0.04:
                    continue
            prefer = 0.0 if self._psi_prev is None else 0.6 * abs(wrap(psi - self._psi_prev))
            for g in (cfg.stage_dist, cfg.stage_dist + 0.3, cfg.stage_dist + 0.7):
                G = B - g * u
                dist = float(np.hypot(*(G - F)))
                if dist < 0.05:
                    continue
                if walls is not None and float(walls.dist(G[0], G[1])) < cfg.stage_clear:
                    continue
                for k0, k1 in ((0.8, 0.8), (1.3, 0.8), (0.5, 0.6), (1.6, 1.2)):
                    P, kap, d1 = hermite(F, h0 * dist * k0, G, u * dist * k1)
                    if np.abs(kap).max() > cfg.stage_kappa:
                        continue
                    if walls is not None and float(np.min(walls.dist(P[:, 0], P[:, 1]))) < cfg.stage_clear:
                        continue
                    if self.obstacles:                                      # the whole car, not just the scoop apex
                        hd = np.arctan2(d1[:, 1], d1[:, 0])
                        poses = [(P[i, 0] - self.apex * math.cos(hd[i]), P[i, 1] - self.apex * math.sin(hd[i]), hd[i])
                                 for i in range(0, len(P), 3)]
                        if self._footprint_clearance(poses, self.obs_world.t if self.obs_world else 0.0) < cfg.mpc_obs_margin:
                            continue
                    L = float(np.sum(np.hypot(*np.diff(P, axis=0).T)))
                    cost = L + 2.0 * float(np.abs(kap).max()) + 0.5 * g + 1.5 * abs(dpsi) + prefer
                    if best is None or cost < best[0]:
                        best = (cost, P, G, u, psi)
        if best is None:
            self._psi_prev = None
            return None
        self._psi_prev = best[4]
        return best[1], best[2], best[3]

    def _reachable_push(self, F, yaw, B, u0, psi_path):
        """Final approach with no staging curve (the car is already close): of the push directions wanted (u0), along the
        path, toward the path at most approach_max_angle, and the line of sight from the scoop to the ball, the one the car
        can get onto best (heading change now + heading change to close the lateral offset before the ball), with a mild
        preference for u0.  Only directions with the car behind the ball, the ball free to roll >= 0.8 m and within
        60 deg of the path direction count.  Returns u0 when none does."""
        cfg = self.cfg
        walls = self.obs_world if self.obs_world is not None else self.walls
        psi0 = math.atan2(u0[1], u0[0])
        d = B - F
        cands = [psi0, psi_path, math.atan2(d[1], d[0])]
        if cfg.approach_max_angle > 0:
            cands += [psi_path + cfg.approach_max_angle, psi_path - cfg.approach_max_angle]
        rel = F - B
        best = None
        for psi in cands:
            if abs(wrap(psi - psi_path)) > math.radians(60.0) + 1e-9:
                continue
            u = np.array([math.cos(psi), math.sin(psi)])
            a_along = float(rel @ u)
            if a_along >= -0.02:
                continue                                                  # the scoop is not behind the ball on this line
            if walls is not None:
                ahead = B[None, :] + np.outer([0.15, 0.4, 0.8], u)
                if float(np.min(walls.dist(ahead[:, 0], ahead[:, 1]))) < cfg.ball_radius + 0.04:
                    continue
            e_line = float(u[0] * rel[1] - u[1] * rel[0])
            cost = (abs(wrap(psi - yaw)) + abs(math.atan2(e_line, max(-a_along, 0.15)))
                    + 0.5 * abs(wrap(psi - psi0)))
            if best is None or cost < best[0]:
                best = (cost, u)
        return u0 if best is None else best[1]

    def _slew(self, target, dt, up, down):
        if target > self.v_cmd:
            self.v_cmd = min(target, self.v_cmd + up * dt)
        else:
            self.v_cmd = max(target, self.v_cmd - down * dt)

    def update(self, t, pose, v, yaw_rate=0.0, t_pose=None):
        """t: now; pose/v/yaw_rate: latest car state, stamped t_pose (<= t). Returns (speed command, steering command)."""
        cfg, tr = self.cfg, self.tracker
        t_pose = t if t_pose is None else t_pose
        dt = 0.05 if self.last_t is None else max(1e-3, t - self.last_t)
        self.last_t = t
        if cfg.pose_jump_follow > 0 and tr.hist and tr.hist[-1][0] < t_pose < tr.hist[-1][0] + 0.5:
            pred = tr.pose_at(t_pose)                                              # odometry-extrapolated last pose
            jump = math.hypot(pose[0] - pred[0], pose[1] - pred[1])
            if jump > cfg.pose_jump_follow or abs(wrap(pose[2] - pred[2])) > 2.0 * cfg.pose_jump_follow:
                tr.shift_frame(pred[:3], pose)                                     # localisation jumped: the ball moves with the car
                self.pose_jumps = getattr(self, 'pose_jumps', 0) + 1
                self.last_pose_jump = (t, jump, wrap(pose[2] - pred[2]))
        tr.add_pose(t_pose, pose, v, yaw_rate)
        tr.walls = self.walls
        tr.predict_to(t)
        pc, predicted_speed = self.act.predict(pose, v, t_pose, t + cfg.lead, (self.v_cmd, self.steer_cmd))
        in_contact = tr.contact(t)
        F = car_to_world(pc, np.array([[self.apex, 0.0]]))[0]                     # scoop apex in the world
        rider = car_to_world(pc, np.array([[self.rider, 0.0]]))[0]
        # a ball predicted inside the scoop region counts as held, even when the camera cannot see it (blind zone)
        near = False
        if tr.has:
            bc = world_to_car(tr.pose_at(t)[:3] if cfg.ball_rel_now else pc, tr.p)[0]
            ax, hw = cfg.held_x_ahead, cfg.held_half_width
            if cfg.kick_follow_pred and self._kick_follow_t is not None and not cfg.ball_rel_now:
                # E46: pc is the pose at the command time (lead ahead); a free rolling ball moves on meanwhile too
                bc = world_to_car(pc, tr.p + tr.v * cfg.lead)[0]
            if cfg.kick_follow_pred and self._kick_follow_t is not None:
                # E46: a kicked ball rolling ahead is re-seated by APPROACH, PUSH only once it is there (kept up to 12 cm:
                # flicking between the two modes swung the scoop into the ball)
                ax = min(ax, 0.12 if self.mode in ('PUSH', 'BLOCKED') else 0.06)
            elif self.mode in ('PUSH', 'BLOCKED'):                                   # hysteresis: harder to leave than to enter
                ax, hw = (cfg.held_keep_x_ahead or ax), (cfg.held_keep_half_width or hw)
            near = (self.apex - 0.04 < bc[0] < self.apex + ax) and abs(bc[1]) < hw
            so = self._last_seat_obs
            if cfg.seat_from_camera > 0 and so is not None and t - so[0] <= cfg.seat_from_camera:
                near, bc = True, so[1]                     # the camera sees it in the notch: held, at the measured offset
        held = (in_contact and not cfg.held_box_only) or near
        if cfg.kick_follow_pred and self._kick_follow_t is not None and not near:
            held = False                    # E46: the tracker's predicted touch alone does not re-seat a kicked ball
        lost = (not tr.has) or ((t - tr.last_seen) > cfg.lost_time and not held)
        disproved = getattr(self, '_phantom_seen', None) == tr.last_seen          # this estimate was in clear view, not there
        lost = lost or disproved
        if not lost and cfg.phantom_time > 0 \
                and t - tr.last_seen > cfg.phantom_time and self._should_see(pc, tr.p, t):
            lost = disproved = True                                              # a phantom: it would be seen if it were there
            self.phantom_events = getattr(self, 'phantom_events', 0) + 1
            self._phantom_seen = tr.last_seen
        steer = 0.0
        steer_rate = cfg.steer_rate_limit
        v_target, down = 0.0, cfg.approach_decel
        mode = 'SEARCH' if lost else ('PUSH' if held else 'APPROACH')
        if self.push_mpc is not None and self.mode in ('PUSH', 'BLOCKED') and mode != 'PUSH':
            self.push_mpc.reset()
        obstacle_mode = cfg.obstacle_mode
        blocked_stop = False
        mpc_failed = False
        v_des = None
        v_plan = None                                                       # PUSH: speed plan before the MPC
        if obstacle_mode:
            if self.obs_world is not None:
                self.obs_world.set_time(t)
            anchor = tr.p if (tr.has and float(np.hypot(*(tr.p - F))) < 1.5) else F
            self._replan(t, pc, v, anchor)

        if self.unstick is not None:
            out = self._unstick_step(t, pc, v, dt, mode)
            if out is not None:
                return out
        if self.kick is not None:
            out = self._kick_step(t, pc, v, dt, F)
            if out is not None:
                return out
        if mode == 'PUSH':
            self.push_since = t if self.push_since is None else self.push_since
            if cfg.kick_follow_pred:                                         # E46: over once the ball is SEATED for 1 s
                bcs = world_to_car(pc, tr.p)[0] if tr.has else None
                if in_contact or (bcs is not None and bcs[0] < self.apex + 0.06):
                    self._seated_since = t if getattr(self, '_seated_since', None) is None else self._seated_since
                else:
                    self._seated_since = None
                if self._kick_follow_t is not None and self._seated_since is not None and t - self._seated_since > 1.0:
                    self._kick_follow_t = None
            elif self._kick_follow_t is not None and t - self.push_since > 1.0:
                self._kick_follow_t = None                                   # ball held again: follow phase over
        else:
            self.push_since = None
            self.kick_plan = None
            self._seated_since = None                                        # E46: seated time counts within one PUSH spell

        kick_path = None
        if self.push_mpc is not None:
            self.push_mpc.free_from = None                                  # set again below during a launch run-up
        if mode == 'PUSH':
            progress = self.path.project(rider)
            s, e, _, kap, vref = progress
            ahead = self.path.at(s + max(0.0, v) * cfg.lead + 0.2)[3]
            kr = float(self.path.rear_curvature(kap))
            down = max(0.03, self.path.budget() - (max(v, 0.0) * kr) ** 2 * self.path.x_b)    # what the ball can follow right now
            v_target = min(vref, ahead) / (1.0 + 2.5 * max(0.0, abs(e) - 0.05))     # ball off the path: go gently until it is back
            up = cfg.speed_up
            stop_s = None
            v_target_free = v_target
            if obstacle_mode:
                # stop the ball on the target, or before a passage the car cannot get through, braking only as hard as the
                # ball can follow
                s_bb = self.base_path.project(rider)[0]
                stop_d = math.inf
                if self.blocked_s is not None:
                    stop_d = self._dist_ahead(s_bb, self.blocked_s) - 0.05
                    blocked_stop = stop_d < 0.4
                if self.target_s is not None:
                    d_t = self._dist_ahead(s_bb, self.target_s)
                    if d_t > -0.5:
                        stop_d = min(stop_d, d_t)
                if math.isfinite(stop_d):
                    v_target = min(v_target, math.sqrt(2.0 * self.path.budget() * max(0.0, stop_d)))
                    stop_s = s + max(0.0, stop_d)
                if self.plan is not None and self.plan.get('tight'):
                    v_target = min(v_target, cfg.tight_speed)                  # little room: go slowly
                    self.kick_plan = None
                if cfg.obs_zone_speed > 0 and self.obstacles:
                    # E41: dodges at full speed throw the ball out of the V notch (its yaw rates scale with speed and the
                    # held ball lets the car brake at only ~0.1 m/s^2): slow down while an obstacle beside the path is
                    # within obs_zone_dist ahead of the ball, until it is 1 m behind
                    mu_z = self.path.budget() * cfg.profile_brake_scale
                    for o in self.obstacles:
                        s_o, e_o = self.base_path.project(np.asarray(o.center(t), float))[:2]
                        d_o = self._dist_ahead(s_bb, float(s_o))
                        if d_o <= -1.0 or abs(float(e_o)) >= 1.5:
                            continue
                        if d_o < cfg.obs_zone_dist:
                            v_target = min(v_target, cfg.obs_zone_speed)
                            if not cfg.obs_zone_brake:
                                break
                        elif cfg.obs_zone_brake:                               # brake toward the zone as the ball can follow
                            v_target = min(v_target, math.sqrt(cfg.obs_zone_speed ** 2
                                                               + 2.0 * mu_z * (d_o - cfg.obs_zone_dist)))
                if cfg.kick_mode:
                    self._kick_consider(t, s_bb, v)
                    if (self.kick_plan is not None and 's_commit' in self.kick_plan and not self.kick_plan.get('committed')
                            and self._dist_ahead(s_bb, self.kick_plan['s_commit']) <= 0.0):
                        if self._kick_commit_ok(t, pc, v):
                            self.kick_plan['committed'] = True
                        else:
                            self.kick_plan = None                              # called off while it is still safe
                    if self.kick_plan is not None:
                        d_rel = self._dist_ahead(s_bb, self.kick_plan['s_release'])
                        win = cfg.kick_release_window
                        if (win > 0 and self.kick_plan.get('committed') and self.kick_plan.get('kind', 'corner') == 'corner'
                                and 'dv' not in self.kick_plan):
                            # E46: committed, so the ball goes: release at the first tick within +-win of the planned point
                            # whose actual state passes the release check (it re-predicts from the tracker and the car's
                            # heading), at the end of the window regardless
                            go = d_rel <= -0.5 * win
                            ok_release = True
                            if go and v <= float(np.interp(s_bb, self.base_path.s, self.base_path.v_ref,
                                                           period=self.base_path.length)) + 0.1:
                                ok_release = False         # no good release found, but the held ball can still make the corner
                            elif not go and d_rel <= win and t - self.kick_plan.get('chk_t', -1e9) >= 0.1:
                                self.kick_plan['chk_t'] = t
                                go = self._kick_release_ok(t, pc, v)
                        elif d_rel <= 0.0 and self.kick_plan.get('committed'):
                            go = True
                            self._kick_release_ok(t, pc, v)                    # logged only: past the commit point
                            ok_release = True
                        else:
                            go = d_rel <= 0.0
                            ok_release = d_rel > 0.0 or self._kick_release_ok(t, pc, v)
                        if go and not ok_release:
                            self.kick_plan = None                              # actual release would be bad: keep dribbling
                        elif go:                                               # release point reached: let the ball go
                            self.kick = dict(t0=t, v_release=max(v, 0.0), kind=self.kick_plan.get('kind', 'corner'),
                                             yaw_r=float(self.base_path.at(self.kick_plan['s_release'])[1]))
                            self._kick_follow_t = t if cfg.kick_follow else None
                            if 'dv' in self.kick_plan:                     # solenoid: fire, keep the car's speed
                                self.kick_impulse = self.kick_plan['dv']
                                self.kick['v_release'] = max(v, 0.0) + cfg.kick_speed_drop
                            self.kick_count += 1
                            self.kick_plan = None
                            if self.push_mpc is not None:
                                self.push_mpc.reset()
                            out = self._kick_step(t, pc, v, dt, F)
                            if out is not None:
                                return out
                        elif self.kick_plan.get('kind') == 'target':           # run-up: arrive at v_release, no target stop
                            mu, v_r = self.path.budget(), self.kick_plan['v_release']
                            v_target = min(v_target_free, math.sqrt(v_r * v_r + 2.0 * mu * d_rel))
                            stop_s = None
                            kick_path = copy.copy(self.path)
                            d_i = (np.asarray(self.path.s) - s) % self.path.length
                            kick_path.v_ref = np.minimum(self.path.v_ref, np.sqrt(v_r * v_r + 2.0 * mu * np.maximum(0.0, d_rel - d_i)))
                        elif 'dv' in self.kick_plan:                           # solenoid: no run-up, dribble on
                            pass
                        else:                                                  # run-up: no ball-hold braking
                            v_target = self.kick_plan['v_release']
                            kick_path = copy.copy(self.path)
                            kick_path.v_ref = np.full(len(self.path.v_ref), v_target)
                            if cfg.kick_v_options > 1:                         # E46: brake (held ball) to the planned
                                v_cap = min(cfg.max_speed, self.push_mpc.cfg.max_speed if self.push_mpc is not None
                                            else cfg.max_speed)                # release speed, faster before it
                                mu_r = self._release_mu()
                                v_target = min(v_cap, math.sqrt(v_target ** 2 + 2.0 * mu_r * max(0.0, d_rel)))
                                d_i = (np.asarray(self.path.s) - s) % self.path.length
                                kick_path.v_ref = np.minimum(v_cap, np.sqrt(self.kick_plan['v_release'] ** 2
                                                                            + 2.0 * mu_r * np.maximum(0.0, d_rel - d_i)))
                                if 'runup_v' in self.kick_plan:                # the plan's curve limits on the way there
                                    rv = self.kick_plan['runup_v']
                                    dd = np.linspace(0.0, 1.0, len(rv)) * (len(rv) - 1)
                                    d_run = (self.kick_plan['runup_s'][-1] - self.kick_plan['runup_s'][0]) % self.base_path.length
                                    dd = dd * (d_run / max(len(rv) - 1, 1))
                                    d_now = d_run - d_rel                          # how far along the run-up the ball is
                                    v_target = min(v_target, float(np.interp(d_now, dd, rv)))
                                    kick_path.v_ref = np.minimum(kick_path.v_ref, np.interp(d_now + d_i, dd, rv,
                                                                                            right=float(rv[-1])))
                            if cfg.kick_launch:                                # arrive straight along the release heading
                                xy_r, yaw_r = self.base_path.at(self.kick_plan['s_release'])[:2]
                                kick_path = LaunchPath(kick_path, s + d_rel, xy_r, yaw_r, brake=cfg.chase_brake)
                                if self.push_mpc is not None:                  # the MPC may brake / turn freely after it
                                    self.push_mpc.free_from = int(math.ceil(d_rel / max(v, 0.3) / self.push_mpc.cfg.dt))
            if cfg.kick_follow_pred and self._kick_follow_t is not None and not in_contact and tr.has:
                # E46: a kicked ball rolling just ahead of the scoop counts as held (the box) but is not seated yet: close in at
                # the touch speed, not at the dribbling speed (a 0.5 m/s impact bounced it away, into the next corner)
                bcx = world_to_car(pc, tr.p)[0]
                if bcx[0] > self.apex + 0.03:
                    v_ball_al = max(0.0, float(tr.v @ np.array([math.cos(pc[2]), math.sin(pc[2])])))
                    v_target = min(v_target, v_ball_al + 0.05)
            v_plan = v_target
            if self.push_mpc is None:
                steer, _ = self._stanley(rider, pc[2], v, s_proj=progress)
            else:
                mpc = self.push_mpc
                try:
                    if obstacle_mode:
                        v_des = v_target
                        sc = cfg.mpc_tight_scale if (self.plan is not None and self.plan.get('tight')) else 1.0
                        if mpc.cfg.obs_margin != cfg.mpc_obs_margin * sc:
                            mpc.cfg = replace(mpc.cfg, obs_margin=cfg.mpc_obs_margin * sc, wall_margin=cfg.mpc_wall_margin * sc)
                        ref_path = kick_path if (cfg.kick_mode and self.kick_plan is not None and kick_path is not None) else self.path
                        reseat = cfg.kick_follow_pred and self._kick_follow_t is not None   # E46: a just re-seated ball is
                        ref = push_reference(ref_path, mpc.cfg, s, pc[2], v_target, stop_s=stop_s, stop_decel=self.path.budget(),
                                             rear0=pc[:2] if (cfg.mpc_ref_trailer or reseat) else None,   # eased back onto
                                             ease=max(cfg.mpc_ref_ease, 1.5) if reseat else cfg.mpc_ref_ease)   # the path
                        v_target, steer = mpc.solve([pc[0], pc[1], predicted_speed, pc[2]], ref, self.steer_cmd, float(bc[1]),
                                                    obstacles=self.obstacles, t=t + cfg.lead,
                                                    out_time=self.control_period, walls=self.walls)
                        a0 = float(mpc.last_plan[0, 0])
                        if cfg.mpc_lag_comp and (a0 < 0.0 or predicted_speed > 0.5):
                            # lead the first-order speed loop so the planned acceleration is realised (not when pulling
                            # away from standstill: there the MPC's steering is ill-conditioned and a fast start was seen
                            # to lock the steering the wrong way)
                            v_target = float(np.clip(mpc.initial.value[2] + cfg.speed_tau * a0, 0.0, mpc.cfg.max_speed))
                    else:
                        ref = push_reference(self.path, mpc.cfg, s, pc[2], v_target, rear0=pc[:2] if cfg.mpc_ref_trailer else None, ease=cfg.mpc_ref_ease)
                        v_target, steer = mpc.solve(
                            [pc[0], pc[1], predicted_speed, pc[2]], ref, self.steer_cmd, float(bc[1]),
                        )
                except Exception:
                    mpc.reset()
                    if not obstacle_mode:
                        # The ROS node publishes zero on a control error. Keep its
                        # next actuator prediction consistent with that command.
                        self.v_cmd = self.steer_cmd = 0.0
                        self.act.add(t, 0.0, 0.0)
                        raise
                    # obstacle_mode: a failed solve falls back to Stanley for this tick and slows down at the ball's
                    # pace (stopping dead would roll the ball out of the scoop); the failure is still counted upstream
                    steer, _ = self._stanley(rider, pc[2], v, s_proj=progress)
                    v_target = min(v_target, max(0.0, v - self.path.budget() * self.control_period))
                    mpc_failed = True
                up = min(up, mpc.cfg.max_accel)
                down = min(down, mpc.cfg.max_brake)
                steer_rate = min(steer_rate, mpc.cfg.max_steer_rate)
        elif mode == 'APPROACH':
            follow_brake = False                                                # kick_follow_pred asks to stop short of the ball
            shadow_brake = False
            w = tr.v
            sp = float(np.hypot(*w))
            T = cfg.lead
            disp = min(sp * T - 0.5 * cfg.ball_roll_decel * T * T, sp * sp / (2 * cfg.ball_roll_decel)) if sp > 1e-3 else 0.0
            B = tr.p + (w / sp * disp if sp > 1e-3 else 0.0)
            s_b, e_b, psi_b, kap_b, vref_b = self.path.project(B)
            s_c = self.path.project(F)[0]
            d = (s_b - s_c) % self.path.length
            if d > self.path.length / 2:
                d -= self.path.length                                              # signed distance to the ball along the path
            near_ball = float(np.hypot(*(B - F))) < 2.2 and abs(e_b) > 0.25            # ball resting away from the path: plan to it directly
            if (-0.1 < d < cfg.final_range) or near_ball:
                # --- final approach: line "behind the ball, pointing along the path", Stanley onto that line ---
                A = self.path.at(s_b + cfg.aim_dist)[0]
                u = A - B
                if abs(e_b) > 0.25:                                                # ball off the path: push it back toward it
                    u = u + 0.8 * (self.path.at(s_b)[0] - B)
                u = u / max(float(np.hypot(*u)), 1e-6)
                if cfg.approach_max_angle > 0:                                     # not too far from the path direction
                    d_psi = wrap(math.atan2(u[1], u[0]) - psi_b)
                    if abs(d_psi) > cfg.approach_max_angle:
                        a_u = psi_b + math.copysign(cfg.approach_max_angle, d_psi)
                        u = np.array([math.cos(a_u), math.sin(a_u)])
                rolling_kick = False
                if cfg.kick_follow_pred and self._kick_follow_t is not None and sp > 0.3:
                    w_dir = w / sp                                                 # E46: a rolling kicked ball is shadowed
                    bcw = world_to_car(pc, B)[0]                                   # and re-seated along its OWN course, from
                    if bcw[0] > self.apex - 0.05 and abs(bcw[1]) < 0.3 and float(w_dir @ np.array([math.cos(pc[2]), math.sin(pc[2])])) > 0.8:
                        u, rolling_kick = w_dir, True                              # behind (no staging curve)
                plan = None if rolling_kick else self._plan_stage(F, pc[2], B, u)
                if plan is not None:
                    u = plan[2]                                                    # push direction actually possible here
                rel = F - B
                a_along = float(rel @ u)
                e_line = float(u[0] * rel[1] - u[1] * rel[0])
                theta = wrap(math.atan2(u[1], u[0]) - pc[2])
                gap = -a_along - cfg.ball_radius
                aligned = abs(e_line) < 0.18 and abs(theta) < 0.5 and a_along < 0.0
                if aligned and gap < 1.0:
                    plan = None
                if plan is None and not aligned and cfg.approach_reachable:
                    u = self._reachable_push(F, pc[2], B, u, psi_b)                # a line the car can still get onto
                    a_along = float(rel @ u)
                    e_line = float(u[0] * rel[1] - u[1] * rel[0])
                    theta = wrap(math.atan2(u[1], u[0]) - pc[2])
                    gap = -a_along - cfg.ball_radius
                    aligned = abs(e_line) < 0.18 and abs(theta) < 0.5 and a_along < 0.0
                if plan is not None:
                    P, G, _ = plan
                    steer, _, _ = poly_stanley(F, pc[2], v, P, cfg.k_line, cfg.k_soft)
                    v_target = min(cfg.stage_speed, self.path.free_speed(s_c) + 0.3)
                    gap = 1.0                                                      # not touching yet
                else:
                    steer = theta - math.atan2(cfg.k_line * e_line, max(abs(v), 0.3) + cfg.k_soft)
                    v_ball = max(0.0, float(w @ u))
                    closing = float(np.clip(0.8 * gap + cfg.touch_speed, cfg.touch_speed, cfg.approach_speed))
                    shadow = False
                    if rolling_kick:
                        # E46: while the free ball is still faster than the held-ball profile where it is, SHADOW it ~10 cm
                        # behind (nothing touches, so the car brakes as hard as it must); once it has slowed to the
                        # profile, re-seat it gently (the scoop cannot slow a ball, a hard impact knocks it on)
                        look = max(3.0, cfg.kick_catch_clear)
                        curve_near = max(abs(float(self.path.at(s_b + q)[2])) for q in np.arange(0.5, look + 1e-9, 0.5)) \
                            > 0.5 * cfg.kick_corner_kappa
                        if gap < 1.0 and (abs(e_line) > 0.05 or (v_ball > vref_b + 0.05 and not curve_near)):
                            # shadow (also while not lined up: an off-centre touch pushes the ball off the end of the scoop)
                            closing, shadow = 0.8 * (gap - 0.10), True
                        else:
                            # soft: the speed loop lags ~0.25 s, and above 0.25 m/s the ball bounces off the scoop
                            closing = min(closing, 0.05 + 0.4 * max(0.0, gap - 0.05))
                    v_target = max(0.0, v_ball + closing)
                    if abs(theta) > 0.5 or abs(e_line) > 0.25:
                        v_target = min(v_target, 0.5)
                    if gap < 0.25 and abs(e_line) > 0.06 and not shadow:
                        v_target = min(v_target, v_ball + cfg.touch_speed)
                    v_target = min(v_target, cfg.max_speed, self.path.free_speed(s_c))
                    if cfg.approach_hold_speed:                                    # re-seat no faster than PUSH may go here
                        v_target = min(v_target, max(self.path.project(F)[4], cfg.touch_speed))
                    shadow_brake = shadow
                mode = 'APPROACH'
            else:
                # --- chase: follow the path (forward, always: a ball that ended up behind is reached by going around the loop) ---
                steer, (s, e, psi, kap, vref) = self._stanley(F, pc[2], v)
                v_ball_s = max(0.0, float(w @ np.array([math.cos(psi_b), math.sin(psi_b)])))
                v_target = min(self.path.free_speed(s_c + max(v, 0) * cfg.lead), cfg.chase_speed)
                if cfg.chase_brake_profile and d > 0:                              # arrive at the final approach no faster than
                    v_arr = cfg.approach_speed + v_ball_s                          # approach speed + ball speed (chase_brake)
                    v_target = min(v_target, math.sqrt(v_arr * v_arr + 2.0 * cfg.chase_brake * max(0.0, d - cfg.final_range)))
                elif 0 < d < cfg.final_range + 2.0:                                # about to start the final approach: slow down
                    v_target = min(v_target, cfg.approach_speed + v_ball_s + 0.6 * (d - cfg.final_range))
                self._chase_back_req = cfg.chase_back > 0 and -cfg.chase_back < d < -0.1 and v_ball_s < 1.0
                if self._chase_back_req:                                           # the ball is just behind: stop, then back up
                    v_target = 0.0                                                 # to it (not a whole lap round the track)
                mode = 'CHASE'
            if self._kick_follow_t is not None:
                if t - self._kick_follow_t > cfg.kick_follow_time:
                    self._kick_follow_t = None
                else:
                    # E35b: never overtake the released ball (it slows abruptly at a wall bounce); a ball that got behind
                    # the scoop is waited for (and backed up to once slow, chase_back), not chased round the whole loop
                    vbs = max(0.0, float(tr.v @ np.array([math.cos(psi_b), math.sin(psi_b)])))
                    if d > cfg.kick_follow_gap:
                        v_target = min(v_target, vbs + math.sqrt(2.0 * cfg.chase_brake * (d - cfg.kick_follow_gap)))
                    elif d < -0.1 and d > -(cfg.chase_back + 2.0):
                        v_target = 0.0
                    if cfg.kick_follow_pred and d > 0.3 and float(np.hypot(*tr.v)) > 0.5:
                        # E46: stop short of where the (still rolling) ball will be least far along the path over the
                        # next horizon; a slow ball is left to the normal approach
                        from .kick import predict_roll
                        r_f = predict_roll(tr.p, tr.v, self.walls if cfg.track_walls else None, (), tr.prm, dt=0.02,
                                           t_max=cfg.kick_follow_horizon)
                        L_p = self.path.length
                        q5 = r_f['traj'][::5]
                        sq = [float(self.path.project(q)[0]) for q in q5]
                        d_min = min(math.remainder(x - s_c, L_p) for x in sq)
                        # slowest along-path progress of the ball over the horizon (0 if a bounce stalls or reverses it)
                        v_al = min([max(0.0, math.remainder(b_ - a_, L_p) / (5 * 0.02)) for a_, b_ in zip(sq, sq[1:])] or [0.0])
                        v_follow = v_al + math.sqrt(2.0 * cfg.chase_brake * max(0.0, d_min))
                        if v_follow < v_target:
                            v_target = v_follow
                            follow_brake = True
                    down = max(down, cfg.chase_brake)
            up = cfg.speed_up * 1.5
            if mode == 'APPROACH' and shadow_brake:
                down = cfg.chase_brake                                          # shadowing a free ball: brake at the car's rate
            elif mode == 'APPROACH' and gap < 0.2 and not follow_brake and not (
                    cfg.kick_follow_pred and self._kick_follow_t is not None and gap > 0.03):
                down = self.path.budget()
            elif mode == 'CHASE' or follow_brake:
                down = cfg.chase_brake
        else:  # SEARCH
            steer, (s, e, psi, kap, vref) = self._stanley(F, pc[2], v)
            v_target = cfg.search_speed if tr.has else 0.0
            if obstacle_mode and not tr.has:                                  # never seen (e.g. hidden behind an obstacle):
                v_target = cfg.search_unseen_speed                             # creep along the obstacle-free path to find it
            up = 0.8

        v_intent = v_plan if v_plan is not None else v_target                 # what the mode wants (PUSH: the speed plan)
        self._slew(max(v_target, 0.0), dt, up, down)
        if mode == 'PUSH' and self.push_mpc is not None:
            self.v_cmd = min(self.v_cmd, self.push_mpc.cfg.max_speed)
        floor = cfg.min_drive_speed
        if floor > 0.0 and 0.02 < self.v_cmd < floor and v_intent > 0.05 and (mode != 'PUSH' or v_intent >= floor):
            self.v_cmd = min(floor, cfg.max_speed)                             # move, or not at all (motor deadband)
        steer = float(np.clip(steer, -cfg.max_steer, cfg.max_steer))
        fired = False
        if obstacle_mode or (cfg.wall_guard and self.walls is not None):
            v_safe, steer_safe, fired = self._safety_filter(pc, predicted_speed, self.v_cmd, steer, t, mode=mode,
                                                            mpc_ok=self.push_mpc is not None and not mpc_failed)
            if fired:
                self.safety_events += 1
                steer = steer_safe
                steer_rate = cfg.steer_rate_limit                          # an evasive steer may use the full servo rate
                self.v_cmd = min(self.v_cmd, v_safe)
        step = steer_rate * dt
        self.steer_cmd = float(np.clip(steer, self.steer_cmd - step, self.steer_cmd + step))
        self.act.add(t, self.v_cmd, self.steer_cmd)
        if mode == 'PUSH' and blocked_stop:
            mode = 'BLOCKED'
        if obstacle_mode and cfg.unstick_time > 0:
            self._check_stuck(t, pc, v, F, mode, v_des if v_des is not None else v_target)
        if obstacle_mode and cfg.recover_reverse and self._stop_is_clear(t, pc, v):
            self._check_recover(t, pc, F, mode)
        if (obstacle_mode and mode == 'CHASE' and getattr(self, '_chase_back_req', False) and self.unstick is None
                and abs(v) < 0.1 and tr.has):
            self._start_look_reverse(t, pc, tr.p, cfg.chase_back + 1.5)
        self.mode = mode
        self.info = dict(mode=mode, contact=in_contact, ball=tr.p.copy(), ball_std=tr.pos_std(), age=t - tr.last_seen)
        if obstacle_mode:
            self.info.update(safety=fired, blocked=self.blocked_s is not None, n_obstacles=len(self.obstacles),
                             replanned=self.plan is not None)
            if v_des is not None:
                self.info['v_des'] = v_des
        return self.v_cmd, self.steer_cmd


# =============================================================================================
# ROS parameter helper (every Config field is a ROS parameter of the same name)
# =============================================================================================
def config_fields():
    return {f.name: f.default for f in fields(Config)}
