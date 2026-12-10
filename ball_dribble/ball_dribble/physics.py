"""Physics shared by the simulator and by the controller's ball estimator.

Frames: world (x, y), car frame = origin at the REAR AXLE, x forward, y left (same as the Frenet node).
A "scoop" is a polyline attached to the front of the car; the ball is a rolling disc that is pushed by it.
"""
import math
from dataclasses import dataclass
import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------------------------------------
# Car geometry (same numbers as the Frenet node's Config)
# ---------------------------------------------------------------------------------------------
BODY_FRONT = 0.1651 + 0.58 / 2          # front edge of the body, ahead of the rear axle [m]
BODY_REAR = 0.1651 - 0.58 / 2
SCOOP_APEX_X = 0.52                      # back of the scoop ahead of the rear axle, measured on the real car (ball centre ~0.553)
LEGACY_SCOOP_APEX_X = BODY_FRONT + 0.02  # value used before the measurement (0.475)
# plant values used for every result before the real-car measurements (2026-11-29); benchmark --legacy reproduces them
LEGACY_BALL = dict(roll_decel=0.35, e_wall=0.45, wall_tangential=1.0)
LEGACY_CAR = dict(wheelbase=0.46, speed_tau=0.25, cmd_latency=0.10)
HALF_WIDTH = 0.155


EXTRA_SCOOPS = {}      # name -> f(apex_x) -> polyline; lets experiments try other shapes without editing make_scoop


def make_scoop(kind='v', apex_x=None, depth=0.14, half_width=0.15, claw_in=0.05):
    """Polyline of points in the car frame (x forward, y left).

    'v'    : two straight arms, apex on the centre line, opening forward (self-centring pusher).
    'claw' : the V, but the arm tips curve back inward, so the ball is also held when the car slows down.
    'flat' : a plain bumper (for comparison; the ball slides off sideways).
    'arc'  : the real printed pusher: a shallow concave arc, R = 160 mm (see below).
    """
    if apex_x is None:
        apex_x = SCOOP_APEX_X
    if kind in EXTRA_SCOOPS:
        return EXTRA_SCOOPS[kind](apex_x)
    if kind == 'v':
        return np.array([[apex_x + depth, half_width], [apex_x, 0.0], [apex_x + depth, -half_width]])
    if kind == 'claw':
        return np.array([[apex_x + depth - 0.02, half_width - claw_in], [apex_x + depth + 0.03, half_width],
                         [apex_x + 0.03, 0.06], [apex_x, 0.0], [apex_x + 0.03, -0.06],
                         [apex_x + depth + 0.03, -half_width], [apex_x + depth - 0.02, -(half_width - claw_in)]])
    if kind == 'channel':
        # funnel mouth -> narrow channel (parallel walls, 0.10 m apart for a 0.066 m ball) -> flat back wall.
        # Parallel walls push the ball sideways only, so it is steered around corners instead of being squeezed out forward.
        a, ch, fl = apex_x, 0.05, 0.17
        return np.array([[a + 0.20, fl], [a + 0.07, ch], [a, ch], [a, -ch], [a + 0.07, -ch], [a + 0.20, -fl]])
    if kind == 'notch':
        # The pusher on the real car (measured 2026-12-09 from the camera bags cam_dbg_1209_*: the white top faces seen
        # from the RealSense, projected onto their 4 cm height): two solid wedges whose inner faces form a V (faces 33 deg
        # off the car axis),
        # tips at 0.603 / +-0.066 m ahead of the rear axle, the V bottom at ~0.50 (apex_x); the outer faces run almost
        # straight back to the bumper (+-0.077..0.085 m).  A ball seated in the V sits at x = 0.562 (bags: 0.560, y 0.000).
        # Unlike 'channel' (parallel walls holding the ball +-1.7 cm, a funnel catching it out to +-17 cm) the ball is held
        # only by the V faces: it rides up a face and over a tip once it is ~3-4 cm off centre, and a ball approached
        # more than ~4 cm off centre glances off a tip.  The bumper segments (BODY_FRONT) catch a ball beside the pusher.
        a = apex_x
        tip_x, tip_y = a + 0.103, 0.066
        back = min(BODY_FRONT, a - 0.02)
        return np.array([[back, HALF_WIDTH], [back, 0.08], [tip_x, tip_y], [a, 0.0], [tip_x, -tip_y], [back, -0.08],
                         [back, -HALF_WIDTH]])
    if kind == 'flat':
        return np.array([[apex_x, half_width], [apex_x, -half_width]])
    if kind == 'vnarrow':
        # the printed narrow-V pusher (ball_pusher_V_narrow_v1.stl): two straight walls, inner faces from the tip (apex_x) to +-0.10 m at
        # 0.20 m ahead (half angle 26.6 deg).  The ball centre sits 0.075 m ahead of the tip (rider_x handles 3-point V shapes).
        return np.array([[apex_x + 0.20, 0.10], [apex_x, 0.0], [apex_x + 0.20, -0.10]])
    if kind == 'arc':
        # The printed pusher (ball_pusher_clamp_v1.stl, 240 x 145 x 40 mm): a block whose front edge is a SHALLOW CONCAVE ARC,
        # radius 160.6 mm, 34.9 mm deep over +-100 mm, then flat out to +-120 mm.  No side walls: the ball is only held by the slope
        # of the arc (a ball 33.5 mm in radius sits at the bottom, apex_x = arc bottom).
        R, half, ext = 0.1606, 0.100, 0.120
        lat = np.linspace(half, -half, 41)
        fwd = apex_x + (R - np.sqrt(R * R - lat * lat))
        top = apex_x + (R - math.sqrt(R * R - half * half))
        return np.vstack([[top, ext], np.column_stack([fwd, lat]), [top, -ext]])
    raise ValueError(kind)


def scoop_apex(scoop):
    """Back of the scoop on the car's centre line: where the polyline crosses y = 0 (the farthest back crossing), else its
    rearmost point.  Equals scoop[:, 0].min() for every shape except 'notch', whose bumper segments lie further back."""
    xs = []
    for a, b in zip(scoop[:-1], scoop[1:]):
        if (a[1] <= 0.0 <= b[1]) or (b[1] <= 0.0 <= a[1]):
            f = 0.0 if abs(b[1] - a[1]) < 1e-12 else a[1] / (a[1] - b[1])
            xs.append(float(a[0] + f * (b[0] - a[0])))
    return min(xs) if xs else float(scoop[:, 0].min())


def rider_x(scoop, radius):
    """Where the centre of a ball sits when it is pushed by this scoop (car frame, x forward)."""
    apex = scoop_apex(scoop)
    if len(scoop) == 3:                                   # V: ball touches both arms
        half, depth = abs(scoop[0, 1]), scoop[0, 0] - apex
        return apex + radius / max(math.sin(math.atan2(half, max(depth, 1e-6))), 0.3)
    for a, b in zip(scoop[:-1], scoop[1:]):               # flat / channel: a back wall across the centre line
        if abs(a[0] - apex) < 1e-12 and abs(b[0] - apex) < 1e-12 and min(a[1], b[1]) <= 0.0 <= max(a[1], b[1]):
            return apex + radius
    # any other shape (the real 'notch', claw, arc): the farthest point on the centre line that a ball of this radius
    # still touches, i.e. where a ball pushed straight ahead sits (both V faces touching, or the bottom)
    def touches(x):
        p = np.array([x, 0.0])
        return min(math.hypot(*(p - _closest_on_segment(p, a, b))) for a, b in zip(scoop[:-1], scoop[1:])) <= radius

    hi = float(scoop[:, 0].max()) + radius
    xs = np.arange(hi, float(scoop[:, 0].min()) - radius, -0.002)
    lo = next((float(x) for x in xs if touches(x)), None)
    if lo is None:
        return apex + radius
    hi = lo + 0.002
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if touches(mid) else (lo, mid)
    return lo


def car_to_world(pose, pts):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    pts = np.atleast_2d(pts)
    return np.column_stack([x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]])


def world_to_car(pose, pts):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    pts = np.atleast_2d(pts)
    dx, dy = pts[:, 0] - x, pts[:, 1] - y
    return np.column_stack([c * dx + s * dy, -s * dx + c * dy])


# ---------------------------------------------------------------------------------------------
# Ball
# ---------------------------------------------------------------------------------------------
@dataclass
class BallParams:
    radius: float = 0.033          # tennis-ball size
    roll_decel: float = 0.187      # constant rolling-resistance deceleration [m/s^2] (measured on the real floor: median 0.187)
    e_scoop: float = 0.35          # restitution against the scoop (only above `e_speed`)
    e_wall: float = 0.563          # restitution against walls (measured median 0.563, range 0.547-0.609)
    wall_tangential: float = 0.598  # share of the along-wall speed kept in a wall impact (measured median 0.598)
    e_speed: float = 0.25          # slower impacts are inelastic, so a pushed ball stays in contact
    stop_speed: float = 0.015      # below this the ball is at rest


def _closest_on_segment(p, a, b):
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0.0, 1.0)
    return a + t * ab


def ball_step(p, v, dt, prm, scoop_world=None, car_vel_at=None, track=None):
    """Advance the ball by dt. scoop_world: (K,2) polyline in world coordinates; car_vel_at(point)->velocity of the
    car body at that point. Returns (p, v, touching)."""
    touching = False
    sp = math.hypot(v[0], v[1])
    if sp > prm.stop_speed:
        dec = min(prm.roll_decel * dt, sp)
        v = v * (1.0 - dec / sp)
    else:
        v = np.zeros(2)
    p = p + v * dt
    if scoop_world is not None:
        for i in range(len(scoop_world) - 1):
            c = _closest_on_segment(p, scoop_world[i], scoop_world[i + 1])
            d = p - c
            dist = math.hypot(d[0], d[1])
            if dist < prm.radius:
                n = d / dist if dist > 1e-9 else np.array([1.0, 0.0])
                vc = car_vel_at(c)
                vrel = float(np.dot(v - vc, n))
                p = p + n * (prm.radius - dist)
                if vrel < 0.0:
                    e = prm.e_scoop if -vrel > prm.e_speed else 0.0
                    v = v - (1.0 + e) * vrel * n
        for i in range(len(scoop_world) - 1):          # "touching" = within 4 mm of the scoop after resolving
            c = _closest_on_segment(p, scoop_world[i], scoop_world[i + 1])
            if math.hypot(*(p - c)) < prm.radius + 0.004:
                touching = True
    if track is not None:
        w = float(track.dist(p[0], p[1]))
        if w < prm.radius:
            gx, gy = track.grad(p[0], p[1])
            g = math.hypot(gx, gy)
            if g > 1e-6:
                n = np.array([gx, gy]) / g
                p = p + n * (prm.radius - w)
                vn = float(np.dot(v, n))
                if vn < 0.0:
                    impact = -vn > prm.e_speed
                    e = prm.e_wall if impact else 0.0
                    v = v - (1.0 + e) * vn * n
                    if impact and prm.wall_tangential != 1.0:      # friction during the bounce slows the along-wall part
                        vt = v - float(np.dot(v, n)) * n
                        v = v - (1.0 - prm.wall_tangential) * vt
    return p, v, touching


def car_velocity_field(pose, v, yaw_rate):
    """Velocity of the car body at a world point, for a car moving with speed v and turning at yaw_rate about the rear axle."""
    x, y, yaw = pose
    vx, vy = v * math.cos(yaw), v * math.sin(yaw)

    def at(pt):
        rx, ry = pt[0] - x, pt[1] - y
        return np.array([vx - yaw_rate * ry, vy + yaw_rate * rx])
    return at


# ---------------------------------------------------------------------------------------------
# Car footprint against the walls
# ---------------------------------------------------------------------------------------------
def footprint_points(scoop, step=0.04):
    """Sample points on the body outline plus the scoop, in the car frame."""
    corners = np.array([[BODY_REAR, -HALF_WIDTH], [BODY_FRONT, -HALF_WIDTH], [BODY_FRONT, HALF_WIDTH], [BODY_REAR, HALF_WIDTH]])
    loops = [np.vstack([corners, corners[:1]]), scoop]
    pts = []
    for poly in loops:
        for a, b in zip(poly[:-1], poly[1:]):
            n = max(2, int(np.hypot(*(b - a)) / step))
            pts.append(np.linspace(a, b, n, endpoint=False))
    return np.vstack(pts)


def wall_clearance(track, pose, foot):
    """Smallest distance between the car outline and a wall (negative = inside a wall).

    Uses the signed field when the wall object has one: the plain distance field is 0 inside walls, so with dist() alone
    the documented "negative = inside a wall" could never happen and wall hits went uncounted."""
    pts = car_to_world(pose, foot).T
    w = track.sdist(*pts) if hasattr(track, 'sdist') else track.dist(*pts)
    return float(w.min())


# ---------------------------------------------------------------------------------------------
# Car
# ---------------------------------------------------------------------------------------------
@dataclass
class CarParams:
    wheelbase: float = 0.33        # measured on the real car (was 0.46, an earlier 'effective' value)
    max_steer: float = 0.4189
    steer_tau: float = 0.08        # servo lag [s]
    steer_rate: float = 4.0        # servo rate limit [rad/s]
    speed_tau: float = 0.19        # VESC speed-loop lag [s] (measured, 2026-11-30)
    max_accel: float = 4.0
    max_brake: float = 2.0         # the real car brakes weakly (measured median ~0.9 m/s^2)
    cmd_latency: float = 0.06      # drive command -> actuator [s] (measured, 2026-11-30)
    steer_offset: float = 0.0      # servo trim error: the wheels sit this far from the commanded angle [rad] (0 = off)
    speed_deadband: float = 0.0    # |speed command| below this -> the motor does not turn (0 = off).  Real VESC (bag
                                   # lidar_dbg_1203_1648): < 0.2 m/s the car stands / stops, 0.2-0.3 only half the time


class Car:
    def __init__(self, pose, prm=None):
        self.prm = prm or CarParams()
        self.x, self.y, self.yaw = pose
        self.v = 0.0
        self.delta = 0.0
        self.yaw_rate = 0.0
        self.queue = []            # (t_apply, v_cmd, steer_cmd)
        self.v_cmd = 0.0
        self.s_cmd = 0.0

    @property
    def pose(self):
        return (self.x, self.y, self.yaw)

    def command(self, t, v_cmd, steer_cmd):
        self.queue.append((t + self.prm.cmd_latency, v_cmd, steer_cmd))

    def step(self, t, dt):
        while self.queue and self.queue[0][0] <= t:
            _, self.v_cmd, self.s_cmd = self.queue.pop(0)
        p = self.prm
        target = float(np.clip(self.s_cmd + p.steer_offset, -p.max_steer, p.max_steer))
        d_delta = np.clip((target - self.delta) / p.steer_tau, -p.steer_rate, p.steer_rate) * dt
        self.delta += d_delta
        v_cmd = self.v_cmd if abs(self.v_cmd) >= p.speed_deadband else 0.0
        a = np.clip((v_cmd - self.v) / p.speed_tau, -p.max_brake, p.max_accel)
        v_new = self.v + a * dt
        if (self.v >= 0) != (v_new >= 0) and abs(v_cmd) < 1e-3:      # stopping: do not pass through zero
            v_new = 0.0                                                      # (was: snapped any reversing car to 0)
        self.yaw_rate = v_new * math.tan(self.delta) / p.wheelbase
        self.yaw += self.yaw_rate * dt
        self.x += v_new * math.cos(self.yaw) * dt
        self.y += v_new * math.sin(self.yaw) * dt
        self.v = v_new


# ---------------------------------------------------------------------------------------------
# Depth camera (RealSense D435-like) looking forward
# ---------------------------------------------------------------------------------------------
@dataclass
class CameraParams:
    # Defaults = the real mount (config/ball.yaml: cam_x 0.295, cam_z 0.175, cam_pitch_deg 19: the owner's 19 deg mount, 2026-12-01)
    # and the RealSense D435 COLOUR field of view (the detector uses depth aligned to colour; at the 640x480 stream: K fx 612.2 fy 612.15 -> 55.2 x 42.8 deg).  At 19 deg
    # the ball is visible from in the scoop out to the 4 m depth limit; at the earlier 30 deg only up to ~1 m.  LEGACY_CAMERA = the model used before E21.
    x: float = 0.295               # mounting position ahead of the rear axle [m] (measured, to the RGB lens)
    fov: float = math.radians(27.6)   # half horizontal field of view (2 atan(320 / 612.2) = 55.2 deg full)
    min_range: float = 0.20        # depth blind zone (slant distance to the ball centre) [m]
    max_range: float = 4.0
    z: float = 0.175               # lens height above the floor [m] (measured at the 19 deg mount)
    pitch: float = math.radians(19.0)   # tilt of the optical axis below horizontal (recommended mount, E22; 30 saw only ~1 m)
    vfov: float = math.radians(21.4)    # half vertical field of view (2 atan(240 / 612.15) = 42.8 deg full); 0 = no vertical limit (legacy model)
    p_detect: float = 0.97
    bearing_sigma: float = 0.008   # [rad]
    range_sigma0: float = 0.004
    range_sigma2: float = 0.004    # sigma_r = s0 + s2 * r^2
    latency: float = 0.07          # image -> detection available [s]
    rate: float = 30.0


LEGACY_CAMERA = dict(x=0.15, fov=math.radians(43.5), min_range=0.28, vfov=0.0, z=0.18)


class Camera:
    def __init__(self, prm=None, seed=0):
        self.prm = prm or CameraParams()
        self.rng = np.random.default_rng(seed)

    def sense(self, pose, ball, radius, track):
        """Returns (x, y) of the ball centre in the CAR frame as the detector would report it, or None."""
        p = self.prm
        cx, cy, yaw = pose
        cam = np.array([cx + p.x * math.cos(yaw), cy + p.x * math.sin(yaw)])
        d = ball - cam
        rng_ = math.hypot(*d)
        bearing = wrap(math.atan2(d[1], d[0]) - yaw)
        if p.vfov > 0:                                      # pitched camera: the whole ball must be inside the image
            dz = p.z - radius
            slant = math.hypot(rng_, dz)
            ang_r = math.asin(min(1.0, radius / max(slant, radius)))
            dep = math.atan2(dz, max(rng_, 1e-6))           # depression angle of the ball centre
            if slant < p.min_range or slant > p.max_range or abs(bearing) > p.fov - ang_r:
                return None
            if not (p.pitch - p.vfov + ang_r <= dep <= p.pitch + p.vfov - ang_r):
                return None
        elif rng_ < p.min_range or rng_ > p.max_range or abs(bearing) > p.fov:
            return None
        if self.rng.random() > p.p_detect:
            return None
        n = max(3, int(rng_ / 0.05))                       # line of sight against walls
        line = cam + np.outer(np.linspace(0, 1, n), d)
        if track is not None and track.dist(line[:, 0], line[:, 1]).min() < 0.01:
            return None
        r = rng_ + self.rng.normal(0, p.range_sigma0 + p.range_sigma2 * rng_ ** 2)
        b = bearing + self.rng.normal(0, p.bearing_sigma)
        return (p.x + r * math.cos(b), r * math.sin(b))
