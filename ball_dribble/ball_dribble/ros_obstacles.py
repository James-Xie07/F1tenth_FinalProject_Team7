"""Obstacles <-> ROS: files and visualization_msgs/MarkerArray (used by ball_push_node and ball_sim_node).

Marker convention (map frame):  CYLINDER -> circle, radius = scale.x / 2;  CUBE -> box, half sizes = scale.x / 2,
scale.y / 2, yaw from the orientation quaternion.  Markers carry no velocity, so ObstacleTracker estimates it per marker id
from successive positions.  The functions only touch message attributes, so they work with the stub messages of the
offline tests too.
"""
import json
import math

import numpy as np

from .obstacles import Obstacle

CYLINDER, CUBE, ADD, DELETEALL = 3, 1, 0, 3          # visualization_msgs/Marker constants


def load_obstacles(path):
    """Obstacles from a JSON or YAML file: a scenario (key 'obstacles') or a plain list of obstacle dicts."""
    with open(path) as f:
        text = f.read()
    try:
        data = json.loads(text)
    except json.JSONDecodeError:
        import yaml
        data = yaml.safe_load(text)
    if isinstance(data, dict):
        data = data.get('obstacles', [])
    return [Obstacle.from_dict(d) for d in data]


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def fill_marker(m, o, t, idx, frame, stamp, height=0.3):
    """Write obstacle o (at time t) into marker m."""
    c = o.center(t)
    m.header.frame_id, m.header.stamp = frame, stamp
    m.ns, m.id, m.action = 'obstacles', int(idx), ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(c[0]), float(c[1]), height / 2
    if o.kind == 'circle':
        m.type = CYLINDER
        m.scale.x = m.scale.y = 2.0 * o.radius
        m.pose.orientation.z, m.pose.orientation.w = 0.0, 1.0
    else:
        m.type = CUBE
        m.scale.x, m.scale.y = 2.0 * o.hx, 2.0 * o.hy
        m.pose.orientation.z, m.pose.orientation.w = math.sin(o.yaw / 2), math.cos(o.yaw / 2)
    m.scale.z = height
    m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.3, 0.3, 0.9
    return m


def marker_to_obstacle(m):
    """One marker -> Obstacle (static), or None for a marker type that is not an obstacle."""
    x, y = float(m.pose.position.x), float(m.pose.position.y)
    if m.type == CYLINDER:
        return Obstacle('circle', x, y, radius=max(1e-3, float(m.scale.x) / 2))
    if m.type == CUBE:
        return Obstacle('box', x, y, hx=max(1e-3, float(m.scale.x) / 2), hy=max(1e-3, float(m.scale.y) / 2),
                        yaw=_yaw(m.pose.orientation))
    return None


class ObstacleTracker:
    """Keeps the latest obstacle of every marker id and a low-passed velocity estimate (moving obstacles)."""

    def __init__(self, alpha=0.5, still=0.03, timeout=1.0):
        self.alpha, self.still, self.timeout = alpha, still, timeout
        self.tracks = {}                                   # id -> (t, Obstacle, velocity)

    def update(self, markers, t):
        for m in markers:
            if getattr(m, 'action', ADD) == DELETEALL:
                self.tracks.clear()
                continue
            o = marker_to_obstacle(m)
            if o is None:
                continue
            key = (getattr(m, 'ns', ''), int(m.id))
            vel = np.zeros(2)
            if key in self.tracks:
                t0, o0, v0 = self.tracks[key]
                if t > t0 + 1e-3:
                    raw = (np.array([o.x, o.y]) - np.array([o0.x, o0.y])) / (t - t0)
                    vel = self.alpha * raw + (1 - self.alpha) * v0
                else:
                    vel = v0
            self.tracks[key] = (t, o, vel)

    def obstacles(self, t):
        """Obstacles valid at time t: static ones as they are, moving ones extrapolated from their last state."""
        out = []
        for key, (t0, o, v) in list(self.tracks.items()):
            if t - t0 > self.timeout:
                del self.tracks[key]
                continue
            q = Obstacle.from_dict(o.to_dict())
            if np.hypot(*v) > self.still:
                q.vx, q.vy, q.t_span, q.t0 = float(v[0]), float(v[1]), 0.0, t0
            out.append(q)
        return out
