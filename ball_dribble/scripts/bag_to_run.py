"""Extract a real-car run (a lidar_dbg_* bag, REAL_CAR_GUIDE 5h) into a pickle for scripts/replay_controller.py.

    source /opt/ros/jazzy/setup.bash; /usr/bin/python3 scripts/bag_to_run.py ../bags/lidar_dbg_1209_1750 /tmp/run_1750.pkl

Timeline per topic: particle-filter pose, VESC speed, ball detections (car frame), the controller's ball estimate / mode /
plan / drive commands, LiDAR obstacles, scans, the map (EXPERIMENT_LOG E39)."""
import sys, math, pickle
from pathlib import Path
import numpy as np
PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))
sys.path.insert(0, str(PKG / 'scripts'))
from replay_lidar_bag import read_bag, stamp

def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

bag = sys.argv[1]
topics = ['/pf/pose/odom', '/odom', '/ball/position', '/ball_push_node/ball', '/ball_push_node/mode', '/ball_push_node/plan',
          '/drive', '/teleop', '/joy', '/lidar_obstacles', '/lidar_obstacle_node/points', '/commands/motor/speed',
          '/commands/servo/position', '/rosout', '/map', '/scan']
D = {k: [] for k in ['pf', 'odom', 'ballobs', 'ballest', 'mode', 'plan', 'drive', 'teleop', 'joy', 'obs', 'pts', 'motor', 'servo', 'rosout', 'scan']}
mapmsg = None
for topic, m, t in read_bag(bag, topics):
    if topic == '/pf/pose/odom':
        p = m.pose.pose
        D['pf'].append((t, stamp(m), p.position.x, p.position.y, yaw_of(p.orientation), m.twist.twist.linear.x))
    elif topic == '/odom':
        D['odom'].append((t, stamp(m), m.twist.twist.linear.x))
    elif topic == '/ball/position':
        D['ballobs'].append((t, stamp(m), m.point.x, m.point.y, m.point.z))
    elif topic == '/ball_push_node/ball':
        c = m.color
        D['ballest'].append((t, m.pose.position.x, m.pose.position.y, c.r, c.g, c.b))
    elif topic == '/ball_push_node/mode':
        D['mode'].append((t, m.data))
    elif topic == '/ball_push_node/plan':
        D['plan'].append((t, np.array([(q.x, q.y) for q in m.points])))
    elif topic == '/drive':
        D['drive'].append((t, stamp(m), m.drive.speed, m.drive.steering_angle))
    elif topic == '/teleop':
        D['teleop'].append((t, stamp(m), m.drive.speed, m.drive.steering_angle))
    elif topic == '/joy':
        D['joy'].append((t, list(m.axes), list(m.buttons)))
    elif topic == '/lidar_obstacles':
        obs = []
        for mk in m.markers:
            if mk.action != 0:
                obs.append(('del', mk.id))
                continue
            obs.append((mk.type, mk.id, mk.pose.position.x, mk.pose.position.y, mk.scale.x, mk.scale.y, yaw_of(mk.pose.orientation)))
        D['obs'].append((t, obs))
    elif topic == '/lidar_obstacle_node/points':
        D['pts'].append((t, np.array([(q.x, q.y) for q in m.points]) if m.points else np.zeros((0, 2)),
                         np.array([(c.r, c.g, c.b) for c in m.colors]) if m.colors else None))
    elif topic == '/commands/motor/speed':
        D['motor'].append((t, m.data))
    elif topic == '/commands/servo/position':
        D['servo'].append((t, m.data))
    elif topic == '/rosout':
        D['rosout'].append((t, m.name, m.msg))
    elif topic == '/map':
        mapmsg = dict(w=m.info.width, h=m.info.height, res=m.info.resolution, ox=m.info.origin.position.x,
                      oy=m.info.origin.position.y, data=np.array(m.data, np.int8).reshape(m.info.height, m.info.width))
    elif topic == '/scan':
        D['scan'].append((t, stamp(m), m.angle_min, m.angle_increment, np.array(m.ranges, np.float32)))
for k in ['pf', 'odom', 'ballobs', 'ballest', 'drive', 'teleop', 'motor', 'servo']:
    D[k] = np.array(D[k], float) if D[k] else np.zeros((0, 3))
D['map'] = mapmsg
out = Path(sys.argv[2])
pickle.dump(D, open(out, 'wb'))
print(bag, {k: len(v) for k, v in D.items() if k != 'map'})
