"""Real-car motor deadband (bag lidar_dbg_1203_1648): the plant model and the controller's min_drive_speed floor."""
from ball_dribble.physics import Car, CarParams


def test_plant_deadband_holds_the_car():
    car = Car((0.0, 0.0, 0.0), CarParams(speed_deadband=0.2))
    car.command(0.0, 0.15, 0.0)
    for k in range(40):
        car.step(0.05 * k, 0.05)
    assert car.v == 0.0
    car.command(2.0, 0.3, 0.0)
    for k in range(40, 80):
        car.step(0.05 * k, 0.05)
    assert car.v > 0.25


def test_min_drive_speed_floor():
    """MPC PUSH from standstill with a car that does not move (the real VESC below ~0.2 m/s): without the floor the
    command stays at one tick of acceleration (~0.05 m/s) forever -- the PUSH stall at 91-98 s of the bag."""
    from pathlib import Path
    from ball_dribble.ball_control import BallPusher, Config
    path = str(Path(__file__).resolve().parents[1] / 'paths' / 'ball_path_levine2nd.csv')
    out = {}
    for floor in (0.0, 0.3):
        bp = BallPusher(Config(path_file=path, push_controller='mpc', min_drive_speed=floor))
        (x, y), yaw = bp.path.at(5.0)[0], bp.path.at(5.0)[1]
        v = []
        for k in range(20):
            t = 0.05 * k
            bp.observe(t, (0.7, 0.0))                                           # ball in the scoop
            v.append(bp.update(t, (x, y, yaw), 0.0)[0])                         # the car does not move
        assert bp.mode == 'PUSH'
        out[floor] = max(v[-5:])
    assert out[0.0] < 0.1 and abs(out[0.3] - 0.3) < 1e-9, out


def test_phantom_ball_is_declared_lost():
    """A ball estimate held 'in the scoop' by the prediction but in clear view and never detected again -> SEARCH."""
    from pathlib import Path
    from ball_dribble.ball_control import BallPusher, Config
    path = str(Path(__file__).resolve().parents[1] / 'paths' / 'ball_path_levine2nd.csv')
    modes = {}
    for ph in (0.0, 0.5):
        bp = BallPusher(Config(path_file=path, push_controller='stanley', phantom_time=ph, lost_time=1.2))
        (x, y), yaw = bp.path.at(5.0)[0], bp.path.at(5.0)[1]
        bp.update(0.0, (x, y, yaw), 0.0)                 # a pose first: the tracker places images with it
        bp.observe(0.0, (0.75, 0.0))                     # seen once, 0.45 m ahead of the camera, then never again
        m = []
        for k in range(1, 20):                           # 0.95 s: before lost_time (1.2 s)
            m.append(bp.update(0.05 * k, (x, y, yaw), 0.0) and bp.mode)
        modes[ph] = m[-1]
    assert modes[0.0] != 'SEARCH' and modes[0.5] == 'SEARCH', modes


def test_unseen_ball_estimate_is_capped():
    """E31: a ball seen rolling at 1.2 m/s, then never again.  Without the cap the estimate rolls on for metres (the car
    then searches in the wrong place); with unseen_roll_max it stays within that distance of where it was last seen."""
    import numpy as np
    from ball_dribble.ball_control import BallTracker, Config
    out = {}
    for cap in (0.0, 0.3):
        tr = BallTracker(Config(unseen_roll_max=cap))
        for k in range(400):
            tr.add_pose(0.01 * k, (-5.0, 0.0, 0.0), 0.0, 0.0)                 # the car stands far behind
        for k in range(10):
            tr.update(0.05 * k, (5.0 + 1.2 * 0.05 * k, 0.0))                  # car frame = world frame + 5 m
        last = tr.p.copy()
        tr.predict_to(3.0)
        out[cap] = float(np.hypot(*(tr.p - last)))
    assert out[0.0] > 0.6 and out[0.3] <= 0.3 + 1e-6, out
