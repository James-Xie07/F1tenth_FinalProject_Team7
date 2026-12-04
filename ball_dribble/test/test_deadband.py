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
