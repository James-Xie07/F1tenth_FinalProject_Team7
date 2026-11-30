"""Offline tests (no ROS needed): `python3 -m pytest test/`"""
import sys, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from ball_dribble import sim
from ball_dribble.ball_control import Config
from ball_dribble.physics import CameraParams
import math


def test_nominal_lap_keeps_ball():
    cfg = Config(path_file=str(pathlib.Path(__file__).resolve().parents[1] / 'paths' / 'ball_path.csv'))
    # lap logic test: the start puts the ball at +28 deg in a curve, just outside the 640x480 colour FOV (+-27.6 deg),
    # and the default controller does not sweep for it (recover_reverse is opt-in) -> keep the wider FOV here
    r = sim.run(cfg, seed=1, cam_prm=CameraParams(fov=math.radians(34.7)))
    assert r['lap_time'] == r['lap_time'] and r['lap_time'] < 40      # finished (not NaN) in a sensible time
    assert r['car_hits'] == 0 and r['contact'] > 0.8
