"""Ball detection (ball_vision.py) on the owner's real-car frames (test/data/ball_screens: 640x480 versions of the
screenshots in "Ball Detection Issues", 2026-12-01) and on synthetic images with depth."""
import math
from pathlib import Path

import cv2
import numpy as np

from ball_dribble.ball_vision import camera_to_car, detect, pitch_from_ball

DATA = Path(__file__).parent / 'data' / 'ball_screens'
K = (612.198, 612.150, 303.5, 246.2)              # the real camera_info at 640x480
TRUTH = [(209, 74), (265, 63), (272, 33), (157, 91)]     # ball centres, hand-labelled


def _img(i):
    return cv2.imread(str(DATA / ('screen%d.jpg' % i)))


def test_core_finds_the_ball_in_every_real_frame():
    for i, (u, v) in enumerate(TRUTH):
        for K_, prm in ((None, {}), (K, dict(pitch_rad=math.radians(23.5), cam_z=0.175))):
            d = detect(_img(i), None, K_, prm)
            assert d is not None, i
            assert math.hypot(d['cx'] - u, d['cy'] - v) < 6, (i, d)


def test_original_rule_fails_on_these_frames():
    """Documents why the detector changed: the largest-blob rule finds floor speckle, the reflection-enlarged ball or
    nothing in most of these frames."""
    ok = 0
    for i, (u, v) in enumerate(TRUTH):
        d = detect(_img(i), None, None, dict(detector='blob'))
        ok += d is not None and math.hypot(d['cx'] - u, d['cy'] - v) < 6
    assert ok <= 2


def _scene(ball_uv, r, z, patch=None, tail=True):
    """Grey floor, a yellow ball (with its mirror image below it), optionally a big yellowish floor patch; depth image."""
    img = np.full((480, 640, 3), (90, 95, 100), np.uint8)
    depth = np.full((480, 640), 1.5, np.float32)
    yellow = (60, 200, 210)                                          # BGR, H ~ 26, S ~ 180
    if tail:
        cv2.ellipse(img, (ball_uv[0], ball_uv[1] + int(1.6 * r)), (int(0.8 * r), int(0.9 * r)), 0, 0, 360, (55, 150, 160), -1)
    cv2.circle(img, ball_uv, r, yellow, -1)
    cv2.circle(depth, ball_uv, r, z, -1)
    if patch is not None:
        cv2.circle(img, patch[0], patch[1], (60, 170, 180), -1)          # big floor patch, its depth = the floor
    return img, depth


def test_reflection_tail_does_not_move_the_centre():
    img, depth = _scene((320, 200), 20, 0.95)
    d = detect(img, depth, K, {})
    assert d is not None and abs(d['cy'] - 200) <= 2 and abs(d['r'] - 20) < 3
    old = detect(img, depth, K, dict(detector='blob'))
    assert old is None or old['cy'] > 205 or old['r'] > 25          # the old rule: enlarged / shifted down (or rejected)


def test_patch_of_the_wrong_size_for_its_depth_is_rejected():
    # a large yellowish patch on the floor 1.5 m away (radius 45 px; a ball there would be ~14 px) and a small far ball
    r_far = int(round(K[0] * 0.0335 / 2.4))
    img, depth = _scene((150, 120), r_far, 2.4 - 0.0335, patch=((450, 330), 45), tail=False)
    d = detect(img, depth, K, {})
    assert d is not None and math.hypot(d['cx'] - 150, d['cy'] - 120) < 3, d


def test_pitch_from_ball_roundtrip():
    for pitch in (15.0, 19.0, 23.5):
        p = math.radians(pitch)
        # a ball on the floor 1.2 m ahead: its optical-frame point
        cam = np.array([0.295, 0.035, 0.175])
        ball = np.array([1.2 + 0.295, 0.1, 0.0335])
        c, s = math.cos(p), math.sin(p)
        tilt = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        body_from_optical = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
        opt = np.linalg.solve(tilt @ body_from_optical, ball - cam)
        assert np.allclose(camera_to_car(opt, p, cam), ball, atol=1e-9)
        assert abs(math.degrees(pitch_from_ball(opt, 0.175, 0.0335)) - pitch) < 1e-6
