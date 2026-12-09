"""Ball detection (ball_vision.py) on the owner's real-car frames and on synthetic images with depth.
  test/data/ball_screens: 640x480 versions of the screenshots in "Ball Detection Issues" (2026-12-01, no depth).
  test/data/cam_frames: raw frames from the owner's camera bags cam_bags/cam_dbg* (2026-12-09): colour (lossless webp)
      + aligned depth (16-bit png, mm), the hard cases of the bags; labels.json = ball centre and radius [px] (checked by
      eye on zoomed crops), null = no ball in view."""
import json
import math
from pathlib import Path

import cv2
import numpy as np

from ball_dribble.ball_vision import (camera_to_car, car_from_optical, detect, detect_robust, fit_floor, pitch_from_ball,
                                      plane_depth)

DATA = Path(__file__).parent / 'data' / 'ball_screens'
K = (612.198, 612.150, 303.5, 246.2)              # the real camera_info at 640x480
TRUTH = [(209, 74), (265, 63), (272, 33), (157, 91)]     # ball centres, hand-labelled


def _img(i):
    return cv2.imread(str(DATA / ('screen%d.jpg' % i)))


def test_core_finds_the_ball_in_every_real_frame():
    for i, (u, v) in enumerate(TRUTH):
        for K_, prm in ((None, {}), (K, dict(pitch_rad=math.radians(23.5), cam_z=0.175))):
            d = detect(_img(i), None, K_, dict(prm, detector='core'))
            assert d is not None, i
            assert math.hypot(d['cx'] - u, d['cy'] - v) < 6, (i, d)


def test_robust_finds_the_ball_in_the_old_screens():
    """No depth here (Foxglove screenshots, screen3 with a green overlay circle across the ball); in screen1 the ball's
    reflection joins the ball (the fitted circle takes both in: the core circle is used instead)."""
    for i, (u, v) in enumerate(TRUTH):
        d = detect_robust(_img(i), None, K, dict(pitch_rad=math.radians(23.5), cam_z=0.175))
        assert d is not None and math.hypot(d['cx'] - u, d['cy'] - v) < 6, (i, d)


def test_original_rule_fails_on_these_frames():
    """Documents why the detector changed: the largest-blob rule finds floor speckle, the reflection-enlarged ball or
    nothing in most of these frames."""
    ok = 0
    for i, (u, v) in enumerate(TRUTH):
        d = detect(_img(i), None, None, dict(detector='blob'))
        ok += d is not None and math.hypot(d['cx'] - u, d['cy'] - v) < 6
    assert ok <= 2


# ---- frames from the camera bags (2026-12-09) ----------------------------------------------------------------------
FR = Path(__file__).parent / 'data' / 'cam_frames'
K_BAG = (612.1984252929688, 612.1502685546875, 303.4848327636719, 246.16323852539062)
# the camera pose relative to the floor in these bags (fit_floor on the depth images; configured was 19 / 0 / 0.175)
POSE = dict(pitch_rad=math.radians(15.5), roll_rad=math.radians(4.3), cam_z=0.189)


def _frame(name):
    bgr = cv2.imread(str(FR / (name + '.webp')))
    depth = cv2.imread(str(FR / (name + '_depth.png')), cv2.IMREAD_UNCHANGED).astype(np.float32) * 0.001
    return bgr, depth


def test_robust_on_the_bag_frames():
    """The cases the 'core' detector got wrong on the car: a ball 1.4 m ahead while the baseboard / a door frame is in
    view (it picked those), a pale ball 2.2 m ahead (missed), the ball in the scoop and mostly under it (circle on a
    part of it), a ball cut by the image border (rejected), the ball on the red stripe with a reflection smear attached,
    and an empty corridor (must stay empty)."""
    labels = json.load(open(FR / 'labels.json'))
    for name, lab in labels.items():
        bgr, depth = _frame(name)
        d = detect(bgr, depth, K_BAG, dict(POSE))
        if lab is None:
            assert d is None, (name, d)
            continue
        u, v, r = lab
        assert d is not None and d['z_surface'] is not None, name
        assert math.hypot(d['u'] - u, d['v'] - v) <= 0.2 * r + 2.0, (name, d)
        assert abs(d['r'] - r) <= 0.2 * r + 1.0, (name, d)
        assert abs(d['height'] - 0.0335) < 0.05, (name, d)        # the 3-D centre lies at ball height


def test_core_picked_ghosts_in_the_bag_frames():
    """Documents the failure the owner saw: with the baseboard / door in view the old detector does not return the
    ball (it returns a ghost)."""
    labels = json.load(open(FR / 'labels.json'))
    wrong = 0
    for name in ('cam_dbg_00192', 'cam_dbg_00040'):
        bgr, depth = _frame(name)
        d = detect(bgr, depth, K_BAG, dict(detector='core', pitch_rad=math.radians(19.0), cam_z=0.175,
                                           plane_ratio_lo=0.33, plane_ratio_hi=3.0))
        u, v, r = labels[name]
        wrong += d is None or math.hypot(d['cx'] - u, d['cy'] - v) > r
    assert wrong == 2


def test_robust_is_deterministic():
    bgr, depth = _frame('cam_dbg_3_00810')
    a = detect(bgr, depth, K_BAG, dict(POSE))
    for _ in range(3):
        b = detect(bgr, depth, K_BAG, dict(POSE))
        assert (a['u'], a['v'], a['r']) == (b['u'], b['v'], b['r'])


def test_fit_floor_on_the_bag_frames():
    """Single frames vary by +-1.5 deg in pitch (the car rocks on its suspension; the node uses a median of fits)."""
    fits = []
    for name in ('cam_dbg_00192', 'cam_dbg_00800', 'cam_dbg_01700', 'cam_dbg_3_00810'):
        bgr, depth = _frame(name)
        f = fit_floor(depth, K_BAG, bgr)
        assert f is not None and f['inliers'] > 0.9, (name, f)
        assert abs(f['pitch_deg'] - 15.5) < 2.0 and abs(f['roll_deg'] - 4.3) < 1.0 and abs(f['height'] - 0.189) < 0.01, f
        fits.append((f['pitch_deg'], f['roll_deg']))
    assert abs(np.median([p for p, _ in fits]) - 15.5) < 1.0


def test_fit_floor_synthetic_roundtrip():
    """A synthetic floor seen with a known pitch / roll / height is measured back."""
    for pitch, roll, h in ((15.0, 4.0, 0.19), (23.5, -2.0, 0.175), (19.0, 0.0, 0.18)):
        p, r = math.radians(pitch), math.radians(roll)
        depth = np.zeros((480, 640), np.float32)
        for v in range(240, 480):
            for u in range(0, 640, 2):
                zz = plane_depth(u, v, K_BAG, p, h, 0.0, r)
                if zz is not None:
                    depth[v, u] = zz
        f = fit_floor(depth, K_BAG, step=2)
        assert abs(f['pitch_deg'] - pitch) < 0.2 and abs(f['roll_deg'] - roll) < 0.2 and abs(f['height'] - h) < 0.003, f


def test_camera_to_car_roll():
    """A floor point seen with a rolled camera maps back onto the floor only with the roll."""
    p, r, h = math.radians(15.5), math.radians(4.3), 0.189
    for (u, v) in ((60, 420), (580, 300), (320, 250)):
        zz = plane_depth(u, v, K_BAG, p, h, 0.0, r)
        opt = [(u - K_BAG[2]) * zz / K_BAG[0], (v - K_BAG[3]) * zz / K_BAG[1], zz]
        assert abs(camera_to_car(opt, p, (0.0, 0.0, h), r)[2]) < 1e-9


def _floor_scene(pitch=math.radians(19.0), h=0.175, roll=0.0):
    """Grey floor seen from a camera at pitch / roll / height h, a wall (depth 1.6 m) above the floor's far edge."""
    img = np.full((480, 640, 3), (90, 95, 100), np.uint8)
    depth = np.full((480, 640), 1.6, np.float32)
    for v in range(480):
        for u in range(0, 640, 8):
            zz = plane_depth(u, v, K, pitch, h, 0.0, roll)
            if zz is not None and zz < 1.6:
                depth[v, u:u + 8] = zz
    return img, depth


def _project(pt_car, pitch, h, roll=0.0):
    """Car point (camera at the origin, height h) -> pixel and optical depth."""
    opt = car_from_optical(pitch, roll).T @ (np.asarray(pt_car, float) - [0.0, 0.0, h])
    return K[0] * opt[0] / opt[2] + K[2], K[1] * opt[1] / opt[2] + K[3], opt[2]


def _draw_ball(img, depth, u, v, zc, r_px, colour=(60, 200, 210)):
    cv2.circle(img, (int(round(u)), int(round(v))), int(round(r_px)), colour, -1)
    cv2.circle(depth, (int(round(u)), int(round(v))), int(round(0.6 * r_px)), zc - 0.0335, -1)


def test_robust_synthetic_floor_and_wall():
    """A ball on the floor 1.2 m ahead with its mirror image below it, and a ball-sized yellow disc on the WALL (a
    ghost: its 3-D centre is 0.3 m above the floor): the robust detector takes the ball and its centre, and never the
    wall disc alone."""
    for roll in (0.0, math.radians(4.3)):
        p, h = math.radians(19.0), 0.175
        prm = dict(pitch_rad=p, cam_z=h, roll_rad=roll)
        img, depth = _floor_scene(p, h, roll)
        u, v, zc = _project([1.2, 0.1, 0.0335], p, h, roll)
        r_px = K[0] * 0.0335 / zc
        cv2.ellipse(img, (int(u), int(v + 1.7 * r_px)), (int(0.8 * r_px), int(0.7 * r_px)), 0, 0, 360, (55, 150, 160), -1)
        _draw_ball(img, depth, u, v, zc, r_px)
        d = detect(img, depth, K, prm)
        assert d is not None and math.hypot(d['u'] - u, d['v'] - v) < 2.5 and abs(d['r'] - r_px) < 2.5, (u, v, r_px, d)
        assert abs(d['height'] - 0.0335) < 0.02, d
        # the ghost: a disc of the right size for 1.6 m, 0.3 m up the wall; alone in view it must not be detected
        img2, depth2 = _floor_scene(p, h, roll)
        gu, gv, gz = _project([1.6, -0.3, 0.33], p, h, roll)
        _draw_ball(img2, depth2, gu, gv, gz, K[0] * 0.0335 / gz)
        assert detect(img2, depth2, K, prm) is None
        # both in view: the ball
        _draw_ball(img, depth, gu, gv, gz, K[0] * 0.0335 / gz)
        d = detect(img, depth, K, prm)
        assert d is not None and math.hypot(d['u'] - u, d['v'] - v) < 2.5, d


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


# The synthetic scenes below have a flat 1.5 m background (no floor geometry): 'core' only checks the ball's size
# against its depth.  The robust detector also checks the 3-D height: see test_robust_synthetic_floor_and_wall.
def test_reflection_tail_does_not_move_the_centre():
    img, depth = _scene((320, 200), 20, 0.95)
    d = detect(img, depth, K, dict(detector='core'))
    assert d is not None and abs(d['cy'] - 200) <= 2 and abs(d['r'] - 20) < 3
    old = detect(img, depth, K, dict(detector='blob'))
    assert old is None or old['cy'] > 205 or old['r'] > 25          # the old rule: enlarged / shifted down (or rejected)


def test_patch_of_the_wrong_size_for_its_depth_is_rejected():
    # a large yellowish patch on the floor 1.5 m away (radius 45 px; a ball there would be ~14 px) and a small far ball
    r_far = int(round(K[0] * 0.0335 / 2.4))
    img, depth = _scene((150, 120), r_far, 2.4 - 0.0335, patch=((450, 330), 45), tail=False)
    d = detect(img, depth, K, dict(detector='core'))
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
