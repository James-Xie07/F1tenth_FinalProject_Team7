"""Ball detection in a colour (+ aligned depth) image, ROS-free (used by ball_detector_node.py and
scripts/ball_detect_tune.py; tested in test/test_ball_vision.py).

Two detectors:
  * 'blob' (the team's original rule, ball_detection_speed_v2.py): HSV threshold, the LARGEST compact blob (area, fill
    ratio, aspect, not cut by the border).
  * 'core' (default since 2026-12-02, after the owner's real-car screenshots): the same HSV mask, then for every blob
    its INSCRIBED circle (peak of the distance transform).  On the glossy Levine floor the ball's mirror image hangs
    under the ball in the mask: the blob is a ball plus a tail, its enclosing circle is too large and too low (the
    ball position is off) and the aspect check often rejects it.  The inscribed circle is the round core: centre and
    radius of the ball itself.  Floor speckle that passes the colour threshold is thin and gives a small inscribed
    circle.  A candidate must also have the size a 6.7 cm ball has at its distance: the expected radius comes from the
    depth (fx * R / z) or, without a valid depth, from the ground plane (the ball lies on the floor: the pixel row
    gives its distance from the camera mount).  The candidate with the largest core that passes wins.
"""
import math

import cv2
import numpy as np


def make_mask(bgr, h_min, h_max, s_min, v_min, open_k=5, close_k=5):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array([min(h_min, h_max), s_min, v_min], np.uint8),
                       np.array([max(h_min, h_max), 255, 255], np.uint8))
    if open_k > 1:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_k, open_k)))
    if close_k > 1:
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_k, close_k)))
    return mask


def find_ball(mask, min_area=150.0, min_radius=7.0, min_fill=0.35, min_aspect=0.60, max_aspect=1.60):
    """Original rule: largest compact blob -> (cx, cy, radius_px) or None."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best, best_area = None, 0.0
    h_img, w_img = mask.shape
    for c in contours:
        area = float(cv2.contourArea(c))
        if area < min_area:
            continue
        x, y, w, h = cv2.boundingRect(c)
        if not (min_aspect <= w / float(max(h, 1)) <= max_aspect):
            continue
        (cx, cy), r = cv2.minEnclosingCircle(c)
        if r < min_radius or area / max(math.pi * r * r, 1.0) < min_fill:
            continue
        if x <= 1 or y <= 1 or x + w >= w_img - 1 or y + h >= h_img - 1:       # cut by the image border
            continue
        if area > best_area:
            best_area, best = area, (int(round(cx)), int(round(cy)), float(r))
    return best


def surface_depth(depth_m, mask, cx, cy, radius_px, min_depth, max_depth):
    """Median depth of the central part of the coloured ball [m], or None when it is not trustworthy."""
    h, w = depth_m.shape
    r = max(3, int(round(radius_px * 0.40)))
    x0, x1, y0, y1 = max(cx - r, 0), min(cx + r + 1, w), max(cy - r, 0), min(cy + r + 1, h)
    if x1 <= x0 or y1 <= y0:
        return None
    yy, xx = np.ogrid[y0:y1, x0:x1]
    patch = depth_m[y0:y1, x0:x1]
    ok = (((xx - cx) ** 2 + (yy - cy) ** 2) <= r * r) & (mask[y0:y1, x0:x1] > 0) & np.isfinite(patch) \
        & (patch >= min_depth) & (patch <= max_depth)
    d = patch[ok]
    if d.size < 6:
        return None
    med = float(np.median(d))
    good = d[np.abs(d - med) < 0.10]
    if good.size < max(6, int(0.6 * d.size)):
        return None
    return float(np.median(good))


def camera_to_car(pt_optical, pitch_rad, mount):
    """Optical frame (x right, y down, z forward) -> car frame (x forward, y left, z up) at the rear axle."""
    c, s = math.cos(pitch_rad), math.sin(pitch_rad)
    body_from_optical = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)     # optical -> (forward, left, up)
    tilt = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)                    # nose down by pitch
    return tilt @ body_from_optical @ np.asarray(pt_optical, float) + np.asarray(mount, float)


def plane_depth(u, v, K, pitch_rad, cam_z, ball_radius):
    """Optical depth z of a ball resting on the floor seen at pixel (u, v) (the ray meets the plane of ball centres,
    height ball_radius), or None when the ray does not point down to it.  Pitch errors matter at long range: at 2 m
    one degree is ~15 % of the distance, so this is only used for a size check with a wide tolerance."""
    fx, fy, cx, cy = K
    d = camera_to_car([(u - cx) / fx, (v - cy) / fy, 1.0], pitch_rad, (0.0, 0.0, 0.0))     # direction per unit z
    dz = ball_radius - cam_z
    if d[2] >= -1e-6:
        return None
    t = dz / d[2]
    return float(t) if t > 0 else None


def detect(bgr, depth_m, K, prm, mask=None):
    """One image -> dict(cx, cy, r, z_surface, ratio, mode, score) or None.
    prm: dict with h_min h_max s_min v_min, detector ('core' / 'blob'), the blob rule's min_area min_radius min_fill
    min_aspect max_aspect, core_min_radius, core_min_fill, size_ratio_lo/hi, plane_ratio_lo/hi, ball_radius,
    min_depth, max_depth, cam_z, pitch_rad (for the plane check; K = (fx, fy, cx, cy) or None)."""
    g = prm.get
    if mask is None:
        mask = make_mask(bgr, int(g('h_min', 20)), int(g('h_max', 48)), int(g('s_min', 58)), int(g('v_min', 23)),
                         int(g('open_k', 3 if g('detector', 'core') == 'core' else 5)), int(g('close_k', 5)))
    R = float(g('ball_radius', 0.0335))
    if g('detector', 'core') == 'blob':
        det = find_ball(mask, float(g('min_area', 150.0)), float(g('min_radius', 7.0)), float(g('min_fill', 0.35)),
                        float(g('min_aspect', 0.6)), float(g('max_aspect', 1.6)))
        if det is None:
            return None
        cx, cy, r = det
        z = surface_depth(depth_m, mask, cx, cy, r, float(g('min_depth', 0.18)), float(g('max_depth', 4.0))) \
            if depth_m is not None else None
        return dict(cx=cx, cy=cy, r=r, z_surface=z, ratio=math.nan, mode='blob')
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if n <= 1:
        return None
    dist = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    h_img, w_img = mask.shape
    best = None
    for k in range(1, n):
        x, y, w, h, area = stats[k]
        if area < 12:
            continue
        sub = dist[y:y + h, x:x + w] * (labels[y:y + h, x:x + w] == k)
        j = int(np.argmax(sub))
        r_in = float(sub.flat[j])
        if r_in < float(g('core_min_radius', 3.0)):
            continue
        cy, cx = y + j // w, x + j % w
        r = r_in + 0.5                                           # distance transform: centre pixel to the edge
        # the disc of the inscribed circle must be filled (the distance transform is approximate on small blobs)
        rr = int(math.ceil(r))
        y0, y1, x0, x1 = max(cy - rr, 0), min(cy + rr + 1, h_img), max(cx - rr, 0), min(cx + rr + 1, w_img)
        yy, xx = np.ogrid[y0:y1, x0:x1]
        disc = ((xx - cx) ** 2 + (yy - cy) ** 2) <= r ** 2
        fill = float(np.count_nonzero(mask[y0:y1, x0:x1][disc])) / max(int(np.count_nonzero(disc)), 1)
        if fill < float(g('core_min_fill', 0.75)):
            continue
        m = 0.25 * r + 1.0                                       # cut by (or touching) the image border
        if cx - r < m or cy - r < m or cx + r > w_img - 1 - m or cy + r > h_img - 1 - m:
            continue
        z = surface_depth(depth_m, mask, cx, cy, r, float(g('min_depth', 0.18)), float(g('max_depth', 4.0))) \
            if depth_m is not None else None
        ratio = math.nan
        if K is not None:
            if z is not None:
                r_exp = K[0] * R / (z + R)
                lo, hi = float(g('size_ratio_lo', 0.6)), float(g('size_ratio_hi', 1.5))
            else:
                zp = plane_depth(cx, cy, K, float(g('pitch_rad', math.radians(19.0))), float(g('cam_z', 0.175)), R)
                if zp is None or zp > float(g('plane_max', 8.0)):
                    continue                                     # at / above the horizon: not a ball on the floor
                r_exp = K[0] * R / zp
                lo, hi = float(g('plane_ratio_lo', 0.5)), float(g('plane_ratio_hi', 2.0))
            if r_exp:
                ratio = r / r_exp
                if not (lo <= ratio <= hi):
                    continue
        # largest core, discounted by how far its size is from the size a ball has there
        score = r * (math.exp(-2.0 * abs(math.log(ratio))) if math.isfinite(ratio) else 1.0)
        if best is None or score > best['score']:
            best = dict(cx=int(cx), cy=int(cy), r=float(r), z_surface=z, ratio=ratio, mode='core', score=score)
    return best


def pitch_from_ball(pt_optical, cam_z, ball_radius):
    """Camera pitch [rad] that puts a detected ball centre (optical frame) at its true height ball_radius above the
    floor.  The detector publishes the ball height (z); a reported z far from the ball radius means the configured
    cam_pitch_deg (or cam_z) is off: one degree moves the height by ~1.7 cm per metre of distance.  Solves
    -sin(p) zo + cos(p) (-yo) = R - cam_z."""
    A, B, C = -float(pt_optical[1]), float(pt_optical[2]), ball_radius - cam_z
    rho = math.hypot(A, B)
    if rho < 1e-6 or abs(C) > rho:
        return None
    return math.acos(C / rho) - math.atan2(B, A)
