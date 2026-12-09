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


def car_from_optical(pitch_rad, roll_rad=0.0):
    """Rotation optical frame (x right, y down, z forward) -> car frame (x forward, y left, z up): the camera pitched
    nose-down by pitch_rad and rolled by roll_rad about its forward axis (positive: the camera's left side up, i.e.
    the image's horizon runs down to the right).  fit_floor() measures both."""
    c, s = math.cos(pitch_rad), math.sin(pitch_rad)
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    body_from_optical = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)     # optical -> (forward, left, up)
    roll = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], float)
    tilt = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)                    # nose down by pitch
    return tilt @ roll @ body_from_optical


def camera_to_car(pt_optical, pitch_rad, mount, roll_rad=0.0):
    """Optical frame (x right, y down, z forward) -> car frame (x forward, y left, z up) at the rear axle."""
    return car_from_optical(pitch_rad, roll_rad) @ np.asarray(pt_optical, float) + np.asarray(mount, float)


def plane_depth(u, v, K, pitch_rad, cam_z, ball_radius, roll_rad=0.0):
    """Optical depth z of a ball resting on the floor seen at pixel (u, v) (the ray meets the plane of ball centres,
    height ball_radius), or None when the ray does not point down to it.  Pitch errors matter at long range: at 2 m
    one degree is ~15 % of the distance, so this is only used for a size check with a wide tolerance."""
    fx, fy, cx, cy = K
    d = camera_to_car([(u - cx) / fx, (v - cy) / fy, 1.0], pitch_rad, (0.0, 0.0, 0.0), roll_rad)  # direction per unit z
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
    if g('detector', 'robust') == 'robust':
        return detect_robust(bgr, depth_m, K, prm, prev=prm.get('prev'))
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


# ---------------------------------------------------------------------------------------------------------------------
# 'robust' detector (default since 2026-12-09, after the owner's cam_bags/cam_dbg* recordings and the second set of
# screenshots in "Ball Detection Issues").  What the 'core' detector got wrong on the real car, and the fix for each:
#   * ghost balls on the dark olive wall baseboard, door frames and the floor's mirror image of the wall: those surfaces
#     have the ball's hue and saturation but are DARK (V ~40-60; the ball is V >= 85 even in the dark spots).
#     -> colour gate with a real brightness floor (v_min 23 -> 70), and an ISOLATION test: a ball is a compact blob with
#     background around it; a disc inside a band (baseboard, door edge, kick plate) has ball-coloured pixels on two
#     sides of its ring.
#   * the pale (old) ball at 2-4 m dropped out of the mask: s_min 58 -> 40 (the grey floor stays out: S <= 25 and a
#     hue of ~80, outside the window).
#   * the circle covered only part of the ball: the inscribed circle shrinks when the seam, the print or a highlight
#     splits the mask, and when the scoop or the image border hides part of the ball.  -> holes are filled, then a
#     circle is fitted (RANSAC + least squares) to the part of the outline that borders KNOWN background.  Outline
#     next to the image border or next to bright, colourless pixels (the white scoop, the seam, floor highlights) is
#     ignored, so a partly hidden ball still gets its full circle.  A ball cut by the image border is now accepted when
#     at least half of it is visible (it was dropped).  A large blob that no circle fits is not a ball.
#   * geometry with the depth image: the radius must be the size a 6.7 cm ball has at that depth, and the 3-D centre
#     must lie at ball height above the floor (a blob on a wall or a mirror image in the floor is rejected).  This
#     needs the camera's true pitch / roll / height: fit_floor() measures them from the floor in the depth image (the
#     cam_dbg bags: pitch 15.5 deg, roll 4.3 deg, height 0.189 m, where 19 deg / 0 / 0.175 were configured).
# ---------------------------------------------------------------------------------------------------------------------


def make_masks_robust(bgr, prm):
    """-> (ball_mask uint8 0/255, unknown bool).
    Colour: y = b* - a* in CIE Lab (yellow minus red): a tennis ball is yellow-GREEN (a* < 0, b* >> 0); the floor's warm
    speckle, the olive baseboard, wooden doors and the red stripe are yellow-RED or grey.  On the cam_dbg bags y
    separates ball pixels from the scene far better than HSV saturation (at 0.5 % false positives: 96 % of the ball
    pixels vs 30 %), and it holds for the washed-out top of a pale ball under ceiling lights (HSV S ~30 there).
    Hysteresis: blobs of weak pixels (y >= col_weak, L >= l_min) are kept only if enough of their pixels are strong
    (y >= col_strong, L >= l_seed): the ball's pale edge stays attached, isolated floor speckle goes.
    unknown: bright, colourless pixels (the white scoop, the seam, highlights on the glossy floor) that may hide the
    ball's outline.  The ball must also have a* >= a_min (not saturated green)."""
    g = prm.get
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
    L = lab[:, :, 0]
    a = lab[:, :, 1].astype(np.int16) - 128
    b = lab[:, :, 2].astype(np.int16) - 128
    y = b - a
    # a* >= a_min: a tennis ball's a* is -18 .. +6 (cam_dbg bags); saturated green (a* < -35) is a drawn overlay
    # (Foxglove / debug circles in screenshots) or a green object, never the ball
    weak = ((y >= int(g('col_weak', 13))) & (L >= int(g('l_min', 50))) & (a >= int(g('a_min', -35)))).astype(np.uint8) * 255
    k = int(g('open_k', 3))
    if k > 1:
        weak = cv2.morphologyEx(weak, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    k = int(g('close_k', 5))
    if k > 1:
        weak = cv2.morphologyEx(weak, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    strong = (y >= int(g('col_strong', 20))) & (L >= int(g('l_seed', 70))) & (weak > 0)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(weak, connectivity=8)
    if n > 1:
        ns = np.bincount(labels[strong], minlength=n)
        keep = (ns >= np.maximum(3, float(g('seed_frac', 0.15)) * stats[:, cv2.CC_STAT_AREA]))
        keep[0] = False
        mask = (keep[labels]).astype(np.uint8) * 255
    else:
        mask = weak
    chroma = np.abs(a) + np.abs(b)
    unknown = (L >= int(g('occ_l_min', 160))) & (chroma <= int(g('occ_chroma_max', 16))) & (mask == 0)
    return mask, unknown


def _fit_circle_lsq(x, y):
    """Algebraic (Kasa) circle fit -> (cx, cy, r) or None."""
    A = np.column_stack([x, y, np.ones_like(x)])
    sol, *_ = np.linalg.lstsq(A, x * x + y * y, rcond=None)
    cx, cy = sol[0] / 2.0, sol[1] / 2.0
    r2 = sol[2] + cx * cx + cy * cy
    return (float(cx), float(cy), float(math.sqrt(r2))) if r2 > 0 else None


_RNG = np.random.default_rng(12345)


def _ransac_circle(px, py, r_lo, r_hi, tol, iters=96, core=None, r_pref=None):
    """Robust circle through outline points -> (cx, cy, r, inlier mask) or None.  Vectorised: all hypotheses (circles
    through 3 random points, closed form) are scored at once.  Deterministic (seeded by the point count).
    core: (u, v, r0) of the blob's inscribed circle; the ball's circle contains it, so a hypothesis whose centre is
    more than half a radius from it, or that is smaller than it, is not the ball (e.g. a circle through the ragged
    outline of a reflection attached to the ball).
    r_pref: the radius the depth says a ball has there; hypotheses are weighted by exp(-(ln(r / r_pref) / 0.15)^2)
    (the depth gives the radius to ~1 % on clean balls; this stops a larger circle through the clean half of the
    outline and the junction with a reflection from winning on inlier count)."""
    n = len(px)
    if n < 8:
        return None
    ijk = np.random.default_rng(n).integers(0, n, size=(iters, 3))
    x1, y1, x2, y2, x3, y3 = px[ijk[:, 0]], py[ijk[:, 0]], px[ijk[:, 1]], py[ijk[:, 1]], px[ijk[:, 2]], py[ijk[:, 2]]
    d = 2.0 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
    ok = np.abs(d) > 1e-6
    d = np.where(ok, d, 1.0)
    s1, s2, s3 = x1 * x1 + y1 * y1, x2 * x2 + y2 * y2, x3 * x3 + y3 * y3
    ux = (s1 * (y2 - y3) + s2 * (y3 - y1) + s3 * (y1 - y2)) / d
    uy = (s1 * (x3 - x2) + s2 * (x1 - x3) + s3 * (x2 - x1)) / d
    rr = np.hypot(x1 - ux, y1 - uy)
    ok &= (rr >= r_lo) & (rr <= r_hi)
    if core is not None:
        ok &= (np.hypot(ux - core[0], uy - core[1]) <= 0.5 * rr + 2.0) & (rr >= 0.8 * core[2])
    if not ok.any():
        return None
    ux, uy, rr = ux[ok], uy[ok], rr[ok]
    res = np.abs(np.hypot(px[None, :] - ux[:, None], py[None, :] - uy[:, None]) - rr[:, None])
    cnt = (res <= tol).sum(axis=1)
    wcnt = cnt * np.exp(-(np.log(rr / r_pref) / 0.15) ** 2) if r_pref else cnt
    b = int(np.argmax(wcnt))
    if cnt[b] < 6:
        return None
    c = (float(ux[b]), float(uy[b]), float(rr[b]))
    for _ in range(2):                                              # least-squares refinement on the inliers
        inl = np.abs(np.hypot(px - c[0], py - c[1]) - c[2]) <= tol
        if inl.sum() < 6:
            break
        c2 = _fit_circle_lsq(px[inl], py[inl])
        if c2 is None or not (r_lo <= c2[2] <= r_hi):
            break
        if core is not None and (math.hypot(c2[0] - core[0], c2[1] - core[1]) > 0.5 * c2[2] + 2.0 or c2[2] < 0.8 * core[2]):
            break
        c = c2
    inl = np.abs(np.hypot(px - c[0], py - c[1]) - c[2]) <= tol
    return c[0], c[1], c[2], inl


def _disc_stats(mask, unknown, cx, cy, r):
    """(visible fraction of the disc, ball fraction of its visible known part, ball fraction of the known ring
    1.15r+1 .. 1.7r+2 without its lower sector: the ball's mirror image on the glossy floor hangs below it)."""
    H, W = mask.shape
    r_out = 1.7 * r + 2.0
    Rr = int(math.ceil(r_out)) + 1
    x0, y0 = int(round(cx)) - Rr, int(round(cy)) - Rr
    yy, xx = np.mgrid[y0:y0 + 2 * Rr + 1, x0:x0 + 2 * Rr + 1]
    dx, dy = xx - cx, yy - cy
    d = np.hypot(dx, dy)
    inside = (xx >= 0) & (xx < W) & (yy >= 0) & (yy < H)
    xs, ys = np.clip(xx, 0, W - 1), np.clip(yy, 0, H - 1)
    m = (mask[ys, xs] > 0) & inside
    known = inside & (~unknown[ys, xs] | m)
    disc = d <= r
    lower = (dy > 0.5 * d)                                          # 30..150 deg below the centre
    ring = (d > r * 1.15 + 1.0) & (d <= r_out) & ~lower
    vis = float((disc & inside).sum()) / max(int(disc.sum()), 1)
    kd = disc & known
    fill = float((m & disc).sum()) / max(int(kd.sum()), 1)
    kr = ring & known
    ring_frac = float((m & ring).sum()) / int(kr.sum()) if kr.sum() >= 8 else 0.0
    return vis, fill, ring_frac


def _note(debug, cx, cy, r, why):
    if debug is not None:
        debug.append((round(float(cx), 1), round(float(cy), 1), round(float(r), 1), why))


def detect_robust(bgr, depth_m, K, prm, masks=None, prev=None, debug=None):
    """'robust' detector -> dict(cx, cy, r, z_surface, ratio, mode, score, height, ...) or None.
    prm (all optional): h_min h_max s_min v_min open_k close_k (colour mask), occ_v_min occ_s_max (occluders),
    pitch_rad roll_rad cam_z (camera pose relative to the floor), ball_radius, min_depth max_depth, rb_size_lo/hi
    (radius / depth-expected radius), rb_plane_lo/hi (same without depth, floor plane), rb_core_min_radius,
    height_tol height_tol_per_m, min_visible min_fill_r max_ring min_cover fit_min_radius.
    prev: (u, v, r) of the last published detection (a small bonus for continuity, never a requirement).
    debug: a list that receives (u, v, r, reason) for every rejected blob and every candidate."""
    g = prm.get
    mask, unknown = masks if masks is not None else make_masks_robust(bgr, prm)
    H, W = mask.shape
    R = float(g('ball_radius', 0.0335))
    pitch, roll, cam_z = float(g('pitch_rad', math.radians(19.0))), float(g('roll_rad', 0.0)), float(g('cam_z', 0.175))
    Rot = car_from_optical(pitch, roll)
    zmin, zmax = float(g('min_depth', 0.18)), float(g('max_depth', 4.0))
    htol0, htol1 = float(g('height_tol', 0.05)), float(g('height_tol_per_m', 0.03))

    def height_of(u, v, zc):
        if K is None:
            return math.nan
        return float(Rot[2] @ np.array([(u - K[2]) * zc / K[0], (v - K[3]) * zc / K[1], zc])) + cam_z

    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    cands = []
    for k in range(1, n):
        x, y, w, h, area = stats[k]
        if area < int(g('min_area_px', 12)):
            continue
        xa, ya, xb, yb = max(x - 2, 0), max(y - 2, 0), min(x + w + 2, W), min(y + h + 2, H)
        comp = (labels[ya:yb, xa:xb] == k).astype(np.uint8)
        cnts, _ = cv2.findContours(comp, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        filled = np.zeros_like(comp)
        cv2.drawContours(filled, cnts, -1, 1, -1)                    # holes (seam, print, highlight) filled
        dist = cv2.distanceTransform(filled, cv2.DIST_L2, 5)
        j = int(np.argmax(dist))
        r0 = float(dist.flat[j]) + 0.5
        c0x, c0y = xa + j % (xb - xa), ya + j // (xb - xa)
        if r0 < float(g('rb_core_min_radius', 2.5)):
            continue
        r_ext = 0.5 * max(w, h)
        # --- cheap geometric gates with the core: depth of the ball's own surface, expected size, height ----------
        z = None
        if depth_m is not None:
            z = surface_depth(depth_m[ya:yb, xa:xb], filled * 255, c0x - xa, c0y - ya, r0, zmin, zmax)
        r_exp = None
        if K is not None:
            if z is not None:
                r_exp = K[0] * R / (z + R)
                if r0 > 1.6 * r_exp or r_ext < 0.55 * r_exp:
                    _note(debug, c0x, c0y, r0, 'core size %.1f / extent %.1f vs ball %.1f px at z %.2f' % (r0, r_ext, r_exp, z))
                    continue
                hc = height_of(c0x, c0y, z + R)
                if abs(hc - R) > htol0 + htol1 * z + 0.5 * R:
                    _note(debug, c0x, c0y, r0, 'core height %.3f at z %.2f' % (hc, z))
                    continue
            else:
                zp = plane_depth(c0x, c0y, K, pitch, cam_z, R, roll)
                if zp is None or zp > float(g('plane_max', 8.0)):
                    _note(debug, c0x, c0y, r0, 'above the horizon')
                    continue
                r_exp_p = K[0] * R / zp
                if r0 > 2.5 * r_exp_p or r_ext < 0.4 * r_exp_p:
                    _note(debug, c0x, c0y, r0, 'core size %.1f vs ball %.1f px on the floor plane' % (r0, r_exp_p))
                    continue
        # --- circle fit to the outline that borders known background -----------------------------------------------
        pts = np.vstack([c.reshape(-1, 2) for c in cnts]).astype(np.float64)
        px, py = pts[:, 0] + xa, pts[:, 1] + ya
        vx, vy = px - c0x, py - c0y
        nv = np.maximum(np.hypot(vx, vy), 1e-6)
        ox = np.clip(np.round(px + 2.0 * vx / nv), 0, W - 1).astype(int)
        oy = np.clip(np.round(py + 2.0 * vy / nv), 0, H - 1).astype(int)
        good = ~((px <= 1) | (py <= 1) | (px >= W - 2) | (py >= H - 2)) & ~unknown[oy, ox]
        fitted, cover, fit = False, math.nan, None
        if r0 >= float(g('fit_min_radius', 5.0)) and good.sum() >= max(10, 0.25 * len(px)):
            if r_exp is not None:
                r_lo, r_hi = 0.7 * r_exp, 1.25 * r_exp
            else:
                r_lo, r_hi = 0.85 * r0, 2.6 * r0
            fit = _ransac_circle(px[good], py[good], max(r_lo, 0.8 * r0), r_hi, max(1.0, 0.06 * r0 + 0.5),
                                 core=(c0x, c0y, r0), r_pref=r_exp)
            if fit is not None:
                ang = np.degrees(np.arctan2(py[good][fit[3]] - fit[1], px[good][fit[3]] - fit[0]))
                cover = len(np.unique(np.floor(ang / 10.0))) / 36.0
                if cover < float(g('min_cover', 0.3)):
                    _note(debug, fit[0], fit[1], fit[2], 'outline covers only %.2f of the circle' % cover)
                    fit = None
            if fit is None and float(filled.sum()) > 2.5 * math.pi * r0 * r0:
                _note(debug, c0x, c0y, r0, 'no circle fits the outline of a large blob (area %d px, core r %.1f)'
                      % (int(filled.sum()), r0))
                continue
        # small blob, mostly hidden outline, or a compact blob whose outline is ragged: the core circle
        r_core = max(r0, min(math.sqrt(float(filled.sum()) / math.pi), 1.5 * r0))
        if r_exp is not None:                                       # the dim rim of the ball is often not in the mask
            r_core = max(r_core, min(r_exp, 1.35 * r_core))
        if fit is not None:
            cx, cy, r = fit[0], fit[1], fit[2]
            fitted = True
        else:
            cx, cy, r = float(c0x), float(c0y), r_core
        if not (0 <= cx < W and 0 <= cy < H):
            _note(debug, cx, cy, r, 'centre outside the image')
            continue
        vis, fill, ring = _disc_stats(mask, unknown, cx, cy, r)
        if fitted and fill < float(g('min_fill_r', 0.6)):
            # the fit took in the reflection below the ball (joined by a neck of mask; no depth to bound the radius):
            # the core circle instead
            _note(debug, cx, cy, r, 'fitted circle fill %.2f: core circle instead' % fill)
            cx, cy, r, fitted = float(c0x), float(c0y), max(r0, min(r_exp, 1.35 * r0)) if r_exp else r0, False
            vis, fill, ring = _disc_stats(mask, unknown, cx, cy, r)
        if vis < float(g('min_visible', 0.5)) or fill < float(g('min_fill_r', 0.6)) or ring > float(g('max_ring', 0.3)):
            _note(debug, cx, cy, r, 'visible %.2f fill %.2f ring %.2f' % (vis, fill, ring))
            continue
        # --- final size / height checks with the fitted circle ------------------------------------------------------
        ratio, height = math.nan, math.nan
        if K is not None:
            if z is not None:
                ratio = r / r_exp
                lo, hi = float(g('rb_size_lo', 0.7)), float(g('rb_size_hi', 1.45))
                height = height_of(cx, cy, z + R)
                if abs(height - R) > htol0 + htol1 * z:
                    _note(debug, cx, cy, r, 'height %.3f at z %.2f' % (height, z))
                    continue
            else:
                zp = plane_depth(cx, cy, K, pitch, cam_z, R, roll)
                if zp is None:
                    _note(debug, cx, cy, r, 'above the horizon')
                    continue
                ratio = r / (K[0] * R / zp)
                lo, hi = float(g('rb_plane_lo', 0.4)), float(g('rb_plane_hi', 2.5))
            if not (lo <= ratio <= hi):
                _note(debug, cx, cy, r, 'size ratio %.2f (z %s)' % (ratio, z))
                continue
        score = r * (math.exp(-2.0 * abs(math.log(ratio))) if math.isfinite(ratio) else 1.0)
        score *= (1.0 - ring) * min(1.0, fill / 0.85) * (1.0 if z is not None or K is None else 0.7)
        if prev is not None and math.hypot(cx - prev[0], cy - prev[1]) < 2.0 * max(prev[2], r) + 10:
            score *= 1.3
        _note(debug, cx, cy, r, 'CANDIDATE score %.2f fill %.2f ring %.2f cover %.2f ratio %.2f h %.3f z %s fitted %s'
              % (score, fill, ring, cover, ratio, height, z, fitted))
        cands.append(dict(cx=int(round(cx)), cy=int(round(cy)), r=float(r), z_surface=z, ratio=ratio, mode='robust',
                          score=score, height=height, fill=fill, ring=ring, vis=vis, cover=cover, fitted=fitted,
                          u=float(cx), v=float(cy)))
    if not cands:
        return None
    return max(cands, key=lambda c: c['score'])


def fit_floor(depth_m, K, bgr=None, row_from=0.55, step=4, max_range=2.0, iters=60, tol=0.012, rng=None):
    """Fit the floor plane in the lower part of an aligned depth image -> dict(pitch_deg, roll_deg, height, inliers,
    n) of the camera relative to the floor (the same convention as car_from_optical), or None.  Bright colourless
    pixels (the white scoop) are skipped when the colour image is given.  ~2 ms at the default subsampling."""
    rng = rng if rng is not None else _RNG
    H, W = depth_m.shape
    v0 = int(row_from * H)
    d = depth_m[v0::step, ::step]
    vv, uu = np.mgrid[v0:H:step, 0:W:step]
    sel = np.isfinite(d) & (d > 0.2) & (d < max_range)
    if bgr is not None:
        hsv = cv2.cvtColor(bgr[v0::step, ::step], cv2.COLOR_BGR2HSV)
        sel &= ~((hsv[:, :, 2] > 150) & (hsv[:, :, 1] < 45))
    if sel.sum() < 300:
        return None
    z = d[sel].astype(np.float64)
    P = np.column_stack([(uu[sel] - K[2]) * z / K[0], (vv[sel] - K[3]) * z / K[1], z])
    if len(P) > 3000:
        P = P[rng.choice(len(P), 3000, replace=False)]
    tri = rng.integers(0, len(P), size=(iters, 3))
    a, b, c = P[tri[:, 0]], P[tri[:, 1]], P[tri[:, 2]]
    nrm = np.cross(b - a, c - a)
    nn = np.linalg.norm(nrm, axis=1)
    okk = nn > 1e-9
    nrm, a = nrm[okk] / nn[okk, None], a[okk]
    if len(nrm) == 0:
        return None
    dist = np.abs(P @ nrm.T - np.sum(nrm * a, axis=1)[None, :])
    cnt = (dist < tol).sum(axis=0)
    bi = int(np.argmax(cnt))
    inl = dist[:, bi] < tol
    Q = P[inl]
    m = Q.mean(axis=0)
    _, _, vt = np.linalg.svd(Q - m, full_matrices=False)
    nvec = vt[2]
    if nvec[1] > 0:                                                 # the floor's up normal points to -y (image up)
        nvec = -nvec
    # up normal in the optical frame = (-sin(roll) cos(p), -cos(roll) cos(p), -sin(p))
    pitch = math.asin(max(-1.0, min(1.0, -nvec[2])))
    roll = math.atan2(-nvec[0], -nvec[1])
    return dict(pitch_deg=math.degrees(pitch), roll_deg=math.degrees(roll), height=float(abs(nvec @ m)),
                inliers=float(inl.mean()), n=int(len(P)))
