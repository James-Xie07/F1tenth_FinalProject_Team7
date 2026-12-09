#!/usr/bin/env python3
"""Render a simulation run as a "football" GIF: the car is a striped number-10 player, obstacles are defenders, the
ball is a football, the target a goal, the track a mown pitch with white boards for walls. For presentations only;
the technical view is scripts/make_video.py.

    python3 scripts/make_football_video.py results/e36_full levineclosed_lap5x2_s7 ../videos/f1.gif --t0 3 --t1 22

Same inputs as make_video.py (traces/<name>.npz + scenarios/<name>.json). The camera turns with the track (ball
path direction, centred on the path), so the player runs to the right and weaves up and down past the defenders;
sprites stay upright and are drawn back-to-front. Car-obstacle contact (from the trace) shows "FOUL!". --car-image swaps the drawn player for any
PNG with transparency (e.g. a cut-out photo), feet at the bottom edge.
"""
import argparse
import json
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

from ball_dribble.obstacles import Obstacle  # noqa: E402
from ball_dribble.scenarios import Scenario, base_path, load_walls  # noqa: E402
import football_sprites as fs  # noqa: E402

GRASS = (np.array([58, 140, 62]), np.array([70, 158, 72]))
BOARD = np.array([245, 245, 245])
BOARD_EDGE = np.array([30, 60, 150])


def font(size):
    return fs._font(size)


def background(walls, x0, y0, x1, y1, res, stripe=2.0, seed=0):
    """World raster (row 0 = y1): mown grass stripes on free space, a white board with a blue edge along every wall,
    and "stands" (dark, with crowd speckle) on the rest of the occupied area."""
    from scipy.ndimage import distance_transform_edt
    gx = np.arange(x0, x1, res)
    gy = np.arange(y1, y0, -res)
    X, Y = np.meshgrid(gx, gy)
    occ = walls.dist(X.ravel(), Y.ravel()).reshape(X.shape) <= 0.6 * res
    depth = distance_transform_edt(occ) * res                   # how far inside the occupied area
    band = (np.floor((X + Y) / stripe).astype(int) % 2).astype(bool)
    img = np.where(band[..., None], GRASS[1], GRASS[0]).astype(np.uint8)
    rng = np.random.default_rng(seed)
    stands = np.full(X.shape + (3,), (38, 42, 58), np.uint8)
    blk = max(1, int(round(0.12 / res)))                       # crowd: one coloured dot per 12 cm cell
    ny, nx = -(-X.shape[0] // blk), -(-X.shape[1] // blk)
    cols = np.array([(38, 42, 58), (38, 42, 58), (96, 44, 50), (112, 114, 124), (70, 100, 130), (120, 106, 56)],
                    np.uint8)                                   # muted, so the pitch stays the focus
    cells = cols[rng.integers(0, len(cols), (ny, nx))]
    cells = np.repeat(np.repeat(cells, blk, 0), blk, 1)[:X.shape[0], :X.shape[1]]
    dot = (((np.arange(X.shape[0]) % blk) < blk * 0.5)[:, None] & ((np.arange(X.shape[1]) % blk) < blk * 0.5)[None, :])
    stands[dot] = cells[dot]
    img[occ] = stands[occ]
    img[occ & (depth <= 0.16)] = BOARD_EDGE
    img[occ & (depth <= 0.10)] = BOARD
    return Image.fromarray(img, 'RGB'), gx[0], gy[0]


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('scenario')
    ap.add_argument('out')
    ap.add_argument('--t0', type=float, default=0.0)
    ap.add_argument('--t1', type=float, default=None)
    ap.add_argument('--speedup', type=float, default=2.0)
    ap.add_argument('--fps', type=int, default=12)
    ap.add_argument('--size', default='720x405', help='output WxH [px]')
    ap.add_argument('--view', type=float, default=6.5, help='visible width [m]')
    ap.add_argument('--player', type=float, default=1.0, help='player height [m] (cartoon scale, not the car size)')
    ap.add_argument('--ball', type=float, default=0.26, help='drawn ball diameter [m]')
    ap.add_argument('--name', default='AnCARa Messi')
    ap.add_argument('--title', default='')
    ap.add_argument('--car-image', default=None, help='PNG with transparency to use instead of the drawn player')
    ap.add_argument('--colors', type=int, default=64)
    a = ap.parse_args(argv)

    tr = np.load(os.path.join(a.run_dir, 'traces', a.scenario + '.npz'), allow_pickle=True)
    with open(os.path.join(a.run_dir, 'scenarios', a.scenario + '.json')) as f:
        scn = Scenario.from_dict(json.load(f))
    walls = load_walls(scn.map)
    obstacles = [Obstacle.from_dict(o) for o in scn.obstacles]
    t = tr['t']
    t1 = t[-1] if a.t1 is None else min(a.t1, t[-1])
    frames = np.searchsorted(t, np.arange(a.t0, t1 + 1e-9, a.speedup / a.fps))
    frames = frames[frames < len(t)]
    W, H = (int(v) for v in a.size.split('x'))
    ppm = W / a.view                                         # pixels per metre on screen

    # background raster around the clip (rotating crop needs the diagonal as margin)
    res = 0.025
    xs, ys = tr['car_x'][frames], tr['car_y'][frames]  # camera stays within ~1 m of the car
    pad = math.hypot(W, H) / ppm
    bg, bx0, by1 = background(walls, xs.min() - pad, ys.min() - pad, xs.max() + pad, ys.max() + pad, res)

    # sprites, pre-scaled to screen pixels
    def scaled(im, height_m):
        h = max(2, int(round(height_m * ppm * im.height / fs.H)))
        return im.resize((max(2, int(round(im.width * h / im.height))), h), Image.LANCZOS)

    if a.car_image:
        src = Image.open(a.car_image).convert('RGBA')
        hh = max(2, int(round(a.player * ppm)))
        star = [src.resize((int(src.width * hh / src.height), hh), Image.LANCZOS)] * 2
    else:
        star = [scaled(fs.player('star', k, name=a.name), a.player) for k in (0, 1)]
    numbers = ['2', '3', '4', '5', '6', '8', '14', '15', '16', '21', '22', '23', '17', '19', '20', '11', '7', '9']
    opp = {}
    nb = max(2, int(round(a.ball * ppm)))
    balls = [fs.football(ang, 120).resize((nb, nb), Image.LANCZOS) for ang in range(0, 72, 6)]  # 5-fold symmetric
    goal_im = fs.goal()
    gw = int(2 * scn.target_radius * ppm) if scn.target_radius else int(0.8 * ppm)
    goal_im = goal_im.resize((max(4, gw), max(4, int(gw * goal_im.height / goal_im.width))), Image.LANCZOS)

    def opp_sprite(k, stride):
        key = (k % len(numbers), stride)
        if key not in opp:
            opp[key] = scaled(fs.player('opp', stride, number=numbers[key[0]]), a.player)
        return opp[key]

    f_hud, f_big = font(18), font(64)
    # camera: on the ball path at the car's arc length, turned with the path direction (averaged over +-1.5 m), so the
    # pitch stays level and the player weaves up and down past the defenders
    bp = base_path(scn.map)
    s_car, _ = bp.to_frenet(np.column_stack([tr['car_x'], tr['car_y']]))
    s_car = np.unwrap(s_car, period=bp.length)
    offs = np.linspace(-1.5, 1.5, 7)
    _, yw, _ = bp.at(s_car[:, None] + offs[None, :])
    cam = np.unwrap(np.arctan2(np.sin(yw).mean(1), np.cos(yw).mean(1)))
    cam_xy = bp.at(s_car)[0]
    dt = float(t[1] - t[0])
    ball_roll = np.r_[0.0, np.cumsum(np.hypot(np.diff(tr['ball_x']), np.diff(tr['ball_y'])))]
    car_dist = np.r_[0.0, np.cumsum(np.abs(tr['car_v'][1:]) * dt)]
    clear = tr['car_obs_clear'] if 'car_obs_clear' in tr.files else np.full(len(t), np.inf)

    out = []
    foul_until = -1.0
    for i in frames:
        cx, cy, th = cam_xy[i, 0], cam_xy[i, 1], cam[i]
        c, s = math.cos(th), math.sin(th)
        # screen anchor of the car's centre: left of middle, so more of the road ahead is visible
        ax_, ay_ = 0.36 * W, 0.62 * H

        def to_screen(x, y):
            dx, dy = x - cx, y - cy
            fwd, left = c * dx + s * dy, -s * dx + c * dy
            return ax_ + fwd * ppm, ay_ - left * ppm

        # crop: output pixel (u, v) -> world -> background pixel (affine)
        # world = car + R(th) [ (u-ax)/ppm, -(v-ay)/ppm ];  bg col = (x-bx0)/res, row = (by1-y)/res
        k = 1.0 / (ppm * res)
        A = c * k
        B = s * k
        D = -s * k
        E = c * k
        C = (cx - bx0) / res - A * ax_ - B * ay_
        F = (by1 - cy) / res - D * ax_ - E * ay_
        frame = bg.transform((W, H), Image.AFFINE, (A, B, C, D, E, F), resample=Image.BILINEAR).convert('RGBA')
        shadow = Image.new('RGBA', (W, H), (0, 0, 0, 0))
        sd = ImageDraw.Draw(shadow)

        items = []                                           # (feet y on screen, image, x, y)
        stride = int(car_dist[i] / 0.25) % 2 if abs(tr['car_v'][i]) > 0.05 else 0
        u, v = to_screen(tr['car_x'][i], tr['car_y'][i])
        im = star[stride]
        items.append((v, im, int(u - im.width / 2), int(v - im.height)))
        sd.ellipse([u - 0.30 * ppm, v - 0.07 * ppm, u + 0.30 * ppm, v + 0.07 * ppm], fill=(0, 0, 0, 70))
        bu, bv = to_screen(tr['ball_x'][i], tr['ball_y'][i])
        bim = balls[int(math.degrees(ball_roll[i] / (a.ball / 2)) / 6) % len(balls)]
        items.append((1e9, bim, int(bu - nb / 2), int(bv - nb)))          # ball always on top (readability)
        sd.ellipse([bu - 0.6 * nb, bv - 0.15 * nb, bu + 0.6 * nb, bv + 0.15 * nb], fill=(0, 0, 0, 70))
        for j, o in enumerate(obstacles):
            ox, oy = o.center(t[i])
            ou, ov = to_screen(ox, oy)
            if -2 * ppm < ou < W + 2 * ppm and -ppm < ov < H + 2 * ppm:
                st = int(t[i] * 3) % 2 if o.dynamic else 0
                im = opp_sprite(j, st)
                items.append((ov, im, int(ou - im.width / 2), int(ov - im.height)))
                sd.ellipse([ou - 0.30 * ppm, ov - 0.07 * ppm, ou + 0.30 * ppm, ov + 0.07 * ppm], fill=(0, 0, 0, 70))
        if scn.target_xy is not None:
            gu, gv = to_screen(*scn.target_xy)
            if -W < gu < 2 * W and -H < gv < 2 * H:
                items.append((gv - 0.5, goal_im, int(gu - goal_im.width / 2), int(gv - goal_im.height)))
        frame.alpha_composite(shadow)
        for _, im, x, y in sorted(items, key=lambda q: q[0]):
            frame.alpha_composite(im, (x, y)) if 0 <= x and 0 <= y and x + im.width <= W and y + im.height <= H \
                else _paste_clipped(frame, im, x, y)

        d = ImageDraw.Draw(frame)
        if clear[i] <= 0.0:
            foul_until = t[i] + 1.0
        if t[i] < foul_until:
            txt = 'FOUL!'
            tw = d.textlength(txt, font=f_big)
            d.text(((W - tw) / 2, H * 0.12), txt, font=f_big, fill=(255, 220, 40, 255), stroke_width=4,
                   stroke_fill=(150, 0, 0, 255))
        hud = '%s   %5.1f s   %.2f m/s   x%g' % (a.name, t[i], tr['car_v'][i], a.speedup)
        tw = d.textlength(hud, font=f_hud)
        d.rounded_rectangle([8, 8, 24 + tw, 38], 6, fill=(15, 20, 40, 200))
        d.text((16, 12), hud, font=f_hud, fill=(255, 255, 255, 255))
        if a.title:
            tw = d.textlength(a.title, font=f_hud)
            d.rounded_rectangle([(W - tw) / 2 - 10, H - 38, (W + tw) / 2 + 10, H - 8], 6, fill=(15, 20, 40, 200))
            d.text(((W - tw) / 2, H - 34), a.title, font=f_hud, fill=(255, 255, 255, 255))
        out.append(frame.convert('RGB'))

    # one shared palette from a few frames, plus fixed entries for the kit / skin / text colours (median cut alone
    # spends every entry on grass and crowd, and the small sprites come out grey)
    KEY = [(108, 172, 228), (88, 150, 205), (250, 250, 250), (20, 20, 20), (35, 70, 180), (30, 50, 140), (224, 172, 125),
           (190, 140, 100), (92, 58, 30), (240, 120, 30), (255, 220, 40), (150, 0, 0), (200, 160, 90), (120, 70, 35)]
    probe = Image.new('RGB', (W, H * 4))
    for n, k in enumerate(np.linspace(0, len(out) - 1, 4).astype(int)):
        probe.paste(out[k], (0, n * H))
    base = probe.quantize(colors=a.colors - len(KEY), method=Image.MEDIANCUT).getpalette()[:3 * (a.colors - len(KEY))]
    pal = Image.new('P', (1, 1))
    pal.putpalette(base + [c for rgb in KEY for c in rgb] + [0] * (768 - 3 * a.colors))
    q = [fr.quantize(palette=pal, dither=Image.NONE) for fr in out]
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    q[0].save(a.out, save_all=True, append_images=q[1:], duration=int(1000 / a.fps), loop=0, optimize=True)
    print('%s: %d frames, %.1f MB' % (a.out, len(q), os.path.getsize(a.out) / 1e6))


def _paste_clipped(frame, im, x, y):
    x0, y0 = max(0, -x), max(0, -y)
    x1, y1 = min(im.width, frame.width - x), min(im.height, frame.height - y)
    if x1 > x0 and y1 > y0:
        frame.alpha_composite(im.crop((x0, y0, x1, y1)), (x + x0, y + y0))


if __name__ == '__main__':
    main()
