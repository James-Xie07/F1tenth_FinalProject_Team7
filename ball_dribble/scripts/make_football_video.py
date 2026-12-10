#!/usr/bin/env python3
"""Render a simulation run as a "football" GIF, top-down and to scale: the car wears a sky-blue/white striped number-10
livery (with its scoop and steered front wheels), every obstacle is a defender: a jersey in a team kit with a random
number, drawn inside the obstacle's exact footprint (shown as a tinted patch; moving ones leave a fading trail), the ball is a football, the track a mown pitch with white boards for walls, and the
area beyond the walls is a stadium crowd. For presentations; the technical view is scripts/make_video.py.

    python3 scripts/make_football_video.py results/e36_full levineclosed_lap5x2_s7 ../videos/46_x.gif --t0 3 --t1 22

Same inputs as make_video.py (traces/<name>.npz + scenarios/<name>.json). The camera sits on the ball path at the
car's arc length and turns with the path direction, so the car runs to the right and weaves past the defenders.
Every position, heading and steering angle comes from the trace. Car-obstacle contact in the trace shows "FOUL!".
--minimap adds the whole track (car, defenders) in a corner; "GOAL!" shows from the run's target_reached event; a goal (posts, crossbar, net) is drawn with its line at the near
edge of the target circle, so the ball crosses it as the run registers the reach.
Sizes are true except the ball, drawn --ball (default 0.09 m) across instead of 0.066 m so it stays visible.
"""
import argparse
import json
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

from ball_dribble.obstacles import Obstacle  # noqa: E402
from ball_dribble.physics import BODY_FRONT, BODY_REAR, HALF_WIDTH, car_to_world, make_scoop  # noqa: E402
from ball_dribble.scenarios import Scenario, base_path, load_walls  # noqa: E402
import football_sprites as fs  # noqa: E402

GRASS = (np.array([58, 140, 62]), np.array([70, 158, 72]))
BOARD = np.array([245, 245, 245])
BOARD_EDGE = np.array([30, 60, 150])
WHEELBASE = 0.33                     # the real car (physics.CarParams.wheelbase)
SS = 2                               # supersampling: draw at 2x, shrink at the end (smooth edges)


def background(walls, x0, y0, x1, y1, res, stripe=2.0, seed=0):
    """World raster (row 0 = y1): mown grass stripes on free space, a white board with a blue edge along every wall,
    and "stands" (dark, with a muted crowd) on the rest of the occupied area."""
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


# T-shirt outline in a [-1, 1] box: neck at +x, sleeves at the +x corners, hem at -x (scaled by an obstacle's hx, hy)
SHIRT = np.array([[1, 0.30], [1, 0.62], [0.50, 1.0], [0.20, 0.80], [0.36, 0.66], [-1, 0.66], [-1, -0.66], [0.36, -0.66],
                  [0.20, -0.80], [0.50, -1.0], [1, -0.62], [1, -0.30], [0.76, 0.0]], float)
NECK = np.array([[1, 0.30], [0.76, 0.0], [1, -0.30]], float)


def rect(x0, x1, y0, y1):
    return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('scenario')
    ap.add_argument('out')
    ap.add_argument('--t0', type=float, default=0.0)
    ap.add_argument('--t1', type=float, default=None)
    ap.add_argument('--speedup', type=float, default=2.0)
    ap.add_argument('--fps', type=int, default=10)
    ap.add_argument('--size', default='720x405', help='output WxH [px]')
    ap.add_argument('--view', type=float, default=4.4, help='visible width [m]')
    ap.add_argument('--ball', type=float, default=0.09, help='drawn ball diameter [m] (real 0.066)')
    ap.add_argument('--name', default='AnCARa Messi')
    ap.add_argument('--title', default='')
    ap.add_argument('--seed', type=int, default=7, help='defender kits and numbers')
    ap.add_argument('--colors', type=int, default=80)
    ap.add_argument('--goal-width', type=float, default=1.2, help='goal drawn at the target [m]; 0 = circle only')
    ap.add_argument('--minimap', action='store_true', help='inset with the whole track, the car and every defender')
    ap.add_argument('--hold', type=float, default=0.0, help='hold the last frame this long [s] before the GIF loops')
    ap.add_argument('--scoop', default='channel', help="pusher drawn: channel (simulator default) or notch (the real car's V notch, apex 0.50)")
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
    last = int(np.searchsorted(t, t1 - 1e-9))               # always end on the clip's last sample (e.g. the goal)
    if last < len(t) and frames[-1] != last:
        frames = np.r_[frames, last]
    W, H = (int(v) for v in a.size.split('x'))
    Wf, Hf = W * SS, H * SS
    ppm = Wf / a.view                                        # pixels per metre on the 2x canvas

    # background raster around the clip (the rotating crop needs the diagonal as margin)
    res = 0.02
    xs, ys = tr['car_x'][frames], tr['car_y'][frames]       # the camera stays within ~1 m of the car
    pad = math.hypot(W, H) * SS / ppm
    bg, bx0, by1 = background(walls, xs.min() - pad, ys.min() - pad, xs.max() + pad, ys.max() + pad, res)

    # defenders: a kit and a number each (never 10)
    rng = np.random.default_rng(a.seed)
    nums = rng.permutation([n for n in range(2, 30) if n != 10])
    kits = [fs.KITS[k] for k in rng.integers(0, len(fs.KITS), len(obstacles))]
    num_tiles = {}

    def num_tile(j, size_m):
        if j not in num_tiles:
            shirt, trim = kits[j]
            num_tiles[j] = fs.text_sprite(str(nums[j % len(nums)]), 0.75 * size_m * ppm, trim, shirt)
        return num_tiles[j]

    ten = fs.text_sprite('10', 0.15 * ppm, fs.INK, fs.WHITE)
    nb = max(2, int(round(a.ball * ppm)))
    balls = [fs.football(ang, 120).resize((nb, nb), Image.LANCZOS) for ang in range(0, 72, 6)]  # 5-fold symmetric
    f_hud, f_big, f_tag = fs.font(18 * SS), fs.font(64 * SS), fs.font(13 * SS)

    # car parts in the car frame (x forward from the rear axle, y left)
    shell_x0, shell_x1, shell_hw = BODY_REAR + 0.02, BODY_FRONT - 0.01, HALF_WIDTH - 0.045
    bands = np.linspace(-shell_hw, shell_hw, 6)             # 5 stripes along the car: sky, white, sky, white, sky
    stripes = [(rect(shell_x0, shell_x1, bands[k], bands[k + 1]), fs.SKY if k % 2 == 0 else fs.WHITE) for k in range(5)]
    collar = np.array([[shell_x1, 0.06], [shell_x1 - 0.07, 0.0], [shell_x1, -0.06]])    # jersey V-neck at the front
    wheel = rect(-0.05, 0.05, -0.022, 0.022)
    wheel_at = [(0.0, HALF_WIDTH - 0.025), (0.0, -HALF_WIDTH + 0.025), (WHEELBASE, HALF_WIDTH - 0.025),
                (WHEELBASE, -HALF_WIDTH + 0.025)]
    scoop = make_scoop(a.scoop, apex_x=0.50 if a.scoop == 'notch' else None)
    chassis = rect(BODY_REAR + 0.05, BODY_FRONT + 0.02, -0.08, 0.08)      # dark plate between body and scoop

    # camera: on the ball path at the car's arc length, turned with the path direction (averaged over +-1.5 m)
    bp = base_path(scn.map)
    s_car, _ = bp.to_frenet(np.column_stack([tr['car_x'], tr['car_y']]))
    s_car = np.unwrap(s_car, period=bp.length)
    offs = np.linspace(-1.5, 1.5, 7)
    _, yw, _ = bp.at(s_car[:, None] + offs[None, :])
    cam = np.unwrap(np.arctan2(np.sin(yw).mean(1), np.cos(yw).mean(1)))
    cam_xy = bp.at(s_car)[0]
    ball_roll = np.r_[0.0, np.cumsum(np.hypot(np.diff(tr['ball_x']), np.diff(tr['ball_y'])))]
    clear = tr['car_obs_clear'] if 'car_obs_clear' in tr.files else np.full(len(t), np.inf)
    steer = tr['steer'] if 'steer' in tr.files else np.zeros(len(t))
    sh_off = np.array([0.035, 0.045]) * ppm                 # shadow offset on screen (light from the top left)

    # minimap: the ball path (north up) on a dark panel in the top-right corner; markers drawn per frame
    mini = None
    if a.minimap:
        lo, hi = bp.xy.min(0), bp.xy.max(0)
        mw = int(0.30 * Wf)
        msc = (mw - 16 * SS) / max(hi[0] - lo[0], 1e-6)
        mh = int((hi[1] - lo[1]) * msc + 16 * SS)
        if mh > 0.45 * Hf:                                   # tall tracks: fit the height instead
            mh = int(0.45 * Hf)
            msc = (mh - 16 * SS) / max(hi[1] - lo[1], 1e-6)
            mw = int((hi[0] - lo[0]) * msc + 16 * SS)
        mx0, my0 = Wf - mw - 8 * SS, 8 * SS

        def M(p):
            p = np.atleast_2d(p)
            return list(zip(mx0 + 8 * SS + (p[:, 0] - lo[0]) * msc, my0 + mh - 8 * SS - (p[:, 1] - lo[1]) * msc))
        mini = Image.new('RGBA', (Wf, Hf), (0, 0, 0, 0))
        md = ImageDraw.Draw(mini)
        md.rounded_rectangle([mx0, my0, mx0 + mw, my0 + mh], 8 * SS, fill=(15, 20, 40, 200))
        loop = np.vstack([bp.xy, bp.xy[:1]])
        md.line(M(loop), fill=(70, 158, 72, 255), width=7 * SS, joint='curve')
        md.line(M(loop), fill=(235, 235, 235, 255), width=SS, joint='curve')
        if scn.target_xy is not None:
            gu, gv = M(np.array(scn.target_xy))[0]
            md.rectangle([gu - 2 * SS, gv - 5 * SS, gu + 2 * SS, gv + 5 * SS], fill=(255, 255, 255, 255))

    # goal at the target: goal line across the path at the near edge of the target circle (the ball is in the circle,
    # i.e. "reached", as it crosses it), net covering the circle, mouth facing the approaching car
    goal = None
    if scn.target_xy is not None and a.goal_width > 0:
        r = scn.target_radius or 0.3
        s_t = float(bp.to_frenet(np.array(scn.target_xy, float))[0][0])
        gp, gyaw, _ = bp.at(s_t - r)
        gpose = (float(gp[0]), float(gp[1]), float(gyaw))
        hw, dep = a.goal_width / 2, 2 * r + 0.05
        net = [np.array([[x, -hw], [x, hw]]) for x in np.arange(0.1, dep, 0.1)] + \
              [np.array([[0, y], [dep, y]]) for y in np.arange(-hw + 0.1, hw, 0.1)]
        goal = dict(box=car_to_world(gpose, rect(0, dep, -hw, hw)),
                    net=[car_to_world(gpose, n_) for n_ in net],
                    frame=car_to_world(gpose, np.array([[0, -hw], [dep, -hw], [dep, hw], [0, hw]])),
                    bar=car_to_world(gpose, np.array([[0, -hw], [0, hw]])),
                    posts=car_to_world(gpose, np.array([[0, -hw], [0, hw]])))

    reach_t = None                                           # "GOAL!" from the episode's target_reached event
    ev = json.loads(str(tr['events'].item())) if 'events' in tr.files else []     # stored as one JSON string
    for e in ev:
        if e.get('kind') == 'target_reached':
            reach_t = float(e['t'])
    out = []
    foul_until = -1.0
    for i in frames:
        cx, cy, th = cam_xy[i, 0], cam_xy[i, 1], cam[i]
        c, s = math.cos(th), math.sin(th)
        ax_, ay_ = 0.36 * Wf, 0.55 * Hf                     # screen anchor of the camera point

        def S(pts):
            """World points -> screen pixel tuples."""
            p = np.atleast_2d(pts)
            dx, dy = p[:, 0] - cx, p[:, 1] - cy
            return list(zip(ax_ + (c * dx + s * dy) * ppm, ay_ - (-s * dx + c * dy) * ppm))

        k = 1.0 / (ppm * res)                                # output pixel -> background pixel (affine)
        A, B, D, E = c * k, s * k, -s * k, c * k
        C = (cx - bx0) / res - A * ax_ - B * ay_
        F = (by1 - cy) / res - D * ax_ - E * ay_
        frame = bg.transform((Wf, Hf), Image.AFFINE, (A, B, C, D, E, F), resample=Image.BILINEAR).convert('RGBA')

        pose = (tr['car_x'][i], tr['car_y'][i], tr['car_yaw'][i])
        rot = math.degrees(pose[2] - th)                     # car heading on screen (CCW)
        if scn.target_xy is not None:
            tx, ty = scn.target_xy
            r = scn.target_radius or 0.3
            ring = np.column_stack([tx + r * np.cos(np.linspace(0, 2 * np.pi, 40)),
                                    ty + r * np.sin(np.linspace(0, 2 * np.pi, 40))])
            ImageDraw.Draw(frame).line(S(ring), fill=(255, 255, 255, 200), width=2 * SS)
            if goal is not None:                             # goal (top-down): net, side/back frame, crossbar, posts
                gl = Image.new('RGBA', (Wf, Hf), (0, 0, 0, 0))
                gd = ImageDraw.Draw(gl)
                gd.polygon([(x + sh_off[0], y + sh_off[1]) for x, y in S(goal['box'])], fill=(0, 0, 0, 60))
                gd.polygon(S(goal['box']), fill=(255, 255, 255, 55))
                for seg in goal['net']:
                    gd.line(S(seg), fill=(255, 255, 255, 120), width=SS)
                gd.line(S(goal['frame']), fill=(235, 235, 235, 255), width=3 * SS, joint='curve')
                gd.line(S(goal['bar']), fill=(255, 255, 255, 255), width=6 * SS)
                for px, py in S(goal['posts']):
                    rp = 0.045 * ppm
                    gd.ellipse([px - rp, py - rp, px + rp, py + rp], fill=(255, 255, 255, 255), outline=fs.INK + (255,),
                               width=SS)
                frame.alpha_composite(gl)

        visible = []
        for j, o in enumerate(obstacles):
            u, v = S(o.center(t[i]))[0]
            if -0.6 * ppm < u < Wf + 0.6 * ppm and -0.6 * ppm < v < Hf + 0.6 * ppm:
                visible.append((j, o, (u, v)))

        # shadows (one blurred layer)
        shadow = Image.new('RGBA', (Wf, Hf), (0, 0, 0, 0))
        sd = ImageDraw.Draw(shadow)

        def shade(poly):
            sd.polygon([(x + sh_off[0], y + sh_off[1]) for x, y in poly], fill=(0, 0, 0, 95))
        for j, o, _ in visible:
            shade(S(o.corners(t[i])[:-1] if o.kind == 'box' else o.corners(t[i])))
        shade(S(car_to_world(pose, rect(BODY_REAR, BODY_FRONT, -HALF_WIDTH, HALF_WIDTH))))
        frame.alpha_composite(shadow.filter(ImageFilter.GaussianBlur(3 * SS)))
        d = ImageDraw.Draw(frame)

        # moving defenders: a fading trail of where they were over the last second
        for j, o, _ in visible:
            if o.dynamic:
                trail = S(np.array([o.center(t[i] - dt_) for dt_ in np.linspace(1.0, 0.0, 9)]))
                for n in range(len(trail) - 1):
                    d.line([trail[n], trail[n + 1]], fill=(255, 255, 255, 40 + 20 * n), width=int((2 + n) * SS))
        # defenders: the true footprint as a tinted patch with a trim outline, a jersey filling it, upright number
        tint = Image.new('RGBA', (Wf, Hf), (0, 0, 0, 0))
        td = ImageDraw.Draw(tint)
        for j, o, _ in visible:
            shirt, trim = kits[j]
            td.polygon(S(o.corners(t[i])), fill=shirt + (90,), outline=trim + (200,), width=SS)
        frame.alpha_composite(tint)
        d = ImageDraw.Draw(frame)
        for j, o, (u, v) in visible:                         # upright shirt (neck up), inside the footprint
            shirt, trim = kits[j]
            h = (0.85 * min(o.hx, o.hy) if o.kind == 'box' else 0.80 * o.radius) * ppm
            d.polygon([(u + b * h, v - aa * h) for aa, b in SHIRT], fill=shirt + (255,), outline=fs.INK + (255,),
                      width=SS)
            d.line([(u + b * h, v - aa * h) for aa, b in NECK], fill=trim + (255,), width=2 * SS)
            tile = num_tile(j, h / ppm)
            x0, y0 = int(u - tile.width / 2), int(v - 0.15 * h - tile.height / 2)
            if 0 <= x0 and x0 + tile.width < Wf and 0 <= y0 and y0 + tile.height < Hf:
                frame.alpha_composite(tile, (x0, y0))

        # the car: chassis, wheels (front ones steered), striped shell, V-neck, outline, "10", scoop
        d.polygon(S(car_to_world(pose, chassis)), fill=(45, 45, 50, 255))
        for n, (wx, wy) in enumerate(wheel_at):
            dl = steer[i] if wx > 0 else 0.0
            w = wheel @ np.array([[math.cos(dl), math.sin(dl)], [-math.sin(dl), math.cos(dl)]]) + [wx, wy]
            d.polygon(S(car_to_world(pose, w)), fill=(15, 15, 15, 255))
        for poly, col in stripes:
            d.polygon(S(car_to_world(pose, poly)), fill=col + (255,))
        d.line(S(car_to_world(pose, collar)), fill=fs.SKY + (255,), width=3 * SS)
        d.polygon(S(car_to_world(pose, rect(shell_x0, shell_x1, -shell_hw, shell_hw))), outline=fs.INK + (255,),
                  width=2 * SS)
        cu, cv = S(car_to_world(pose, np.array([[0.5 * (shell_x0 + shell_x1) - 0.03, 0.0]])))[0]
        tt = ten.rotate(rot, expand=True, resample=Image.BICUBIC)
        frame.alpha_composite(tt, (int(cu - tt.width / 2), int(cv - tt.height / 2)))
        d = ImageDraw.Draw(frame)
        d.line(S(car_to_world(pose, scoop)), fill=(40, 40, 45, 255), width=4 * SS, joint='curve')

        # ball (rolls as it moves) and its shadow
        bu, bv = S(np.array([[tr['ball_x'][i], tr['ball_y'][i]]]))[0]
        d.ellipse([bu - nb / 2 + 2 * SS, bv - nb / 2 + 3 * SS, bu + nb / 2 + 2 * SS, bv + nb / 2 + 3 * SS],
                  fill=(0, 0, 0, 90))
        bim = balls[int(math.degrees(ball_roll[i] / (a.ball / 2)) / 6) % len(balls)]
        frame.alpha_composite(bim, (int(bu - nb / 2), int(bv - nb / 2)))

        # name tag above the car (upright)
        d = ImageDraw.Draw(frame)
        mid = car_to_world(pose, np.array([[0.5 * (BODY_REAR + BODY_FRONT), 0.0]]))
        tu, tv = S(mid)[0]
        tv -= 0.36 * ppm
        tw = d.textlength(a.name, font=f_tag)
        d.rounded_rectangle([tu - tw / 2 - 6 * SS, tv - 10 * SS, tu + tw / 2 + 6 * SS, tv + 9 * SS], 5 * SS,
                            fill=(15, 20, 40, 190))
        d.text((tu - tw / 2, tv - 8 * SS), a.name, font=f_tag, fill=(255, 255, 255, 255))

        if clear[i] <= 0.0:
            foul_until = t[i] + 1.0
        if t[i] < foul_until:
            tw = d.textlength('FOUL!', font=f_big)
            d.text(((Wf - tw) / 2, Hf * 0.10), 'FOUL!', font=f_big, fill=(255, 220, 40, 255), stroke_width=4 * SS,
                   stroke_fill=(150, 0, 0, 255))
        if mini is not None:
            frame.alpha_composite(mini)
            d = ImageDraw.Draw(frame)
            for j, o in enumerate(obstacles):
                mu, mv = M(np.array(o.center(t[i])))[0]
                d.ellipse([mu - 2 * SS, mv - 2 * SS, mu + 2 * SS, mv + 2 * SS], fill=kits[j][0] + (255,))
            mu, mv = M(np.array([tr['car_x'][i], tr['car_y'][i]]))[0]
            d.ellipse([mu - 5 * SS, mv - 5 * SS, mu + 5 * SS, mv + 5 * SS], fill=fs.SKY + (255,), outline=fs.WHITE + (255,),
                      width=2 * SS)
        if reach_t is not None and t[i] >= reach_t - 1.01 * (t[1] - t[0]):     # the trace is sampled every dt
            tw = d.textlength('GOAL!', font=f_big)
            d.text(((Wf - tw) / 2, Hf * 0.11), 'GOAL!', font=f_big, fill=(255, 255, 255, 255), stroke_width=4 * SS,
                   stroke_fill=fs.SKY)
        hud = '%s   %5.1f s   %.2f m/s   x%g' % (a.name, t[i], tr['car_v'][i], a.speedup)
        tw = d.textlength(hud, font=f_hud)
        d.rounded_rectangle([8 * SS, 8 * SS, 24 * SS + tw, 38 * SS], 6 * SS, fill=(15, 20, 40, 200))
        d.text((16 * SS, 12 * SS), hud, font=f_hud, fill=(255, 255, 255, 255))
        if a.title:
            tw = d.textlength(a.title, font=f_hud)
            d.rounded_rectangle([(Wf - tw) / 2 - 10 * SS, Hf - 38 * SS, (Wf + tw) / 2 + 10 * SS, Hf - 8 * SS], 6 * SS,
                                fill=(15, 20, 40, 200))
            d.text(((Wf - tw) / 2, Hf - 34 * SS), a.title, font=f_hud, fill=(255, 255, 255, 255))
        out.append(frame.convert('RGB').resize((W, H), Image.LANCZOS))

    # one shared palette from a few frames, plus fixed entries for the livery / kit / text colours (median cut alone
    # spends every entry on grass and crowd, and small coloured parts come out grey)
    KEY = [fs.SKY, fs.WHITE, fs.INK, (15, 15, 15), (45, 45, 50), (255, 220, 40), (150, 0, 0)] + \
        sorted({k for kit in fs.KITS for k in kit})
    probe = Image.new('RGB', (W, H * 4))
    for n, k in enumerate(np.linspace(0, len(out) - 1, 4).astype(int)):
        probe.paste(out[k], (0, n * H))
    nbase = a.colors - len(KEY)
    base = probe.quantize(colors=nbase, method=Image.MEDIANCUT).getpalette()[:3 * nbase]
    pal = Image.new('P', (1, 1))
    pal.putpalette(base + [v for rgb in KEY for v in rgb] + [0] * (768 - 3 * a.colors))
    q = [fr.quantize(palette=pal, dither=Image.NONE) for fr in out]
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    durs = [int(1000 / a.fps)] * len(q)
    durs[-1] += int(1000 * a.hold)
    q[0].save(a.out, save_all=True, append_images=q[1:], duration=durs, loop=0, optimize=True)
    print('%s: %d frames, %.1f MB' % (a.out, len(q), os.path.getsize(a.out) / 1e6))


if __name__ == '__main__':
    main()
