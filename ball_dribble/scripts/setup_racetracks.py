#!/usr/bin/env python3
"""Simulation tracks from f1tenth_racetracks-main (1:10 F1 / DTM circuits, 2.2 m wide; owner, 2026-12-04: "a bunch of
maps that you can use to run the sims").  SIMULATION ONLY: the real car runs on the Levine map.

For each track: maps/rt_<name>.png/.yaml (only the track corridor is free: the source maps also mark the area outside
the track as free) and paths/rt_<name>.csv (the given centre line, resampled every 0.1 m with a periodic smoothing
spline; columns x, y, yaw, curvature, wall_distance like the other paths; where the centre line curves more than
--kcap, the most centred path within the corridor that respects it).  scenarios.MAPS registers them as
'rt<name>' (lower case, no spaces), so `benchmark --scenarios rtmonza_lap0x0_s0 rtspa_lap6x2d3_s0 ...` works.

    python3 scripts/setup_racetracks.py [--src ~/F1Tenth-Race-Optimization/racetracks] [--only Monza Spa]

The sources now live in the separate F1Tenth-Race-Optimization repo (folder racetracks/); clone it to ~ or pass --src.
The converted maps and paths are committed here, so this is needed only to regenerate them.
"""
import argparse
import glob
import os
import pathlib
import sys

import numpy as np
import yaml
from PIL import Image
from scipy import interpolate
from scipy import ndimage as ndi

HERE = pathlib.Path(__file__).resolve().parent
PKG = HERE.parent
sys.path.insert(0, str(PKG))
sys.path.insert(0, str(HERE))


def map_name(track):
    return 'rt' + track.lower().replace(' ', '')


def resample(xy, step=0.1, smooth=0.5):
    """Closed curve -> points every `step` m (periodic smoothing spline), yaw, curvature."""
    d = np.hypot(*np.diff(np.r_[xy, xy[:1]], axis=0).T)
    keep = np.r_[True, d[:-1] > 1e-6]
    xy = xy[keep]
    tck, _ = interpolate.splprep([xy[:, 0], xy[:, 1]], s=smooth * len(xy) * 1e-3, per=1)
    u = np.linspace(0, 1, 20 * len(xy), endpoint=False)
    p = np.array(interpolate.splev(u, tck)).T
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(np.r_[p, p[:1]], axis=0).T))]
    L = s[-1]
    n = int(L / step)
    uu = np.interp(np.arange(n) * L / n, s, np.r_[u, 1.0])
    x, y = interpolate.splev(uu, tck)
    dx, dy = interpolate.splev(uu, tck, der=1)
    ddx, ddy = interpolate.splev(uu, tck, der=2)
    yaw = np.arctan2(dy, dx)
    kappa = (dx * ddy - dy * ddx) / np.maximum((dx * dx + dy * dy) ** 1.5, 1e-12)
    return np.column_stack([x, y, yaw, kappa]), L


def setup(track, src, kcap=0.7, clearance=0.5):
    from ball_dribble.track import Track
    d = src / track
    meta = yaml.safe_load(open(glob.glob(str(d / '*_map.yaml'))[0]))
    img = np.array(Image.open(glob.glob(str(d / '*_map.png'))[0]).convert('L'))
    res, origin = float(meta['resolution']), [float(v) for v in meta['origin'][:2]]
    cl = np.loadtxt(glob.glob(str(d / '*_centerline.csv'))[0], delimiter=',', comments='#')
    pts, L = resample(cl[:, :2])
    # the corridor = the free blob that contains the centre line
    lab, _ = ndi.label(img >= 250)
    col = ((pts[:, 0] - origin[0]) / res).astype(int)
    row = (img.shape[0] - 1 - (pts[:, 1] - origin[1]) / res).astype(int)
    ids = lab[np.clip(row, 0, img.shape[0] - 1), np.clip(col, 0, img.shape[1] - 1)]
    ids = ids[ids > 0]
    corridor = lab == np.bincount(ids).argmax()
    name = map_name(track)
    out_png = PKG / 'maps' / ('rt_%s.png' % name[2:])
    Image.fromarray(np.where(corridor, 254, 0).astype(np.uint8)).save(out_png, optimize=True)
    out_yaml = PKG / 'maps' / ('rt_%s.yaml' % name[2:])
    yaml.safe_dump(dict(image=out_png.name, resolution=res, origin=origin + [0.0], negate=0, occupied_thresh=0.65,
                        free_thresh=0.196, source='f1tenth_racetracks-main/%s (simulation only)' % track),
                   open(out_yaml, 'w'), sort_keys=False)
    tr = Track.from_map_yaml(str(out_yaml))
    out_csv = PKG / 'paths' / ('rt_%s.csv' % name[2:])
    if np.abs(pts[:, 3]).max() > kcap:
        # hairpins tighter than the car can follow with the ball (rear-axle curvature <= tan(max_steer) / wheelbase
        # ~ 1.35; ball path ~0.9): the most centred path with |curvature| <= kcap (setup_levine2nd.centered_path)
        import setup_levine2nd as sl
        sl.centered_path(tr, pts[:, :2], clearance, kcap, str(out_csv), spacing=0.1)
        arr = np.loadtxt(out_csv, delimiter=',', skiprows=1)
    else:
        arr = np.column_stack([pts, tr.dist(pts[:, 0], pts[:, 1])])
        np.savetxt(out_csv, arr, delimiter=',', header='x,y,yaw,curvature,wall_distance', comments='')
    print('%-14s -> %-16s L %6.1f m  |kappa| max %.2f (centre line %.2f)  wall distance min %.2f median %.2f' % (
        track, name, L, np.abs(arr[:, 3]).max(), np.abs(pts[:, 3]).max(), arr[:, 4].min(), np.median(arr[:, 4])))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--src', default=os.path.expanduser('~/F1Tenth-Race-Optimization/racetracks'))
    ap.add_argument('--only', nargs='*', default=None)
    ap.add_argument('--kcap', type=float, default=0.7, help='max path curvature [1/m] (car with the ball: ~0.9)')
    ap.add_argument('--clearance', type=float, default=0.5, help='ball centre to wall at least [m]')
    a = ap.parse_args()
    src = pathlib.Path(a.src)
    tracks = a.only or sorted(p.name for p in src.iterdir() if p.is_dir() and glob.glob(str(p / '*_map.yaml')))
    for t in tracks:
        try:
            setup(t, src, a.kcap, a.clearance)
        except Exception as exc:
            print('%s: skipped (%r)' % (t, exc))
    return 0


if __name__ == '__main__':
    sys.exit(main())
