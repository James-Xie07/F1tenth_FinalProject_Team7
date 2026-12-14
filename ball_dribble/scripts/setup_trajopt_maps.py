#!/usr/bin/env python3
"""More test tracks for the simulator from the SpatialTrajoptRacing-main maps (owner, 2026-12-02: "testing runs later on
... on different tracks").  For each map: a cleaned copy (free space = the largest free blob; small blobs inside it such
as start-line flags or labels are made free) in maps/st_<name>.png/.yaml and a centred ball path paths/st_<name>.csv
(the same builder as the Levine path: scripts/make_car_path.py build).  scenarios.MAPS registers every maps/st_*.yaml
that has a path, so `benchmark --scenarios st_f1aut_lap2x1_s0 ...` (laps.generate_lap) works on them.

    python3 scripts/setup_trajopt_maps.py [--src ~/F1Tenth-Race-Optimization/spatial-trajopt-racing/maps] [--only f1aut wall1] [--clearance 0.45]

The sources now live in the separate F1Tenth-Race-Optimization repo (folder spatial-trajopt-racing/); clone it to ~ or
pass --src.  The converted maps and paths are committed here, so this is needed only to regenerate them.

Needs cvxpy (the workspace venv).  Maps with more than one loop (levine.png: open side corridors) are skipped.
"""
import argparse
import os
import pathlib
import sys

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage as ndi

HERE = pathlib.Path(__file__).resolve().parent
PKG = HERE.parent
sys.path.insert(0, str(PKG))
sys.path.insert(0, str(HERE))

# name -> (image, yaml with origin / resolution, reverse direction)
MAPS = {
    'f1aut': ('f1_aut.png', 'f1_aut.yaml', False),
    'wall1': ('wall1.png', 'wall1.yaml', False),
    'race1': ('race1.pgm', 'race1.yaml', False),
    'race2': ('race2_remapped_edited.pgm', 'race2_remapped_edited.yaml', False),
    'spielberg': ('Spielberg.png', 'Spielberg.yaml', False),      # its yaml names a missing *_optimization.png
    'operngasse': ('Operngasse_9.png', 'Operngasse_9.yaml', False),
    'levineblocked': ('levine_blocked.png', 'levine_blocked.yaml', False),
}


def clean(img_path, res, small_area=1.0):
    p = np.array(Image.open(img_path).convert('L'))
    lab, n = ndi.label(p >= 250)
    main = lab == 1 + int(np.argmax(ndi.sum(lab > 0, lab, range(1, n + 1))))
    holes, m = ndi.label(~main)
    sizes = ndi.sum(np.ones_like(holes), holes, range(1, m + 1)) * res * res
    edge = set(np.unique(np.concatenate([holes[0], holes[-1], holes[:, 0], holes[:, -1]])))
    for i, a in enumerate(sizes, start=1):
        if i not in edge and a < small_area:
            main |= holes == i                                   # a flag / label drawn on the track: free
    return main


def setup(name, src, clearance, kcap):
    import setup_levine2nd as sl
    from make_car_path import report
    from ball_dribble.track import Track
    img, yml, rev = MAPS[name]
    meta = yaml.safe_load(open(src / yml))
    res = float(meta['resolution'])
    free = clean(src / img, res)
    out_png = PKG / 'maps' / ('st_%s.png' % name)
    Image.fromarray(np.where(free, 254, 0).astype(np.uint8)).save(out_png)
    out_yaml = PKG / 'maps' / ('st_%s.yaml' % name)
    yaml.safe_dump(dict(image=out_png.name, resolution=res, origin=[float(v) for v in meta['origin'][:2]] + [0.0], negate=0,
                        occupied_thresh=0.65, free_thresh=0.196, source='SpatialTrajoptRacing-main/maps/' + img),
                   open(out_yaml, 'w'), sort_keys=False)
    sl.ORIGIN, sl.RES = list(meta['origin']), res
    main, hole = sl.clean_map(str(out_png))
    loop = sl.loop_through_corridor(main, hole)
    if rev:
        loop = loop[::-1]
    track = Track.from_map_yaml(str(out_yaml))
    out_csv = PKG / 'paths' / ('st_%s.csv' % name)
    arr = sl.centered_path(track, loop, clearance, kcap, str(out_csv))
    report(track, arr, name)
    return arr


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--src', default=os.path.expanduser('~/F1Tenth-Race-Optimization/spatial-trajopt-racing/maps'))
    ap.add_argument('--only', nargs='*', default=list(MAPS))
    ap.add_argument('--clearance', type=float, default=0.45)
    ap.add_argument('--kcap', type=float, default=0.5)
    a = ap.parse_args()
    for name in a.only:
        try:
            setup(name, pathlib.Path(a.src), a.clearance, a.kcap)
        except Exception as exc:                                  # e.g. not a single loop
            print('%s: skipped (%r)' % (name, exc))
    return 0


if __name__ == '__main__':
    sys.exit(main())
