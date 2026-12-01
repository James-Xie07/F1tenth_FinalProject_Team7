"""Automatic occupancy-map-to-raceline pipeline for F1TENTH.

The graph extraction explicitly requires a substantial closed skeleton cycle.
The fallback backend uses scipy periodic cubic splines, while the optional native
backend integrates with the repository's RacelineOptim and splinepy NURBS APIs.
All geometry is in the ROS map frame (metres), including maps with nonzero yaw.
"""
from __future__ import annotations

import json
import logging
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import cv2
import networkx as nx
import numpy as np
import yaml
from PIL import Image
from scipy import interpolate, ndimage, optimize
from skimage.morphology import skeletonize

LOG = logging.getLogger("f1tenth_raceline")


class PipelineError(RuntimeError):
    """Expected stage failure. No unsafe raceline CSV is exported."""


@dataclass
class OccupancyMap:
    gray: np.ndarray  # original top-down ROS map-server image
    free: np.ndarray  # True only for explicitly free cells
    resolution: float
    origin: np.ndarray  # [x, y, yaw] in ROS map/world coordinates
    clearance: np.ndarray  # Euclidean distance in metres to blocked/edge cell

    @classmethod
    def load(cls, image_path, yaml_path):
        image_path, yaml_path = Path(image_path), Path(yaml_path)
        for path in (image_path, yaml_path):
            if not path.is_file():
                raise PipelineError(f"Input file missing: {path}")
        with Image.open(image_path) as f:
            gray = np.array(f.convert('L'))
        with yaml_path.open(encoding="utf-8") as f:
            meta = yaml.safe_load(f)
        if not isinstance(meta, dict):
            raise PipelineError("Map YAML must be a mapping")
        for k in ('resolution', 'origin', 'negate', 'free_thresh', 'occupied_thresh'):
            if k not in meta:
                raise PipelineError(f"Map YAML lacks required field {k}")
        if meta.get('mode', 'trinary') != 'trinary':
            raise PipelineError('Only ROS map_server trinary mode is supported; do not reinterpret other modes')
        if len(meta['origin']) != 3:
            raise PipelineError('Map origin must be [x, y, yaw]')
        resolution = float(meta['resolution'])
        origin = np.array(meta['origin'], dtype=float)
        occ, fr = float(meta['occupied_thresh']), float(meta['free_thresh'])
        neg = int(meta['negate'])
        if resolution <= 0 or not np.all(np.isfinite(origin)) or not (0 <= fr < occ <= 1) or neg not in (0, 1):
            raise PipelineError('Invalid map resolution/origin/threshold/negate value')
        # ROS map_server calculates occupancy probability from the image intensity.
        prob = gray.astype(float) / 255.0
        prob = prob if neg else 1.0 - prob
        free = prob <= fr
        # Probability between thresholds is unknown, treated as blocked.
        if not np.any(free):
            raise PipelineError('Map contains no definitely free cells')
        padded = np.pad(free, 1, constant_values=False)
        clearance = ndimage.distance_transform_edt(padded, sampling=resolution)[1:-1, 1:-1]
        return cls(gray, free, resolution, origin, clearance)

    @property
    def shape(self):
        return self.gray.shape

    def pixel_to_world(self, col, row):
        col, row = np.asarray(col, float), np.asarray(row, float)
        h = self.gray.shape[0]
        x = (col + 0.5) * self.resolution
        y = (h - row - 0.5) * self.resolution
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        return np.stack([self.origin[0] + c*x - s*y, self.origin[1] + s*x + c*y], axis=-1)

    def world_to_pixel(self, xy):
        xy = np.asarray(xy, dtype=float)
        d = xy - self.origin[:2]
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        x = c*d[...,0] + s*d[...,1]
        y = -s*d[...,0] + c*d[...,1]
        col = x / self.resolution - 0.5
        row = self.shape[0] - 0.5 - y / self.resolution
        return np.stack([col, row], axis=-1)

    def clearance_at(self, xy):
        cr = self.world_to_pixel(xy)
        col, row = cr[...,0], cr[...,1]
        # Border margin is explicit, and interpolation never wraps/clips OOB.
        inside = (col >= 0) & (col <= self.shape[1]-1) & (row >= 0) & (row <= self.shape[0]-1)
        d = ndimage.map_coordinates(self.clearance, [np.asarray(row).ravel(), np.asarray(col).ravel()], order=1, mode='constant', cval=0.0)
        d = d.reshape(np.shape(row))
        # Half pixel diagonal removed from interpolated cell-centre distance.
        return np.where(inside, np.maximum(0, d - self.resolution / math.sqrt(2)), 0)

    def is_free_at(self, xy):
        cr = self.world_to_pixel(xy)
        col = np.floor(cr[...,0] + 0.5).astype(int)
        row = np.floor(cr[...,1] + 0.5).astype(int)
        inside = (col >= 0) & (col < self.shape[1]) & (row >= 0) & (row < self.shape[0])
        result = np.zeros(np.shape(col), dtype=bool)
        result[inside] = self.free[row[inside], col[inside]]
        return result


def boundary_contours(m: OccupancyMap):
    n, lab, stats, _ = cv2.connectedComponentsWithStats(m.free.astype(np.uint8), 8)
    largest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    contours, hierarchy = cv2.findContours((lab == largest).astype(np.uint8), cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    result = []
    for ctr in contours:
        if len(ctr) < 8: continue
        pix = ctr[:,0,:]
        result.append(m.pixel_to_world(pix[:,0], pix[:,1]))
    return result


def extract_centerline(m: OccupancyMap, cfg):
    """Trace the dominant graph cycle; reject disjoint, branch-only or open skeletons."""
    settings = cfg['map_processing']
    n, lab, stats, _ = cv2.connectedComponentsWithStats(m.free.astype(np.uint8), 8)
    labels = sorted(range(1, n), key=lambda i: int(stats[i, cv2.CC_STAT_AREA]), reverse=True)
    if not labels or stats[labels[0], cv2.CC_STAT_AREA] < settings['min_component_pixels']:
        raise PipelineError('No drivable connected component large enough')
    track = (lab == labels[0])
    other_large = [int(stats[i, cv2.CC_STAT_AREA]) for i in labels[1:]
                   if stats[i, cv2.CC_STAT_AREA] >= settings['min_component_pixels']]
    if other_large:
        # Some F1TENTH maps draw only two thin black boundary lines on a
        # white canvas. The background, infield and actual lane are then
        # separate, *white* connected components. Selecting the largest
        # component would incorrectly use the outside of the course.
        #
        # Detect the one enclosed, ring-shaped free component. A simple
        # infield is filled (no hole), while the outside touches the map
        # border. Never guess if more than one eligible ring is present.
        ring_candidates = []
        for component_id in labels:
            x, y, w, h, area = (int(v) for v in stats[component_id])
            if area < settings['min_component_pixels']:
                continue
            if x == 0 or y == 0 or x + w >= m.shape[1] or y + h >= m.shape[0]:
                continue  # map exterior, not the enclosed racing lane
            roi = (lab[y:y+h, x:x+w] == component_id).astype(np.uint8)
            contours, hierarchy = cv2.findContours(
                roi, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
            if hierarchy is None:
                continue
            significant_holes = [cv2.contourArea(contour)
                                 for j, contour in enumerate(contours)
                                 if hierarchy[0, j, 3] != -1
                                 and cv2.contourArea(contour) >= settings['min_component_pixels']]
            if significant_holes:
                ring_candidates.append((component_id, area, max(significant_holes)))
        if len(ring_candidates) != 1:
            raise PipelineError(
                f'Multiple large disconnected free areas: {other_large}; '
                f'found {len(ring_candidates)} enclosed ring candidates; '
                'cannot safely identify a unique track')
        chosen, area, hole_area = ring_candidates[0]
        LOG.info('Selected enclosed white racing lane: component %d, '
                 '%d free pixels, enclosed infield %.0f px²',
                 chosen, area, hole_area)
        # Restrict all downstream footprint/clearance checks to the lane.
        # Otherwise the white background/infield could be considered safe.
        track = lab == chosen
        m.free = track
        m.clearance = ndimage.distance_transform_edt(
            np.pad(track, 1, constant_values=False), sampling=m.resolution)[1:-1, 1:-1]
    skeleton = skeletonize(track)
    pixels = np.argwhere(skeleton)
    lookup = {tuple(yx): i for i,yx in enumerate(pixels)}
    G = nx.Graph()
    G.add_nodes_from(range(len(pixels)))
    for i,(row,col) in enumerate(pixels):
        for dr,dc in ((0,1),(1,0),(1,1),(1,-1)):
            j = lookup.get((row+dr,col+dc))
            if j is not None:
                G.add_edge(i,j,weight=float(np.hypot(dr,dc)))
    if not G.nodes:
        raise PipelineError('Skeleton is empty')
    # Reject components that have no proper circuit. Tiny 3/4-pixel diagonal
    # cycles at intersections are artifacts, not laps.
    counts=np.array([deg for _,deg in G.degree()])
    LOG.info('Skeleton topology: endpoints=%d, branch nodes=%d, connected pieces=%d',
             int(np.sum(counts==1)),int(np.sum(counts>2)), nx.number_connected_components(G))
    cycles = nx.cycle_basis(G)
    qualified = []
    for cycle in cycles:
        length_px = sum(G[a][b]['weight'] for a,b in zip(cycle, cycle[1:]+cycle[:1]))
        if length_px*m.resolution >= settings['min_cycle_length_m']:
            qualified.append((length_px,cycle))
    if not qualified:
        raise PipelineError('No closed circuit in free-space skeleton; check map wall gaps or track topology')
    qualified.sort(key=lambda t:t[0],reverse=True)
    length_px, cycle = qualified[0]
    if len(cycle) / len(pixels) < settings['min_cycle_fraction']:
        raise PipelineError('Closed skeleton covers too little of the track; ambiguous branches or incomplete loop')
    if len(qualified) > 1 and qualified[1][0] >= 0.65 * length_px:
        raise PipelineError('Multiple competing large closed circuits; automatic course selection is ambiguous')
    cr = pixels[cycle]
    xy = m.pixel_to_world(cr[:,1],cr[:,0])
    # cycle_basis returns connected, ordered node ids, but check explicitly.
    if not all(G.has_edge(a,b) for a,b in zip(cycle,cycle[1:]+cycle[:1])):
        raise PipelineError('Extracted skeleton cycle is not edge-adjacent')
    LOG.info('Selected closed skeleton cycle: %d pixels, %.2f m; skeleton %d pixels', len(cycle), length_px*m.resolution,len(pixels))
    return xy, boundary_contours(m)


@dataclass
class Trajectory:
    points: np.ndarray
    tangent: np.ndarray
    second: np.ndarray
    heading: np.ndarray
    curvature: np.ndarray
    ds: np.ndarray
    length: float
    speed: np.ndarray | None = None


def geometry_from_derivatives(points, tangent, second):
    points, tangent, second = map(lambda a:np.asarray(a,dtype=float), (points,tangent,second))
    norms = np.linalg.norm(tangent,axis=1)
    if np.any(norms < 1.e-7) or not np.all(np.isfinite(tangent)):
        raise PipelineError('Spline has zero/nonfinite tangent')
    k = (tangent[:,0]*second[:,1]-tangent[:,1]*second[:,0])/norms**3
    yaw = np.arctan2(tangent[:,1],tangent[:,0])
    ds = np.linalg.norm(np.roll(points,-1,axis=0)-points,axis=1)
    if np.any(ds < 1.e-8):
        raise PipelineError('Spline has duplicate or collapsed sampled points')
    return Trajectory(points,tangent,second,yaw,k,ds,float(np.sum(ds)))


def cyclic_speed(tr: Trajectory, veh, csvcfg):
    """Cyclic forward/backward passes on v² over each arc-length segment."""
    if np.any(~np.isfinite(tr.curvature)):
        raise PipelineError('Nonfinite curvature')
    vmax = min(float(veh['v_max']), float(csvcfg['velocity_max']))
    alat, along, abrake = (float(veh[k]) for k in ('a_max_lat','a_max_long','brake_max'))
    if min(vmax,alat,along,abrake) <= 0:
        raise PipelineError('Speed and acceleration limits must be positive')
    v = np.minimum(vmax, np.sqrt(alat / np.maximum(np.abs(tr.curvature),1.e-12)))
    # Forward pass prevents acceleration from any preceding point, including wrap.
    # Backward pass similarly prevents impossible braking before the first waypoint.
    for _ in range(200):
        old = v.copy()
        for j in range(2):
            for i in range(len(v)):
                prev = (i-1)%len(v)
                v[i] = min(v[i],math.sqrt(v[prev]**2 + 2*along*tr.ds[prev]))
        for j in range(2):
            for i in range(len(v)-1,-1,-1):
                nxt = (i+1)%len(v)
                v[i] = min(v[i],math.sqrt(v[nxt]**2 + 2*abrake*tr.ds[i]))
        if np.max(np.abs(old-v)) < 1.e-9:break
    if np.any(v < float(csvcfg.get('velocity_min',0))-1e-5):
        raise PipelineError('Required minimum velocity exceeds physically allowed cornering velocity')
    return v


def sample_curve(curve: Callable, spacing: float, dense_n=3000):
    """Arc-length reparameterization of a parametric periodic curve.
    curve(u) returns (position, first derivative, second derivative).
    """
    if not np.isfinite(spacing) or spacing <= 0:
        raise PipelineError('CSV spacing must be finite and positive')
    if not isinstance(dense_n, (int, np.integer)) or not 10 <= dense_n <= 100_000:
        raise PipelineError('Invalid dense sampling count')
    u_dense = np.linspace(0,1,dense_n+1)
    p_dense,dp_dense,ddp_dense = curve(u_dense)
    if any(np.any(~np.isfinite(a)) for a in (p_dense,dp_dense,ddp_dense)):
        raise PipelineError('Nonfinite dense spline geometry')
    # Verify the closed seam itself, rather than merely closing a polyline
    # artificially at its final sampled waypoint.
    if np.linalg.norm(p_dense[0]-p_dense[-1]) > 1e-3:
        raise PipelineError('Curve does not close at u=0/1')
    first_scale=max(1.0,np.linalg.norm(dp_dense[0]))
    second_scale=max(1.0,np.linalg.norm(ddp_dense[0]))
    if np.linalg.norm(dp_dense[0]-dp_dense[-1]) > 0.02*first_scale or \
       np.linalg.norm(ddp_dense[0]-ddp_dense[-1]) > 0.05*second_scale:
        raise PipelineError('Curve is not smooth (C2) at the start/finish seam')
    gap = np.linalg.norm(np.diff(p_dense,axis=0),axis=1)
    arc = np.r_[0,np.cumsum(gap)]
    length = arc[-1]
    if length <= 1 or not np.isfinite(length):
        raise PipelineError('Spline length invalid')
    count = max(8,int(round(length/spacing)))
    if count > 100_000:
        raise PipelineError(f'Raceline waypoint limit exceeded ({count} > 100000); increase spacing')
    u = np.interp(np.arange(count)*length/count,arc,u_dense)
    p,dp,ddp = curve(u)
    tr = geometry_from_derivatives(p,dp,ddp)
    if not np.all(np.isfinite(tr.points)):
        raise PipelineError('Nonfinite trajectory coordinates')
    return tr


def scipy_spline(points, smoothing=0.5):
    """Fit a periodic C2 cubic spline in real ROS world coordinates."""
    p = np.asarray(points,float)
    if len(p)<8:raise PipelineError('Not enough ordered centerline points')
    try:
        tck,_ = interpolate.splprep(p.T, per=True, s=float(smoothing), k=3)
    except Exception as e:
        raise PipelineError(f'Periodic spline fit failed: {e}') from e
    def curve(u):
        u=np.asarray(u)
        return tuple(np.asarray(interpolate.splev(u,tck,der=d)).T for d in (0,1,2))
    curve.tck = tck
    return curve,tck


def validate(tr: Trajectory, m: OccupancyMap, cfg, dense: bool=True):
    """Check sampled oriented 2D rectangular vehicle footprints on original map.

    Footprint is sampled at corners and 3x3 grid; between-waypoint sampling
    uses linear pose interpolation. This is geometric raster validation, not
    a full swept-volume or vehicle dynamics safety proof.
    """
    veh=cfg['vehicle']; settings=cfg['map_processing']
    kmax=math.tan(veh['delta_max'])/veh['wheelbase']
    if np.any(~np.isfinite(tr.curvature)) or np.max(np.abs(tr.curvature)) > kmax+1e-4:
        raise PipelineError(f'Steering limit exceeded: max |curvature| {np.max(np.abs(tr.curvature)):.3f} > {kmax:.3f} 1/m')
    if not np.all(np.isfinite(tr.points)) or not np.all(np.isfinite(tr.heading)):
        raise PipelineError('Nonfinite trajectory geometry')
    if tr.length < cfg['map_processing']['min_cycle_length_m']:
        raise PipelineError('Trajectory too short to be a complete lap')
    dx=np.diff(np.r_[tr.points[:,0],tr.points[0,0]])
    dy=np.diff(np.r_[tr.points[:,1],tr.points[0,1]])
    if np.max(np.hypot(dx,dy)) > max(2*float(settings['validation_step']),0.3) and dense:
        raise PipelineError('Trajectory contains discontinuous waypoints')
    if dense:
        # Evaluate 3x3 footprint samples and interpose poses along segments.
        step=float(settings['validation_step'])
        if not np.isfinite(step) or step <= 0:
            raise PipelineError('Invalid validation step')
        requested = np.maximum(1.0,np.ceil(tr.ds/step))
        if not np.all(np.isfinite(requested)) or float(np.sum(requested)) > 1_000_000:
            raise PipelineError('Footprint pose sampling limit exceeded; increase validation_step')
        count=requested.astype(int)
        starts=np.repeat(np.arange(len(tr.points)),count)
        frac=np.concatenate([np.arange(k)/k for k in count])
        nexts=(starts+1)%len(tr.points)
        positions=(1-frac[:,None])*tr.points[starts]+frac[:,None]*tr.points[nexts]
        heading=tr.heading[starts]+frac*np.angle(np.exp(1j*(tr.heading[nexts]-tr.heading[starts])))
    else:
        positions=tr.points;heading=tr.heading
    # 3 longitudinal x 3 lateral footprint points, with obstacle-aware distance.
    # Testing these samples + clearance margin is conservative for cell-center
    # geometry but cannot guarantee every point of the swept footprint.
    xs=np.linspace(-veh['car_length']/2,veh['car_length']/2,3)
    ys=np.linspace(-veh['car_width']/2,veh['car_width']/2,3)
    dmin=1.e9
    margin=float(settings['safety_margin'])
    for a in xs:
        for b in ys:
            c=np.cos(heading);s=np.sin(heading)
            xy=positions+np.stack([a*c-b*s,a*s+b*c],axis=1)
            dist=m.clearance_at(xy)
            dmin=min(dmin,float(np.min(dist)))
            if np.min(dist)<margin:
                raise PipelineError(f'Footprint touches blocked/unknown/outside area: min conservative clearance {np.min(dist):.3f} m < {margin:.3f} m')
    if tr.speed is not None:
        if not np.all(np.isfinite(tr.speed)) or np.min(tr.speed)<0 or np.max(tr.speed)>min(veh['v_max'],cfg['csv']['velocity_max'])+1e-5:
            raise PipelineError('Invalid target velocity')
        if np.max(tr.speed**2 * np.abs(tr.curvature))>veh['a_max_lat']+1e-4:
            raise PipelineError('Lateral acceleration limit violated')
        nxt=np.roll(tr.speed,-1)
        accelerations=(nxt**2 - tr.speed**2)/(2*tr.ds)
        if np.max(accelerations)>veh['a_max_long']+1e-4 or np.min(accelerations)<-veh['brake_max']-1e-4:
            raise PipelineError('Cyclic acceleration/braking limit violated')
    return dmin


def repair_initial_curve(centerline_points, m, cfg):
    """Find a closed curvature-feasible spline by moving spline anchors within free space.

    Least-squares residuals include excess steering curvature, footprint
    clearance deficit and a small regularizer. All candidates still require
    dense map validation before they may be accepted.
    """
    veh = cfg['vehicle']
    kmax = math.tan(veh['delta_max']) / veh['wheelbase']
    margin = float(cfg['map_processing']['safety_margin'])
    last_error = ''
    for starting_smooth in (8.0, 3.0, 12.0, 1.5, 20.0):
        base, _ = scipy_spline(centerline_points, starting_smooth)
        anchors = sample_curve(base, 0.45)
        unit_tangent = anchors.tangent / np.linalg.norm(anchors.tangent, axis=1)[:, None]
        normal = np.column_stack([-unit_tangent[:, 1], unit_tangent[:, 0]])
        u = np.linspace(0, 1, 250, endpoint=False)
        longitudinal = (-veh['car_length']/2, 0, veh['car_length']/2)
        lateral = (-veh['car_width']/2, 0, veh['car_width']/2)

        def make_curve(z):
            new_points = anchors.points + z[:,None] * normal
            return scipy_spline(new_points, smoothing=0.3)[0]

        def residual(z):
            curve = make_curve(z)
            pos, dp, ddp = curve(u)
            norm = np.maximum(np.linalg.norm(dp, axis=1),1e-8)
            k = (dp[:,0]*ddp[:,1]-dp[:,1]*ddp[:,0])/norm**3
            heading = np.arctan2(dp[:,1],dp[:,0])
            c, s = np.cos(heading),np.sin(heading)
            footprint_penalty = []
            for a in longitudinal:
                for b in lateral:
                    shifted = pos + np.column_stack([a*c-b*s,a*s+b*c])
                    footprint_penalty.append(np.maximum(0, margin+0.01 - m.clearance_at(shifted)))
            return np.r_[18*np.maximum(0,np.abs(k)-(kmax-0.07)),
                         *[22*x for x in footprint_penalty],
                         0.05*z, 0.3*(np.roll(z,1)-2*z+np.roll(z,-1))]

        try:
            x0=np.zeros(len(anchors.points))
            result=optimize.least_squares(residual,x0,bounds=(-0.8,0.8),
                max_nfev=65,ftol=1e-4,gtol=1e-4,xtol=1e-4)
            curve=make_curve(result.x)
            tr=sample_curve(curve,min(.035,float(cfg['csv']['spacing'])))
            validate(tr,m,cfg)
            LOG.info('Repaired safe initial spline: smoothing %.1f, max curvature %.3f, offsets [%.3f, %.3f] m',
                     starting_smooth,max(abs(tr.curvature)),min(result.x),max(result.x))
            return curve,None,tr
        except (PipelineError, ValueError) as e:
            last_error=str(e)
            LOG.info('Curvature/safety repair with smoothing %.1f failed: %s',starting_smooth,e)
    raise PipelineError('Cannot find a physically feasible closed initial trajectory. '+last_error)


def make_centerline_curve(points,m,cfg):
    s=float(cfg['map_processing']['centerline_smoothing'])
    if s < 0:
        raise PipelineError('centerline_smoothing must be nonnegative')
    # Try direct periodic smoothing first. Fitting a closed centreline to
    # a sharp pixel skeleton alone can violate the vehicle steering limit.
    # Narrow, long circuits can need more than four smoothing attempts.
    # First search a wider range of ordinary periodic splines. This avoids
    # triggering an expensive hundreds-of-anchors least-squares repair when
    # a moderately smoothed centerline already passes every vehicle check.
    max_s = float(cfg['map_processing'].get('max_smoothing', 200.0))
    if not math.isfinite(max_s) or max_s < s:
        raise PipelineError('max_smoothing must be finite and >= centerline_smoothing')
    for _ in range(30):
        curve,tck=scipy_spline(points,s)
        try:
            tr=sample_curve(curve, min(.035,float(cfg['csv']['spacing'])))
            validate(tr,m,cfg)
            LOG.info('Validated initial periodic centerline spline at smoothing=%.3g',s)
            return curve,tck,tr
        except PipelineError as e:
            LOG.info('Initial spline at smoothing %.3g needs repair: %s',s,e)
        if s >= max_s:
            break
        s=min(max_s, max(s*1.4, s+0.15))
    return repair_initial_curve(points,m,cfg)


def scipy_optimizer(initial_curve, m, cfg):
    """Optional numerical fallback that perturbs normal offsets of periodic spline anchors.
    Keeps initial safe trajectory; accepts only valid lower-lap-time candidates.
    """
    initial=sample_curve(initial_curve,0.35)
    anchors=initial.points
    normals=np.stack([-np.sin(initial.heading),np.cos(initial.heading)],axis=-1)
    current_curve=initial_curve
    best=sample_curve(current_curve,min(.035,cfg['csv']['spacing']))
    best.speed=cyclic_speed(best,cfg['vehicle'],cfg['csv'])
    best_time=float(np.sum(best.ds / ((best.speed+np.roll(best.speed,-1))/2)))
    LOG.info('Scipy fallback initial time %.3f s',best_time)
    maxiter=int(cfg['optim']['maxiter'])
    # Fixed non-rational periodic spline representation in fallback.
    def build(z):
        anchors_new=anchors + z[:,None]*normals
        return scipy_spline(anchors_new, smoothing=float(cfg['nurbs']['s_smooth']))[0]
    def loss(z):
        nonlocal current_curve,best,best_time
        try:
            curve=build(z)
            tr=sample_curve(curve,.08,dense_n=1200)
            validate(tr,m,cfg,dense=False)
            tr.speed=cyclic_speed(tr,cfg['vehicle'],cfg['csv'])
            t=float(np.sum(tr.ds/((tr.speed+np.roll(tr.speed,-1))/2)))
            if t < best_time - 1e-6:
                fine=sample_curve(curve,min(.035,cfg['csv']['spacing']))
                fine.speed=cyclic_speed(fine,cfg['vehicle'],cfg['csv'])
                validate(fine,m,cfg)
                best_time=t;best=fine;current_curve=curve
            return t+ 0.02 * np.sum(np.diff(z,2)**2)
        except (PipelineError,ValueError,FloatingPointError):
            return 1e5 + 10*np.sum(z*z)
    # Powell's coordinate moves are robust when occupancy penalty is discontinuous.
    if maxiter>0:
        opt=optimize.minimize(loss,np.zeros(len(anchors)),method='Powell',
                              bounds=[(-0.24,0.24)]*len(anchors),
                              options={'maxiter':maxiter,'maxfev':max(100,maxiter*15),'xtol':0.05,'ftol':1e-4})
        LOG.info('Fallback optimizer evaluations=%s, message=%s',opt.nfev,opt.message)
    fine=sample_curve(current_curve,cfg['csv']['spacing'])
    fine.speed=cyclic_speed(fine,cfg['vehicle'],cfg['csv'])
    validate(fine,m,cfg)
    # scipy's parametric tck representation is valid; don't call it native NURBS.
    tck=current_curve.tck
    return current_curve,{'backend':'scipy_periodic_bspline','description':'Validated periodic cubic B-spline, fallback (not native NURBS)',
                          'k':int(tck[2]),'t':np.asarray(tck[0]).tolist(),
                          'c':np.asarray(tck[1]).tolist(),
                          'lap_time_s':best_time}


def periodic_offset_curve(reference, offsets):
    """C2 periodic XY displacements of a previously validated reference curve.

    Each parameter controls a scalar displacement at a uniformly spaced knot
    along the reference's left normal. The periodic cubic interpolation of
    XY displacements retains the reference's exact derivative geometry at z=0.
    """
    z = np.asarray(offsets, dtype=float)
    if z.ndim != 1 or len(z) < 8 or not np.all(np.isfinite(z)):
        raise PipelineError('Offset vector must have at least eight finite values')
    u_anchor = np.arange(len(z), dtype=float) / len(z)
    _, tangents, _ = reference(u_anchor)
    lengths = np.linalg.norm(tangents, axis=1)
    if np.any(lengths < 1e-8):
        raise PipelineError('Reference has degenerate normal')
    normals = np.column_stack((-tangents[:, 1], tangents[:, 0])) / lengths[:, None]
    xy_offsets = normals * z[:, None]
    knots = np.r_[u_anchor, 1.0]
    # CubicSpline(..., bc_type='periodic') is C2 across knots, including seam.
    offsets_x = interpolate.CubicSpline(knots, np.r_[xy_offsets[:, 0], xy_offsets[0, 0]], bc_type='periodic')
    offsets_y = interpolate.CubicSpline(knots, np.r_[xy_offsets[:, 1], xy_offsets[0, 1]], bc_type='periodic')

    def curve(u):
        u = np.atleast_1d(np.asarray(u, dtype=float))
        reference_values = reference(u)
        return tuple(reference_values[d] + np.column_stack((offsets_x(u, nu=d), offsets_y(u, nu=d)))
                     for d in (0, 1, 2))

    curve.base_tck = getattr(reference, 'tck', None)
    curve.offset_controls = z.copy()
    curve.offset_knots = knots
    return curve


def cma_offset_optimizer(center_curve, m, cfg):
    """Feasible-seeded CMA-ES over small periodic offsets of the safe centerline.

    This remains a genuine CMA-ES lap-time search, but the curve is a periodic
    cubic spline rather than NURBS. Never claim a NURBS result for this mode.
    """
    try:
        import cma
    except ImportError as exc:
        raise PipelineError(f'CMA-ES offset search requires the cma package: {exc}') from exc

    original = sample_curve(center_curve, float(cfg['csv']['spacing']))
    original.speed = cyclic_speed(original, cfg['vehicle'], cfg['csv'])
    validate(original, m, cfg)
    initial_time = float(np.sum(original.ds / ((original.speed + np.roll(original.speed, -1)) / 2)))
    best_curve, best_time = center_curve, initial_time
    best_offsets = None
    total_valid = 1
    history = []

    # The number of design variables scales with lap length, not with every
    # output waypoint. Relatively small perturbations preserve a feasible search.
    spacing = float(cfg['optim'].get('offset_anchor_spacing_m', 10.0))
    max_offset = float(cfg['optim'].get('offset_max_m', 0.18))
    sigma = float(cfg['optim'].get('offset_sigma_m', 0.045))
    if not np.all(np.isfinite([spacing, max_offset, sigma])) or min(spacing, max_offset, sigma) <= 0:
        raise PipelineError('CMA offset spacing, max displacement and sigma must be positive and finite')
    n_ctrl = max(8, min(100, int(round(original.length / spacing))))
    zeros = np.zeros(n_ctrl)
    iterations = int(cfg['optim']['maxiter'])
    patience = int(cfg['optim'].get('offset_patience', 35))
    improvement_threshold = float(cfg['optim'].get('offset_min_improvement_s', 0.01))
    if patience < 0 or not np.isfinite(improvement_threshold) or improvement_threshold < 0:
        raise PipelineError('Invalid CMA offset early-stopping settings')
    significant_best = initial_time
    last_significant_iteration = 0
    LOG.info('Feasible CMA-ES offset search: %d controls, max offset %.3f m, seed lap %.3f s',
             n_ctrl, max_offset, initial_time)

    def evaluate(z):
        nonlocal total_valid
        try:
            if np.any(~np.isfinite(z)) or np.max(np.abs(z)) > max_offset + 1e-9:
                return 1e5 + 10.0 * np.dot(z, z)
            curve = periodic_offset_curve(center_curve, z)
            sampled = sample_curve(curve, 0.3, dense_n=1200)
            validate(sampled, m, cfg, dense=False)
            sampled.speed = cyclic_speed(sampled, cfg['vehicle'], cfg['csv'])
            time_est = float(np.sum(sampled.ds / ((sampled.speed + np.roll(sampled.speed, -1)) / 2)))
            if not np.isfinite(time_est):
                return 1e5
            total_valid += 1
            return time_est + 0.001 * float(np.dot(z, z))
        except (PipelineError, ValueError, FloatingPointError, ArithmeticError):
            return 1e5 + 10.0 * float(np.dot(z, z))

    def accept_if_better(z, coarse_fitness):
        nonlocal best_time, best_curve, best_offsets
        if coarse_fitness >= best_time + 0.03:
            return
        try:
            curve = periodic_offset_curve(center_curve, z)
            fine = sample_curve(curve, float(cfg['csv']['spacing']))
            fine.speed = cyclic_speed(fine, cfg['vehicle'], cfg['csv'])
            validate(fine, m, cfg)
            actual_time = float(np.sum(fine.ds / ((fine.speed + np.roll(fine.speed, -1)) / 2)))
            if actual_time < best_time - 1e-6:
                best_time, best_curve, best_offsets = actual_time, curve, np.asarray(z).copy()
        except (PipelineError, ValueError, FloatingPointError, ArithmeticError):
            pass

    if iterations > 0:
        opts = {'bounds': [-max_offset, max_offset],
                'maxiter': iterations,
                'popsize': int(cfg['optim']['popsize']),
                'seed': int(cfg['optim'].get('seed', 42)),
                'verb_disp': 0, 'verb_log': 0}
        es = cma.CMAEvolutionStrategy(zeros.tolist(), sigma, opts)
        for i in range(iterations):
            if es.stop():
                break
            candidates = es.ask()
            fitness = [evaluate(np.asarray(candidate)) for candidate in candidates]
            es.tell(candidates, fitness)
            # Only the best one or two candidates per generation need the
            # expensive full-resolution swept-footprint validation.
            for idx in np.argsort(fitness)[:2]:
                accept_if_better(np.asarray(candidates[idx]), fitness[idx])
            if significant_best - best_time >= improvement_threshold and improvement_threshold > 0:
                significant_best, last_significant_iteration = best_time, i + 1
            if (i + 1) % 10 == 0 or i == 0 or i + 1 == iterations:
                history.append({'iteration': i + 1,
                                'best_feasible_lap_time_s': best_time,
                                'valid_candidates_evaluated': total_valid})
                LOG.info('CMA offsets iteration %d/%d: best valid lap %.3f s, valid candidates %d',
                         i + 1, iterations, best_time, total_valid)
            if patience and i + 1 - last_significant_iteration >= patience:
                LOG.info('CMA offsets early stop at iteration %d: no improvement of %.3f s for %d iterations',
                         i + 1, improvement_threshold, patience)
                break
        iterations_done = i + 1
    else:
        iterations_done = 0

    LOG.info('CMA offsets done: initial %.3f s, best %.3f s, gain %.3f s',
             initial_time, best_time, initial_time - best_time)
    reference_tck = getattr(center_curve, 'tck', None)
    out = {'backend': 'cma_periodic_offset_bspline',
           'description': 'CMA-ES optimization of periodic C2 XY offsets of the validated reference curve; not NURBS',
           'initial_lap_time_s': initial_time, 'lap_time_s': best_time,
           'offset_values_m': (best_offsets if best_offsets is not None else zeros).tolist(),
           'offset_knots': np.linspace(0, 1, n_ctrl + 1).tolist(),
           'optimization': {'iterations_completed': iterations_done,
                            'valid_candidates_evaluated': total_valid,
                            'history': history}}
    if reference_tck is not None:
        out['reference_spline'] = {'k': int(reference_tck[2]),
                                   't': np.asarray(reference_tck[0]).tolist(),
                                   'c': np.asarray(reference_tck[1]).tolist()}
    return best_curve, out


def native_optimizer(center_curve, m, cfg):
    """Optimize NURBS when the starting NURBS is safe; otherwise use CMA offsets.

    The original code rebuilt a 30-control-point NURBS without checking whether
    it was still on track. The all-or-nothing penalty left CMA-ES on a flat
    fitness plateau (1e9) and its unverified best curve was then exported.
    """
    try:
        from splinepy import nurbs
        from .config import Config, NurbsParams, VehicleParams, OptimParams
        from .optimizer import RacelineOptim
    except ImportError as exc:
        raise PipelineError(f'Native backend needs splinepy and cma: {exc}') from exc
    if int(cfg['nurbs']['p']) != 3 or int(cfg['nurbs']['n_deriv']) != 3:
        raise PipelineError('Repository native NURBS optimizer requires cubic degree p=3, n_deriv=3')
    n_ctrl = int(cfg['nurbs']['n_ctrl'])
    if n_ctrl < 8:
        raise PipelineError('nurbs.n_ctrl must be at least 8')
    u = np.linspace(0, 1, n_ctrl)
    p = center_curve(u)[0]
    d = center_curve(np.array([0.0]))[1][0]
    xsp = interpolate.make_interp_spline(u, p[:, 0], k=3, bc_type=([(1, d[0])], [(1, d[0])]))
    ysp = interpolate.make_interp_spline(u, p[:, 1], k=3, bc_type=([(1, d[1])], [(1, d[1])]))
    P = np.column_stack([xsp.c, ysp.c])
    spl = nurbs.NURBS(degrees=[3], knot_vectors=[xsp.t],
                      control_points=P, weights=np.ones(len(P)))

    def nurbs_curve(spline):
        def curve(u):
            args = np.asarray(u).reshape(-1, 1)
            return spline.evaluate(args), spline.derivative(args, 1), spline.derivative(args, 2)
        return curve

    # Do not give a nonfeasible NURBS to CMA-ES. In Spielberg the native seed
    # can violate geometry even when center_curve passed all checks.
    try:
        seed_track = sample_curve(nurbs_curve(spl), float(cfg['csv']['spacing']))
        validate(seed_track, m, cfg)
    except (PipelineError, ValueError, RuntimeError) as exc:
        LOG.warning('Rebuilt NURBS centerline is infeasible (%s). '
                    'Switching to feasible periodic-offset CMA-ES.', exc)
        return cma_offset_optimizer(center_curve, m, cfg)

    from dataclasses import fields
    vfields = {f.name for f in fields(VehicleParams)}
    vdata = {k: v for k, v in cfg['vehicle'].items() if k in vfields}
    vdata['car_width'] = cfg['vehicle']['car_width'] / 2
    base = Config(vehicle=VehicleParams(**vdata), nurbs=NurbsParams(**cfg['nurbs']),
                  optim=OptimParams(**{k:v for k,v in cfg['optim'].items()
                                      if k in {f.name for f in fields(OptimParams)}}))

    class SafeNativeOptimizer(RacelineOptim):
        def eval_candidate(self, x, spline, debug=False):
            try:
                sp = self.sample_NURBS(x, spline)
                return self.loss(sp, debug=debug)
            except (ValueError, PipelineError, ArithmeticError, RuntimeError):
                return 1e10

        def loss(self, spline, debug=False):
            try:
                path = sample_curve(nurbs_curve(spline), 0.12, dense_n=1800)
                validate(path, m, cfg, dense=False)
                path.speed = cyclic_speed(path, cfg['vehicle'], cfg['csv'])
                time = float(np.sum(path.ds / ((path.speed + np.roll(path.speed, -1)) / 2)))
                return time if np.isfinite(time) else 1e9
            except (PipelineError, ValueError, FloatingPointError, ZeroDivisionError):
                return 1e9

    opt = SafeNativeOptimizer(base)
    opt.set_image(cv2.flip(m.gray, 0),
                  {'resolution': m.resolution, 'origin': m.origin,
                   'width': m.shape[1], 'height': m.shape[0]})
    opt.set_centerline(spl)

    seed_track.speed = cyclic_speed(seed_track, cfg['vehicle'], cfg['csv'])
    seed_time = float(np.sum(seed_track.ds / ((seed_track.speed + np.roll(seed_track.speed, -1)) / 2)))
    best_sp = spl
    best_time = seed_time
    valid_count = 1
    history = []

    def cb(es):
        nonlocal best_sp, best_time, valid_count
        if es.best.x is not None:
            try:
                sp = opt.sample_NURBS(es.best.x, opt.NURBS_center.copy())
                trial = sample_curve(nurbs_curve(sp), float(cfg['csv']['spacing']))
                trial.speed = cyclic_speed(trial, cfg['vehicle'], cfg['csv'])
                validate(trial, m, cfg)
                lap = float(np.sum(trial.ds / ((trial.speed + np.roll(trial.speed, -1)) / 2)))
                valid_count += 1
                if lap < best_time - 1e-6:
                    best_sp, best_time = sp, lap
            except (PipelineError, ValueError, FloatingPointError, ArithmeticError, RuntimeError):
                pass
        history.append({'iteration': opt.iterations_completed,
                        'best_feasible_lap_time_s': best_time})

    opt.optimize(callback=cb)
    LOG.info('Native NURBS optimization: initial %.3f s, best verified %.3f s',
             seed_time, best_time)
    curve = nurbs_curve(best_sp)
    out = {'P': np.asarray(best_sp.control_points).T.tolist(),
           'W': np.asarray(best_sp.weights).flatten().tolist(),
           'U': np.asarray(best_sp.knot_vectors).flatten().tolist(),
           'p': 3, 'T': best_time,
           'backend': 'native_nurbs_cma',
           'optimization': {'iterations_completed': opt.iterations_completed,
                            'valid_candidates_evaluated': valid_count,
                            'history': history}}
    return curve, out


def save_visualization(m, contours, centerline, tr, target):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    from matplotlib.colors import Normalize
    fig,ax=plt.subplots(figsize=(12,8))
    h,w=m.shape
    # extent in (unrotated) map-local XY, use affine transformation for yaw.
    from matplotlib.transforms import Affine2D
    rotation=Affine2D().rotate(m.origin[2]).translate(m.origin[0],m.origin[1])
    ax.imshow(m.gray, cmap='gray', origin='upper', extent=[0,w*m.resolution,0,h*m.resolution],
              transform=rotation+ax.transData, interpolation='nearest',vmin=0,vmax=255)
    for c in contours:
        ax.plot(c[:,0],c[:,1],color='teal',linewidth=.8,alpha=.55)
    ax.plot(np.r_[centerline[:,0],centerline[0,0]],np.r_[centerline[:,1],centerline[0,1]],
            color='dodgerblue',lw=1.1,alpha=.85,label='Automatic centerline')
    pts=np.vstack([tr.points,tr.points[0]])
    lines=np.stack([pts[:-1],pts[1:]],axis=1)
    collection=LineCollection(lines,cmap='plasma',norm=Normalize(0,max(tr.speed.max(),0.1)),linewidths=2.7)
    collection.set_array(tr.speed)
    ax.add_collection(collection)
    ax.scatter(*tr.points[0],s=65,marker='o',color='lime',edgecolors='black',zorder=6,label='Start / finish')
    cb=fig.colorbar(collection,ax=ax,pad=.02,shrink=.75)
    cb.set_label('Target speed (m/s)')
    corners=m.pixel_to_world(np.array([0,w-1,w-1,0]),np.array([0,0,h-1,h-1]))
    pad=0.7;ax.set_xlim(corners[:,0].min()-pad,corners[:,0].max()+pad);ax.set_ylim(corners[:,1].min()-pad,corners[:,1].max()+pad)
    ax.set_aspect('equal');ax.set_xlabel('ROS map frame X (m)');ax.set_ylabel('ROS map frame Y (m)')
    ax.legend(loc='best');ax.set_title('F1TENTH automatic centerline and optimized racing line')
    fig.tight_layout();fig.savefig(target,dpi=165);plt.close(fig)


def save_centerline(m,contours,points,target):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.transforms import Affine2D
    fig,ax=plt.subplots(figsize=(10,6))
    h,w=m.shape
    rot=Affine2D().rotate(m.origin[2]).translate(m.origin[0],m.origin[1])
    ax.imshow(m.gray,cmap='gray',origin='upper',extent=[0,w*m.resolution,0,h*m.resolution],transform=rot+ax.transData)
    for c in contours:ax.plot(c[:,0],c[:,1],color='teal',linewidth=.7)
    ax.plot(np.r_[points[:,0],points[0,0]],np.r_[points[:,1],points[0,1]],'b-',lw=1.5)
    corners=m.pixel_to_world(np.array([0,w-1,w-1,0]),np.array([0,0,h-1,h-1]))
    pad=0.7;ax.set_xlim(corners[:,0].min()-pad,corners[:,0].max()+pad);ax.set_ylim(corners[:,1].min()-pad,corners[:,1].max()+pad)
    ax.set_aspect('equal');ax.set_xlabel('map X (m)');ax.set_ylabel('map Y (m)');ax.set_title('Detected closed centerline')
    fig.tight_layout();fig.savefig(target,dpi=165);plt.close(fig)


def signed_loop_area(points):
    """Signed planar loop area in ROS map coordinates: positive is CCW."""
    xy = np.asarray(points, dtype=float)
    if xy.ndim != 2 or xy.shape[1] != 2 or len(xy) < 3:
        raise PipelineError('Need at least 3 x,y points to determine loop direction')
    return 0.5 * float(np.sum(xy[:, 0] * np.roll(xy[:, 1], -1)
                              - xy[:, 1] * np.roll(xy[:, 0], -1)))


def generate(map_path,yaml_path,config_path,outdir,backend=None,spacing=None,iterations=None,vmax=None,direction='auto'):
    outdir=Path(outdir)
    with open(config_path,encoding='utf-8') as f:cfg=yaml.safe_load(f)
    if not isinstance(cfg,dict) or any(k not in cfg for k in ('vehicle','nurbs','optim','csv','map_processing','output')):
        raise PipelineError('Malformed config: expected vehicle, nurbs, optim, csv, map_processing, output')
    if spacing is not None:cfg['csv']['spacing']=float(spacing)
    if iterations is not None:cfg['optim']['maxiter']=int(iterations)
    if vmax is not None:cfg['vehicle']['v_max']=cfg['csv']['velocity_max']=float(vmax)
    backend=(backend or cfg['output']['backend']).lower()
    if backend not in ('auto','scipy','native','cma-offset'):raise PipelineError(f'Unknown backend {backend}')
    LOG.info('[1/7] Loading map and ROS metadata')
    m=OccupancyMap.load(map_path,yaml_path)
    LOG.info('Map %d x %d, resolution %.3f m/px, origin %s, explicit free pixels %d',m.shape[1],m.shape[0],m.resolution,m.origin, m.free.sum())
    LOG.info('[2/7] Extracting closed circuit and boundaries')
    points,contours=extract_centerline(m,cfg)
    direction = str(direction).lower()
    if direction not in ('auto','ccw','cw'):
        raise PipelineError('Direction must be auto, ccw, or cw')
    area = signed_loop_area(points)
    if abs(area) < 1e-6:
        raise PipelineError('Cannot identify loop orientation (zero signed area)')
    if (direction == 'ccw' and area < 0) or (direction == 'cw' and area > 0):
        points = points[::-1].copy()
        area = -area
    LOG.info('Centerline traversal: %s (signed area %.2f m^2)',
             'CCW' if area > 0 else 'CW', area)
    outdir.mkdir(parents=True,exist_ok=True)
    if cfg['output'].get('save_centerline_png',True):save_centerline(m,contours,points,outdir/'centerline.png')
    LOG.info('[3/7] Fitting and validating periodic initial spline')
    initial,tck,ctr=make_centerline_curve(points,m,cfg)
    LOG.info('[4/7] Optimizing lap time with vehicle and map limits')
    if backend=='auto':
        try:
            import splinepy,cma
            backend='native'
        except ImportError:
            backend='scipy'
            LOG.warning('splinepy or cma unavailable; using scipy periodic B-spline optimizer instead of repository CMA-ES')
    if backend=='native':
        curve,representation=native_optimizer(initial,m,cfg)
    elif backend=='cma-offset':
        curve,representation=cma_offset_optimizer(initial,m,cfg)
    else:
        curve,representation=scipy_optimizer(initial,m,cfg)
    LOG.info('[5/7] Uniform-distance sampling and cyclic speed limits')
    tr=sample_curve(curve,float(cfg['csv']['spacing']))
    tr.speed=cyclic_speed(tr,cfg['vehicle'],cfg['csv'])
    LOG.info('[6/7] Final map footprint and kinematics validation')
    minclear=validate(tr,m,cfg)
    lap=float(np.sum(tr.ds / ((tr.speed+np.roll(tr.speed,-1))/2)))
    LOG.info('PASS: %d waypoints, length %.2f m, estimated lap %.2f s, min sampled clearance %.3f m, max curvature %.3f 1/m',
             len(tr.points),tr.length,lap,minclear,float(np.max(abs(tr.curvature))))
    LOG.info('[7/7] Writing CSV, representation, and map visualization')
    data=np.column_stack([tr.points,tr.heading,tr.speed,tr.curvature])
    # Atomic replacement after complete validation. Existing output is not silently overwritten on failure.
    target=outdir/'raceline.csv';temp=outdir/'raceline.csv.tmp'
    np.savetxt(temp,data,delimiter=',',header='x,y,yaw,velocity,curvature' if cfg['csv']['header'] else '',
               comments='',fmt='%.9f')
    temp.replace(target)
    if cfg['output'].get('save_json',True):
        (outdir/'raceline.json').write_text(json.dumps(representation,indent=2),encoding='utf-8')
    if cfg['output'].get('save_overlay_png',True):save_visualization(m,contours,points,tr,outdir/'raceline.png')
    stats={'map_image':Path(map_path).name,'map_yaml':Path(yaml_path).name,
           'backend':backend, 'backend_actual':representation.get('backend',backend),
           'optimization':representation.get('optimization',{}), 'direction':'ccw' if signed_loop_area(tr.points)>0 else 'cw','lap_time_s':lap,'track_length_m':tr.length,'waypoints':len(tr.points),
           'max_curvature_inv_m':float(np.max(abs(tr.curvature))),'min_footprint_clearance_m':minclear,
           'speed_range_mps':[float(np.min(tr.speed)),float(np.max(tr.speed))],
           'geometric_validation':'sampled rectangular footprint against map; not a swept-volume/dynamics guarantee'}
    (outdir/'validation.json').write_text(json.dumps(stats,indent=2),encoding='utf-8')
    return stats
