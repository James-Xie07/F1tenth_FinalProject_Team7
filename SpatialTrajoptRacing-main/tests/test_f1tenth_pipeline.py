"""Run with pytest -q tests/test_f1tenth_pipeline.py.
Integration tests use provided map; native CMA-ES requires both optional libraries.
"""
import importlib.util
import json
import math
import pathlib
import shutil

import numpy as np
import pytest
import yaml
from PIL import Image
from scipy import interpolate

from spatial_trajopt_racing.f1tenth_pipeline import (
    OccupancyMap, PipelineError, extract_centerline, geometry_from_derivatives,
    cyclic_speed, scipy_spline, sample_curve, generate, validate, make_centerline_curve
)

ROOT = pathlib.Path(__file__).resolve().parent.parent
CFG = yaml.safe_load((ROOT/'config/f1tenth_config.yaml').read_text())


def test_ros_map_metadata_and_unknown():
    m=OccupancyMap.load(ROOT/'maps/race1.pgm',ROOT/'maps/race1.yaml')
    assert m.shape == (297,473)
    assert m.resolution==pytest.approx(.05)
    assert np.allclose(m.origin, [-7.622,-13.660,0])
    gray=m.gray
    assert np.all(m.free[gray==254])
    assert not np.any(m.free[gray==205])
    assert not np.any(m.free[gray==0])


def test_rotation_axis_inversion_and_origin(tmp_path):
    pixels=np.array([[255,0,205],[254,254,0],[0,254,255]],dtype=np.uint8)
    Image.fromarray(pixels).save(tmp_path/'a.pgm')
    meta={'mode':'trinary','resolution':0.1,'origin':[4.0,-2.3,0.63],
          'negate':0,'occupied_thresh':0.65,'free_thresh':0.196}
    (tmp_path/'a.yaml').write_text(yaml.safe_dump(meta))
    m=OccupancyMap.load(tmp_path/'a.pgm',tmp_path/'a.yaml')
    for col in range(3):
        for row in range(3):
            xy=m.pixel_to_world(col,row)
            assert np.allclose(m.world_to_pixel(xy),[col,row],atol=1e-12)
    bottom=m.pixel_to_world(0,2)
    top=m.pixel_to_world(0,0)
    assert np.linalg.norm(top-bottom)==pytest.approx(0.2)
    assert np.allclose(m.world_to_pixel(bottom),[0,2])
    assert m.is_free_at(m.pixel_to_world(np.array([0,0]),np.array([0,1]))).tolist()==[True,True]
    assert not m.is_free_at(np.array([[100,100]]))[0]
    meta['mode']='scale'
    (tmp_path/'a.yaml').write_text(yaml.safe_dump(meta))
    with pytest.raises(PipelineError,match='trinary'):
        OccupancyMap.load(tmp_path/'a.pgm',tmp_path/'a.yaml')


def test_closed_centerline_on_actual_map():
    m=OccupancyMap.load(ROOT/'maps/race1.pgm',ROOT/'maps/race1.yaml')
    xy,boundaries=extract_centerline(m,CFG)
    assert len(xy)>300
    assert len(boundaries)>=2
    jumps=np.linalg.norm(np.roll(xy,-1,axis=0)-xy,axis=1)
    assert np.max(jumps)<=math.sqrt(2)*m.resolution+1e-9


def test_open_free_region_rejected(tmp_path):
    a=np.zeros((200,200),dtype=np.uint8)
    a[30:170,60:140]=254
    Image.fromarray(a).save(tmp_path/'open.pgm')
    (tmp_path/'open.yaml').write_text(yaml.safe_dump({'mode':'trinary','resolution':0.05,
        'origin':[0,0,0],'negate':0,'free_thresh':0.196,'occupied_thresh':0.65}))
    m=OccupancyMap.load(tmp_path/'open.pgm',tmp_path/'open.yaml')
    with pytest.raises(PipelineError,match='No closed circuit'):
        extract_centerline(m,CFG)


def test_periodic_c2_spline():
    theta=np.linspace(0,2*math.pi,55,endpoint=False)
    pts=np.column_stack([5*np.cos(theta),4*np.sin(theta)])
    curve,_=scipy_spline(pts,0.0)
    start=curve(np.array([0.0]));end=curve(np.array([1.0]))
    for d in range(3):
        assert np.allclose(start[d],end[d],atol=1e-8)


def test_curvature_circle_and_cyclic_speed_limits():
    radius=2.5
    def curve(u):
        ang=2*math.pi*u
        return (np.column_stack([radius*np.cos(ang),radius*np.sin(ang)]),
                np.column_stack([-radius*2*math.pi*np.sin(ang),radius*2*math.pi*np.cos(ang)]),
                np.column_stack([-radius*(2*math.pi)**2*np.cos(ang),-radius*(2*math.pi)**2*np.sin(ang)]))
    tr=sample_curve(curve,.05)
    assert np.allclose(tr.curvature,1/radius,atol=1e-7)
    v=cyclic_speed(tr,CFG['vehicle'],CFG['csv'])
    assert np.all(v<=math.sqrt(CFG['vehicle']['a_max_lat']*radius)+1e-6)
    assert np.linalg.norm(tr.points[-1]-tr.points[0])<0.051
    tr.curvature[0] = 1.0
    speed=cyclic_speed(tr,CFG['vehicle'],CFG['csv'])
    accel=(np.roll(speed,-1)**2-speed**2)/(2*tr.ds)
    assert accel.max() <= CFG['vehicle']['a_max_long']+1e-8
    assert accel.min() >= -CFG['vehicle']['brake_max']-1e-8
    assert speed[0]<speed[1]
    assert speed[-1]>speed[0]


def test_full_pipeline_scipy_real_map_and_json(tmp_path):
    stats=generate(ROOT/'maps/race1.pgm',ROOT/'maps/race1.yaml',
            ROOT/'config/f1tenth_config.yaml',tmp_path,backend='scipy',iterations=5)
    assert stats['waypoints']>450
    assert stats['min_footprint_clearance_m'] >= CFG['map_processing']['safety_margin']
    assert (tmp_path/'raceline.png').stat().st_size>10000
    assert (tmp_path/'centerline.png').stat().st_size>10000
    assert (tmp_path/'validation.json').exists()
    csv=(tmp_path/'raceline.csv').read_text().splitlines()
    assert csv[0] == 'x,y,yaw,velocity,curvature'
    data=np.loadtxt(tmp_path/'raceline.csv',delimiter=',',skiprows=1)
    assert data.shape==(stats['waypoints'],5)
    assert np.all(np.isfinite(data))
    assert np.all(data[:,3]>=0)
    assert data[:,3].max()<=5.0
    assert np.max(np.linalg.norm(np.roll(data[:,:2],-1,axis=0)-data[:,:2],axis=1)) < .052
    info=json.loads((tmp_path/'raceline.json').read_text())
    assert info['backend']=='scipy_periodic_bspline'
    assert info['k']==3
    tck=(info['t'],info['c'],info['k'])
    sample=np.column_stack(interpolate.splev(np.linspace(0,1,100,endpoint=False),tck))
    from scipy.spatial import cKDTree
    assert np.max(cKDTree(data[:,:2]).query(sample)[0])<.08


def test_rotated_ros_map_full_generation(tmp_path):
    shutil.copy(ROOT/'maps/race1.pgm',tmp_path/'race.pgm')
    info=yaml.safe_load((ROOT/'maps/race1.yaml').read_text())
    info['origin'][2]=0.41
    (tmp_path/'race.yaml').write_text(yaml.safe_dump(info))
    stats=generate(tmp_path/'race.pgm',tmp_path/'race.yaml',ROOT/'config/f1tenth_config.yaml',
                   tmp_path/'out',backend='scipy',iterations=0)
    assert stats['waypoints']>=400
    assert (tmp_path/'out'/'raceline.png').exists()


@pytest.mark.skipif(not (importlib.util.find_spec('splinepy') and importlib.util.find_spec('cma')),
                    reason='Requires actual splinepy and cma dependencies; unavailable in this runtime')
def test_native_optimizer_real_api(tmp_path):
    stats=generate(ROOT/'maps/race1.pgm',ROOT/'maps/race1.yaml',
                   ROOT/'config/f1tenth_config.yaml',tmp_path,backend='native',iterations=5)
    assert stats['backend']=='native'
    native=json.loads((tmp_path/'raceline.json').read_text())
    assert set(('P','W','U','p','T')).issubset(native)
    assert stats['optimization']['iterations_completed']==5
    assert stats['optimization']['history'][-1]['iteration']==5
    assert stats['optimization']['history'][-1]['best_feasible_lap_time_s']==pytest.approx(native['T'])
    assert native['T']==pytest.approx(stats['lap_time_s'])


def test_synthetic_closed_annular_track(tmp_path):
    height=width=250
    row,col=np.mgrid[:height,:width]
    rad=np.hypot(col-125,row-125)
    free=(rad>62)&(rad<108)
    array=np.zeros((height,width),dtype=np.uint8)
    array[free]=254
    Image.fromarray(array).save(tmp_path/'annulus.pgm')
    (tmp_path/'annulus.yaml').write_text(yaml.safe_dump({'resolution':0.05,
        'origin':[-5.0,-5.0,0], 'negate':0,'free_thresh':0.196,'occupied_thresh':0.65,'mode':'trinary'}))
    m=OccupancyMap.load(tmp_path/'annulus.pgm',tmp_path/'annulus.yaml')
    points,_=extract_centerline(m,CFG)
    assert len(points)>300
    length=np.linalg.norm(np.roll(points,-1,axis=0)-points,axis=1).sum()
    assert length>22


def test_reject_non_closed_spline():
    def open_curve(u):
        u=np.asarray(u)
        return (np.column_stack([u,np.zeros_like(u)]),
                np.column_stack([np.ones_like(u),np.zeros_like(u)]),
                np.zeros((len(u),2)))
    with pytest.raises(PipelineError,match='does not close'):
        sample_curve(open_curve,0.05)


def test_pathological_curve_rejected_before_large_allocation(monkeypatch):
    # A closed, smooth curve can still have an absurd finite arc length.
    # Reproduce the terabyte allocation path without risking test-runner OOM.
    arange=np.arange
    def bounded_arange(stop, *args, **kwargs):
        assert stop <= 100_000, 'attempted unbounded waypoint allocation'
        return arange(stop, *args, **kwargs)
    monkeypatch.setattr(np,'arange',bounded_arange)
    def huge_circle(u):
        theta=2*np.pi*u
        p=1e12*np.column_stack([np.cos(theta),np.sin(theta)])
        d=2*np.pi*1e12*np.column_stack([-np.sin(theta),np.cos(theta)])
        return p,d,-(2*np.pi)**2*p
    with pytest.raises(PipelineError,match='waypoint limit'):
        sample_curve(huge_circle,.05)


@pytest.mark.parametrize('spacing',[float('nan'),float('inf'),0,-1])
def test_invalid_sampling_spacing(spacing):
    with pytest.raises(PipelineError,match='spacing'):
        sample_curve(lambda u: None,spacing)


def test_nonfinite_dense_geometry_rejected():
    def bad(u):
        p=np.zeros((len(u),2));p[len(u)//2]=np.nan
        return p,np.ones_like(p),np.zeros_like(p)
    with pytest.raises(PipelineError,match='Nonfinite dense'):
        sample_curve(bad,.05)


def test_footprint_pose_allocation_is_bounded():
    import copy
    theta=np.linspace(0,2*np.pi,60)
    curve,_=scipy_spline(np.column_stack([3*np.cos(theta),3*np.sin(theta)]),0)
    tr=sample_curve(curve,.05)
    cfg=copy.deepcopy(CFG)
    cfg['map_processing']['validation_step']=1e-12
    m=OccupancyMap.load(ROOT/'maps/race1.pgm',ROOT/'maps/race1.yaml')
    with pytest.raises(PipelineError,match='pose sampling limit'):
        validate(tr,m,cfg)


@pytest.mark.skipif(not (importlib.util.find_spec('splinepy') and importlib.util.find_spec('cma')),
                    reason='Requires native dependencies')
def test_native_rejects_nonpositive_weights():
    from spatial_trajopt_racing.optimizer import RacelineOptim
    opt=RacelineOptim()
    opt.p_init=np.zeros(6)
    opt.W_init=np.ones(2)
    opt.U_init=np.array([.3,.6])
    x=np.r_[opt.p_init,[-1.0,0.0],np.zeros(2)]
    with pytest.raises(ValueError,match='weights must be positive'):
        opt.sample_NURBS(x,None)
