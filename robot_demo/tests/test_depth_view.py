"""Projection equivalence, display-only filling and native optical-space picking."""
import copy
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from fastapi.testclient import TestClient

from robot_demo.server.app import create_app
from robot_demo.server.depth_view import align_depth, colorize_depth, depth_rays, fill_display_holes, project_optical
from robot_demo.server.perception import pick_xyz
from robot_demo.server.settings import Settings


@pytest.mark.parametrize('count',[4,5,8,12,14])
def test_projection_matches_opencv_with_distortion(count):
    rng=np.random.default_rng(8)
    xyz=rng.uniform([-.5,-.3,.4],[.5,.3,3],(2000,3))
    k=np.array([[680.,0,641.],[0,682.,359.],[0,0,1.]])
    d=np.array([-.03,.015,.001,-.0008,-.002,.003,-.001,.0002,.0001,-.0002,.0002,-.0001,.005,-.006])[:count]
    expected=cv2.projectPoints(xyz,np.zeros(3),np.zeros(3),k,d)[0].reshape(-1,2)
    assert project_optical(xyz,k,d)==pytest.approx(expected,abs=1e-9)


def camera(width,height):
    return {'width':width,'height':height,'k':[80.,0,width/2,0,81.,height/2,0,0,1.],
            'd':[-.02,.01,.001,-.001,.002],'distortion_model':'plumb_bob'}


def reference_alignment(depth,di,ci,T):
    v,u=np.nonzero(np.isfinite(depth)&(depth>.05)&(depth<8));z=depth[v,u]
    rays=cv2.undistortPoints(np.c_[u,v].astype(np.float32).reshape(-1,1,2),np.array(di['k']).reshape(3,3),np.array(di['d'])).reshape(-1,2)
    xyz=np.c_[rays,np.ones(len(z))]*z[:,None];xyz=xyz@T[:3,:3].T+T[:3,3];xyz=xyz[xyz[:,2]>.05]
    uv=np.rint(cv2.projectPoints(xyz,np.zeros(3),np.zeros(3),np.array(ci['k']).reshape(3,3),np.array(ci['d']))[0].reshape(-1,2)).astype(int)
    w,h=ci['width'],ci['height'];valid=(uv[:,0]>=0)&(uv[:,0]<w)&(uv[:,1]>=0)&(uv[:,1]<h)
    result=np.full((h,w),np.inf,np.float32);np.minimum.at(result,(uv[valid,1],uv[valid,0]),xyz[valid,2]);result[~np.isfinite(result)]=0
    return result


def test_cached_alignment_matches_reference_and_rebuilds_for_new_intrinsics():
    rng=np.random.default_rng(5);depth=rng.uniform(.3,3,(48,64)).astype(np.float32);depth[::3,::3]=0
    di,ci=camera(64,48),camera(128,72);ci['k'][0]=150;ci['k'][4]=150
    T=np.eye(4);T[0,3]=-.024
    depth_rays.cache_clear()
    for shift in [0,0,2]:
        config=copy.deepcopy(di);config['k'][2]+=shift
        assert np.array_equal(align_depth(depth,config,ci,T),reference_alignment(depth,config,ci,T))
    assert depth_rays.cache_info().misses==2
    assert depth_rays.cache_info().hits==1


def test_display_fill_only_closes_small_consistent_holes_and_keeps_measurements():
    z=np.ones((9,9),np.float32);z[:,5:]=2;z[4,2]=0;z[4,4]=0
    original=z.copy();display=fill_display_holes(z)
    assert display[4,2]==pytest.approx(1)
    assert display[4,4]==0 # inconsistent foreground/background edge
    assert np.array_equal(z,original)
    visual,scale=colorize_depth(display,'auto')
    assert visual.shape==(9,9,3) and not visual[4,4].any()
    assert scale[0]<=1 and scale[1]>=2
    invalid=np.zeros((4,4),np.float32);invalid[0,0]=np.nan
    visual,scale=colorize_depth(invalid,'auto')
    assert not visual.any() and scale==[0.,3.]


@pytest.fixture
def client():
    with TestClient(create_app(Settings(token='depth-test',lease_seconds=30)),headers={'Authorization':'Bearer depth-test'}) as c:yield c


def test_native_depth_pick_uses_internal_optical_transform_and_saved_raw_values(client,monkeypatch):
    backend=client.app.state.controller.backend;p=backend.perception;raw=p.raw
    def shifted():
        color,depth,T,joint,sync,error=raw();T[0,3]=.024;T[2,3]=.003
        return color,depth,T,joint,sync,error
    monkeypatch.setattr(p,'raw',shifted)
    before=copy.deepcopy(backend.parts)
    response=client.get('/api/perception/head/frame?depth_view=native&depth_range=auto&include_references=false')
    assert response.status_code==200,response.text
    frame=response.json();assert frame['depth_pixel_space']=='depth' and not frame['display_only_fill']
    assert frame['gripper_references']=={} and frame['processing_ms']>=0
    cache=p.cache[frame['frame_id']];u,v=frame['depth_width']//2,frame['depth_height']//2
    expected,_=pick_xyz(cache['native'],cache['depth_info'],u,v)
    color=(cache['color_T_depth']@np.r_[expected,1])[:3]
    result=client.post('/api/perception/head/point',json={'frame_id':frame['frame_id'],'u':u,'v':v,'space':'depth'})
    assert result.status_code==200,result.text
    point=result.json();assert point['pixel_space']=='depth'
    assert point['camera_xyz_m']==pytest.approx(color)
    assert point['base_xyz_m']==pytest.approx((cache['B_T_C']@np.r_[color,1])[:3])
    assert cache['aligned'] is None and frame['alignment_deferred']
    assert frame['aligned_depth_valid_fraction'] is None
    result=client.post('/api/perception/head/point',json={'frame_id':frame['frame_id'],'u':u,'v':v,'space':'color'})
    assert result.status_code==200,result.text
    assert cache['aligned'] is not None
    for view in ('aligned','aligned_raw'):
        image=client.get('/api/perception/head/frame?depth_view='+view).json()
        assert image['depth_pixel_space']=='color'
        assert image['display_only_fill']==(view=='aligned')
        assert image['depth_width']==image['width']
        saved=p.cache[image['frame_id']]
        assert np.array_equal(saved['native'],cache['native'])
        assert np.array_equal(saved['aligned'],cache['aligned'])
    assert backend.parts==before and backend.owned is None


def test_native_video_does_not_project_and_concurrent_rgb_picks_share_the_saved_snapshot(client,monkeypatch):
    from concurrent.futures import ThreadPoolExecutor
    import robot_demo.server.perception as module
    p=client.app.state.controller.backend.perception;original=module.align_depth;calls=[]
    def measured(*args):
        calls.append(True)
        time.sleep(.03) # concurrent point requests must share this work
        return original(*args)
    monkeypatch.setattr(module,'align_depth',measured)
    image=p.capture('native','auto',False);saved=p.cache[image['frame_id']]
    assert not calls
    expected=reference_alignment(saved['native'],saved['depth_info'],saved['info'],saved['color_T_depth'])
    # New captures and joint feedback cannot change the retained image or pose.
    before=saved['B_T_C'].copy()
    client.app.state.controller.backend.parts['h']['degrees'][0]+=1
    next_image=p.capture('native','3',False)
    assert next_image['frame_id']!=image['frame_id'] and not calls
    u,v=image['width']//2,image['height']//2
    with ThreadPoolExecutor(max_workers=4) as pool:
        points=list(pool.map(lambda _:p.point(image['frame_id'],u,v,'color'),range(4)))
    assert len(calls)==1 and np.array_equal(saved['aligned'],expected)
    xyz,_=pick_xyz(expected,saved['info'],u,v)
    for result in points:
        assert result['camera_xyz_m']==pytest.approx(xyz)
        assert result['base_xyz_m']==pytest.approx((before@np.r_[xyz,1])[:3])
    assert client.app.state.controller.backend.owned is None


def test_slow_aligned_reader_does_not_queue_native_video_or_replace_its_cache(client,monkeypatch):
    from concurrent.futures import ThreadPoolExecutor
    import threading
    import robot_demo.server.perception as module
    p=client.app.state.controller.backend.perception;original=module.align_depth
    entered,release=threading.Event(),threading.Event()
    # Fix only the capture-cache clock to make reuse independent of machine load.
    monkeypatch.setattr(module,'time',SimpleNamespace(monotonic=lambda:100.,time=time.time))
    def delayed(*args):
        entered.set();assert release.wait(timeout=3)
        return original(*args)
    monkeypatch.setattr(module,'align_depth',delayed)
    with ThreadPoolExecutor(max_workers=2) as pool:
        aligned=pool.submit(p.capture,'aligned_raw','3',False)
        try:
            assert entered.wait(timeout=2)
            native=pool.submit(p.capture,'native','auto',False).result(timeout=2)
            assert not aligned.done() and native['alignment_deferred']
        finally:release.set()
        image=aligned.result(timeout=2)
    assert image['depth_pixel_space']=='color'
    assert p.capture('native','auto',False)['frame_id']==native['frame_id']
    assert p.capture('aligned_raw','3',False)['frame_id']==image['frame_id']


def test_capture_rate_cache_is_measured_from_generation_start(client,monkeypatch):
    import robot_demo.server.perception as module
    p=client.app.state.controller.backend.perception;clock=[time.monotonic()];raw=p.raw
    def delayed_raw():
        result=raw();clock[0]+=.08;return result
    monkeypatch.setattr(module,'time',SimpleNamespace(monotonic=lambda:clock[0],time=time.time))
    monkeypatch.setattr(p,'raw',delayed_raw)
    first=p.capture();clock[0]+=.05 # next 8 Hz request, 130 ms after prior start
    second=p.capture()
    assert second['frame_id']!=first['frame_id']
    assert p.capture()['frame_id']==second['frame_id'] # same-period readers reuse work


def test_bad_view_range_and_pixel_space_are_rejected(client):
    assert client.get('/api/perception/head/frame?depth_view=unknown').status_code==422
    assert client.get('/api/perception/head/frame?depth_range=-1').status_code==422
    frame=client.get('/api/perception/head/frame').json()
    assert frame['depth_pixel_space']=='color' and not frame['display_only_fill'] # legacy API
    assert client.post('/api/perception/head/point',json={'frame_id':frame['frame_id'],'u':0,'v':0,'space':'unknown'}).status_code==422


def test_nonfinite_depth_is_never_returned_as_a_measurement():
    z=np.full((5,5),np.nan,np.float32)
    with pytest.raises(ValueError,match='无有效深度'):pick_xyz(z,camera(5,5),2,2)
    z[:]=1;z[2,2]=np.inf
    xyz,quality=pick_xyz(z,camera(5,5),2,2)
    assert np.isfinite(xyz).all() and quality['method']=='consistent_5x5_median'
