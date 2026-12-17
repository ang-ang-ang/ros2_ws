import io
import json
from pathlib import Path
from types import SimpleNamespace
import threading
import time
from zipfile import ZipFile

import cv2
import numpy as np
import pytest
from fastapi.testclient import TestClient
from scipy.spatial.transform import Rotation
import yaml

from robot_demo.calibration.core import (Board, RobotModel, angle, camera_matrix, detect, depth_plane,
    homogeneous, motion_diversity, solve_handeye, solve_intrinsics, stationary_joint_sample)
from robot_demo.calibration.engine import Capture, Config, Engine
from robot_demo.calibration.server import create_app
from robot_demo.calibration.sources import MockSource, RosSource, Frame, validate_frame
from robot_smoke.waist_kinematics import WaistModel

cv2.setNumThreads(1)
ROOT=Path(__file__).resolve().parents[2]
BASELINE=ROOT/'artifacts/camera_calibration_20261216'
BOARD=Board(columns=8,rows=5,square_mm=100)


def info():
    return {'width':640,'height':480,'k':[620.,0,320.,0,622.,240.,0,0,1.],
            'd':[-.025,.01,.0002,-.0001,-.001],'distortion_model':'plumb_bob',
            'header':{'frame_id':'test_optical'}}


def intrinsic_samples(noise=.04):
    rng=np.random.default_rng(123);k,d=camera_matrix(info());samples=[]
    for i in range(42):
        rot=rng.uniform([-.65,-.65,-.4],[.65,.65,.4]);R=Rotation.from_rotvec(rot).as_matrix()
        center=np.array([.35,.2,0.]);target=np.r_[rng.uniform(-.37,.37),rng.uniform(-.27,.27),rng.uniform(1.5,2.4)]
        t=target-R@center
        corners=cv2.projectPoints(BOARD.points(),rot,t,k,d)[0].reshape(-1,2)
        corners+=rng.normal(0,noise,corners.shape)
        samples.append({'id':str(i),'role':'train' if i<30 else 'validation','corners':corners.tolist()})
    return samples


def handeye_samples(noise=0.):
    rng=np.random.default_rng(99);k,d=camera_matrix(info())
    X=homogeneous(Rotation.from_euler('xyz',[.1,-.2,.15]).as_matrix(),[.04,.02,.08])
    Y=homogeneous(Rotation.from_euler('xyz',[.02,.1,-.05]).as_matrix(),[.7,-.2,.9])
    samples=[]
    for i in range(26):
        r=rng.uniform(-.5,.5,3);t=np.r_[rng.uniform(-.25,.1),rng.uniform(-.15,.1),rng.uniform(1.3,2.2)]
        C=homogeneous(Rotation.from_rotvec(r).as_matrix(),t);G=Y@np.linalg.inv(C)@np.linalg.inv(X)
        corners=cv2.projectPoints(BOARD.points(),r,t,k,d)[0].reshape(-1,2)
        corners+=rng.normal(0,noise,corners.shape)
        samples.append({'id':str(i),'role':'train' if i<20 else 'validation','corners':corners.tolist(),'B_T_G':G.tolist()})
    return samples,X


def test_intrinsic_fit_recovers_known_parameters_with_independent_validation():
    result=solve_intrinsics(BOARD,intrinsic_samples(),info())
    assert result['status']=='candidate_pass',result
    assert result['K'][0][0]==pytest.approx(620,rel=.01)
    assert result['K'][1][1]==pytest.approx(622,rel=.01)
    assert result['validation']['max_px']<.2
    assert len(result['training']['per_view'])==30
    assert len(result['validation']['per_view'])==12


def test_intrinsic_holdout_corruption_is_not_hidden_by_training_fit():
    samples=intrinsic_samples()
    for s in samples:
        if s['role']=='validation':
            corners=np.array(s['corners']);corners[::2,0]+=5;s['corners']=corners.tolist()
    r=solve_intrinsics(BOARD,samples,info())
    assert r['status']=='needs_review' and r['validation']['max_px']>1
    assert r['training']['max_px']<.2


def test_insufficient_or_repeated_views_rejected():
    samples=intrinsic_samples()
    with pytest.raises(ValueError,match='独立验证'):solve_intrinsics(BOARD,[s for s in samples if s['role']=='train'],info())
    for s in samples:s['corners']=samples[0]['corners']
    with pytest.raises(ValueError,match='覆盖不足'):solve_intrinsics(BOARD,samples,info())


@pytest.mark.parametrize('method',['park','tsai','horaud'])
def test_handeye_transform_direction_and_units(method):
    samples,X=handeye_samples(.01)
    result=solve_handeye(BOARD,samples,info(),method)
    actual=np.array(result['G_T_C'])
    assert result['status']=='candidate_pass'
    assert np.linalg.norm(actual[:3,3]-X[:3,3])<.001
    assert angle(actual,X)<.05
    assert result['validation']['max_position_mm']<1
    assert result['point_convention']=='p_G = G_T_C @ p_C'


def test_handeye_refuses_single_axis_rotations():
    samples,_=handeye_samples()
    for i,s in enumerate(samples):s['B_T_G']=homogeneous(Rotation.from_rotvec([0,0,i*.04]).as_matrix(),[i*.01,0,0]).tolist()
    assert not motion_diversity(samples)['sufficient']
    with pytest.raises(ValueError,match='旋转激励不足'):solve_handeye(BOARD,samples,info())


def test_handeye_wrong_heldout_board_origin_fails_validation():
    samples,_=handeye_samples()
    for s in samples:
        if s['role']=='validation':s['corners']=s['corners'][::-1]
    r=solve_handeye(BOARD,samples,info())
    assert r['status']=='needs_review' and r['validation']['max_rotation_deg']>170


def test_full_robot_fk_matches_waist_and_includes_moving_body():
    groups=yaml.safe_load((BASELINE/'robot_model.yaml').read_text())['robot_model']['groups']
    model=RobotModel(BASELINE/'robot.urdf',groups);waist=WaistModel(BASELINE/'robot.urdf')
    positions={name:0. for group in groups.values() for name in group['joints']}
    q=[-20.,-50.,25.,1.,3.]
    for i,v in enumerate(q):positions[f'body_joint_{i+1}']=np.radians(v)
    body,_=model.fk(positions,'body')
    assert body==pytest.approx(np.array(waist.fk(q)),abs=1e-12)
    old={key:model.fk(positions,key)[0] for key in ('head','left','right')}
    positions['body_joint_5']+=.1
    for key in old:assert angle(old[key],model.fk(positions,key)[0])>5
    del positions['body_joint_1']
    with pytest.raises(ValueError,match='缺少'):model.fk(positions,'left')


def test_stationarity_rejects_clock_skew_and_movement():
    history=[{'stamp':10+i*.01,'positions':{'q':0.}} for i in range(61)]
    _,quality=stationary_joint_sample(history,10.59)
    assert quality['joint_image_skew_ms']<1
    with pytest.raises(ValueError,match='时间差'):stationary_joint_sample(history,12.)
    history[-5]['positions']['q']=.003
    with pytest.raises(ValueError,match='尚未停稳'):stationary_joint_sample(history,10.59)
    with pytest.raises(ValueError,match='窗口不足'):stationary_joint_sample(history[-3:],10.59)


def test_depth_scale_plane_and_invalid_units():
    f=MockSource().frame('head',BOARD,'depth')
    r=depth_plane(f.image,f.info,.0001,[.3,.3,.7,.7],650.)
    assert r['median_z_mm']==pytest.approx(650.) and abs(r['bias_mm'])<1e-6
    assert r['plane_rms_mm']<1e-5 and r['reference_valid']
    with pytest.raises(ValueError,match='ROI'):depth_plane(f.image,f.info,.0001,[.8,.1,.2,.9])
    with pytest.raises(ValueError,match='尺度'):depth_plane(f.image,f.info,float('nan'),[.3,.3,.7,.7])
    with pytest.raises(ValueError,match='不足'):depth_plane(np.zeros_like(f.image),f.info,.0001,[.3,.3,.7,.7])


def test_big_endian_depth_and_row_padding_decode_without_ros():
    source=RosSource.__new__(RosSource);source.lock=threading.Lock();now=time.monotonic();stamp=time.time()
    arr=np.array([[1234,6500],[32000,5]],dtype='>u2');raw=np.zeros((2,6),np.uint8);raw[:,:4]=arr.view(np.uint8).reshape(2,4)
    msg=SimpleNamespace(height=2,width=2,step=6,is_bigendian=True,encoding='16UC1',data=raw.tobytes(),
        header=SimpleNamespace(stamp=SimpleNamespace(sec=int(stamp),nanosec=int(stamp%1*1e9)),frame_id='test'))
    ci={**info(),'width':2,'height':2,'header':{'frame_id':'test'}}
    source.images={('head','depth'):(msg,now,1,'test')};source.infos={('head','depth'):(ci,now,stamp)}
    frame=source.frame('head',stream='depth')
    assert np.array_equal(frame.image,np.array([[1234,6500],[32000,5]],np.uint16))


def test_bad_camera_metadata_and_stale_frame_are_rejected():
    f=MockSource().frame('head',BOARD);f.info['width']=100
    with pytest.raises(ValueError,match='分辨率'):validate_frame(f)
    f=MockSource().frame('head',BOARD);f.received-=2
    with pytest.raises(ValueError,match='过期'):validate_frame(f)
    v=info();v['d']+=[.1,0,0]
    with pytest.raises(ValueError,match='额外'):camera_matrix(v)


@pytest.fixture
def client(tmp_path):
    with TestClient(create_app('calibration-test',tmp_path)) as c:
        c.headers['Authorization']='Bearer calibration-test'
        yield c


def config(mode='intrinsics',**kwargs):
    return {**dict(name='标定测试',camera='head',mode=mode,board=BOARD.model_dump(),serial_confirmed=True),**kwargs}


def test_api_auth_origin_no_motion_routes_and_configuration(client):
    assert client.get('/api/status',headers={'Authorization':'Bearer bad'}).status_code==401
    assert client.post('/api/session',headers={'Origin':'http://evil.example'},json={'token':'calibration-test'}).status_code==403
    assert client.post('/api/control/power-on',json={'part':'l'}).status_code==404
    status=client.get('/api/status').json()
    assert status['board_default']=={'columns':8,'rows':5,'square_mm':100}
    assert status['hardware_access']=='read_only_unless_auto_started'
    assert client.post('/api/sessions',json=config(serial_confirmed=False)).status_code==422


def test_capture_roundtrip_roles_staleness_and_original_export(client):
    response=client.post('/api/sessions',json=config());assert response.status_code==201,response.text
    ident=response.json()['id']
    response=client.post(f'/api/sessions/{ident}/capture',json={});assert response.status_code==200,response.text
    s=response.json();sample=s['samples'][0]
    assert len(sample['corners'])==40
    response=client.post(f'/api/sessions/{ident}/capture',json={});assert response.status_code==422
    s=client.patch(f'/api/sessions/{ident}/samples/{sample["id"]}',json={'role':'validation','reverse':True}).json()
    assert s['revision']==2 and s['counts']['validation']==1
    with ZipFile(io.BytesIO(client.get(f'/api/sessions/{ident}/export.zip').content)) as z:
        image=cv2.imdecode(np.frombuffer(z.read('images/'+sample['image_file']),np.uint8),cv2.IMREAD_COLOR)
        assert image.shape==(480,640,3)
        metadata=json.loads(z.read('session.json'));assert metadata['samples'][0]['reverse']
    assert client.get('/api/sessions/../../etc/passwd').status_code in (404,422)


def test_handeye_requires_explicit_mount_and_fixed_board(client):
    assert client.post('/api/sessions',json=config('handeye')).status_code==422
    s=client.post('/api/sessions',json=config('handeye',mount='head',board_and_base_fixed=True)).json()
    v=client.post(f'/api/sessions/{s["id"]}/capture',json={})
    assert v.status_code==200,v.text
    assert 'B_T_G' in v.json()['samples'][0]
    assert v.json()['samples'][0]['synchronization']['joint_image_skew_ms']<80


def test_depth_requires_scale_confirmation_and_known_reference(client):
    assert client.post('/api/sessions',json=config('depth')).status_code==422
    s=client.post('/api/sessions',json=config('depth',depth_scale_m=.0001,depth_scale_confirmed=True)).json()
    assert client.post(f'/api/sessions/{s["id"]}/capture',json={'expected_mm':650.}).status_code==422
    r=client.post(f'/api/sessions/{s["id"]}/capture',json={});assert r.status_code==200,r.text


def test_persistent_session_reload_and_intrinsic_change_refusal(tmp_path):
    source=MockSource();engine=Engine(source,tmp_path);s=engine.create(Config(**config()))
    engine.capture(s['id'],Capture());engine.close()
    engine=Engine(source,tmp_path);assert engine.detail(s['id'])['counts']['train']==1
    engine.sessions[s['id']]['camera_info']['k'][0]+=1
    with pytest.raises(ValueError,match='已变化'):engine.capture(s['id'],Capture())
    engine.close()


def test_async_solve_marks_result_stale_if_samples_change(tmp_path,monkeypatch):
    engine=Engine(MockSource(),tmp_path);s=engine.create(Config(**config()));s=engine.capture(s['id'],Capture())
    started=threading.Event();release=threading.Event()
    def solve(*args):
        started.set();release.wait(3)
        return {'kind':'intrinsics_validation','status':'needs_review'}
    monkeypatch.setattr('robot_demo.calibration.engine.solve_intrinsics',solve)
    job=engine.submit(s['id'],'validate_intrinsics');assert started.wait(2)
    with pytest.raises(ValueError,match='已有求解'):engine.submit(s['id'],'validate_intrinsics')
    engine.change_sample(s['id'],s['samples'][0]['id'],role='validation');release.set()
    for _ in range(100):
        if engine.job(job['id'])['status']!='running':break
        time.sleep(.01)
    assert engine.job(job['id'])['status']=='succeeded'
    assert engine.detail(s['id'])['result']['stale']
    engine.close()


def depth_dataset():
    samples=[]
    for i,raw in enumerate([400,600,800,500,700]):
        samples.append({'id':str(i),'role':'train' if i<3 else 'validation',
                        'quality':{'expected_z_mm':raw*1.002+2,'median_raw':raw,'reference_valid':True}})
    return {'samples':samples,'config':{'depth_scale_m':.001}}


def test_depth_scale_fit_units_independent_validation_and_degeneracy():
    s=depth_dataset();r=Engine._solve_depth(s,True)
    assert r['status']=='candidate_pass'
    assert r['scale_m_per_raw_unit']==pytest.approx(.001002)
    assert r['bias_m']==pytest.approx(.002)
    s['samples'][-1]['quality']['expected_z_mm']+=10
    assert Engine._solve_depth(s,True)['status']=='needs_review'
    s=depth_dataset()
    for sample in s['samples']:sample['quality']['median_raw']=650
    with pytest.raises(ValueError,match='原始深度'):Engine._solve_depth(s,True)
    s=depth_dataset();s['samples'][-1]['quality']['reference_valid']=False
    with pytest.raises(ValueError,match='倾角'):Engine._solve_depth(s,True)


def test_missing_joint_in_stationary_window_is_a_clear_rejection():
    history=MockSource().joints();stamp=history[-1]['stamp']
    history[-3]['positions']={}
    with pytest.raises(ValueError,match='关节列表'):stationary_joint_sample(history,stamp)


def test_intrinsic_candidate_cannot_cross_camera_backend_or_stale_revision(tmp_path):
    engine=Engine(MockSource(),tmp_path)
    s=engine.create(Config(**config()));ident=s['id']
    r=solve_intrinsics(BOARD,intrinsic_samples(),info())
    r.update(revision=0,created=time.time())
    engine.sessions[ident]['result']=r
    setup=config('handeye',mount='head',board_and_base_fixed=True,intrinsics_session=ident)
    linked=engine.create(Config(**setup))
    assert linked['intrinsics_source']['session']==ident
    for field,value in [('revision',1),('backend','ros'),('serial','wrong')]:
        previous=engine.sessions[ident][field];engine.sessions[ident][field]=value
        with pytest.raises(ValueError,match='候选内参'):engine.create(Config(**setup))
        engine.sessions[ident][field]=previous
    setup.update(camera='wrist_a',mount='left')
    with pytest.raises(ValueError,match='候选内参'):engine.create(Config(**setup))
    engine.close()
