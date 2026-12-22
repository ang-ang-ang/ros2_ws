"""Offline teleoperation collection and quality checks; no hardware or saved-data fixtures."""
import copy
import io
import json
import time
from types import SimpleNamespace
from zipfile import ZipFile

import cv2
import numpy as np
import pytest
from fastapi.testclient import TestClient
from scipy.spatial.transform import Rotation

from robot_demo.calibration.core import Board, camera_matrix, homogeneous, motion_diversity, solve_handeye
from robot_demo.calibration.engine import Capture, Config, Engine
from robot_demo.calibration.guidance import assessment, current_guidance, grid_coverage, view_metrics
from robot_demo.calibration.server import create_app
from robot_demo.calibration.sources import MockSource

BOARD=Board(columns=8,rows=5,square_mm=100)


def configuration(**kwargs):
    return dict(name='遥操作外参 · 离线',camera='wrist_a',mode='handeye',mount='right',
                board=BOARD.model_dump(),serial_confirmed=True,board_and_base_fixed=True,**kwargs)


def dataset():
    """Known eye-in-hand transform, fixed board, 24 training + 6 unseen poses inside image."""
    source=MockSource();info=source.frame('wrist_a',BOARD).info;k,d=camera_matrix(info)
    X=homogeneous(Rotation.from_euler('xyz',[.1,-.2,.15]).as_matrix(),[.04,.02,.08])
    Y=homogeneous(Rotation.from_euler('xyz',[.02,.1,-.05]).as_matrix(),[.7,-.2,.9])
    rng=np.random.default_rng(931);samples=[]
    for i in range(30):
        r=rng.uniform(-.5,.5,3);R=Rotation.from_rotvec(r).as_matrix()
        t=np.r_[rng.uniform(-.16,.16),rng.uniform(-.1,.1),rng.uniform(1.8,2.5)]-R@BOARD.points().mean(axis=0)
        C=homogeneous(R,t);G=Y@np.linalg.inv(C)@np.linalg.inv(X)
        points=cv2.projectPoints(BOARD.points(),r,t,k,d)[0].reshape(-1,2)
        samples.append({'id':f'sample-{i:02}','role':'train' if i<24 else 'validation',
                        'corners':points.tolist(),'B_T_G':G.tolist(),
                        'joint_positions_rad':{'q':i*.01},'joint_stamp':100+i,
                        'synchronization':{'joint_image_skew_ms':5.,'stationary_jitter_deg':.01,'window_seconds':.6}})
    return dict(id='offline-test',revision=30,config=configuration(),backend='ros',
                robot_model_sha256='known-model',solve_camera_info=info,samples=samples),X


@pytest.fixture
def client(tmp_path):
    with TestClient(create_app('offline-test-token',tmp_path,control_url='http://127.0.0.1:1')) as c:
        c.headers['Authorization']='Bearer offline-test-token'
        yield c


@pytest.mark.parametrize('count',[0,1,2])
def test_small_pose_sets_report_insufficient_without_svd_index_error(count):
    session,_=dataset()
    report=motion_diversity(session['samples'][:count])
    assert len(report['rotation_singular_values_deg'])==3
    assert not report['sufficient']


def test_view_metrics_and_grid_distinguish_complete_board_from_image_coverage():
    s,_=dataset();v=view_metrics(BOARD,s['samples'][0]['corners'],s['solve_camera_info'])
    assert v['complete'] and v['corner_count']==v['expected_corner_count']==40
    assert v['margin_px']>8 and v['reprojection_rms_px']<1e-4
    assert 1800<v['center_depth_mm']<2500
    grid=grid_coverage([s['samples'][0]],s['solve_camera_info'])
    assert grid['covered_cells']<9 and grid['missing_cells']
    assert len(grid['sample_hits'])==9 and max(grid['sample_hits'])==1
    for corners in (s['samples'][0]['corners'][:-1],[[float('nan'),1]]*40,[[-1,0]]*40):
        with pytest.raises(ValueError):view_metrics(BOARD,corners,s['solve_camera_info'])


def test_good_data_passes_precheck_with_coverage_advice_and_no_mutation():
    s,_=dataset();original=copy.deepcopy(s)
    a=assessment(s,SimpleNamespace(sha256='known-model'))
    assert a['ready_to_solve'],a['blockers']
    assert a['counts']==dict(train=24,validation=6,excluded=0)
    assert a['motion']['sufficient'] and a['views']['normal_x_span_deg']>20
    assert a['synchronization']['checked_samples']==30 and a['validation_overlap']==[]
    assert a['coverage']['train']['covered_cells']<9
    assert any('画面覆盖' in n for n in a['recommendations'])
    assert s==original


def test_pure_translation_and_duplicated_holdouts_are_rejected():
    s,_=dataset()
    for i,x in enumerate(s['samples']):x['B_T_G']=homogeneous(np.eye(3),[i*.01,0,0]).tolist()
    a=assessment(s)
    assert not a['ready_to_solve'] and not a['motion']['sufficient']
    s,_=dataset();s['samples'][-1]['B_T_G']=s['samples'][0]['B_T_G']
    a=assessment(s)
    assert not a['ready_to_solve'] and len(a['validation_overlap'])==1


@pytest.mark.parametrize('corruption',['corners','timing','joints','rigid_transform','blur'])
def test_bad_sample_is_named_and_exclusion_restores_precheck(corruption):
    s,_=dataset();sample=s['samples'][0]
    if corruption=='corners':sample['corners']=sample['corners'][:-1]
    if corruption=='timing':sample['synchronization']['joint_image_skew_ms']=180
    if corruption=='joints':del sample['joint_positions_rad']
    if corruption=='rigid_transform':sample['B_T_G'][0][0]=2
    if corruption=='blur':sample['quality']={'blur_score':10}
    a=assessment(s)
    assert not a['ready_to_solve'] and sample['id'] in a['invalid_sample_ids']
    sample['role']='excluded';s['revision']+=1
    assert assessment(s)['ready_to_solve']


def test_wrong_wrist_and_model_mismatch_are_visible():
    s,_=dataset();s['config']['mount']='left'
    a=assessment(s,SimpleNamespace(sha256='changed'))
    assert not a['ready_to_solve']
    assert any('法兰不匹配' in x for x in a['blockers'])
    assert any('模型已变化' in x for x in a['blockers'])


def test_live_guidance_requires_stationarity_and_distinct_pose():
    s,_=dataset();sample=s['samples'][0];G=np.array(sample['B_T_G'])
    q={'blur_score':100,'area_fraction':.03};f=SimpleNamespace(sequence=9)
    a=current_guidance(s,f,sample['corners'],q,{'ready':False,'error':'实际关节尚未停稳'},G)
    assert not a['capture_ready'] and any('停稳' in x for x in a['blockers'])
    assert any('重复' in x for x in a['blockers'])
    s['samples']=[]
    a=current_guidance(s,f,sample['corners'],q,{'ready':True},G)
    assert a['capture_ready'] and a['view']['complete']
    a=current_guidance(s,f,None,q,{'ready':True},G)
    assert not a['capture_ready'] and any('完整' in x for x in a['blockers'])


def test_api_manual_capture_without_control_service_and_after_feedback_failure(client,monkeypatch):
    s=client.post('/api/sessions',json=configuration()).json();ident=s['id']
    assert s['assessment']['counts']['train']==0
    r=client.get(f'/api/live/wrist_a?session_id={ident}&columns=3&rows=3').json()
    assert r['guidance']['capture_ready'] and r['quality']['corner_count']==40
    assert client.get(f'/api/live/wrist_b?session_id={ident}').status_code==422
    s=client.post(f'/api/sessions/{ident}/capture',json={}).json()
    assert s['assessment']['counts']['train']==1 and len(s['samples'][0]['joint_positions_rad'])>0
    assert not client.get(f'/api/live/wrist_a?session_id={ident}').json()['guidance']['capture_ready']
    assert client.post(f'/api/sessions/{ident}/capture',json={}).status_code==422
    client.post('/api/mock/advance')
    def moving():raise ValueError('实际关节尚未停稳')
    monkeypatch.setattr(client.app.state.source,'joints',moving)
    live=client.get(f'/api/live/wrist_a?session_id={ident}').json()
    assert not live['guidance']['capture_ready'] and '停稳' in live['guidance']['blockers'][0]
    assert client.post(f'/api/sessions/{ident}/capture',json={}).status_code==422
    assert client.get(f'/api/sessions/{ident}').json()['revision']==1
    assert client.get(f'/api/sessions/{ident}/assessment').json()['counts']['train']==1
    assert client.get(f'/api/sessions/{ident}/assessment',headers={'Authorization':'Bearer wrong'}).status_code==401
    assert not client.app.state.automation.status()['running']


def test_calibration_cookie_keeps_other_backend_and_control_login(client):
    client.headers.pop('Authorization')
    client.cookies.set('inex_calibration_ros','online-calibration')
    client.cookies.set('inex_session_ros','online-control')
    assert client.post('/api/session',json={'token':'offline-test-token'}).status_code==200
    assert client.cookies.get('inex_calibration_mock')=='offline-test-token'
    assert client.cookies.get('inex_calibration_ros')=='online-calibration'
    assert client.cookies.get('inex_session_ros')=='online-control'
    assert client.get('/api/status').status_code==200


def test_calibration_legacy_cookie_and_backend_isolation(client):
    client.headers.pop('Authorization')
    client.cookies.set('inex_calibration','offline-test-token')
    assert client.get('/api/status').status_code==200
    client.cookies.set('inex_calibration_mock','invalid')
    assert client.get('/api/status').status_code==401
    client.cookies.clear();client.cookies.set('inex_calibration_ros','offline-test-token')
    assert client.get('/api/status').status_code==401


def test_wrong_mount_api_does_not_save_or_claim_ready(client):
    config=configuration();config['mount']='left'
    s=client.post('/api/sessions',json=config).json();ident=s['id']
    r=client.get(f'/api/live/wrist_a?session_id={ident}').json()
    assert not r['guidance']['capture_ready'] and '法兰不匹配' in r['guidance']['blockers'][0]
    assert client.post(f'/api/sessions/{ident}/capture',json={}).status_code==422
    assert client.get(f'/api/sessions/{ident}').json()['revision']==0


def test_exact_handeye_quality_and_holdout_independence():
    s,X=dataset();original=copy.deepcopy(s['samples'])
    first=solve_handeye(BOARD,s['samples'],s['solve_camera_info'])
    assert first['status']=='candidate_pass'
    assert np.array(first['G_T_C'])==pytest.approx(X,abs=1e-6)
    q=first['quality_evaluation']
    assert q['method_consensus']['successful']==3 and q['method_consensus']['max_translation_mm']<.001
    assert q['training_subset_stability']['successful']==8
    assert not q['training_subset_stability']['is_confidence_interval']
    assert q['pixel_prediction']['validation']['max_px']<.001
    assert q['relative_motion_residual']['training']['rms_translation_mm']<.001
    assert s['samples']==original
    # Corrupt HELD-OUT feedback; training X, board Y, algorithm and subset fits must not change.
    for sample in s['samples'][24:]:sample['B_T_G'][0][3]+=.05
    second=solve_handeye(BOARD,s['samples'],s['solve_camera_info'])
    assert second['status']=='needs_review' and second['validation']['max_position_mm']>49
    assert first['G_T_C']==second['G_T_C']
    assert first['B_T_board_training_mean']==second['B_T_board_training_mean']
    assert q['method_comparison']==second['quality_evaluation']['method_comparison']
    assert q['training_subset_stability']==second['quality_evaluation']['training_subset_stability']
    assert second['quality_evaluation']['pixel_prediction']['validation']['max_px']>10


@pytest.mark.parametrize('problem',['algorithm_disagreement','subset_failure'])
def test_postfit_instability_cannot_receive_candidate_pass(problem,monkeypatch):
    from robot_demo.calibration import handeye_quality
    original=handeye_quality.fit_transform
    def unstable(robot,visual,method):
        if problem=='subset_failure' and len(robot)<24:raise ValueError('synthetic subset degeneracy')
        transform=original(robot,visual,method)
        if problem=='algorithm_disagreement' and method=='tsai':transform[0,3]+=.02
        return transform
    monkeypatch.setattr(handeye_quality,'fit_transform',unstable)
    s,_=dataset();result=solve_handeye(BOARD,s['samples'],s['solve_camera_info'])
    assert result['training']['max_position_mm']<.001
    assert result['validation']['max_position_mm']<.001
    assert result['status']=='needs_review' and result['quality_evaluation']['review_required']
    assert result['quality_evaluation']['warnings']


def wait_job(engine,job):
    deadline=time.monotonic()+10
    while time.monotonic()<deadline:
        result=engine.job(job['id'])
        if result['status']!='running':return result
        time.sleep(.01)
    pytest.fail('Offline solve did not finish')


def test_engine_solve_export_revision_and_reopen(tmp_path):
    source=MockSource();engine=Engine(source,tmp_path)
    try:
        s=engine.create(Config(**configuration()));ident=s['id']
        failed=wait_job(engine,engine.submit(ident,'handeye'))
        assert failed['status']=='failed' and '数据质量预检' in failed['error']
        assert engine.detail(ident)['samples']==[]
        for i in range(30):
            source.advance();s=engine.capture(ident,Capture(role='train' if i<24 else 'validation'))
        assert s['assessment']['ready_to_solve'],s['assessment']['blockers']
        job=wait_job(engine,engine.submit(ident,'handeye'))
        assert job['status']=='succeeded',job['error']
        assert job['result']['status']=='candidate_pass'
        s=engine.change_sample(ident,s['samples'][0]['id'],role='excluded')
        assert s['result']['stale'] and s['assessment']['counts']['train']==23
        with ZipFile(io.BytesIO(engine.export(ident))) as z:
            assert {'data_quality.json','handeye_quality.json','candidate_handeye.yaml'}<=set(z.namelist())
            assert json.loads(z.read('data_quality.json'))['revision']==31
            assert json.loads(z.read('handeye_quality.json'))['training_subset_stability']['successful']==8
            assert json.loads(z.read('handeye_quality.json'))['stale']
            assert json.loads(z.read('handeye_quality.json'))['result_revision']==30
            saved=json.loads(z.read('session.json'))
            assert saved['result']['stale'] and len(saved['samples'])==30
    finally:engine.close()
    reopened=Engine(source,tmp_path)
    try:
        s=reopened.detail(ident)
        assert s['result']['stale'] and s['assessment']['counts']['excluded']==1
    finally:reopened.close()
