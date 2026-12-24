import copy
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace
from zipfile import ZipFile
import io

import numpy as np
import pytest
import yaml

from robot_demo.calibration.core import RobotModel, solve_handeye, Board
from robot_demo.calibration.engine import Engine, Capture
from robot_demo.calibration.rebuild import rebuild_session

ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/'artifacts/camera_calibration_20261216'
SOURCE=ROOT/'artifacts/auto_cancel_28_samples_20261217/session.json'
PROFILE=yaml.safe_load((ROOT/'calibration/profiles/f1_head.yaml').read_text())


def models():
    groups=yaml.safe_load((BASE/'robot_model.yaml').read_text())['robot_model']['groups']
    return RobotModel(BASE/'robot.urdf',groups),RobotModel(BASE/'robot.urdf',groups,PROFILE)


def test_profile_corrects_only_fk_head_axis_and_freezes_mapping():
    original,corrected=models();raw=json.loads(SOURCE.read_text())['samples'][0]['joint_positions_rad']
    before=copy.deepcopy(raw);raw['head_3']=.12;expected=copy.deepcopy(raw);expected['head_3']=-.12
    assert np.allclose(corrected.fk(raw,'head')[0],original.fk(expected,'head')[0])
    assert not np.allclose(corrected.fk(raw,'head')[0],original.fk(raw,'head')[0])
    assert np.allclose(corrected.fk(raw,'left')[0],original.fk(raw,'left')[0])
    assert raw=={**before,'head_3':.12}
    assert corrected.urdf_sha256==original.sha256 and corrected.sha256!=original.sha256
    assert corrected.metadata()['joint_signs']['head_joint_3']==-1


@pytest.mark.parametrize('field,value',[('urdf_sha256','wrong'),('joint_signs',{'head_joint_3':0}),
    ('joint_signs',{'bad_joint':-1}),('joint_signs',{'head_joint_3':True})])
def test_wrong_profile_rejected(field,value):
    original,_=models();bad={**PROFILE,field:value}
    with pytest.raises(ValueError):RobotModel(original.path,original.groups,bad)


def seed(tmp_path):
    s=json.loads(SOURCE.read_text());folder=tmp_path/s['id'];folder.mkdir()
    raw=SOURCE.read_bytes();(folder/'session.json').write_bytes(raw)
    for entry in s['samples']:(folder/entry['image_file']).write_bytes(b'preserved raw PNG bytes')
    return s,folder,raw


def test_rebuild_keeps_raw_data_and_solves_independent_validation(tmp_path):
    original,corrected=models();old,folder,raw=seed(tmp_path)
    new=rebuild_session(tmp_path,old['id'],corrected,'head auto ex 1 · J3修正')
    assert not new['config']['record_depth']
    assert new['id']!=old['id'] and new['result'] is None
    assert (folder/'session.json').read_bytes()==raw
    assert new['derived_from']['session_json_sha256']==sha256(raw).hexdigest()
    for a,b in zip(old['samples'],new['samples']):
        for key in ('joint_positions_rad','image_stamp','joint_stamp','synchronization','corners','role'):
            assert a[key]==b[key]
        assert b['fk_rebuild']['source_B_T_G']==a['B_T_G']
        assert (tmp_path/new['id']/b['image_file']).read_bytes()==(folder/a['image_file']).read_bytes()
    result=solve_handeye(Board.model_validate(new['config']['board']),new['samples'],new['solve_camera_info'],'park')
    assert result['status']=='candidate_pass'
    assert result['validation']['max_position_mm']<1.6
    assert result['validation']['max_rotation_deg']<.13
    engine=Engine(SimpleNamespace(backend='ros'),tmp_path,corrected)
    try:
        for operation in (lambda:engine.submit(old['id'],'handeye'),lambda:engine.capture(old['id'],Capture())):
            with pytest.raises(ValueError,match='模型已变化'):operation()
        new['result']={**result,'revision':new['revision']};engine.sessions[new['id']]=new
        with ZipFile(io.BytesIO(engine.export(new['id']))) as archive:
            candidate=yaml.safe_load(archive.read('candidate_handeye.yaml'))
            assert candidate['kinematics']['joint_signs']['head_joint_3']==-1
            assert candidate['derived_from']['session_id']==old['id']
            assert len([x for x in archive.namelist() if x.startswith('images/')])==28
    finally:engine.close()


def test_rebuild_preserves_paired_depth_files_and_metadata(tmp_path):
    _,corrected=models();s,folder,_=seed(tmp_path)
    entry=s['samples'][0];prefix='depth/'+entry['id'];(folder/'depth').mkdir()
    entry['rgbd']={'depth':{'image_file':prefix+'.png','metadata_file':prefix+'.json'},
                   'cross_validation_ready':True,'pairing':{'skew_ms':4.}}
    (folder/(prefix+'.png')).write_bytes(b'original lossless depth bytes')
    metadata=json.dumps(entry['rgbd']).encode();(folder/(prefix+'.json')).write_bytes(metadata)
    s['config']['record_depth']=True;(folder/'session.json').write_text(json.dumps(s))
    source_bytes=(folder/'session.json').read_bytes()
    new=rebuild_session(tmp_path,s['id'],corrected,'RGB-D FK rebuild')
    assert new['config']['record_depth']
    assert new['samples'][0]['rgbd']==entry['rgbd']
    assert (tmp_path/new['id']/(prefix+'.png')).read_bytes()==b'original lossless depth bytes'
    assert (tmp_path/new['id']/(prefix+'.json')).read_bytes()==metadata
    assert (folder/'session.json').read_bytes()==source_bytes


def test_rebuild_rejects_missing_raw_feedback_without_creating_copy(tmp_path):
    _,corrected=models();s,folder,_=seed(tmp_path)
    del s['samples'][4]['joint_positions_rad']
    (folder/'session.json').write_text(json.dumps(s))
    with pytest.raises(ValueError,match='原始同步反馈'):rebuild_session(tmp_path,s['id'],corrected,'bad')
    assert list(tmp_path.iterdir())==[folder]
