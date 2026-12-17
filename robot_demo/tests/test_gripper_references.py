import copy
import json
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient
from scipy.spatial.transform import Rotation

from robot_demo.server.app import create_app
from robot_demo.server.gripper import GripperReferences
from robot_demo.server.settings import Settings


@pytest.fixture
def client():
    with TestClient(create_app(Settings(token='gripper-test')),headers={'Authorization':'Bearer gripper-test'}) as c:yield c


def test_surface_references_lie_on_documented_mesh_triangles_and_no_double_flange_offset(client):
    config=client.get('/api/gripper/references').json()
    for part,profile in config['profiles'].items():
        for key in ('finger_d','finger_u'):
            p=profile['points'][key];vertices=np.array(p['triangle_vertices_flange_mm'])
            assert np.mean(vertices,axis=0)==pytest.approx(p['offset_mm'])
            assert p['offset_mm'][2]==pytest.approx(172,abs=.001)
            assert p['surface_point'] and not p['virtual']
        assert profile['points']['midpoint']['virtual']
        assert profile['points']['midpoint']['offset_mm']==pytest.approx(np.mean([profile['points'][k]['offset_mm'] for k in ('finger_d','finger_u')],axis=0))
    assert config['calibrated_tcp'] is False


def test_current_coordinates_use_flange_rotation_and_translation(client):
    state=client.get('/api/endpoint/state?part=l').json();refs=state['gripper_references']
    R=Rotation.from_quat(state['quaternion_xyzw']).as_matrix()
    for p in refs['points'].values():
        expected=np.array(state['flange_xyz_mm'])+R@np.array(p['offset_mm'])
        assert p['base_xyz_mm']==pytest.approx(expected,abs=1e-8)
    assert refs['opening_compensated'] is False


def test_picked_point_keeps_same_frame_arm_pose_after_arm_moves(client):
    backend=client.app.state.controller.backend;frame=client.get('/api/perception/head/frame').json()
    before=copy.deepcopy(frame['gripper_references'])
    backend.parts['l']['degrees'][0]+=5
    response=client.post('/api/perception/head/point',json={'frame_id':frame['frame_id'],'u':320,'v':240})
    assert response.status_code==200,response.text
    picked=response.json()
    assert picked['gripper_references']==before
    current=client.get('/api/endpoint/state?part=l').json()['gripper_references']
    assert np.linalg.norm(np.array(current['points']['finger_d']['base_xyz_mm'])-before['l']['points']['finger_d']['base_xyz_mm'])>1
    assert picked['image_stamp']==frame['image_stamp']


def test_projection_respects_optical_pose_and_marks_hidden_or_out_of_image(client):
    gripper=client.app.state.controller.backend.endpoint.gripper
    from robot_demo.server.endpoint import positions
    q=positions(client.app.state.controller.backend.snapshot());refs=gripper.at(q,'l');p=np.array(refs['points']['finger_d']['base_xyz_mm'])/1000
    B_T_C=np.eye(4);B_T_C[:3,3]=p-[0,0,1]
    info={'width':5,'height':5,'k':[100,0,2,0,100,2,0,0,1],'d':[0]*5,'distortion_model':'plumb_bob'}
    projected=gripper.project(q,B_T_C,info,np.ones((5,5)))['l']['points']['finger_d']
    assert projected['pixel']==pytest.approx([2,2],abs=1e-5)
    assert projected['in_image'] and projected['projected_depth_difference_mm']==pytest.approx(0)
    B_T_C[:3,3]=p+[0,0,1]
    hidden=gripper.project(q,B_T_C,info,np.ones((5,5)))['l']['points']['finger_d']
    assert hidden['pixel'] is None and not hidden['in_image']


def test_custom_reference_is_explicit_and_bad_values_rejected(client):
    gripper=client.app.state.controller.backend.endpoint.gripper
    for values in (None,[0,0,501],[0,float('nan'),1],[1,2]):
        with pytest.raises(ValueError):gripper.reference('l','custom',values)
    custom=gripper.reference('l','custom',[1,2,3])
    assert custom['offset_mm']==[1,2,3] and custom['source']=='operator_supplied_not_calibrated'
    with pytest.raises(ValueError):gripper.reference('b','finger_d')
