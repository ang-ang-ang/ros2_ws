"""RGB-D evidence integrity and timestamp pairing; no ROS or robot motion."""
from collections import deque
import io
import json
import threading
import time
from types import SimpleNamespace
from zipfile import ZipFile

import cv2
from fastapi.testclient import TestClient
import numpy as np
import pytest

from robot_demo.calibration.core import Board
from robot_demo.calibration.engine import Capture, Config, Engine
from robot_demo.calibration.server import create_app
from robot_demo.calibration.sources import MockSource, RosSource


BOARD=Board(columns=8,rows=5,square_mm=100)


def config(camera='head',mode='intrinsics',**extra):
    return Config(name='RGB-D evidence',camera=camera,mode=mode,board=BOARD,
                  serial_confirmed=True,**extra)


class EvidenceSource(MockSource):
    def __init__(self,*,encoding='16UC1',skew=0.,unknown_geometry=False):
        super().__init__();self.encoding=encoding;self.skew=skew;self.unknown_geometry=unknown_geometry
        self.original=None
        if unknown_geometry:self.depth_scales={}

    def paired_depth(self,*args,**kwargs):
        f=super().paired_depth(*args,**kwargs)
        if self.encoding=='32FC1':
            f.image=f.image.astype(np.float32)*.0001;f.image[0,:5]=[np.nan,np.inf,-1.,0.,.12345679]
        else:f.image[0,:5]=[0,1,65432,6500,23]
        f.encoding=self.encoding;f.stamp+=self.skew;f.info_stamp=f.stamp
        self.original=f.image.copy();return f

    def depth_registration(self,*args):
        return {'T_color_depth':None,'source':'unavailable'} if self.unknown_geometry else super().depth_registration(*args)


@pytest.mark.parametrize('camera',['head','wrist_a','wrist_b'])
@pytest.mark.parametrize('mode',['intrinsics','handeye'])
def test_capture_pair_preserves_raw_values_and_robot_evidence(tmp_path,camera,mode):
    source=EvidenceSource();engine=Engine(source,tmp_path)
    extra={'mount':{'head':'head','wrist_a':'right','wrist_b':'left'}[camera],'board_and_base_fixed':True} if mode=='handeye' else {}
    session=engine.create(config(camera,mode,**extra));s=engine.capture(session['id'],Capture())
    sample=s['samples'][0];pair=sample['rgbd'];depth=pair['depth']
    stored=cv2.imread(str(tmp_path/s['id']/depth['image_file']),cv2.IMREAD_UNCHANGED)
    assert stored.dtype==np.uint16 and np.array_equal(stored,source.original)
    assert pair['color']['stamp']==sample['image_stamp']==depth['stamp']
    assert pair['color']['camera_info']==sample['camera_info']
    assert depth['scale_m_per_unit']==.0001 and not depth['aligned_to_color']
    assert not pair['pairing']['hardware_synchronized']
    assert s['rgbd_summary']=={'paired':1,'total':1,'cross_validation_ready':1,'max_skew_ms':0.}
    if mode=='handeye':assert 'B_T_G' in sample and 'joint_positions_rad' in sample
    assert json.loads((tmp_path/s['id']/depth['metadata_file']).read_text())==pair
    engine.close()


def test_float_depth_download_and_zip_preserve_nan_inf_and_precision(tmp_path):
    source=EvidenceSource(encoding='32FC1')
    with TestClient(create_app('rgbd-test',tmp_path,lambda:source)) as client:
        client.headers['Authorization']='Bearer rgbd-test'
        s=client.post('/api/sessions',json=config().model_dump()).json()
        response=client.post(f'/api/sessions/{s["id"]}/capture',json={});assert response.status_code==200,response.text
        s=response.json();sample=s['samples'][0];depth=sample['rgbd']['depth'];base=f'/api/sessions/{s["id"]}/samples/{sample["id"]}/depth'
        assert depth['image_file'].endswith('.npy') and depth['scale_m_per_unit']==1
        raw=client.get(base+'/raw');assert raw.status_code==200
        loaded=np.load(io.BytesIO(raw.content),allow_pickle=False)
        assert loaded.dtype==np.float32 and np.array_equal(loaded,source.original,equal_nan=True)
        response=client.get(base+'/preview.png');assert response.status_code==200
        preview=cv2.imdecode(np.frombuffer(response.content,np.uint8),cv2.IMREAD_COLOR)
        assert not preview[0,:4].any()
        with ZipFile(io.BytesIO(client.get(f'/api/sessions/{s["id"]}/export.zip').content)) as archive:
            manifest=json.loads(archive.read('rgbd_manifest.json'));entry=manifest['pairs'][0]
            assert archive.read(entry['depth_file'])==raw.content
            assert len(archive.read(entry['color_file']))>1000
            meta=json.loads(archive.read(entry['metadata_file']));assert meta['depth']['scale_m_per_unit']==1
            assert 'RGBD_README.txt' in archive.namelist()


@pytest.mark.parametrize('skew',[.081,-.2])
def test_misaligned_depth_rejects_entire_capture(tmp_path,skew):
    engine=Engine(EvidenceSource(skew=skew),tmp_path);s=engine.create(config())
    with pytest.raises(ValueError,match='时间差'):engine.capture(s['id'],Capture())
    assert engine.detail(s['id'])['samples']==[]
    assert sorted(p.name for p in (tmp_path/s['id']).iterdir())==['session.json']
    engine.close()


def test_unknown_scale_or_transform_is_explicit_not_assumed_identity(tmp_path):
    engine=Engine(EvidenceSource(unknown_geometry=True),tmp_path);s=engine.create(config())
    s=engine.capture(s['id'],Capture());pair=s['samples'][0]['rgbd']
    assert pair['depth']['scale_m_per_unit'] is None and pair['registration']['T_color_depth'] is None
    assert not pair['cross_validation_ready'] and len(pair['warnings'])==2
    assert s['rgbd_summary']['cross_validation_ready']==0
    engine.close()


def test_partial_file_failure_rolls_back_color_depth_and_session(tmp_path,monkeypatch):
    engine=Engine(EvidenceSource(),tmp_path);s=engine.create(config())
    original=cv2.imwrite
    def write(path,image):return False if '/depth/' in path else original(path,image)
    monkeypatch.setattr(cv2,'imwrite',write)
    with pytest.raises(ValueError,match='保存失败'):engine.capture(s['id'],Capture())
    assert engine.detail(s['id'])['revision']==0
    assert [p.name for p in (tmp_path/s['id']).rglob('*') if p.is_file()]==['session.json']
    assert json.loads((tmp_path/s['id']/'session.json').read_text())['samples']==[]
    engine.close()


def test_metadata_failure_rolls_back_files_and_keeps_existing_sample(tmp_path,monkeypatch):
    engine=Engine(EvidenceSource(),tmp_path);s=engine.create(config());s=engine.capture(s['id'],Capture())
    directory=tmp_path/s['id'];before={p.relative_to(directory):p.read_bytes() for p in directory.rglob('*') if p.is_file()}
    source=engine.source;source.advance()
    from robot_demo.calibration import engine as module
    original=module.atomic
    def save(path,value):
        if path.parent.name=='depth':raise OSError('test metadata disk failure')
        return original(path,value)
    monkeypatch.setattr(module,'atomic',save)
    with pytest.raises(OSError,match='metadata disk failure'):engine.capture(s['id'],Capture())
    after={p.relative_to(directory):p.read_bytes() for p in directory.rglob('*') if p.is_file()}
    assert before==after and engine.detail(s['id'])['revision']==1
    engine.close()


def test_missing_or_stale_depth_has_no_rgb_only_fallback(tmp_path):
    class MissingDepth(EvidenceSource):
        def paired_depth(self,*args):raise ValueError('尚未收到原始深度')
    engine=Engine(MissingDepth(),tmp_path);s=engine.create(config())
    with pytest.raises(ValueError,match='尚未收到'):engine.capture(s['id'],Capture())
    assert engine.detail(s['id'])['samples']==[]
    engine.close()


def test_legacy_rgb_only_sessions_reload_without_backfill(tmp_path):
    source=EvidenceSource();engine=Engine(source,tmp_path);s=engine.create(config(record_depth=False))
    engine.capture(s['id'],Capture());engine.close()
    path=tmp_path/s['id']/'session.json';data=json.loads(path.read_text())
    data['config'].pop('record_depth');data['config'].pop('rgbd_max_skew_ms');path.write_text(json.dumps(data))
    original=path.read_bytes();engine=Engine(source,tmp_path)
    assert path.read_bytes()==original
    source.advance();s=engine.capture(s['id'],Capture())
    assert len(s['samples'])==2 and s['rgbd_summary']['paired']==0
    with pytest.raises(ValueError,match='历史样本'):engine.depth_image(s['id'],s['samples'][0]['id'])
    with ZipFile(io.BytesIO(engine.export(s['id']))) as archive:
        assert json.loads(archive.read('rgbd_manifest.json'))['pairs']==[]
    engine.close()


def ros_item(stamp,sequence,value=1000,received=None):
    data=np.full((2,3),value,dtype='>u2');raw=np.zeros((2,8),np.uint8);raw[:,:6]=data.view(np.uint8).reshape(2,6)
    msg=SimpleNamespace(height=2,width=3,step=8,is_bigendian=True,encoding='16UC1',data=raw.tobytes(),
        header=SimpleNamespace(stamp=SimpleNamespace(sec=int(stamp),nanosec=int((stamp%1)*1e9)),frame_id='depth_optical'))
    return msg,time.monotonic() if received is None else received,sequence,'/depth/image_rect_raw'


def test_ros_pair_uses_nearest_stamp_and_matching_info_not_latest_callback():
    source=RosSource.__new__(RosSource);source.lock=threading.Lock();stamp=time.time()
    color=MockSource().frame('head',BOARD);color.stamp=stamp
    ci={'width':3,'height':2,'header':{'frame_id':'depth_optical'}}
    # The final callback is an older acquisition and must not win.
    source.depth_history={('head','depth'):deque([ros_item(stamp+.025,4,65432),ros_item(stamp-.1,5)])}
    source.info_history={('head','depth'):deque([(ci,time.monotonic(),stamp+.025),
        ({**ci,'width':12},time.monotonic(),stamp-.1)])}
    frame=source.paired_depth('head',color,max_skew_ms=80)
    assert frame.sequence==4 and frame.image.shape==(2,3) and frame.image.dtype==np.uint16
    assert (frame.image==65432).all()
    with pytest.raises(ValueError,match='时间差'):source.paired_depth('head',color,max_skew_ms=10)
    source.depth_history[('head','depth')]=deque([ros_item(stamp,6,received=time.monotonic()-2)])
    with pytest.raises(ValueError,match='过期'):source.paired_depth('head',color)


def test_depth_mode_does_not_collect_a_second_depth_frame(tmp_path):
    engine=Engine(EvidenceSource(),tmp_path)
    s=engine.create(config(mode='depth',depth_scale_m=.0001,depth_scale_confirmed=True))
    s=engine.capture(s['id'],Capture())
    assert s['rgbd_summary']['paired']==0 and 'rgbd' not in s['samples'][0]
    engine.close()
