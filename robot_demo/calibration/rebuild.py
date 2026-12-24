"""Rebuild saved hand-eye FK in a separate session; never access robot hardware.

Run with the calibration service stopped to avoid an in-memory session index race.
The source session, raw joints, timestamps and images are preserved byte-for-byte.
"""
import copy
from hashlib import sha256
import json
from pathlib import Path
import re
import shutil
import time
from uuid import uuid4

from .engine import Config, atomic


def rebuild_session(directory, ident, model, name):
    directory=Path(directory)
    if not re.fullmatch('[a-f0-9]{32}',ident):raise ValueError('无效会话 ID')
    source=directory/ident;raw=(source/'session.json').read_bytes();s=json.loads(raw)
    config=Config.model_validate(s['config'])
    if s['id']!=ident or config.mode!='handeye' or s['backend']!='ros' or not s['samples']:
        raise ValueError('只允许重建包含实际同步反馈的真机手眼会话')
    original_urdf=(s.get('kinematics') or {}).get('urdf_sha256',s['robot_model_sha256'])
    if original_urdf!=model.urdf_sha256:raise ValueError('源会话的 URDF 与当前不一致，不能只重算符号映射')
    if s['base_frame']!=model.base or s['mount_frame']!=model.groups[config.mount]['ee_frame']:
        raise ValueError('源会话参考坐标系与模型不一致')
    config.name=name;config.record_depth=s['config'].get('record_depth',False)
    Config.model_validate(config.model_dump())
    derived=copy.deepcopy(s);derived.update(id=uuid4().hex,config=config.model_dump(),created=time.time(),result=None,
        robot_model_sha256=model.sha256,kinematics=model.metadata())
    derived['derived_from']={'session_id':ident,'revision':s['revision'],
        'session_json_sha256':sha256(raw).hexdigest(),'robot_model_sha256':s['robot_model_sha256'],
        'operation':'recompute_all_B_T_G_from_saved_raw_joint_positions',
        'raw_images_joints_timestamps_unchanged':True}
    files=[]
    for entry in derived['samples']:
        if not all(k in entry for k in ('joint_positions_rad','joint_stamp','synchronization','B_T_G')):
            raise ValueError('样本缺少原始同步反馈，拒绝从目标值推测实际位姿')
        transform,required=model.fk(entry['joint_positions_rad'],config.mount)
        entry['fk_rebuild']={'source_B_T_G':entry['B_T_G'],'model_sha256':model.sha256}
        entry.update(B_T_G=transform.tolist(),required_urdf_joints=required)
        filename=entry['image_file']
        if not re.fullmatch(r'[a-f0-9]{32}\.png',filename) or not re.fullmatch('[a-f0-9]{32}',entry['id']):
            raise ValueError('原始图像文件名无效')
        files.append(filename)
        thumb=entry['id']+'_thumb.jpg'
        if (source/thumb).is_file():files.append(thumb)
        if entry.get('rgbd'):
            depth=entry['rgbd']['depth'];prefix='depth/'+entry['id']
            if depth['image_file'] not in (prefix+'.png',prefix+'.npy') or depth['metadata_file']!=prefix+'.json':
                raise ValueError('原始深度文件名无效')
            files.extend((depth['image_file'],depth['metadata_file']))
    target=directory/derived['id'];target.mkdir()
    try:
        for filename in files:
            (target/filename).parent.mkdir(parents=True,exist_ok=True)
            shutil.copy2(source/filename,target/filename)
        atomic(target/'session.json',derived)
        if (source/'session.json').read_bytes()!=raw:raise ValueError('源会话在重建期间发生变化')
    except Exception:
        shutil.rmtree(target);raise
    return derived
