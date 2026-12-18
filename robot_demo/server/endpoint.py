"""Base-frame endpoint plans. Explicit IK, joint PTP and measured FK verification."""
import copy
from pathlib import Path
import threading
import time
from uuid import uuid4

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import yaml

from robot_demo.calibration.core import RobotModel, homogeneous, angle
from robot_smoke.joint_control_core import PARTS

ROOT=Path(__file__).resolve().parent.parent
MAX_ENDPOINT_DISTANCE_MM=300
MAX_PATH_EXCURSION_MM=MAX_ENDPOINT_DISTANCE_MM+20


def load_model(settings):
    if settings.backend=='mock':urdf=ROOT/'models/f1.urdf';groups=ROOT/'models/f1_groups.yaml'
    else:urdf=Path(settings.waist_urdf);groups=Path(settings.robot_groups)
    return RobotModel(urdf,yaml.safe_load(groups.read_text())['robot_model']['groups'],
        yaml.safe_load((ROOT/'calibration/profiles/f1_head.yaml').read_text()))


def positions(state):
    return {name:float(np.radians(q)) for part in state['parts'].values() for name,q in zip(part['names'],part['degrees'])}


def pose_data(T,offset):
    return {'xyz_mm':((T[:3,3]+T[:3,:3]@np.asarray(offset)/1000)*1000).tolist(),
            'rpy_deg':Rotation.from_matrix(T[:3,:3]).as_euler('xyz',degrees=True).tolist(),
            'quaternion_xyzw':Rotation.from_matrix(T[:3,:3]).as_quat().tolist(),
            'flange_xyz_mm':(T[:3,3]*1000).tolist(),'frame_id':'base_link','tcp_offset_mm':list(offset)}


class EndpointPlanner:
    def __init__(self,backend):
        self.backend=backend;self.model=load_model(backend.settings);self.plans={};self.lock=threading.RLock()
        from .gripper import GripperReferences
        self.gripper=GripperReferences(self.model)

    def measured(self,part,offset=(0,0,0)):
        s=self.backend.snapshot()
        if not s.get('healthy'):raise ValueError(s.get('error') or '反馈未就绪')
        mount=PARTS[part].model_key;T,_=self.model.fk(positions(s),mount)
        cross=None
        if self.backend.settings.backend=='ros':
            native=self.backend.native_fk(part)
            cross={'position_mm':float(np.linalg.norm(native[:3,3]-T[:3,3])*1000),'rotation_deg':angle(native,T)}
            if cross['position_mm']>1 or cross['rotation_deg']>.1:
                raise ValueError('SDK / URDF 基座末端 FK 不一致，禁止控制：'+str(cross))
        return s,T,{**pose_data(T,offset),'flange_frame':self.model.groups[mount]['ee_frame'],'sdk_fk_check':cross,
                    'gripper_references':self.gripper.at(positions(s),part)}

    def preview(self,part,mode,xyz_mm,relative_frame,tcp_offset_mm,rpy_deg=None,ik_only=False):
        with self.lock:
            s,T,current=self.measured(part,tcp_offset_mm);p=s['parts'][part]
            if p['out_of_limits']:raise ValueError('手臂反馈超限，禁止末端控制')
            xyz=np.asarray(xyz_mm,dtype=float)/1000;offset=np.asarray(tcp_offset_mm)/1000
            rotation=T[:3,:3] if rpy_deg is None else Rotation.from_euler('xyz',rpy_deg,degrees=True).as_matrix()
            start_tcp=T[:3,3]+T[:3,:3]@offset
            target_tcp=xyz if mode=='absolute' else start_tcp+(T[:3,:3]@xyz if relative_frame=='tool' else xyz)
            distance=float(np.linalg.norm(target_tcp-start_tcp))
            if np.max(np.abs(target_tcp))>3:raise ValueError('目标超出基座 ±3 m 的演示计算范围')
            if not ik_only and distance*1000>MAX_ENDPOINT_DISTANCE_MM+1e-4:
                raise ValueError(f'本次 TCP 位移 {distance*1000:.1f} mm 超过 {MAX_ENDPOINT_DISTANCE_MM} mm，请分步预览，或选择“只算 IK”')
            if not ik_only and Rotation.from_matrix(T[:3,:3].T@rotation).magnitude()>np.radians(10)+1e-8:
                raise ValueError('本次姿态变化超过 10°，请分步调整')
            target=homogeneous(rotation,target_tcp-rotation@offset);seed=np.radians(p['degrees'])
            lo=np.radians(p['lower_deg']);hi=np.radians(p['upper_deg'])
            q0=positions(s);mount=PARTS[part].model_key
            def fk(q):return self.model.fk({**q0,**dict(zip(p['names'],q))},mount)[0]
            if self.backend.settings.backend=='ros':q=np.asarray(self.backend.native_ik(part,target,seed),dtype=float)
            else:
                def residual(q):
                    F=fk(q)
                    return np.r_[(F[:3,3]-target[:3,3])*10,Rotation.from_matrix(target[:3,:3].T@F[:3,:3]).as_rotvec()]
                def regularized(q):return np.r_[residual(q),1e-4*(q-seed)]
                bounds=(lo,hi) if ik_only else (np.maximum(lo,seed-np.radians(10)),np.minimum(hi,seed+np.radians(10)))
                q=least_squares(regularized,seed,bounds=bounds,max_nfev=250,ftol=1e-10,gtol=1e-10,xtol=1e-10).x
            if q.shape!=seed.shape or not np.isfinite(q).all():raise ValueError('IK 返回轴数或数值异常')
            # Revolute solutions may differ by 2*pi; retain the nearest legal branch.
            for i in range(len(q)):
                branches=[q[i]+2*np.pi*k for k in range(-2,3) if lo[i]<=q[i]+2*np.pi*k<=hi[i]]
                if branches:q[i]=min(branches,key=lambda value:abs(value-seed[i]))
            if np.any(q<lo) or np.any(q>hi):raise ValueError('IK 解超出硬件软限位')
            F=fk(q);pos_error=float(np.linalg.norm(F[:3,3]-target[:3,3])*1000);rot_error=angle(F,target)
            if pos_error>1 or rot_error>.1:raise ValueError(f'IK 未通过 FK 回代：{pos_error:.3f} mm / {rot_error:.3f}°')
            delta=np.degrees(q-seed)
            limit=min(10,self.backend.settings.max_step_deg)
            if not ik_only and np.max(np.abs(delta))>limit+1e-6:raise ValueError(f'IK 最大关节变化 {max(abs(delta)):.2f}° 超过 {limit:g}°，请缩小目标位移，或选择“只算 IK”')
            path=[]
            for alpha in np.linspace(0,1,21):
                f=fk(seed+alpha*(q-seed));tcp=f[:3,3]+f[:3,:3]@offset
                if not ik_only and np.linalg.norm(tcp-start_tcp)*1000>MAX_PATH_EXCURSION_MM:
                    raise ValueError(f'关节 PTP 中间 TCP 偏移超过 {MAX_PATH_EXCURSION_MM} mm')
                path.append((tcp*1000).tolist())
            plan={'id':uuid4().hex,'part':part,'created_monotonic':time.monotonic(),'expires_seconds':45,
                'start_positions_rad':q0,'start_deg':p['degrees'],'target_deg':np.degrees(q).tolist(),
                'current':current,'target':pose_data(target,tcp_offset_mm),'target_flange_T':target.tolist(),
                'distance_mm':distance*1000,'joint_delta_deg':delta.tolist(),'ik_position_error_mm':pos_error,
                'ik_rotation_error_deg':rot_error,'tcp_path_mm':path,'model_sha256':self.model.sha256,
                'motion':'joint_ptp','collision_checked':False,'executable':not ik_only,'ik_only':ik_only,
                'note':'关节 PTP；TCP 路径非直线。仅检查 IK/FK、限位、步长和起始姿态；需人工确认环境及自碰撞空间。'}
            self.plans={k:v for k,v in self.plans.items() if time.monotonic()-v['created_monotonic']<45}
            while len(self.plans)>=16:self.plans.pop(next(iter(self.plans)))
            self.plans[plan['id']]=plan
            return copy.deepcopy(plan)

    def validate(self,ident,consume=False):
        with self.lock:
            plan=self.plans.get(ident)
            if not plan or time.monotonic()-plan['created_monotonic']>45:raise ValueError('预览不存在或超过 45 秒，请重新预览')
            if not plan['executable']:raise ValueError('此结果仅测试 IK，禁止执行；请缩小位移并生成可执行预览')
            s=self.backend.snapshot()
            if not s.get('healthy'):raise ValueError('反馈异常')
            q=positions(s)
            if set(q)!=set(plan['start_positions_rad']) or max(abs(q[k]-v) for k,v in plan['start_positions_rad'].items())>np.radians(.2):
                raise ValueError('预览后机器人姿态变化超过 0.2°，请重新预览')
            if consume:self.plans.pop(ident)
            return copy.deepcopy(plan)
