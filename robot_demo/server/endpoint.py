"""Base-frame endpoint plans. Explicit IK, joint PTP and measured FK verification."""
import copy
import math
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
# The request budget is separate from the unchanged single-motion limit.
MAX_ENDPOINT_DISTANCE_MM=100
MAX_ENDPOINT_REQUEST_MM=300
MAX_PATH_EXCURSION_MM=MAX_ENDPOINT_DISTANCE_MM+20
MAX_ENDPOINT_SEGMENTS=64
SEGMENT_TIMEOUT_SECONDS=120


class SegmentStepError(ValueError):
    """A geometrically valid waypoint needs a smaller executable step."""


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
            if not ik_only and distance*1000>MAX_ENDPOINT_REQUEST_MM+1e-4:
                raise ValueError(f'本次 TCP 总位移 {distance*1000:.1f} mm 超过 {MAX_ENDPOINT_REQUEST_MM} mm，请分次预览，或选择“只算 IK”')
            rotation_delta=Rotation.from_matrix(T[:3,:3].T@rotation).as_rotvec()
            if not ik_only and np.linalg.norm(rotation_delta)>np.radians(10)+1e-8:
                raise ValueError('本次姿态变化超过 10°，请分步调整')
            seed=np.radians(p['degrees']);initial_seed=seed.copy()
            lo=np.radians(p['lower_deg']);hi=np.radians(p['upper_deg'])
            q0=positions(s);mount=PARTS[part].model_key
            limit=min(10,self.backend.settings.max_step_deg)
            deadline=time.monotonic()+30
            def fk(q):return self.model.fk({**q0,**dict(zip(p['names'],q))},mount)[0]
            def waypoint(fraction):
                r=T[:3,:3]@Rotation.from_rotvec(fraction*rotation_delta).as_matrix()
                tcp=start_tcp+fraction*(target_tcp-start_tcp)
                return homogeneous(r,tcp-r@offset)
            def solve(target,seed):
                if time.monotonic()>deadline:raise ValueError('分段 IK 规划超过 30 秒，请缩小目标后重试')
                if self.backend.settings.backend=='ros':q=np.asarray(self.backend.native_ik(part,target,seed),dtype=float)
                else:
                    # The mock feedback limits are generic; optimization trials
                    # must also stay inside the actual URDF limits used by FK.
                    model_lo=lo.copy();model_hi=hi.copy()
                    joints={j.get('name'):j for j in self.model.joints.values()}
                    for i,name in enumerate(p['names']):
                        j=joints[self.model.mapping.get(name,name)];limits=j.find('limit')
                        if j.get('type')!='continuous' and limits is not None:
                            sign=self.model.joint_signs.get(j.get('name'),1)
                            bounds=sorted((sign*float(limits.get('lower','-inf')),sign*float(limits.get('upper','inf'))))
                            model_lo[i]=max(model_lo[i],bounds[0]);model_hi[i]=min(model_hi[i],bounds[1])
                    def residual(q):
                        F=fk(q)
                        return np.r_[(F[:3,3]-target[:3,3])*10,Rotation.from_matrix(target[:3,:3].T@F[:3,:3]).as_rotvec(),1e-4*(q-seed)]
                    q=least_squares(residual,seed,bounds=(model_lo,model_hi),max_nfev=250,ftol=1e-10,gtol=1e-10,xtol=1e-10).x
                if q.shape!=seed.shape or not np.isfinite(q).all():raise ValueError('IK 返回轴数或数值异常')
                # Keep the nearest legal revolute branch to the PREVIOUS waypoint.
                for i in range(len(q)):
                    branches=[q[i]+2*np.pi*k for k in range(-2,3) if lo[i]<=q[i]+2*np.pi*k<=hi[i]]
                    if branches:q[i]=min(branches,key=lambda value:abs(value-seed[i]))
                if np.any(q<lo) or np.any(q>hi):raise ValueError('IK 解超出硬件软限位')
                F=fk(q);pos_error=float(np.linalg.norm(F[:3,3]-target[:3,3])*1000);rot_error=angle(F,target)
                if pos_error>1 or rot_error>.1:raise ValueError(f'IK 未通过 FK 回代：{pos_error:.3f} mm / {rot_error:.3f}°')
                delta=np.degrees(q-seed)
                if not ik_only and np.max(np.abs(delta))>limit+1e-6:
                    raise SegmentStepError(f'IK 最大关节变化 {max(abs(delta)):.2f}° 超过每段 {limit:g}°')
                F0=fk(seed);local_start=F0[:3,3]+F0[:3,:3]@offset
                target_point=target[:3,3]+target[:3,:3]@offset
                segment_distance=float(np.linalg.norm(target_point-local_start)*1000)
                if not ik_only and segment_distance>MAX_ENDPOINT_DISTANCE_MM+1e-4:
                    raise SegmentStepError(f'分段 TCP 位移 {segment_distance:.3f} mm 超过 {MAX_ENDPOINT_DISTANCE_MM} mm')
                path=[]
                for alpha in np.linspace(0,1,21):
                    f=fk(seed+alpha*(q-seed));tcp=f[:3,3]+f[:3,:3]@offset
                    if not ik_only and np.linalg.norm(tcp-local_start)*1000>MAX_PATH_EXCURSION_MM:
                        raise SegmentStepError(f'关节 PTP 中间 TCP 偏移超过每段 {MAX_PATH_EXCURSION_MM} mm')
                    path.append((tcp*1000).tolist())
                return q,{'part':part,'start_deg':np.degrees(seed).tolist(),'target_deg':np.degrees(q).tolist(),
                    'start_positions_rad':{**q0,**dict(zip(p['names'],seed.tolist()))},
                    'current':pose_data(F0,tcp_offset_mm),'target':pose_data(target,tcp_offset_mm),
                    'target_flange_T':target.tolist(),'distance_mm':segment_distance,'joint_delta_deg':delta.tolist(),
                    'ik_position_error_mm':pos_error,'ik_rotation_error_deg':rot_error,'tcp_path_mm':path}
            segments=[]
            def append_segment(start_fraction,end_fraction,seed,depth=0):
                try:q,segment=solve(waypoint(end_fraction),seed)
                except SegmentStepError as exc:
                    if depth>=6 or len(segments)>=MAX_ENDPOINT_SEGMENTS-1:
                        raise ValueError(f'无法在分段上限内满足步长：{exc}；请缩小目标') from exc
                    mid=(start_fraction+end_fraction)/2
                    q=append_segment(start_fraction,mid,seed,depth+1)
                    return append_segment(mid,end_fraction,q,depth+1)
                if len(segments)>=MAX_ENDPOINT_SEGMENTS:raise ValueError('分段数超过 64，请缩小目标')
                segment.update(index=len(segments)+1,start_fraction=start_fraction,end_fraction=end_fraction)
                segments.append(segment)
                return q
            count=1 if ik_only else max(1,math.ceil((distance*1000-1e-4)/MAX_ENDPOINT_DISTANCE_MM))
            for i in range(count):
                try:seed=append_segment(i/count,(i+1)/count,seed)
                except (ValueError,RuntimeError) as exc:
                    raise ValueError(f'第 {len(segments)+1} 段规划失败，整条路径未执行：{exc}') from exc
            # A preview may take several SDK calls. Do not publish a stale start.
            latest=self.backend.snapshot();latest_q=positions(latest)
            if not latest.get('healthy') or set(latest_q)!=set(q0) or any(abs(latest_q[n]-v)>np.radians(.2) for n,v in q0.items()):
                raise ValueError('规划期间机器人反馈或起始姿态变化，请重新预览')
            final=segments[-1];path=[]
            for segment in segments:path.extend(segment['tcp_path_mm'] if not path else segment['tcp_path_mm'][1:])
            plan={'id':uuid4().hex,'part':part,'created_monotonic':time.monotonic(),'expires_seconds':45,
                'start_positions_rad':q0,'start_deg':p['degrees'],'target_deg':final['target_deg'],
                'current':current,'target':final['target'],'target_flange_T':final['target_flange_T'],
                'distance_mm':distance*1000,'joint_delta_deg':np.degrees(seed-initial_seed).tolist(),
                'ik_position_error_mm':max(x['ik_position_error_mm'] for x in segments),
                'ik_rotation_error_deg':max(x['ik_rotation_error_deg'] for x in segments),
                'tcp_path_mm':path,'segments':segments,'segment_count':len(segments),
                'max_segment_distance_mm':MAX_ENDPOINT_DISTANCE_MM,'max_segment_joint_deg':limit,
                'execution_timeout_seconds':len(segments)*SEGMENT_TIMEOUT_SECONDS+30,
                'model_sha256':self.model.sha256,'motion':'segmented_joint_ptp' if len(segments)>1 else 'joint_ptp',
                'collision_checked':False,'executable':not ik_only,'ik_only':ik_only,
                'note':'全部分段先通过 IK/FK、限位和步长检查，再逐段关节 PTP；每段实际到位后继续，失败取消后续段。TCP 非直线，无环境或自碰撞检测。'}
            self.plans={k:v for k,v in self.plans.items() if time.monotonic()-v['created_monotonic']<45}
            while len(self.plans)>=16:self.plans.pop(next(iter(self.plans)))
            self.plans[plan['id']]=plan
            return copy.deepcopy(plan)

    def validate_segment_start(self,segment):
        """Do not dispatch a remaining segment after drift or a foreign move."""
        s,T,_=self.measured(segment['part'],segment['target']['tcp_offset_mm'])
        p=s['parts'][segment['part']]
        if p['out_of_limits']:raise RuntimeError('分段起点反馈超限')
        selected=set(p['names']);q=positions(s)
        for name,expected in segment['start_positions_rad'].items():
            tolerance=.3 if name in selected else .25
            if name not in q or abs(q[name]-expected)>np.radians(tolerance)+1e-8:
                raise RuntimeError('分段起点反馈偏离预览，剩余段已取消，请重新预览')
        current=pose_data(T,segment['target']['tcp_offset_mm'])
        expected=homogeneous(Rotation.from_quat(segment['current']['quaternion_xyzw']).as_matrix(),T[:3,3])
        if math.dist(current['xyz_mm'],segment['current']['xyz_mm'])>2 or angle(T,expected)>.5:
            raise RuntimeError('分段起点末端偏离预览，剩余段已取消')
        limit=min(10,self.backend.settings.max_step_deg)
        if max(abs(a-b) for a,b in zip(p['degrees'],segment['target_deg']))>limit+1e-6:
            raise RuntimeError('实际反馈到分段目标的关节变化超过步长，剩余段已取消')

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
