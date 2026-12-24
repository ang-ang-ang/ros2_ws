"""Feedback-driven view selection within an explicitly reviewed joint envelope.

This module never owns hardware clients. Only execute(), reached after the
existing confirmed start, asks Automation.motion to send guarded commands.
"""
import asyncio
import copy
from itertools import permutations, product
import math
import os
from pathlib import Path
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from .core import Board, angle, camera_matrix, homogeneous, motion_diversity, pose, stationary_joint_sample
from .engine import Capture, atomic
from .guidance import view_metrics
from .sources import CAMERAS, ROOT


MOCK_X=homogeneous(Rotation.from_euler('xyz',[.1,-.15,.08]).as_matrix(),[.04,.02,.09])


def synthetic_mount(q):
    """Explicit MOCK geometry shared by simulated motion and rendered images."""
    q=np.asarray(q,float)
    return homogeneous(Rotation.from_euler('zyx',np.radians(q[:3])).as_matrix(),[0.,0.,.6]) if len(q)==3 else homogeneous(
        Rotation.from_euler('zyx',np.radians(q[4:7])).as_matrix(),[.3,0.,.6])


def outer_points(board):
    s=board.square_mm/1000
    return np.array([[-s,-s,0],[board.columns*s,-s,0],
                     [board.columns*s,board.rows*s,0],[-s,board.rows*s,0]],np.float64)


def project(points,C,info):
    xyz=(C[:3,:3]@points.T).T+C[:3,3]
    if not np.isfinite(xyz).all() or np.min(xyz[:,2])<=.03:raise ValueError('预测棋盘在相机后方或过近')
    k,d=camera_matrix(info)
    return cv2.projectPoints(points,Rotation.from_matrix(C[:3,:3]).as_rotvec(),C[:3,3],k,d)[0].reshape(-1,2)


def footprint(board,corners,info):
    k,d=camera_matrix(info);C,_=pose(board,corners,k,d)
    return project(outer_points(board),C,info)


def cells(corners,info,n):
    p=np.asarray(corners)/[info['width'],info['height']]
    p=p[np.all((p>=0)&(p<1),axis=1)]
    ij=np.floor(p*n).astype(int)
    return sorted(set((ij[:,1]*n+ij[:,0]).tolist()))


class Memory:
    """Persist observed evidence, keeping validation samples separate from fit data."""
    def __init__(self,info,n):
        self.info=info;self.n=n;self.views=[];self.attempts=[]

    def add(self,sample,q):
        points=np.asarray(sample['corners'],float);v=view_metrics(Board.model_validate(sample['_board']),points,self.info)
        self.views.append({'sample_id':sample['id'],'role':sample['role'],'q':list(q),'corners':points.tolist(),
                           'cells':cells(points,self.info,self.n),'center':v['center_normalized'],
                           'normal':[v['normal_x_deg'],v['normal_y_deg']],
                           'area':v['area_fraction'],'depth_mm':v['center_depth_mm']})

    def summary(self,reachable=None):
        groups={}
        for role in ('train','validation'):
            hits=np.zeros(self.n*self.n,int);centers=hits.copy();views=[v for v in self.views if v['role']==role]
            for view in views:
                hits[view['cells']]+=1
                col,row=np.clip(np.floor(np.array(view['center'])*self.n).astype(int),0,self.n-1);centers[row*self.n+col]+=1
            groups[role]={'samples':len(views),'sample_hits':hits.tolist(),'center_hits':centers.tolist(),
                          'covered_cells':int(np.count_nonzero(hits)),'missing_cells':np.flatnonzero(hits==0).tolist(),
                          'normal_span_deg':np.ptp([v['normal'] for v in views],axis=0).tolist() if views else [0.,0.],
                          'depth_span_mm':float(np.ptp([v['depth_mm'] for v in views])) if views else 0.,
                          'area_ratio':max(v['area'] for v in views)/min(v['area'] for v in views) if views else 1.}
        all_hits=np.array(groups['train']['sample_hits'])+groups['validation']['sample_hits']
        points=np.asarray([p for view in self.views if view['role']=='train' for p in view['corners']],np.float32)
        hull=float(cv2.contourArea(cv2.convexHull(points))/(self.info['width']*self.info['height'])) if len(points)>=3 else 0.
        return {'rows':self.n,'columns':self.n,'groups':groups,'covered_cells':int(np.count_nonzero(all_hits)),
                'total_cells':self.n*self.n,'missing_cells':np.flatnonzero(all_hits==0).tolist(),
                'predicted_reachable_cells':reachable,'coverage_complete':bool(np.all(np.array(groups['train']['sample_hits'])>0)),
                'training_hull_fraction':hull,
                'training_center_span':np.ptp([v['center'] for v in self.views if v['role']=='train'],axis=0).tolist() if any(v['role']=='train' for v in self.views) else [0.,0.],
                'basis':'observed full-resolution corners; centre occupancy reported separately'}

    def score(self,corners,q,role,board,current):
        views=[v for v in self.views if v['role']==role]
        if any(np.sqrt(np.mean((np.asarray(v['corners'])-corners)**2))<6 for v in self.views):return None
        if any(np.max(np.abs(np.asarray(v['q'])-q))<1.5 for v in self.views):return None
        v=view_metrics(board,corners,self.info);hits=np.zeros(self.n*self.n,int)
        for old in views:hits[old['cells']]+=1
        occupied=cells(corners,self.info,self.n)
        gain=sum(10. if hits[i]==0 else 1./(1+hits[i]) for i in occupied)
        # Continuous attraction prevents a grid boundary from becoming a local plateau.
        normalized=np.asarray(corners)/[self.info['width'],self.info['height']]
        targets=np.array([[(i%self.n+.5)/self.n,(i//self.n+.5)/self.n] for i in range(self.n*self.n)])
        distances=np.min(np.sum((targets[:,None,:]-normalized[None,:,:])**2,axis=2),axis=1)
        attraction=-12*float(np.sum(distances/(1+hits)))
        novelty=min((np.linalg.norm(np.array(v['center_normalized'])-old['center']) for old in views),default=.3)
        tilt=min((np.linalg.norm(np.array([v['normal_x_deg'],v['normal_y_deg']])-old['normal']) for old in views),default=20.)
        scale=min((abs(math.log(v['area_fraction']/old['area'])) for old in views),default=.5)
        center_cell=tuple(np.floor(np.array(v['center_normalized'])*self.n).astype(int))
        old_centers=[tuple(np.floor(np.array(old['center'])*self.n).astype(int)) for old in views]
        center_gain=5./(1+old_centers.count(center_cell))
        return float(gain+attraction+center_gain+novelty*8+min(tilt,25)*.12+min(scale,.7)*2-.08*np.sum(abs(q-current)))


class Geometry:
    def __init__(self,engine,session,state,raw,frame,corners,spec,stored=None):
        self.engine=engine;self.session=session;self.spec=spec;self.camera=session['config']['camera']
        self.part={'head':'h','wrist_a':'r','wrist_b':'l'}[self.camera]
        self.mount={'head':'head','wrist_a':'right','wrist_b':'left'}[self.camera]
        allowed={1,2,3} if self.camera=='head' else {5,6,7}
        if not set(spec.axes)<=allowed:raise ValueError('自适应仅允许头部 J1～J3 或对应手臂 J5～J7')
        self.board=Board.model_validate(session['config']['board']);self.info=session['solve_camera_info']
        self.size=np.array([frame.info['width'],frame.info['height']],float)
        item=state['parts'][self.part];self.names=item['names'];self.q0=np.array(item['degrees'],float)
        self.current=self.q0.copy();self.raw=dict(raw);self.axes=[i-1 for i in spec.axes]
        lo=np.array(item['lower_deg']);hi=np.array(item['upper_deg'])
        if np.any(self.q0<lo) or np.any(self.q0>hi):raise ValueError('当前分区反馈超限，禁止自动回限位')
        self.lower=self.q0.copy();self.upper=self.q0.copy()
        self.lower[self.axes]=np.maximum(self.q0[self.axes]-spec.amplitude_deg,lo[self.axes]+1.05)
        self.upper[self.axes]=np.minimum(self.q0[self.axes]+spec.amplitude_deg,hi[self.axes]-1.05)
        if np.any(self.q0[self.axes]<self.lower[self.axes]) or np.any(self.q0[self.axes]>self.upper[self.axes]):
            raise ValueError('当前采样轴不满足 1° 软限位余量，请先调整起始姿态')
        self.max_step=min(spec.step_deg,state['control'].get('max_step_deg',0),5.)
        if self.max_step<.5:raise ValueError('控制服务单步上限不足 0.5°')
        self.backend=engine.source.backend;self.kind='learned_image_jacobian';self.X=None;self.calibration_source=None
        if self.backend=='mock':self.X=MOCK_X.copy();self.kind='mock_exact';self.calibration_source='MOCK geometry'
        elif self.camera=='head':
            path=Path(os.environ.get('INEX_HEAD_EXTRINSICS',str(ROOT/'config/head_extrinsics.yaml')))
            try:
                c=yaml.safe_load(path.read_text())
                if (c['status']=='candidate_pass' and not c['stale'] and c['backend']=='ros' and
                    c['serial']==session['serial'] and c['parent_frame']=='Head_link' and
                    c['child_optical_frame']==frame.frame_id and (c.get('kinematics') or {}).get('model_sha256')==engine.model.sha256):
                    T=np.asarray(c['G_T_C'],float)
                    if T.shape==(4,4) and np.isfinite(T).all() and np.allclose(T[3],[0,0,0,1]) and np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-5) and np.linalg.det(T[:3,:3])>.999:
                        self.X=T;self.kind='calibrated_head';self.calibration_source=str(path)
            except (OSError,KeyError,TypeError,ValueError):pass
        if stored is not None:
            self.lower=np.asarray(stored['lower_deg']);self.upper=np.asarray(stored['upper_deg']);self.q0=np.asarray(stored['origin_deg'])
            self.X=np.asarray(stored['T_mount_color']) if stored['T_mount_color'] is not None else None
            self.kind=stored['model_kind'];self.calibration_source=stored['calibration_source']
        self.current_corners=np.asarray(corners,float);k,d=camera_matrix(self.info)
        C,_=pose(self.board,corners,k,d);self.world=self.mount_at(self.current)@self.X@C if self.X is not None else None
        self.baseline=self.mount_at(self.q0);self.J=np.zeros((len(corners)*2,len(self.q0)));self.learned=set();self.errors=[]
        self.reachable=None;self.last_candidates=[]
        outer=footprint(self.board,corners,self.info)
        if not self.visible(outer):raise ValueError('棋盘外侧格子靠近或超出画面，请先居中并留足边缘再预览')
        if self.X is None and self.margin(outer)<.09*min(self.size):
            raise ValueError('未标定相机需先小步学习；请让棋盘外侧距画面边缘至少 9% 后再预览')

    def mount_at(self,q):
        if self.backend=='mock':return synthetic_mount(q)
        positions=dict(self.raw);positions.update({name:math.radians(float(v)) for name,v in zip(self.names,q)})
        return self.engine.model.fk(positions,self.mount)[0]

    def validate_q(self,q):
        q=np.asarray(q,float)
        if not np.isfinite(q).all() or np.any(q[self.axes]<self.lower[self.axes]-1e-6) or np.any(q[self.axes]>self.upper[self.axes]+1e-6):
            raise ValueError('候选姿态超出已确认活动范围')
        held=[i for i in range(len(q)) if i not in self.axes]
        if held and np.max(abs(q[held]-self.q0[held]))>.3:raise ValueError('非采样轴反馈变化')
        G=self.mount_at(q)
        if np.linalg.norm(G[:3,3]-self.baseline[:3,3])>(.06 if self.part=='h' else .12):raise ValueError('完整 FK 位移超过头部 6 cm / 腕部 12 cm 上限')
        return G

    def margin(self,outer):return float(np.min(np.c_[outer,self.size-1-outer]))
    def visible(self,outer):return bool(np.isfinite(outer).all() and self.margin(outer)>=.035*min(self.size))

    def predict(self,q):
        self.validate_q(q)
        if self.X is not None:
            C=np.linalg.inv(self.mount_at(q)@self.X)@self.world
            inner=project(self.board.points().astype(float),C,self.info)
            current_C=np.linalg.inv(self.mount_at(self.current)@self.X)@self.world
            correction=self.current_corners-project(self.board.points().astype(float),current_C,self.info)
            return inner+correction
        delta=np.asarray(q)-self.current
        if any(abs(delta[i])>1e-6 and i not in self.learned for i in self.axes):raise ValueError('该轴尚未学习图像响应')
        if np.max(abs(delta))>self.trust_radius()+1e-6:raise ValueError('图像模型候选超出可信半径')
        return self.current_corners+(self.J@delta).reshape(-1,2)

    def trust_radius(self):
        if self.X is not None:return self.spec.amplitude_deg*2
        error=max(self.errors[-5:],default=0.)
        return 2. if error>8 else min(8.,3.+len(self.errors)*.35)

    def observe(self,q,corners):
        q=np.asarray(q,float);corners=np.asarray(corners,float);delta=q-self.current
        try:error=float(np.sqrt(np.mean((self.predict(q)-corners)**2)))
        except ValueError:error=None
        if error is not None:
            self.errors.append(error)
            if error>.05*np.linalg.norm(self.size):raise ValueError('图像预测偏差过大，检查棋盘/底盘是否移动；停止剩余运动')
        changed=np.flatnonzero(abs(delta)>.1)
        if len(changed)==1:
            i=int(changed[0]);response=(corners-self.current_corners).ravel()/delta[i]
            self.J[:,i]=response if i not in self.learned else .7*response+.3*self.J[:,i];self.learned.add(i)
        self.current=q.copy();self.current_corners=corners.copy()
        return error

    def speed(self,outer,delta):
        margin=self.margin(outer)/min(self.size)
        factor=.4 if margin<.08 else .7 if margin<.13 else 1.
        if (self.X is None and len(self.learned)<len(self.axes)) or max(self.errors[-3:],default=0)>8:factor=min(factor,.33)
        return max(.005,min(self.spec.speed_scale,self.spec.speed_scale*factor))

    def route(self,target,via_origin=True):
        """Check full single-axis intermediate paths, including image margins."""
        selected=[i for i in self.axes if abs(target[i]-self.current[i])>.03]
        if not selected:return []
        for order in permutations(selected):
            q=self.current.copy();steps=[]
            try:
                for axis in order:
                    while abs(target[axis]-q[axis])>.03:
                        outer=footprint(self.board,self.predict(q),self.info)
                        cap=min(self.max_step,1. if self.margin(outer)<.1*min(self.size) else self.max_step)
                        dq=float(np.clip(target[axis]-q[axis],-cap,cap));end=q.copy();end[axis]+=dq
                        # Includes samples inside SDK's single-axis motion, not just its endpoint.
                        for t in np.linspace(0,1,max(3,math.ceil(abs(dq)/.5)+1)):
                            prediction=self.predict(q+(end-q)*t)
                            if not self.visible(footprint(self.board,prediction,self.info)):raise ValueError('预测棋盘将靠近边缘')
                        steps.append({'axis':axis+1,'target_deg':end.tolist(),'speed_scale':self.speed(outer,dq)})
                        q=end
                return steps
            except (ValueError,cv2.error):continue
        if via_origin and self.X is not None and np.max(abs(self.current-self.q0))>.5 and np.max(abs(target-self.q0))>.5:
            original=self.current.copy();corners=self.current_corners.copy()
            try:
                middle=self.predict(self.q0);first=self.route(self.q0,False)
                self.current=self.q0.copy();self.current_corners=middle
                second=self.route(target,False)
                return first+second
            except ValueError:pass
            finally:self.current=original;self.current_corners=corners
        raise ValueError('无保持完整棋盘可见的单轴路径')

    def candidates(self):
        radius=self.trust_radius();values=[]
        for axis in self.axes:
            lo=max(self.lower[axis],self.current[axis]-radius);hi=min(self.upper[axis],self.current[axis]+radius)
            values.append(np.unique(np.r_[np.linspace(lo,hi,5),self.current[axis]]))
        # A deterministic bounded lattice; observations, not its traversal order,
        # decide what is visited next.
        entries_list=list(product(*values))
        local=[np.unique(np.clip(self.current[i]+np.array([-4.,0.,4.]),self.lower[i],self.upper[i])) for i in self.axes]
        entries_list.extend(product(*local))
        rng=np.random.default_rng(9024)
        lower=np.maximum(self.lower[self.axes],self.current[self.axes]-radius)
        upper=np.minimum(self.upper[self.axes],self.current[self.axes]+radius)
        entries_list.extend(rng.uniform(lower,upper,(72,len(self.axes))))
        out=[];seen=set()
        for entries in entries_list:
            identity=tuple(np.round(entries,4))
            if identity in seen:continue
            seen.add(identity)
            q=self.current.copy();q[self.axes]=entries
            try:
                corners=self.predict(q)
                if not self.visible(footprint(self.board,corners,self.info)):continue
                if cv2.contourArea(cv2.convexHull(corners.astype(np.float32)))/np.prod(self.size)<.008:continue
                out.append((q,corners))
            except (ValueError,cv2.error):continue
        self.last_candidates=out
        predicted={i for _,p in out for i in cells(p,self.info,self.spec.grid_size)}
        self.reachable=sorted(set(self.reachable or [])|predicted)
        return out

    def choose(self,memory,role):
        ranked=[]
        for q,corners in self.candidates():
            score=memory.score(corners,q,role,self.board,self.current)
            if score is not None:ranked.append((score,q,corners))
        ranked.sort(key=lambda v:v[0],reverse=True)
        for score,q,corners in ranked[:16]:
            try:route=self.route(q)
            except ValueError:continue
            if route:return {'score':score,'target_deg':q.tolist(),'predicted_corners':corners.tolist(),
                             'target_cells':cells(corners,self.info,self.spec.grid_size),'steps':route}
        return None

    def record(self):
        return {'model_kind':self.kind,'calibration_source':self.calibration_source,'origin_deg':self.q0.tolist(),
                'lower_deg':self.lower.tolist(),'upper_deg':self.upper.tolist(),
                'T_mount_color':self.X.tolist() if self.X is not None else None,'max_step_deg':self.max_step,
                'margin_fraction':.035,'max_speed_scale':self.spec.speed_scale,
                'step_budget':min(1500,(self.spec.training+self.spec.validation)*24*(2 if self.spec.return_to_start else 1)),
                'sample_budget':self.spec.training+self.spec.validation}


def prepare(engine,session,state,raw,frame,corners,spec):
    geometry=Geometry(engine,session,state,raw,frame,corners,spec);memory=Memory(geometry.info,spec.grid_size)
    candidates=geometry.candidates() if geometry.X is not None else []
    reachable=sorted(set(i for _,p in candidates for i in cells(p,geometry.info,spec.grid_size))) if candidates else None
    if geometry.X is not None and len(candidates)<4:raise ValueError('当前棋盘及活动范围内的可见候选不足，请调整板的位置/距离后重新预览')
    geometry.reachable=reachable
    examples=[]
    if candidates:
        ranked=sorted(candidates,key=lambda v:memory.score(v[1],v[0],'train',geometry.board,geometry.current) or -1e9,reverse=True)
        for q,p in ranked[:8]:examples.append({'index':len(examples),'role':'train','target_deg':q.tolist(),'predicted_corners':p.tolist()})
    else:
        q=geometry.q0.copy()
        for axis in geometry.axes:
            direction=1 if geometry.upper[axis]-q[axis]>=q[axis]-geometry.lower[axis] else -1
            q=q.copy();q[axis]+=.5*direction;geometry.validate_q(q)
            examples.append({'index':len(examples),'role':'probe','target_deg':q.tolist()})
    record=geometry.record();record.update(grid_size=spec.grid_size,predicted_reachable_cells=reachable,
        predicted_center_cells=sorted(set(int(np.floor(np.mean(p,axis=0)[1]/geometry.size[1]*spec.grid_size))*spec.grid_size+int(np.floor(np.mean(p,axis=0)[0]/geometry.size[0]*spec.grid_size)) for _,p in candidates)) if candidates else None,
        unreachable_cells=[i for i in range(spec.grid_size**2) if i not in reachable] if reachable is not None else None,
        sampling_policy='next best visible view; observed corner coverage, tilt, scale, travel cost; held-out fit split',
        learning_policy={'probe_step_deg':.5,'probe_speed_scale':min(.01,spec.speed_scale),'minimum_border_fraction':.09},
        reachability_basis='finite candidate search, not an impossibility proof',
        memory_scope='current fixed-board session only; no automatic motion resume')
    return {'strategy':'adaptive','part':geometry.part,'mount':geometry.mount,'origin_deg':geometry.q0.tolist(),
            'sample_count':record['sample_budget'],'command_count':record['step_budget'],'poses':examples,'steps':[],
            'effective_step_deg':geometry.max_step,'mount_bounds_m':None,'rotation_diversity':None,'adaptive':record,
            'checks':'动态选姿态；确认的是关节活动范围、最大步长/速度和步数预算，运行时逐步核对完整棋盘和 FK；未做环境/自碰撞规划'}


async def execute(auto,session,plan):
    """Run the reviewed feedback policy; no exception path initiates recovery motion."""
    from .automation import Sweep, state_ready, Interrupted
    spec=Sweep.model_validate(plan['spec']);record=plan['trajectory']['adaptive']
    watch=None;acquired=False;geometry=None;memory=Memory(session['solve_camera_info'],spec.grid_size)
    expected=copy.deepcopy(plan['all_origin_deg']);visited=[];previous=np.asarray(plan['initial_corners']);last_stamp=0.
    warning=None;phase='sampling'

    def persist():
        if geometry is not None:
            auto.run['adaptive']={**record,'coverage':memory.summary(geometry.reachable),
                'phase':phase,'current_deg':geometry.current.tolist(),
                'learned_axes':[i+1 for i in sorted(geometry.learned)],
                'image_jacobian_px_per_deg':geometry.J.tolist(),
                'prediction_error_px':geometry.errors[-20:],'observations':memory.views,
                'recent_attempts':memory.attempts[-30:],'warning':warning}
            # Session-local memory survives service restarts and remains linked
            # to original sample IDs. It never authorizes resuming motion.
            with auto.engine.lock:
                updated=copy.deepcopy(auto.engine._session(session['id']))
                updated['adaptive_collection']={**copy.deepcopy(auto.run['adaptive']),'run_id':auto.run['id']}
                auto.engine._save(updated);auto.engine.sessions[session['id']]=updated
        atomic(auto.engine.directory/session['id']/('automation_'+auto.run['id']+'.json'),auto.run)

    async def observe(after=0.,stable=False):
        nonlocal previous,last_stamp
        deadline=time.monotonic()+5;last_error=None
        while True:
            auto.guard()
            frame=await asyncio.to_thread(auto.source.frame,session['config']['camera'],geometry.board)
            if not auto.engine._same_camera(session['camera_info'],frame.info):raise ValueError('CameraInfo 已变化，停止自适应采集')
            fresh=frame.received>=after and frame.stamp>last_stamp
            if fresh:
                frame,aligned,reverse=await auto.visual(session,previous,frame=frame)
                try:
                    if stable:stationary_joint_sample(auto.source.joints(),frame.stamp)
                    state=await auto.motion.snapshot();state_ready(state,auto.source.backend)
                    auto._check_positions(state,expected,.35)
                    if auto.source.backend=='ros':
                        history=auto.source.joints();joint=min(history,key=lambda x:abs(x['stamp']-frame.stamp))
                        if abs(joint['stamp']-frame.stamp)>.08:raise ValueError('等待图像匹配的实际反馈')
                        for key,values in expected.items():
                            prefix={'h':'head','r':'right','l':'left','b':'body'}[key]
                            measured=[math.degrees(joint['positions'][f'{prefix}_{i+1}']) for i in range(len(values))]
                            if max(abs(a-b) for a,b in zip(measured,values))>.35:raise ValueError('等待图像匹配的到位反馈')
                    previous=aligned;last_stamp=frame.stamp
                    return frame,aligned,reverse,state
                except ValueError as exc:last_error=exc
            if time.monotonic()>deadline:raise ValueError('等待新鲜图像/实际停稳超时：'+str(last_error or '图像采集时间早于本次到位'))
            await auto._pause(.06)

    async def move_step(step,probe=False):
        nonlocal expected
        auto.guard()
        if auto.run['steps_done']>=record['step_budget']:raise ValueError('已达到预览确认的最大控制步数，停止剩余采样')
        state=await auto.motion.snapshot();state_ready(state,auto.source.backend);auto._check_positions(state,expected,.35)
        part=geometry.part;axis=step['axis'];actual=np.array(state['parts'][part]['degrees'])
        target=np.asarray(step['target_deg'],float);delta=float(target[axis-1]-actual[axis-1])
        if abs(delta)>geometry.max_step+.03:raise ValueError('实际单步增量超过已确认上限')
        geometry.validate_q(target)
        if not probe:
            # Revalidate against the newest image/model, not just the old preview.
            route=geometry.route(target)
            if not route:return None
            if len(route)>1:
                axis=route[0]['axis'];target=np.asarray(route[0]['target_deg']);delta=float(target[axis-1]-actual[axis-1])
            speed=geometry.speed(footprint(geometry.board,geometry.current_corners,geometry.info),delta)
        else:speed=min(.01,spec.speed_scale)
        if abs(delta)<.03:return None
        await auto.motion.command('jog',{'part':part,'axis':axis,'delta_deg':delta,'speed_scale':speed},auto.guard)
        expected[part]=target.tolist();state=await auto._wait_positions(expected)
        measured=np.array(state['parts'][part]['degrees'],float)
        arrived=time.monotonic();frame,corners,_,state=await observe(arrived,stable=probe)
        error=geometry.observe(measured,corners);visited.append(measured.tolist())
        outer=footprint(geometry.board,corners,geometry.info)
        if geometry.margin(outer)<8:raise ValueError('实际棋盘已接近画面边缘，停止后续运动')
        auto.run['steps_done']+=1
        auto.event('学习关节—图像响应' if probe else '视觉反馈与实际到位已核对',axis=axis,
                   speed_scale=speed,delta_deg=delta,actual_deg=measured.tolist(),
                   prediction_error_px=error,board_margin_px=geometry.margin(outer))
        return error

    async def capture(role):
        nonlocal warning
        await auto._pause(spec.settle_seconds)
        frame,corners,reverse,state=await observe(stable=True)
        geometry.observe(state['parts'][geometry.part]['degrees'],corners)
        saved=await asyncio.to_thread(auto.engine.capture,session['id'],Capture(role=role,reverse=reverse),True,frame)
        sample=saved['samples'][-1];memory.add({**sample,'_board':session['config']['board']},geometry.current)
        auto.run['samples_done']=len(saved['samples']);auto.run['pose_index']=len(saved['samples'])
        auto.event('已保存新的视角与配对数据',sample_id=sample['id'],role=role,
                   covered_cells=memory.summary()['covered_cells'],grid_cells=spec.grid_size**2)
        persist()

    try:
        auto.guard();state=await auto.motion.snapshot();state_ready(state,auto.source.backend,idle=True)
        frame,corners,_=await auto.visual(session,previous)
        raw=stationary_joint_sample(auto.source.joints(),frame.stamp)[0]['positions']
        geometry=Geometry(auto.engine,session,state,raw,frame,corners,spec,record)
        geometry.reachable=record['predicted_reachable_cells']
        if auto.source.backend=='mock':
            C=pose(geometry.board,corners,*camera_matrix(geometry.info))[0]
            auto.source.configure_adaptive(session['config']['camera'],geometry.mount_at(geometry.current)@MOCK_X@C,MOCK_X,geometry.current,geometry.mount_at(geometry.current))
        visited=[geometry.q0.tolist()]
        await auto.motion.acquire();acquired=True;auto.guard()
        state=await auto.motion.snapshot();state_ready(state,auto.source.backend);auto._check_positions(state,expected)
        watch=asyncio.create_task(auto._watch());auto.run['status']='running'
        auto.event('自适应采样分区上电',part=geometry.part,model=geometry.kind)
        await auto.motion.command('power-on',{'part':geometry.part},auto.guard)
        await capture('train')
        if geometry.X is None:
            phase='learning'
            for axis in geometry.axes:
                outer=footprint(geometry.board,geometry.current_corners,geometry.info)
                if geometry.margin(outer)<.09*min(geometry.size):raise ValueError('学习图像响应时棋盘边缘余量不足，请居中后重新预览')
                q=geometry.current.copy();direction=1 if geometry.upper[axis]-q[axis]>=q[axis]-geometry.lower[axis] else -1
                q[axis]+=direction*.5
                geometry.validate_q(q);await move_step({'axis':axis+1,'target_deg':q.tolist()},True)
            phase='sampling';persist()
        failures=0
        while len(memory.views)<spec.training+spec.validation:
            sampling_budget=record['step_budget']//2 if spec.return_to_start else record['step_budget']
            if auto.run['steps_done']>=sampling_budget:
                warning='已达到采样控制步数预算，保留余量用于沿实际路径返回。';break
            auto.guard();role='train' if sum(v['role']=='train' for v in memory.views)<spec.training else 'validation'
            candidate=await asyncio.to_thread(geometry.choose,memory,role)
            if candidate is None:
                warning='当前已确认范围内没有新的完整可见姿态；请调整棋盘距离/位置或起始姿态后另采。';break
            memory.attempts.append({'role':role,'target_deg':candidate['target_deg'],'target_cells':candidate['target_cells'],'score':candidate['score']})
            auto.event('根据缺失格子与倾角选择下一姿态',role=role,target_cells=candidate['target_cells'],target_deg=candidate['target_deg'])
            target=np.array(candidate['target_deg']);replan=False
            for _ in range(80):
                auto.guard()
                if np.max(abs(target-geometry.current))<=.3:break
                try:route=geometry.route(target)
                except ValueError:
                    replan=True;auto.event('新反馈使原候选不可行，重新选姿态');break
                if not route:break
                error=await move_step(route[0])
                if error is not None and error>8:
                    replan=True;auto.event('图像预测有偏差，缩小步长并重新选姿态',prediction_error_px=error);break
            else:raise ValueError('当前目标控制步数过多，停止而不扩大范围')
            if replan:
                failures+=1;persist()
                if failures>=12:warning='连续重新规划仍无法增加覆盖，已停止并保留样本。';break
                continue
            try:await capture(role);failures=0
            except ValueError as exc:
                if not any(word in str(exc) for word in ('太相似','重复')):raise
                failures+=1;memory.attempts[-1]['rejected']=str(exc)
                if failures>=6:warning='剩余可见姿态过于相似，已停止并保留样本。';break
        coverage=memory.summary(geometry.reachable)
        if not coverage['coverage_complete']:
            warning=warning or '采样预算已用完但网格覆盖未完成；检查未覆盖/不可达格子，调整棋盘或姿态补采。'
        if spec.return_to_start:
            phase='returning';auto.event('检查可见路径并返回起始姿态')
            # The return uses the same reviewed envelope and visibility checks.
            # A verified direct route saves replaying an entire acquisition tour.
            try:
                geometry.route(geometry.q0)
                reverse_path=[geometry.q0.tolist()]
                auto.event('返回起点的可见路径已通过逐步检查')
            except ValueError:reverse_path=list(reversed(visited[:-1]))
            for q in reverse_path:
                goal=np.asarray(q)
                for _ in range(20):
                    if np.max(abs(goal-geometry.current))<=.3:break
                    route=geometry.route(goal)
                    if not route:break
                    await move_step(route[0])
                else:raise ValueError('返回途中的实际反馈未到位，停止剩余返回段')
        auto.event('采集结束，分区下电');await auto.motion.command('power-off',None,auto.guard)
        if watch:watch.cancel();await asyncio.gather(watch,return_exceptions=True);watch=None
        await auto.motion.release();acquired=False;auto.guard();phase='solving'
        counts={role:sum(v['role']==role for v in memory.views) for role in ('train','validation')}
        if counts['train']>=12 and counts['validation']>=3:
            auto.run['status']='solving';auto.event('使用独立验证样本求解，覆盖报告单独保留')
            job=auto.engine.submit(session['id'],spec.action,spec.method,automation=True);auto.run['solve_job']=job['id']
            while auto.engine.job(job['id'])['status']=='running':auto.guard();await asyncio.sleep(.15)
            job=auto.engine.job(job['id'])
            if job['status']=='failed':warning=(warning+'；' if warning else '')+'求解未通过：'+job['error']
            passed=job['status']=='succeeded' and job['result']['status']=='candidate_pass'
        else:passed=False;warning=warning or '样本不足以完成独立验证求解。'
        auto.run['status']='completed' if passed and not warning else 'needs_review'
        phase='finished';auto.event('自适应采集完成' if not warning else warning)
    except Interrupted as exc:
        auto.run['status']='cancelled';auto.run['error']=str(exc);auto.event(str(exc))
    except Exception as exc:
        auto.run['status']='cancelled' if auto.cancelled.is_set() else 'failed'
        auto.run['error']=auto.reason or str(exc);auto.event(auto.run['error'])
    finally:
        if watch:watch.cancel();await asyncio.gather(watch,return_exceptions=True)
        if acquired or auto.motion.lease:
            try:await auto.motion.release()
            except Exception as exc:auto.run['status']='failed';auto.run['error']=(auto.run['error'] or '')+'；释放控制异常：'+str(exc)
        auto.engine.automation_session=None;auto.run['finished']=time.time()
        try:persist()
        except OSError as exc:auto.run['status']='failed';auto.run['error']='自适应采集记录保存失败：'+str(exc)
