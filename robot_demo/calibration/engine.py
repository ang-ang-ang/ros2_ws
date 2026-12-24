"""Persistent, reversible sample collection and offline solve jobs."""
from concurrent.futures import ThreadPoolExecutor
import copy
import io
import json
from pathlib import Path
import re
import threading
import time
from typing import Literal
from uuid import uuid4
from zipfile import ZipFile, ZIP_DEFLATED

import cv2
import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator
import yaml

from .core import (Board, RobotModel, angle, camera_matrix, detect, depth_plane,
                   solve_handeye, solve_intrinsics, stationary_joint_sample)
from .sources import CAMERAS
from .guidance import assessment, current_guidance, setup_blockers, view_metrics
from .rgbd import collect_pair, preview as depth_preview, EXPORT_README


class Config(BaseModel):
    model_config=ConfigDict(extra='forbid',allow_inf_nan=False)
    name: str=Field(min_length=1,max_length=80)
    camera: Literal['head','wrist_a','wrist_b']
    mode: Literal['intrinsics','handeye','depth']
    board: Board | None = None
    mount: Literal['head','left','right'] | None = None
    serial_confirmed: bool
    board_and_base_fixed: bool=False
    intrinsics_session: str | None = None
    depth_scale_m: float | None = Field(default=None,ge=1e-6,le=.01)
    depth_scale_confirmed: bool=False
    depth_reference_confirmed: bool=False
    record_depth: bool=True
    rgbd_max_skew_ms: float=Field(default=80,ge=1,le=200)

    @model_validator(mode='after')
    def validate_setup(self):
        if not self.serial_confirmed:raise ValueError('请先核对相机序列号和实际安装位置')
        if self.mode!='depth' and self.board is None:raise ValueError('请填写棋盘格内角点数与实测方格边长')
        if self.mode=='handeye':
            if not self.board_and_base_fixed:raise ValueError('手眼标定需固定棋盘和底盘')
            if self.mount is None or (self.camera=='head')!=(self.mount=='head'):
                raise ValueError('头部必须选 Head_link，腕相机必须明确选左或右法兰')
            if self.board.columns==self.board.rows:raise ValueError('手眼标定暂不支持正方形内角点阵列，避免 90° 原点歧义')
        if self.mode=='depth' and (self.depth_scale_m is None or not self.depth_scale_confirmed):
            raise ValueError('必须填写并确认每单位深度值对应的米数')
        return self


class Capture(BaseModel):
    model_config=ConfigDict(extra='forbid',allow_inf_nan=False)
    role: Literal['train','validation']='train'
    reverse: bool=False
    expected_mm: float | None=Field(default=None,ge=30,le=10000)
    roi: tuple[float,float,float,float]=(.3,.3,.7,.7)


def atomic(path,data):
    temp=path.with_suffix('.tmp')
    temp.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    temp.replace(path)


class Engine:
    def __init__(self,source,directory,model=None):
        self.source=source;self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True)
        self.model=model;self.lock=threading.RLock();self.sessions={};self.jobs={}
        self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='calibration-solve');self.active_job=None
        self.automation_session=None;self.assessment_cache={}
        for p in self.directory.glob('*/session.json'):
            try:
                s=json.loads(p.read_text());Config.model_validate(s['config'])
                if s['id']==p.parent.name and re.fullmatch('[a-f0-9]{32}',s['id']):self.sessions[s['id']]=s
            except (ValueError,KeyError):continue

    def _session(self,ident):
        if ident not in self.sessions:raise ValueError('标定会话不存在')
        return self.sessions[ident]

    def _save(self,s):atomic(self.directory/s['id']/'session.json',s)

    def listing(self):
        with self.lock:
            return [{'id':s['id'],'config':s['config'],'created':s['created'],'revision':s['revision'],
                     'samples':len(s['samples']),'backend':s['backend'],'result_status':(s.get('result') or {}).get('status'),
                     'result_kind':(s.get('result') or {}).get('kind'),
                     'result_stale':bool(s.get('result') and s['result']['revision']!=s['revision'])}
                    for s in reversed(list(self.sessions.values()))]

    def detail(self,ident):
        with self.lock:
            s=copy.deepcopy(self._session(ident));r=s.get('result')
            if r:r['stale']=r['revision']!=s['revision']
            s['counts']={role:sum(x['role']==role for x in s['samples']) for role in ('train','validation','excluded')}
            pairs=[x['rgbd'] for x in s['samples'] if x.get('rgbd')]
            s['rgbd_summary']={'paired':len(pairs),'total':len(s['samples']),
                               'cross_validation_ready':sum(p['cross_validation_ready'] for p in pairs),
                               'max_skew_ms':max((p['pairing']['skew_ms'] for p in pairs),default=None)}
        s['assessment']=self.assess(s)
        return s

    def assess(self,s):
        key=(s['revision'],s.get('robot_model_sha256'),s['config'].get('mount'),s['backend'])
        with self.lock:
            cached=self.assessment_cache.get(s['id'])
            if cached and cached[0]==key:return copy.deepcopy(cached[1])
        report=assessment(s,self.model)
        with self.lock:self.assessment_cache[s['id']]=(key,report)
        return copy.deepcopy(report)

    def session_snapshot(self,ident):
        with self.lock:return copy.deepcopy(self._session(ident))

    def live_guidance(self,s,frame,corners,quality,stability,G):
        blockers=[]
        if s['backend']!=self.source.backend:blockers.append('会话与当前服务后端不一致，禁止混合真机与模拟数据')
        if not self._same_camera(s['camera_info'],frame.info):blockers.append('CameraInfo/分辨率已变化，请新建会话')
        result=current_guidance(s,frame,corners,quality,stability,G,self.model)
        result['blockers']=blockers+result['blockers'];result['capture_ready']=not result['blockers']
        return result

    def create(self,config):
        stream='depth' if config.mode=='depth' else 'color'
        frame=self.source.frame(config.camera,config.board,stream)
        camera_matrix(frame.info)
        ident=uuid4().hex
        with self.lock:
            if len(self.sessions)>=100:raise ValueError('已达到 100 个会话，请离线归档旧会话后重启')
            intrinsic=copy.deepcopy(frame.info);provenance='live_camera_info'
            if config.intrinsics_session:
                other=self._session(config.intrinsics_session);r=other.get('result')
                if (other['backend']!=self.source.backend or not r or r['revision']!=other['revision'] or r['status']!='candidate_pass'
                    or r['kind']!='intrinsics_fit' or other['config']['camera']!=config.camera
                    or (r['width'],r['height'])!=(frame.info['width'],frame.info['height'])
                    or other['serial']!=CAMERAS[config.camera]['serial']):
                    raise ValueError('候选内参必须同相机/序列号/分辨率、验证通过且样本未更改')
                intrinsic.update(k=np.array(r['K']).ravel().tolist(),d=r['D'],r=np.array(r['R']).ravel().tolist(),
                                 p=np.array(r['P']).ravel().tolist(),distortion_model=r['distortion_model'])
                provenance={'session':other['id'],'revision':other['revision'],'result_created':r['created']}
            s={'id':ident,'config':config.model_dump(),'created':time.time(),'backend':self.source.backend,
               'serial':CAMERAS[config.camera]['serial'],'identity_source':'operator_confirmed_configured_serial',
               'camera_info':copy.deepcopy(frame.info),'solve_camera_info':intrinsic,'intrinsics_source':provenance,
               'frame_id':frame.frame_id,'topic':frame.topic,'samples':[],'revision':0,'result':None,
               'robot_model_sha256':self.model.sha256 if self.model else None,
               'kinematics':self.model.metadata() if self.model else None,
               'base_frame':'base_link','mount_frame':self.model.groups[config.mount]['ee_frame'] if self.model and config.mount else ('MOCK_mount' if config.mount else None)}
            if config.mode=='handeye' and self.source.backend=='ros' and not self.model:raise ValueError('机器人模型未加载，不能采集手眼样本')
            (self.directory/ident).mkdir();self.sessions[ident]=s;self._save(s)
        return self.detail(ident)

    @staticmethod
    def _same_camera(a,b):
        return all(a[k]==b[k] for k in ('width','height','distortion_model','k','d','r','p')) and a['header']['frame_id']==b['header']['frame_id']

    def capture(self,ident,request,automation=False,frame=None):
        with self.lock:
            if self.automation_session==ident and not automation:raise ValueError('此会话由自动流程采集，请先停止自动流程')
            s=self._session(ident);revision=s['revision'];config=Config.model_validate(s['config'])
            problems=setup_blockers(s,self.model)
            if problems:raise ValueError('；'.join(problems))
            if s['backend']!=self.source.backend:raise ValueError('会话后端与当前不一致，不能混合真机与模拟数据')
            if len(s['samples'])>=200:raise ValueError('每会话最多 200 个样本，请新建会话')
            s=copy.deepcopy(s)
        stream='depth' if config.mode=='depth' else 'color'
        frame=frame if frame is not None else self.source.frame(config.camera,config.board,stream)
        from .sources import validate_frame
        validate_frame(frame)
        depth=None;rgbd=None
        # Missing fields identify historical RGB-only sessions; never invent depth.
        if config.mode!='depth' and s['config'].get('record_depth',False):
            depth,rgbd=collect_pair(self.source,config.camera,frame,config.board,config.rgbd_max_skew_ms)
        if not self._same_camera(s['camera_info'],frame.info):raise ValueError('相机分辨率/内参/光学系已变化，请新建会话')
        entry={'id':uuid4().hex,'created':time.time(),'role':request.role,'reverse':request.reverse,
               'image_stamp':frame.stamp,'frame_sequence':frame.sequence,'camera_info':frame.info,
               'image_file':'','quality':{}}
        if config.mode=='depth':
            if request.expected_mm is not None and not config.depth_reference_confirmed:
                raise ValueError('请确认距离从深度光心沿光轴量起，并对准平面')
            if frame.encoding=='32FC1' and abs(config.depth_scale_m-1)>1e-12:
                raise ValueError('32FC1 深度已是浮点米；本版尺度拟合只支持 16UC1 原始整数流')
            entry['quality']=depth_plane(frame.image,frame.info,config.depth_scale_m,request.roi,request.expected_mm)
            entry['quality']['median_raw']=entry['quality']['median_z_mm']/1000/config.depth_scale_m
            entry['roi']=list(request.roi)
        else:
            corners,quality=detect(frame.image,config.board,request.reverse)
            if corners is None:raise ValueError('未检测到完整棋盘，请检查内角点数量、清晰度和边缘遮挡')
            if quality['blur_score']<30 or quality['area_fraction']<.008:raise ValueError('棋盘过小或画面模糊，请改善图像质量')
            entry.update(corners=corners.tolist(),quality={k:v for k,v in quality.items() if k!='corners'})
            if config.mode=='handeye':
                view=view_metrics(config.board,corners,s['solve_camera_info'])
                if view['reprojection_rms_px']>1:raise ValueError('当前帧重投影误差超过 1 px，请检查内参/棋盘规格/原点')
                entry['view_metrics']=view
                history=self.source.joints();joint,sync=stationary_joint_sample(history,frame.stamp)
                if self.source.backend=='mock':G=self.source.mock_mount(config.board);required=['mock_joint']
                else:G,required=self.model.fk(joint['positions'],config.mount)
                entry.update(B_T_G=G.tolist(),joint_positions_rad=joint['positions'],joint_stamp=joint['stamp'],
                             required_urdf_joints=required,synchronization=sync)
        with self.lock:
            live=self._session(ident)
            if live['revision']!=revision:raise ValueError('会话采集状态已变化，请重试')
            for old in live['samples']:
                if old['role']=='excluded':continue
                if old['frame_sequence']==frame.sequence and self.source.backend=='ros':raise ValueError('这帧已经采集，等待下一帧')
                if config.mode=='intrinsics' and np.sqrt(np.mean((np.array(old['corners'])-np.array(entry['corners']))**2))<4:
                    raise ValueError('棋盘姿态与已有样本太相似，请改变位置、距离或倾角')
                if config.mode=='handeye':
                    A=np.array(old['B_T_G']);B=np.array(entry['B_T_G'])
                    if np.linalg.norm(A[:3,3]-B[:3,3])<.002 and angle(A,B)<1:
                        raise ValueError('机器人姿态与已有样本太相似，请改变朝向后停稳采集')
            filename=entry['id']+'.png';entry['image_file']=filename
            thumb=frame.image
            if thumb.dtype!=np.uint8:
                thumb=cv2.normalize(thumb,None,0,255,cv2.NORM_MINMAX).astype(np.uint8)
                thumb=cv2.applyColorMap(thumb,cv2.COLORMAP_TURBO)
            thumb=cv2.resize(thumb,(180,round(thumb.shape[0]*180/thumb.shape[1])))
            images={filename:frame.image,entry['id']+'_thumb.jpg':thumb};documents={}
            if rgbd:
                suffix='.png' if depth.encoding=='16UC1' else '.npy'
                name='depth/'+entry['id']+suffix;metadata_file='depth/'+entry['id']+'.json'
                rgbd['color']['image_file']=filename
                rgbd['depth'].update(image_file=name,metadata_file=metadata_file)
                entry['rgbd']=rgbd;images[name]=depth.image;documents[metadata_file]=rgbd
            self._commit_sample(ident,live,entry,images,documents)
        return self.detail(ident)

    def _commit_sample(self,ident,live,entry,images,documents):
        """Publish the session only after every original and metadata file exists."""
        written=[];temporaries=[]
        try:
            for name,image in images.items():
                path=self.directory/ident/name;path.parent.mkdir(parents=True,exist_ok=True)
                temp=path.with_name(path.stem+'.tmp'+path.suffix);temporaries.append(temp)
                if path.suffix=='.npy':
                    with temp.open('wb') as f:np.save(f,image,allow_pickle=False)
                elif not cv2.imwrite(str(temp),image):raise ValueError('原始图像保存失败：'+name)
                temp.replace(path);written.append(path)
            for name,document in documents.items():
                path=self.directory/ident/name;temporaries.append(path.with_suffix('.tmp'))
                atomic(path,document);written.append(path)
            updated=copy.deepcopy(live);updated['samples'].append(entry);updated['revision']+=1
            temporaries.append((self.directory/ident/'session.json').with_suffix('.tmp'))
            self._save(updated);self.sessions[ident]=updated
        except Exception:
            for path in written+temporaries:path.unlink(missing_ok=True)
            raise

    def change_sample(self,ident,sample_id,role=None,reverse=None):
        with self.lock:
            if self.automation_session==ident:raise ValueError('自动流程运行期间不能修改样本')
            s=self._session(ident);sample=next((x for x in s['samples'] if x['id']==sample_id),None)
            if sample is None:raise ValueError('样本不存在')
            if role is not None:
                if role not in ('train','validation','excluded'):raise ValueError('无效样本分组')
                sample['role']=role
            if reverse is not None and 'corners' in sample and reverse!=sample['reverse']:
                sample['corners']=sample['corners'][::-1];sample['reverse']=reverse
            s['revision']+=1;self._save(s)
        return self.detail(ident)

    def submit(self,ident,action,method='park',automation=False):
        with self.lock:
            if self.automation_session and not automation:raise ValueError('请先等待自动流程结束')
            s=copy.deepcopy(self._session(ident))
            if s['backend']!=self.source.backend:raise ValueError('当前后端与会话不匹配')
            if self.active_job and self.jobs[self.active_job]['status']=='running':raise ValueError('已有求解任务执行中，不排队')
            valid_actions={'intrinsics':('fit_intrinsics','validate_intrinsics'),'handeye':('handeye',),'depth':('depth_validate','depth_fit')}
            if action not in valid_actions[s['config']['mode']]:raise ValueError('求解类型与会话不匹配')
            if s['config']['mode']=='handeye' and self.model and s['robot_model_sha256']!=self.model.sha256:
                raise ValueError('机器人模型已变化，请新建会话')
            job={'id':uuid4().hex,'session_id':ident,'status':'running','error':None,'result':None,'created':time.time()}
            self.jobs[job['id']]=job;self.active_job=job['id']
            while len(self.jobs)>64:self.jobs.pop(next(iter(self.jobs)))
        self.pool.submit(self._solve,job['id'],s,action,method)
        return copy.deepcopy(job)

    def _solve(self,job_id,s,action,method):
        try:
            board=Board.model_validate(s['config']['board']) if s['config']['board'] else None
            if action in ('fit_intrinsics','validate_intrinsics'):
                result=solve_intrinsics(board,s['samples'],s['solve_camera_info'],action=='fit_intrinsics')
            elif action=='handeye':
                quality=self.assess(s)
                if not quality['ready_to_solve']:raise ValueError('数据质量预检未通过：'+'；'.join(quality['blockers']))
                result=solve_handeye(board,s['samples'],s['solve_camera_info'],method)
                result['data_quality']=quality
            elif action in ('depth_validate','depth_fit'):result=self._solve_depth(s,action=='depth_fit')
            else:raise ValueError('未知求解操作')
            result.update(revision=s['revision'],created=time.time(),session_id=s['id'],backend=s['backend'],
                          serial=s['serial'],frame_id=s['frame_id'],base_frame=s['base_frame'],mount_frame=s['mount_frame'],
                          robot_model_sha256=s['robot_model_sha256'],intrinsics_source=s['intrinsics_source'],
                          kinematics=s.get('kinematics'),derived_from=s.get('derived_from'),
                          hardware_policy='离线候选结果；不会上电、运动、写 EEPROM、修改原内参或发布 TF')
            with self.lock:
                result['stale']=self._session(s['id'])['revision']!=s['revision']
                atomic(self.directory/s['id']/f'result_{time.time_ns()}.json',result)
                self._session(s['id'])['result']=result;self._save(self._session(s['id']))
                self.jobs[job_id].update(status='succeeded',result=result)
        except Exception as exc:
            with self.lock:self.jobs[job_id].update(status='failed',error=str(exc))

    @staticmethod
    def _solve_depth(s,fit):
        samples=[x for x in s['samples'] if x['role']!='excluded']
        if not samples:raise ValueError('请先记录平面深度样本')
        if not fit:
            return {'kind':'depth_validation','status':'review_measurements','samples':[{'id':x['id'],**x['quality']} for x in samples],
                    'note':'单帧平面/噪声/尺度检查，需要以独立距离基准评价毫米误差'}
        train=[x for x in samples if x['role']=='train'];validation=[x for x in samples if x['role']=='validation']
        if len(train)<3 or len(validation)<2:raise ValueError('尺度拟合需要至少 3 个不同距离的训练样本和 2 个独立验证样本')
        for sample in train+validation:
            q=sample['quality']
            if q['expected_z_mm'] is None or not q['reference_valid']:raise ValueError('尺度样本需已知光轴 Z 距离、平面倾角<5°、有效/平面占比>90%')
        target=np.array([x['quality']['expected_z_mm'] for x in train])/1000
        raw=np.array([x['quality']['median_raw'] for x in train])
        if len(np.unique(np.round(target,3)))<3 or np.ptp(target)<.03:raise ValueError('训练集需要至少 3 个距离，跨度至少 30mm')
        if len(np.unique(raw))<3 or np.ptp(raw)*s['config']['depth_scale_m']<.02:
            raise ValueError('原始深度未随距离充分变化，无法拟合尺度；请检查目标距离和采样区域')
        a,b=np.linalg.lstsq(np.c_[raw,np.ones(len(raw))],target,rcond=None)[0]
        if not 1e-6<a<.01 or abs(b)>.1:raise ValueError('拟合尺度/偏置异常，请检查距离基准和单位')
        def residual(group):return [{'id':x['id'],'error_mm':float((a*x['quality']['median_raw']+b)*1000-x['quality']['expected_z_mm'])} for x in group]
        tr,va=residual(train),residual(validation);passed=max(abs(x['error_mm']) for x in tr+va)<=5
        return {'kind':'depth_scale_fit','status':'candidate_pass' if passed else 'needs_review','scale_m_per_raw_unit':float(a),
                'bias_m':float(b),'training':tr,'validation':va,'formula':'Z_m = scale_m_per_raw_unit * raw_depth + bias_m',
                'note':'仅应用层一维距离修正候选，非厂家双目重标定；不会写设备，需独立已知距离验证'}

    def job(self,ident):
        with self.lock:
            if ident not in self.jobs:raise ValueError('任务不存在')
            return copy.deepcopy(self.jobs[ident])

    def image(self,ident,sample_id):
        with self.lock:
            s=self._session(ident);sample=next((x for x in s['samples'] if x['id']==sample_id),None)
            if not sample:raise ValueError('样本不存在')
            path=self.directory/ident/sample['image_file']
        return path

    def depth_image(self,ident,sample_id):
        with self.lock:
            s=self._session(ident);sample=next((x for x in s['samples'] if x['id']==sample_id),None)
            if not sample:raise ValueError('样本不存在')
            if not sample.get('rgbd'):raise ValueError('此历史样本没有配对深度，无法补回采集时的深度图')
            return self.directory/ident/sample['rgbd']['depth']['image_file']

    def depth_preview(self,ident,sample_id):
        path=self.depth_image(ident,sample_id)
        image=np.load(path,allow_pickle=False) if path.suffix=='.npy' else cv2.imread(str(path),cv2.IMREAD_UNCHANGED)
        if image is None:raise ValueError('配对深度文件无法读取')
        ok,encoded=cv2.imencode('.png',depth_preview(image))
        if not ok:raise ValueError('深度预览编码失败')
        return encoded.tobytes()

    def export(self,ident):
        s=self.detail(ident);buffer=io.BytesIO()
        with ZipFile(buffer,'w',ZIP_DEFLATED) as archive:
            archive.writestr('session.json',json.dumps(s,ensure_ascii=False,indent=2,allow_nan=False))
            for sample in s['samples']:archive.write(self.directory/ident/sample['image_file'],'images/'+sample['image_file'])
            manifest=[]
            for sample in s['samples']:
                rgbd=sample.get('rgbd')
                if not rgbd:continue
                depth=rgbd['depth']
                for name in (depth['image_file'],depth['metadata_file']):archive.write(self.directory/ident/name,name)
                manifest.append({'sample_id':sample['id'],'role':sample['role'],
                                 'color_file':'images/'+sample['image_file'],
                                 'depth_file':depth['image_file'],'metadata_file':depth['metadata_file'],
                                 'skew_ms':rgbd['pairing']['skew_ms'],
                                 'cross_validation_ready':rgbd['cross_validation_ready']})
            archive.writestr('rgbd_manifest.json',json.dumps({'schema_version':1,'pairs':manifest,
                'rgbd_summary':s['rgbd_summary']},ensure_ascii=False,indent=2,allow_nan=False))
            archive.writestr('RGBD_README.txt',EXPORT_README)
            for result in (self.directory/ident).glob('result_*.json'):archive.write(result,'results/'+result.name)
            for report in (self.directory/ident).glob('automation_*.json'):archive.write(report,'automation/'+report.name)
            archive.writestr('data_quality.json',json.dumps(s['assessment'],ensure_ascii=False,indent=2,allow_nan=False))
            r=s.get('result')
            if r and r['kind']=='handeye':
                quality={**r.get('quality_evaluation',{}),'session_id':s['id'],'result_revision':r['revision'],
                         'data_revision':s['revision'],'stale':r['stale'],'status':r['status'],
                         'backend':s['backend'],'camera':s['config']['camera'],'serial':s['serial'],
                         'mount_frame':s['mount_frame']}
                archive.writestr('handeye_quality.json',json.dumps(quality,ensure_ascii=False,indent=2,allow_nan=False))
            if r and r['kind'] in ('intrinsics_fit','intrinsics_validation'):
                data={'image_width':r['width'],'image_height':r['height'],'camera_name':s['serial'],
                      'distortion_model':r['distortion_model'],'camera_matrix':{'rows':3,'cols':3,'data':np.array(r['K']).ravel().tolist()},
                      'distortion_coefficients':{'rows':1,'cols':len(r['D']),'data':r['D']},
                      'rectification_matrix':{'rows':3,'cols':3,'data':np.array(r['R']).ravel().tolist()},
                      'projection_matrix':{'rows':3,'cols':4,'data':np.array(r['P']).ravel().tolist()},
                      'calibration_metadata':{'status':r['status'],'stale':r['stale'],'backend':s['backend'],
                                              'session_id':s['id'],'revision':r['revision'],'apply_automatically':False}}
                archive.writestr('candidate_camera_info.yaml',yaml.safe_dump(data,sort_keys=False,allow_unicode=True))
            if r and r['kind']=='handeye':
                data={'parent_frame':s['mount_frame'],'child_optical_frame':s['frame_id'],'point_convention':r['point_convention'],
                      'G_T_C':r['G_T_C'],'translation_m':r['translation_m'],'quaternion_xyzw':r['quaternion_xyzw'],
                      'status':r['status'],'stale':r['stale'],'publish_directly':False,
                      'backend':s['backend'],'serial':s['serial'],'session_id':s['id'],
                      'robot_model_sha256':s['robot_model_sha256'],
                      'kinematics':s.get('kinematics'),'derived_from':s.get('derived_from'),
                      'note':'需按现有相机内部 TF 换算安装桥接；禁止重复给 optical child 指定父帧'}
                archive.writestr('candidate_handeye.yaml',yaml.safe_dump(data,sort_keys=False,allow_unicode=True))
            if r and r['kind']=='depth_scale_fit':
                archive.writestr('candidate_depth_scale.yaml',yaml.safe_dump({
                    'formula':r['formula'],'scale_m_per_raw_unit':r['scale_m_per_raw_unit'],
                    'bias_m':r['bias_m'],'status':r['status'],'stale':r['stale'],
                    'backend':s['backend'],'serial':s['serial'],'session_id':s['id'],
                    'apply_automatically':False},sort_keys=False,allow_unicode=True))
            archive.writestr('README.txt','原始 PNG、采集时间、CameraInfo、实际关节和 FK 位姿保存在 session.json。\n样本更改后旧结果 stale=true，必须重新求解。候选结果不会自动应用，含模拟数据时不得用于真机。\n')
        return buffer.getvalue()

    def close(self):self.pool.shutdown(wait=True,cancel_futures=True)
