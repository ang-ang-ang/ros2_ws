"""Timestamped RGB-D picking. No motion writes; never use equal raw pixel indices."""
from collections import deque, OrderedDict
import base64
import copy
import json
from pathlib import Path
import threading
import time
from uuid import uuid4

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from robot_demo.calibration.core import camera_matrix, homogeneous, stationary_joint_sample
from robot_demo.calibration.sources import RosSource


def append_joint_sample(history,stamp,positions,received):
    # Driver can publish faster than 1 kHz. Keep a time window, not just 100 ms.
    if history and received-history[-1]['received']<.008:return
    history.append({'stamp':stamp,'received':received,'positions':positions})


def align_depth(depth_m,depth_info,color_info,color_T_depth):
    """Project depth optical XYZ into distorted RGB pixels, with nearest-Z buffer."""
    kd,dd=camera_matrix(depth_info);kc,dc=camera_matrix(color_info)
    v,u=np.nonzero(np.isfinite(depth_m)&(depth_m>.05)&(depth_m<8))
    if not len(u):return np.zeros((color_info['height'],color_info['width']),np.float32)
    z=depth_m[v,u]
    rays=cv2.undistortPoints(np.c_[u,v].astype(np.float32).reshape(-1,1,2),kd,dd).reshape(-1,2)
    xyz=np.c_[rays,np.ones(len(z))]*z[:,None];T=np.asarray(color_T_depth)
    xyz=xyz@T[:3,:3].T+T[:3,3];xyz=xyz[xyz[:,2]>.05]
    w,h=color_info['width'],color_info['height'];out=np.full((h,w),np.inf,np.float32)
    if len(xyz):
        uv=np.rint(cv2.projectPoints(xyz,np.zeros(3),np.zeros(3),kc,dc)[0].reshape(-1,2)).astype(int)
        good=(uv[:,0]>=0)&(uv[:,0]<w)&(uv[:,1]>=0)&(uv[:,1]<h)
        np.minimum.at(out,(uv[good,1],uv[good,0]),xyz[good,2])
    out[~np.isfinite(out)]=0
    return out


def pick_xyz(aligned,info,u,v):
    h,w=aligned.shape
    if not 0<=u<w or not 0<=v<h:raise ValueError('像素超出原始图像范围')
    z=float(aligned[v,u]);method='exact_pixel';spread=0.
    if z<=0:
        patch=aligned[max(0,v-2):v+3,max(0,u-2):u+3];valid=patch[patch>0]
        if len(valid)<5:raise ValueError('此处无有效深度；请选择物体内部，避开反光、遮挡及深度空洞')
        z=float(np.median(valid));spread=float(np.ptp(valid))
        if spread>max(.02,.02*z):raise ValueError('邻域存在深度边缘，禁止跨边缘补点，请选择表面内部')
        method='consistent_5x5_median'
    k,d=camera_matrix(info);ray=cv2.undistortPoints(np.array([[[u,v]]],np.float32),k,d).reshape(2)
    return np.r_[ray,1]*z,{'depth_z_m':z,'method':method,'neighbor_spread_mm':spread*1000}


class HeadPerception:
    def __init__(self,backend):
        self.backend=backend;self.model=backend.endpoint.model;self.lock=threading.RLock();self.cache=OrderedDict()
        self.capture_lock=threading.Lock();self.last=None;self.last_at=0.;self.sequence=0
        self.candidate=yaml.safe_load(Path(backend.settings.head_extrinsics).read_text())
        c=self.candidate;k=c.get('kinematics') or {}
        if (c.get('status')!='candidate_pass' or c.get('stale') or c.get('backend')!='ros'
            or c.get('serial')!='CPBJ463000B6' or c.get('parent_frame')!='Head_link'
            or c.get('child_optical_frame')!='head_color_optical_frame' or k.get('model_sha256')!=self.model.sha256):
            raise ValueError('头部外参状态、序列号、坐标系或 FK 映射不匹配')
        self.G_T_C=np.asarray(c['G_T_C'],float)
        if (self.G_T_C.shape!=(4,4) or not np.isfinite(self.G_T_C).all() or
            not np.allclose(self.G_T_C[3],[0,0,0,1]) or not np.allclose(self.G_T_C[:3,:3].T@self.G_T_C[:3,:3],np.eye(3),atol=1e-6)
            or np.linalg.det(self.G_T_C[:3,:3])<.999):raise ValueError('外参不是有效刚体变换')
        if c.get('depth_scale_m')!=.001:raise ValueError('本头部驱动 16UC1 深度单位应为毫米')
        self.source=None
        if backend.settings.backend=='ros':self._subscribe()

    def _subscribe(self):
        from sensor_msgs.msg import Image,CameraInfo,JointState
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.convert import message_to_ordereddict
        from tf2_ros import Buffer,TransformListener
        # Reuse raw decoder/validation without a second rclpy context or executor.
        self.source=RosSource.__new__(RosSource);self.source.lock=self.lock;self.source.images={};self.source.infos={}
        self.images={'color':deque(maxlen=6),'depth':deque(maxlen=6)};self.history=deque(maxlen=100)
        self.subs=[];node=self.backend.robot.node;self.tf=Buffer();self.listener=TransformListener(self.tf,node)
        def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec/1e9
        for stream in ('color','depth'):
            topic='/camera/head/'+stream+'/image_raw'
            def image(m,s=stream,t=topic):
                with self.lock:
                    self.sequence+=1;self.images[s].append((m,time.monotonic(),self.sequence,t))
            def info(m,s=stream):
                with self.lock:self.source.infos[('head',s)]=(dict(message_to_ordereddict(m)),time.monotonic(),stamp(m))
            self.subs.append(node.create_subscription(Image,topic,image,qos_profile_sensor_data))
            self.subs.append(node.create_subscription(CameraInfo,'/camera/head/'+stream+'/camera_info',info,qos_profile_sensor_data))
        def joint(m):
            with self.lock:
                append_joint_sample(self.history,stamp(m),{n:float(v) for n,v in zip(m.name,m.position) if n not in ('body_6','head_4','head_5','head_6')},time.monotonic())
        self.subs.append(node.create_subscription(JointState,'/inex/joint_states',joint,qos_profile_sensor_data))

    def raw(self):
        if self.source is None:
            from robot_demo.calibration.sources import MockSource
            from .endpoint import positions
            src=MockSource();color=src.frame('head');depth=src.frame('head',stream='depth');depth.image[:]=1000
            depth.info['header']['frame_id']=color.frame_id;depth.frame_id=color.frame_id
            joints={'positions':positions(self.backend.snapshot())}
            return color,depth,np.eye(4),joints,{'joint_image_skew_ms':0,'stationary_jitter_deg':0},None
        import rclpy.time
        with self.lock:
            if not self.images['color'] or not self.images['depth']:raise ValueError('等待头部 RGB / 深度原图')
            def stamp(item):m=item[0];return m.header.stamp.sec+m.header.stamp.nanosec/1e9
            # Latest RGB and closest raw depth, never match by reception order.
            a=self.images['color'][-1];b=min(self.images['depth'],key=lambda i:abs(stamp(i)-stamp(a)))
            if abs(stamp(a)-stamp(b))>.05:raise ValueError('RGB / 深度采集时间差超过 50 ms')
            self.source.images[('head','color')]=a;self.source.images[('head','depth')]=b
            color=self.source.frame('head');depth=self.source.frame('head',stream='depth');history=list(self.history)
        tf=self.tf.lookup_transform(color.frame_id,depth.frame_id,rclpy.time.Time()).transform
        T=homogeneous(Rotation.from_quat([tf.rotation.x,tf.rotation.y,tf.rotation.z,tf.rotation.w]).as_matrix(),[tf.translation.x,tf.translation.y,tf.translation.z])
        joint_error=None
        try:joint,sync=stationary_joint_sample(history,color.stamp)
        except ValueError as exc:joint=None;sync=None;joint_error=str(exc)
        return color,depth,T,joint,sync,joint_error

    def capture(self):
        with self.capture_lock:
            if self.last and time.monotonic()-self.last_at<.3:return copy.deepcopy(self.last)
            color,depth,internal,joint,sync,joint_error=self.raw()
            if self.source and not all(color.info[k]==self.candidate['camera_info'][k] for k in ('width','height','k','d','distortion_model')):
                raise ValueError('当前彩色内参与外参标定时不一致，请核对后重新求解外参')
            scale=.001 if depth.encoding=='16UC1' else 1. if depth.encoding=='32FC1' else None
            if scale is None:raise ValueError('深度编码必须为 16UC1 或 32FC1')
            aligned=align_depth(depth.image.astype(np.float32)*scale,depth.info,color.info,internal)
            B_T_C=None
            if joint is not None:
                try:B_T_C=self.model.fk(joint['positions'],'head')[0]@self.G_T_C
                except ValueError as exc:joint_error=str(exc)
            if self.source and abs(color.stamp-depth.stamp)>.05:raise ValueError('RGB-D 失配')
            visual=cv2.applyColorMap(np.uint8(np.clip(aligned,0,3)/3*255),cv2.COLORMAP_TURBO);visual[aligned==0]=0
            def jpeg(im):
                ok,data=cv2.imencode('.jpg',im,[cv2.IMWRITE_JPEG_QUALITY,80])
                if not ok:raise ValueError('图像编码失败')
                return 'data:image/jpeg;base64,'+base64.b64encode(data).decode()
            ident=uuid4().hex;at=time.monotonic()
            meta={'frame_id':ident,'width':color.info['width'],'height':color.info['height'],'image_stamp':color.stamp,
                'depth_stamp':depth.stamp,'rgb_depth_skew_ms':abs(color.stamp-depth.stamp)*1000,
                'synchronization':sync,'base_frame':'base_link','optical_frame':color.frame_id,
                'calibration_session':self.candidate['session_id'],'kinematics':self.model.metadata(),
                'picking_ready':B_T_C is not None,'picking_error':joint_error,'backend':self.backend.settings.backend,
                'aligned_depth_valid_fraction':float(np.count_nonzero(aligned)/aligned.size),'depth_range_m':[0,3]}
            meta['gripper_references']=(self.backend.endpoint.gripper.project(joint['positions'],B_T_C,color.info,aligned)
                                        if B_T_C is not None else {})
            with self.lock:
                self.cache[ident]={'aligned':aligned,'info':color.info,'B_T_C':B_T_C,'at':at,'meta':meta}
                while len(self.cache)>6:self.cache.popitem(last=False)
                self.last={**meta,'rgb':jpeg(color.image),'depth':jpeg(visual)};self.last_at=at
            return copy.deepcopy(self.last)

    def point(self,ident,u,v):
        with self.lock:frame=self.cache.get(ident)
        if not frame or time.monotonic()-frame['at']>10:raise ValueError('图像快照过期或已替换，请恢复实时画面后重新点击')
        if frame['B_T_C'] is None:raise ValueError(frame['meta']['picking_error'] or '同步机器人位姿不可用')
        xyz,quality=pick_xyz(frame['aligned'],frame['info'],u,v);base=frame['B_T_C']@np.r_[xyz,1]
        return {**frame['meta'],'pixel':[u,v],'camera_xyz_m':xyz.tolist(),'base_xyz_m':base[:3].tolist(),
            'base_xyz_mm':(base[:3]*1000).tolist(),'quality':quality,'B_T_C':frame['B_T_C'].tolist(),
            'snapshot_age_ms':(time.monotonic()-frame['at'])*1000,'note':'图像采集时刻 base_link 坐标；选点不会移动机器人'}
