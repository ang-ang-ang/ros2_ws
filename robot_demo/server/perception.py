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
from .depth_view import align_depth, fill_display_holes, colorize_depth


def append_joint_sample(history,stamp,positions,received):
    # Driver can publish faster than 1 kHz. Keep a time window, not just 100 ms.
    if history and received-history[-1]['received']<.008:return
    history.append({'stamp':stamp,'received':received,'positions':positions})


def pick_xyz(aligned,info,u,v):
    h,w=aligned.shape
    if not 0<=u<w or not 0<=v<h:raise ValueError('像素超出原始图像范围')
    z=float(aligned[v,u]);method='exact_pixel';spread=0.
    if not np.isfinite(z) or z<=0:
        patch=aligned[max(0,v-2):v+3,max(0,u-2):u+3];valid=patch[np.isfinite(patch)&(patch>0)]
        if len(valid)<5:raise ValueError('此处无有效深度；请选择物体内部，避开反光、遮挡及深度空洞')
        z=float(np.median(valid));spread=float(np.ptp(valid))
        if spread>max(.02,.02*z):raise ValueError('邻域存在深度边缘，禁止跨边缘补点，请选择表面内部')
        method='consistent_5x5_median'
    k,d=camera_matrix(info);ray=cv2.undistortPoints(np.array([[[u,v]]],np.float32),k,d).reshape(2)
    return np.r_[ray,1]*z,{'depth_z_m':z,'method':method,'neighbor_spread_mm':spread*1000}


class HeadPerception:
    def __init__(self,backend):
        self.backend=backend;self.model=backend.endpoint.model;self.lock=threading.RLock();self.cache=OrderedDict()
        self.capture_lock=threading.Lock();self.native_capture_lock=threading.Lock()
        self.last_by_options=OrderedDict();self.sequence=0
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
        from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
        from rosidl_runtime_py.convert import message_to_ordereddict
        from tf2_ros import Buffer,TransformListener
        # Reuse raw decoder/validation without a second rclpy context or executor.
        self.source=RosSource.__new__(RosSource);self.source.lock=self.lock;self.source.images={};self.source.infos={}
        self.images={'color':deque(maxlen=6),'depth':deque(maxlen=6)};self.history=deque(maxlen=100)
        self.subs=[];node=self.backend.robot.node;self.tf=Buffer();self.listener=TransformListener(self.tf,node)
        def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec/1e9
        image_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
        for stream in ('color','depth'):
            topic='/camera/head/'+stream+'/image_raw'
            def image(m,s=stream,t=topic):
                with self.lock:
                    self.sequence+=1;self.images[s].append((m,time.monotonic(),self.sequence,t))
            def info(m,s=stream):
                with self.lock:self.source.infos[('head',s)]=(dict(message_to_ordereddict(m)),time.monotonic(),stamp(m))
            self.subs.append(node.create_subscription(Image,topic,image,image_qos))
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

    def capture(self,depth_view='aligned_raw',depth_range='3',include_references=True):
        options=(depth_view,depth_range,include_references)
        # A slow aligned-view reader must not queue native video behind projection.
        gate=self.native_capture_lock if depth_view=='native' and not include_references else self.capture_lock
        with gate:
            with self.lock:cached=self.last_by_options.get(options)
            # Leave scheduling/transport margin below the UI polling period;
            # an exact 125 ms boundary otherwise repeats every other frame.
            if cached and time.monotonic()-cached[0]<.8/min(self.backend.settings.camera_hz,10):
                result=copy.deepcopy(cached[1])
                result['image_age_ms']=round(max(0,(time.time()-result['image_stamp'])*1000),1)
                return result
            started=time.monotonic()
            color,depth,internal,joint,sync,joint_error=self.raw()
            if self.source and not all(color.info[k]==self.candidate['camera_info'][k] for k in ('width','height','k','d','distortion_model')):
                raise ValueError('当前彩色内参与外参标定时不一致，请核对后重新求解外参')
            scale=.001 if depth.encoding=='16UC1' else 1. if depth.encoding=='32FC1' else None
            if scale is None:raise ValueError('深度编码必须为 16UC1 或 32FC1')
            native=depth.image.astype(np.float32)*scale
            native[~np.isfinite(native)|(native<=.05)|(native>=8)]=0
            raw_at=time.monotonic()
            # Native video needs no RGB-grid projection. Preserve the raw snapshot
            # and project that same snapshot only if a color-space pick requests it.
            # Legacy captures and gripper projections still get the aligned grid.
            aligned=(align_depth(native,depth.info,color.info,internal)
                     if depth_view!='native' or include_references else None)
            aligned_at=time.monotonic()
            B_T_C=None
            if joint is not None:
                try:B_T_C=self.model.fk(joint['positions'],'head')[0]@self.G_T_C
                except ValueError as exc:joint_error=str(exc)
            if self.source and abs(color.stamp-depth.stamp)>.05:raise ValueError('RGB-D 失配')
            display=native if depth_view=='native' else fill_display_holes(aligned) if depth_view=='aligned' else aligned
            visual,display_range=colorize_depth(display,depth_range)
            def jpeg(im):
                ok,data=cv2.imencode('.jpg',im,[cv2.IMWRITE_JPEG_QUALITY,80])
                if not ok:raise ValueError('图像编码失败')
                return 'data:image/jpeg;base64,'+base64.b64encode(data).decode()
            ident=uuid4().hex
            meta={'frame_id':ident,'width':color.info['width'],'height':color.info['height'],'image_stamp':color.stamp,
                'depth_stamp':depth.stamp,'rgb_depth_skew_ms':abs(color.stamp-depth.stamp)*1000,
                'synchronization':sync,'base_frame':'base_link','optical_frame':color.frame_id,
                'calibration_session':self.candidate['session_id'],'kinematics':self.model.metadata(),
                'picking_ready':B_T_C is not None,'picking_error':joint_error,'backend':self.backend.settings.backend,
                'aligned_depth_valid_fraction':(float(np.count_nonzero(aligned)/aligned.size) if aligned is not None else None),
                'alignment_deferred':aligned is None,
                'raw_depth_valid_fraction':float(np.count_nonzero(np.isfinite(native)&(native>0))/native.size),
                'display_depth_valid_fraction':float(np.count_nonzero(display>0)/display.size),
                'depth_range_m':display_range,'depth_view':depth_view,
                'depth_pixel_space':'depth' if depth_view=='native' else 'color',
                'depth_width':visual.shape[1],'depth_height':visual.shape[0],
                'native_depth_width':depth.info['width'],'native_depth_height':depth.info['height'],
                'display_only_fill':depth_view=='aligned'}
            meta['gripper_references']=(self.backend.endpoint.gripper.project(joint['positions'],B_T_C,color.info,aligned)
                                        if B_T_C is not None and include_references else {})
            rgb_jpeg,depth_jpeg=jpeg(color.image),jpeg(visual)
            at=time.monotonic()
            meta.update(processing_ms=round((at-started)*1000,1),image_age_ms=round(max(0,(time.time()-color.stamp)*1000),1),
                        source_received_age_ms=round((at-color.received)*1000,1),
                        timings_ms={'raw':round((raw_at-started)*1000,1),'alignment':round((aligned_at-raw_at)*1000,1),
                                    'render_encode_fk':round((at-aligned_at)*1000,1)})
            with self.lock:
                self.cache[ident]={'aligned':aligned,'alignment_lock':threading.Lock(),
                                   'native':native,'depth_info':depth.info,'color_T_depth':internal,
                                   'depth_optical_frame':depth.frame_id,'info':color.info,'B_T_C':B_T_C,'at':at,'meta':meta}
                while len(self.cache)>16:self.cache.popitem(last=False)
                result={**meta,'rgb':rgb_jpeg,'depth':depth_jpeg}
                self.last_by_options[options]=(started,result)
                self.last_by_options.move_to_end(options)
                while len(self.last_by_options)>24:self.last_by_options.popitem(last=False)
            return copy.deepcopy(result)

    def point(self,ident,u,v,space='color'):
        with self.lock:frame=self.cache.get(ident)
        if not frame or time.monotonic()-frame['at']>10:raise ValueError('图像快照过期或已替换，请恢复实时画面后重新点击')
        if frame['B_T_C'] is None:raise ValueError(frame['meta']['picking_error'] or '同步机器人位姿不可用')
        if space=='depth':
            native_xyz,quality=pick_xyz(frame['native'],frame['depth_info'],u,v)
            xyz=(frame['color_T_depth']@np.r_[native_xyz,1])[:3]
        else:
            # A per-snapshot lock avoids duplicate work without holding the image
            # subscription/capture lock. New video frames can keep arriving.
            with frame['alignment_lock']:
                if frame['aligned'] is None:
                    frame['aligned']=align_depth(frame['native'],frame['depth_info'],frame['info'],frame['color_T_depth'])
                aligned=frame['aligned']
            xyz,quality=pick_xyz(aligned,frame['info'],u,v)
        base=frame['B_T_C']@np.r_[xyz,1]
        return {**frame['meta'],'pixel':[u,v],'camera_xyz_m':xyz.tolist(),'base_xyz_m':base[:3].tolist(),
            'pixel_space':space,'pixel_optical_frame':frame['depth_optical_frame'] if space=='depth' else frame['meta']['optical_frame'],
            'base_xyz_mm':(base[:3]*1000).tolist(),'quality':quality,'B_T_C':frame['B_T_C'].tolist(),
            'snapshot_age_ms':(time.monotonic()-frame['at'])*1000,'note':'来自图像采集时刻的未补孔测量深度和 base_link 坐标；显示补孔不参与测量，选点不会移动机器人'}
