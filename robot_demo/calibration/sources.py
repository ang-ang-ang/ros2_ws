"""ROS subscriptions and visible simulation; this module has no motion clients."""
from collections import deque
import copy
from dataclasses import dataclass
from pathlib import Path
import threading
import time
import json
import subprocess

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .core import homogeneous

ROOT=Path(__file__).resolve().parent.parent
CAMERAS={
    'head':{'label':'头部 · Gemini 335Lg','serial':'CPBJ463000B6','prefix':'/camera/head','frame_prefix':'head'},
    'wrist_a':{'label':'右腕（A）· D405','mount':'right','serial':'260322274065','prefix':'/camera/d405_260322274065','frame_prefix':'d405_260322274065'},
    'wrist_b':{'label':'左腕（B）· D405','mount':'left','serial':'260322276369','prefix':'/camera/d405_260322276369','frame_prefix':'d405_260322276369'},
}


@dataclass
class Frame:
    image: np.ndarray
    info: dict
    stamp: float
    received: float
    info_stamp: float
    info_received: float
    frame_id: str
    topic: str
    sequence: int
    encoding: str


def validate_frame(frame):
    if time.monotonic()-frame.received>.8 or time.monotonic()-frame.info_received>2:
        raise ValueError('图像或 CameraInfo 已过期，请检查相机驱动')
    if frame.stamp<=0 or abs(frame.info_stamp-frame.stamp)>.2:
        raise ValueError('图像与 CameraInfo 时间戳不匹配（要求 ≤200ms）')
    if (frame.info['width'],frame.info['height'])!=(frame.image.shape[1],frame.image.shape[0]):
        raise ValueError('原图与 CameraInfo 分辨率不匹配，拒绝缩放内参采样')
    if frame.info['header']['frame_id']!=frame.frame_id:
        raise ValueError('原图与 CameraInfo 的光学 frame_id 不匹配')


class RosSource:
    backend='ros'
    def __init__(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Image, CameraInfo, JointState
        from inex_ros2_interface.msg import RobotSystemStatus
        from diagnostic_msgs.msg import DiagnosticArray
        from rosidl_runtime_py.convert import message_to_ordereddict
        self.ros=rclpy;rclpy.init(args=['--ros-args','--log-level','error'],signal_handler_options=SignalHandlerOptions.NO)
        self.depth_scales={'head':{'value':.001,'source':'当前 Orbbec 驱动将 getValueScale 后的深度发布为毫米，请核对安装版本'}}
        self.internal_extrinsics=[]
        helper=ROOT/'calibration/bin/read_realsense_factory'
        if helper.is_file():
            try:
                response=subprocess.run([str(helper)],capture_output=True,text=True,timeout=8,check=True)
                self.internal_extrinsics=json.loads(response.stdout)
                for item in self.internal_extrinsics:
                    for key,spec in CAMERAS.items():
                        if spec['serial']==item['serial'] and item.get('depth_scale_m',0)>0:
                            self.depth_scales[key]={'value':item['depth_scale_m'],'source':'本次启动只读 SDK depth_sensor.get_depth_scale()'}
            except (OSError,ValueError,subprocess.SubprocessError):pass
        self.node=rclpy.create_node('inex_camera_calibration_readonly')
        self.lock=threading.Lock();self.images={};self.infos={};self.history=deque(maxlen=500)
        self.status=None;self.diagnostic=None;self.last_joint_at=0.;self.subscriptions=[];self.sequence=0
        def stamp(msg):return msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        for camera,spec in CAMERAS.items():
            for stream in ('color','depth'):
                key=(camera,stream);prefix=spec['prefix']+'/'+stream
                topic=prefix+('/image_raw' if camera=='head' or stream=='color' else '/image_rect_raw')
                def receive(msg,key=key,topic=topic):
                    with self.lock:
                        self.sequence+=1;self.images[key]=(msg,time.monotonic(),self.sequence,topic)
                def info(msg,key=key):
                    with self.lock:self.infos[key]=(dict(message_to_ordereddict(msg)),time.monotonic(),stamp(msg))
                self.subscriptions.append(self.node.create_subscription(Image,topic,receive,qos_profile_sensor_data))
                self.subscriptions.append(self.node.create_subscription(CameraInfo,prefix+'/camera_info',info,qos_profile_sensor_data))
        def joints(msg):
            now=time.monotonic()
            if now-self.last_joint_at<.008:return
            self.last_joint_at=now
            positions={n:float(v) for n,v in zip(msg.name,msg.position)
                       if n not in ('body_6','head_4','head_5','head_6')}
            with self.lock:self.history.append({'stamp':stamp(msg),'received':now,'positions':positions})
        def state(msg):
            with self.lock:self.status=(msg,time.monotonic())
        def diagnostic(msg):
            controller=next((s for s in msg.status if s.name=='inex_controller'),None)
            if controller:
                with self.lock:self.diagnostic=(controller,time.monotonic())
        for cls,topic,callback in [(JointState,'/inex/joint_states',joints),(RobotSystemStatus,'/inex/system_status',state),
                                   (DiagnosticArray,'/diagnostics',diagnostic)]:
            self.subscriptions.append(self.node.create_subscription(cls,topic,callback,qos_profile_sensor_data))
        self.executor=SingleThreadedExecutor();self.executor.add_node(self.node)
        self.thread=threading.Thread(target=self.executor.spin,daemon=True);self.thread.start()

    def frame(self,camera,board=None,stream='color'):
        with self.lock:
            item=self.images.get((camera,stream));info=self.infos.get((camera,stream))
        if not item or not info:raise ValueError('尚未收到 '+camera+' / '+stream+' 原始图像与 CameraInfo')
        msg,at,seq,topic=item;ci,ci_at,ci_stamp=info
        channels={'rgb8':3,'bgr8':3,'rgba8':4,'bgra8':4,'mono8':1,'16UC1':1,'32FC1':1}.get(msg.encoding)
        if channels is None:raise ValueError('不支持图像编码 '+msg.encoding)
        dtype=np.dtype('>u2' if msg.is_bigendian else '<u2') if msg.encoding=='16UC1' else (
            np.dtype('>f4' if msg.is_bigendian else '<f4') if msg.encoding=='32FC1' else np.dtype('u1'))
        raw=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*channels*dtype.itemsize].copy()
        image=raw.view(dtype).reshape(msg.height,msg.width,channels).astype(dtype.newbyteorder('='),copy=False)
        if channels==1:image=image[:,:,0]
        if msg.encoding=='rgb8':image=cv2.cvtColor(image,cv2.COLOR_RGB2BGR)
        elif msg.encoding=='rgba8':image=cv2.cvtColor(image,cv2.COLOR_RGBA2BGR)
        elif msg.encoding=='bgra8':image=cv2.cvtColor(image,cv2.COLOR_BGRA2BGR)
        f=Frame(image,copy.deepcopy(ci),msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,at,ci_stamp,ci_at,
                msg.header.frame_id,topic,seq,msg.encoding)
        validate_frame(f);return f

    def joints(self):
        import re
        with self.lock:history=list(self.history);status=self.status;diag=self.diagnostic
        now=time.monotonic()
        if not status or now-status[1]>.8 or not diag or now-diag[1]>.8:
            raise ValueError('机器人状态或诊断过期，不能采集手眼位姿')
        match=re.search(r'\bfault_part_mask=(\d+)\b',diag[0].message)
        if status[0].state==3 or not match or int(match[1]):raise ValueError('机器人故障或诊断不可判定')
        if not history or now-history[-1]['received']>.4:raise ValueError('实际关节反馈已过期')
        return history

    def close(self):
        self.executor.shutdown(timeout_sec=2);self.thread.join(timeout=2)
        self.node.destroy_node();self.ros.shutdown()


class MockSource:
    backend='mock'
    def __init__(self, seed=7):
        self.rng=np.random.default_rng(seed);self.index=0;self.lock=threading.Lock()
        self.advance()
        self.depth_scales={key:{'value':.0001,'source':'MOCK / 模拟深度单位'} for key in CAMERAS}

    def advance(self):
        with self.lock:
            self.index+=1
            self.rvec=self.rng.uniform([-.55,-.55,-.45],[.55,.55,.45])
            self.z=float(self.rng.uniform(.48,.85))
            self.offset=self.rng.uniform([-.09,-.07],[.09,.07])

    def frame(self,camera,board=None,stream='color'):
        from .core import Board
        board=board or Board(columns=8,rows=5,square_mm=100)
        width,height=640,480;k=np.array([[620.,0,320.],[0,622.,240.],[0,0,1.]])
        s=board.square_mm/1000
        with self.lock:rvec=self.rvec.copy();z=self.z;offset=self.offset.copy();index=self.index
        factor=max(1,board.square_mm/25*board.columns/9);z*=factor;offset*=factor
        R=Rotation.from_rotvec(rvec).as_matrix();center=np.array([(board.columns-1)*s/2,(board.rows-1)*s/2,0])
        T=homogeneous(R,np.r_[offset,z]-R@center)
        if stream=='color':
            pattern=np.zeros(((board.rows+1)*50,(board.columns+1)*50),np.uint8)
            for y in range(board.rows+1):
                for x in range(board.columns+1):pattern[y*50:(y+1)*50,x*50:(x+1)*50]=240 if (x+y)%2 else 15
            outer=np.array([[-s,-s,0],[board.columns*s,-s,0],[board.columns*s,board.rows*s,0],[-s,board.rows*s,0]],np.float32)
            target=cv2.projectPoints(outer,rvec,T[:3,3],k,np.zeros(5))[0].reshape(4,2)
            source=np.array([[-.5,-.5],[pattern.shape[1]-.5,-.5],[pattern.shape[1]-.5,pattern.shape[0]-.5],[-.5,pattern.shape[0]-.5]],np.float32)
            image=cv2.warpPerspective(pattern,cv2.getPerspectiveTransform(source,target),(width,height),borderValue=155)
            image=cv2.cvtColor(image,cv2.COLOR_GRAY2BGR)
            cv2.putText(image,'MOCK / NO HARDWARE',(12,25),cv2.FONT_HERSHEY_SIMPLEX,.55,(40,80,210),2)
            encoding='bgr8'
        else:image=np.full((height,width),6500,np.uint16);encoding='16UC1'
        stamp=time.time();at=time.monotonic();frame_id=f'{CAMERAS[camera]["frame_prefix"]}_{stream}_optical_frame'
        info={'width':width,'height':height,'k':k.ravel().tolist(),'d':[0.]*5,'r':np.eye(3).ravel().tolist(),
              'p':np.c_[k,np.zeros(3)].ravel().tolist(),'distortion_model':'plumb_bob',
              'header':{'frame_id':frame_id,'stamp':{'sec':int(stamp),'nanosec':int(stamp%1*1e9)}}}
        return Frame(image,info,stamp,at,stamp,at,frame_id,CAMERAS[camera]['prefix']+'/'+stream+'/image_raw',index,encoding)

    def joints(self):
        now=time.time();at=time.monotonic()
        return [{'stamp':now-.6+i*.01,'received':at-.6+i*.01,'positions':{'mock_joint':0.}} for i in range(61)]

    def mock_mount(self,board):
        s=board.square_mm/1000
        with self.lock:R=Rotation.from_rotvec(self.rvec).as_matrix();z=self.z;offset=self.offset.copy()
        factor=max(1,board.square_mm/25*board.columns/9);z*=factor;offset*=factor
        C=homogeneous(R,np.r_[offset,z]-R@[(board.columns-1)*s/2,(board.rows-1)*s/2,0])
        X=homogeneous(Rotation.from_euler('xyz',[.1,-.15,.08]).as_matrix(),[.04,.02,.09])
        Y=homogeneous(Rotation.from_euler('xyz',[.02,.03,-.05]).as_matrix(),[.7,.1,.6])
        return Y@np.linalg.inv(C)@np.linalg.inv(X)

    def close(self):pass
