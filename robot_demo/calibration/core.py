"""Offline calibration math. Transforms T_A_B map B coordinates into A."""
from hashlib import sha256
from itertools import combinations
from pathlib import Path
import math
import json
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator
from scipy.spatial.transform import Rotation


class Board(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)
    columns: int = Field(strict=True, ge=3, le=20)
    rows: int = Field(strict=True, ge=3, le=20)
    square_mm: float = Field(gt=1, le=150)

    def points(self):
        p = np.zeros((self.columns*self.rows, 3), np.float32)
        p[:, :2] = np.mgrid[0:self.columns, 0:self.rows].T.reshape(-1, 2)*self.square_mm/1000
        return p


def homogeneous(r, t):
    m = np.eye(4); m[:3, :3] = r; m[:3, 3] = np.asarray(t).reshape(3)
    return m


def angle(a, b):
    return float(np.degrees(Rotation.from_matrix(a[:3, :3].T@b[:3, :3]).magnitude()))


def camera_matrix(info):
    k = np.array(info['k'], dtype=float).reshape(3, 3)
    d = np.asarray(info['d'], dtype=float)
    if info['distortion_model'] not in ('plumb_bob', 'rational_polynomial'):
        raise ValueError('当前仅支持 pinhole/plumb_bob/rational_polynomial，不支持鱼眼模型')
    if len(d) not in (4, 5, 8, 12, 14) or not np.isfinite(d).all() or not np.isfinite(k).all() or min(k[0,0], k[1,1])<=0:
        raise ValueError('CameraInfo 内参无效')
    if info['distortion_model']=='plumb_bob' and len(d)==8:
        if np.max(np.abs(d[5:]))>1e-12: raise ValueError('plumb_bob 的额外畸变项非零，需先核实模型')
        d = d[:5]
    return k, d


def detect(image, board, reverse=False):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim==3 else image
    if gray.dtype!=np.uint8: raise ValueError('棋盘检测需要 8 位原始彩色/灰度图')
    # Classic detector is fast on the robot; SB is the fallback for difficult views.
    size=(board.columns,board.rows)
    found,corners=cv2.findChessboardCorners(gray,size,cv2.CALIB_CB_ADAPTIVE_THRESH|cv2.CALIB_CB_NORMALIZE_IMAGE|cv2.CALIB_CB_FAST_CHECK)
    if found:
        corners=cv2.cornerSubPix(gray,corners,(5,5),(-1,-1),(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,40,.001))
    else:
        found,corners=cv2.findChessboardCornersSB(gray,size,cv2.CALIB_CB_NORMALIZE_IMAGE)
    quality={'found':bool(found),'blur_score':float(cv2.Laplacian(gray,cv2.CV_64F).var()),
             'width':int(gray.shape[1]),'height':int(gray.shape[0]),
             'expected_corner_count':board.columns*board.rows,'corner_count':0,'complete':False}
    if not found:return None,quality
    corners=np.asarray(corners,dtype=np.float32).reshape(-1,2)
    if reverse:corners=corners[::-1].copy()
    hull=cv2.convexHull(corners)
    quality.update(area_fraction=float(cv2.contourArea(hull)/(gray.size)),
                   center=(corners.mean(axis=0)/[gray.shape[1],gray.shape[0]]).tolist(),
                   corners=corners.tolist(),reverse=reverse,corner_count=len(corners),complete=len(corners)==board.columns*board.rows)
    return corners,quality


def pose(board, corners, k, d):
    ok,r,t=cv2.solvePnP(board.points(),np.asarray(corners,np.float32),k,d,flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:raise ValueError('PnP 未求得有效姿态')
    R=cv2.Rodrigues(r)[0];points=(R@board.points().T+t).T
    if np.any(points[:,2]<=0):raise ValueError('棋盘位于相机后方，PnP 方向错误')
    projected=cv2.projectPoints(board.points(),r,t,k,d)[0].reshape(-1,2)
    error=float(np.sqrt(np.mean(np.sum((projected-np.asarray(corners).reshape(-1,2))**2,axis=1))))
    return homogeneous(R,t),error


class RobotModel:
    """Full URDF FK including body and fixed flange joints; no live FK service."""
    def __init__(self, urdf, groups, joint_profile=None):
        self.path=Path(urdf);self.urdf_sha256=sha256(self.path.read_bytes()).hexdigest()
        root=ET.fromstring(self.path.read_bytes());self.joints={j.find('child').get('link'):j for j in root.findall('joint')}
        self.groups=groups;self.mapping={}
        for key,prefix in [('body','body'),('head','head'),('left','left'),('right','right')]:
            g=groups[key]
            for i,name in enumerate(g['joints']):self.mapping[f'{prefix}_{i+1}']=name
        self.base='base_link'
        self.joint_signs={};self.profile_id=None;self.sha256=self.urdf_sha256
        if joint_profile is not None:
            if joint_profile.get('urdf_sha256')!=self.urdf_sha256:
                raise ValueError('标定关节映射与 URDF 校验值不一致，拒绝加载')
            signs=joint_profile.get('joint_signs');ident=joint_profile.get('id')
            names={j.get('name') for j in self.joints.values() if j.get('type')!='fixed'}
            if (not isinstance(ident,str) or not ident or not isinstance(signs,dict) or not signs
                or any(k not in names or type(v) is not int or v not in (-1,1) for k,v in signs.items())):
                raise ValueError('标定关节映射必须包含有效版本和 URDF 关节的 ±1 符号')
            self.profile_id=ident;self.joint_signs=dict(signs)
            self.sha256=sha256(json.dumps({'urdf_sha256':self.urdf_sha256,'groups':groups,
                'profile_id':ident,'joint_signs':self.joint_signs},sort_keys=True,separators=(',',':')).encode()).hexdigest()

    def metadata(self):
        return {'urdf_sha256':self.urdf_sha256,'model_sha256':self.sha256,
                'profile_id':self.profile_id,'joint_signs':dict(self.joint_signs),
                'convention':'q_urdf = joint_sign * q_feedback_rad; unlisted joints use +1',
                'scope':'calibration_fk_only'}

    def fk(self, positions, mount):
        q={self.mapping.get(k,k):float(v) for k,v in positions.items()}
        child=self.groups[mount]['ee_frame'];chain=[];seen=set()
        while child!=self.base:
            if child in seen or child not in self.joints:raise ValueError('URDF 链不完整或包含环')
            seen.add(child);j=self.joints[child];chain.append(j);child=j.find('parent').get('link')
        T=np.eye(4);required=[]
        for j in reversed(chain):
            origin=j.find('origin');rpy=np.fromstring(origin.get('rpy','0 0 0') if origin is not None else '0 0 0',sep=' ')
            xyz=np.fromstring(origin.get('xyz','0 0 0') if origin is not None else '0 0 0',sep=' ')
            T=T@homogeneous(Rotation.from_euler('xyz',rpy).as_matrix(),xyz)
            typ=j.get('type');name=j.get('name')
            if typ=='fixed':continue
            if j.find('mimic') is not None:raise ValueError('本采集器不支持 mimic 关节')
            if name not in q or not math.isfinite(q[name]):raise ValueError('缺少有效反馈关节 '+name)
            value=q[name]*self.joint_signs.get(name,1);required.append(name)
            limits=j.find('limit')
            if typ!='continuous' and limits is not None and not float(limits.get('lower','-inf'))-.005<=value<=float(limits.get('upper','inf'))+.005:
                raise ValueError('用于标定的关节反馈超出模型限位：'+name)
            axis_node=j.find('axis');axis=np.fromstring(axis_node.get('xyz','1 0 0') if axis_node is not None else '1 0 0',sep=' ')
            axis=axis/np.linalg.norm(axis)
            if typ in ('revolute','continuous'):T=T@homogeneous(Rotation.from_rotvec(axis*value).as_matrix(),[0,0,0])
            elif typ=='prismatic':T=T@homogeneous(np.eye(3),axis*value)
            else:raise ValueError('不支持的关节类型 '+typ)
        return T,required


def stationary_joint_sample(history, image_stamp, *, max_skew=.08):
    if not history:raise ValueError('没有实际关节反馈，不能采集手眼样本')
    nearest=min(history,key=lambda x:abs(x['stamp']-image_stamp))
    skew=abs(nearest['stamp']-image_stamp)
    if skew>max_skew:raise ValueError(f'图像与关节时间差 {skew*1000:.1f} ms，要求 ≤{max_skew*1000:g} ms')
    window=[x for x in history if image_stamp-.45<=x['stamp']<=image_stamp+.05]
    if len(window)<5 or window[-1]['stamp']-window[0]['stamp']<.35:
        raise ValueError('静止反馈窗口不足，请停稳至少 0.5 秒后重试')
    names=sorted(nearest['positions'])
    if not names or any(set(x['positions'])!=set(names) for x in window):
        raise ValueError('静止反馈窗口内关节列表缺失或变化，请等待完整反馈后重试')
    values=np.array([[x['positions'][name] for name in names] for x in window])
    if not np.isfinite(values).all():raise ValueError('关节反馈包含非有限数值')
    jitter=float(np.degrees(np.max(np.ptp(values,axis=0))))
    if jitter>.05:raise ValueError(f'机器人尚未停稳：0.4 秒窗口关节变化 {jitter:.3f}°，要求 ≤0.05°')
    return nearest,{'joint_image_skew_ms':skew*1000,'stationary_jitter_deg':jitter,
                    'window_seconds':window[-1]['stamp']-window[0]['stamp']}


def split_samples(samples, minimum=12):
    training=[s for s in samples if s['role']=='train']
    validation=[s for s in samples if s['role']=='validation']
    if len(training)<minimum or len(validation)<3:
        raise ValueError(f'需要至少 {minimum} 个训练样本和 3 个独立验证样本；当前 {len(training)} / {len(validation)}')
    return training,validation


def coverage(samples, size):
    centers=[];areas=[];all_points=[]
    for s in samples:
        points=np.array(s['corners'],np.float32)
        centers.append(points.mean(axis=0)/size);areas.append(cv2.contourArea(cv2.convexHull(points))/np.prod(size));all_points.extend(points)
    span=np.ptp(np.array(centers),axis=0);ratio=max(areas)/max(min(areas),1e-8)
    return {'center_span_x':float(span[0]),'center_span_y':float(span[1]),'size_ratio':float(ratio),
            'image_coverage':float(cv2.contourArea(cv2.convexHull(np.array(all_points,np.float32)))/np.prod(size)),
            'sufficient':bool(min(span)>.22 and ratio>1.5)}


def reprojection(board, samples, k, d):
    values=[]
    for s in samples:
        T,e=pose(board,s['corners'],k,d)
        values.append({'id':s['id'],'error_px':e,'tilt_deg':float(np.degrees(np.arccos(np.clip(abs(T[2,2]),0,1))))})
    return {'median_px':float(np.median([v['error_px'] for v in values])),
            'max_px':float(max(v['error_px'] for v in values)),'per_view':values}


def solve_intrinsics(board, samples, info, estimate=True):
    train,validation=split_samples(samples)
    k0,d0=camera_matrix(info);size=(info['width'],info['height']);cov=coverage(train,np.array(size))
    k,d=k0,d0;rms=None
    if estimate:
        if not cov['sufficient']:raise ValueError('内参样本覆盖不足：需在画面左右/上下移动棋盘，并改变距离，使中心跨度 >22%、面积比 >1.5')
        rms,k,d,_,_=cv2.calibrateCamera([board.points() for _ in train],
            [np.asarray(s['corners'],np.float32) for s in train],size,None,None)
        d=d.ravel()
    a=reprojection(board,train,k,d);b=reprojection(board,validation,k,d)
    baseline=reprojection(board,validation,k0,d0)
    plausible=bool(np.isfinite(k).all() and np.isfinite(d).all()
        and .1*size[0]<k[0,0]<5*size[0] and .1*size[1]<k[1,1]<5*size[1]
        and -.1*size[0]<k[0,2]<1.1*size[0] and -.1*size[1]<k[1,2]<1.1*size[1])
    tilt_span=float(np.ptp([v['tilt_deg'] for v in a['per_view']]))
    # Check radial monotonicity over the image radius for the fitted 5-term model.
    radial=True
    if len(d)==5:
        radius=np.linalg.norm([(max(k[0,2],size[0]-k[0,2]))/k[0,0],max(k[1,2],size[1]-k[1,2])/k[1,1]])
        r=np.linspace(0,radius,100)
        radial=bool(np.min(1+3*d[0]*r*r+5*d[1]*r**4+7*d[4]*r**6)>0)
    passed=bool(plausible and radial and cov['sufficient'] and tilt_span>=12
                and a['median_px']<=.5 and a['max_px']<=1.0 and b['median_px']<=.5 and b['max_px']<=1.0)
    return {'kind':'intrinsics_fit' if estimate else 'intrinsics_validation','status':'candidate_pass' if passed else 'needs_review',
            'K':k.tolist(),'D':d.tolist(),'R':np.eye(3).tolist(),'P':np.c_[k,np.zeros(3)].tolist(),
            'width':size[0],'height':size[1],'distortion_model':'plumb_bob' if len(d)==5 else info['distortion_model'],
            'training_rms_px':None if rms is None else float(rms),'training':a,'validation':b,
            'factory_on_validation':baseline,'coverage':cov,'tilt_span_deg':tilt_span,
            'plausible_intrinsics':plausible,'radial_monotonic':radial,
            'criteria':'训练/独立验证中位数≤0.5px、最大≤1px，覆盖/倾角充分，数值合理；项目初筛，不是任务空间精度认证'}


def motion_diversity(samples):
    transforms=[np.array(s['B_T_G']) for s in samples];vectors=[];max_angle=0.
    for a,b in combinations(transforms,2):
        v=Rotation.from_matrix(a[:3,:3].T@b[:3,:3]).as_rotvec();vectors.append(v)
        max_angle=max(max_angle,float(np.linalg.norm(v)))
    singular=np.linalg.svd(np.array(vectors),compute_uv=False) if vectors else np.zeros(3)
    singular=np.pad(singular,(0,max(0,3-len(singular))))/np.sqrt(max(1,len(vectors)))
    return {'rotation_span_deg':float(np.degrees(max_angle)),
            'rotation_singular_values_deg':np.degrees(singular).tolist(),
            'sufficient':bool(max_angle>=np.radians(20) and singular[1]>=np.radians(4))}


def mean_transform(transforms):
    return homogeneous(Rotation.from_matrix(np.array(transforms)[:,:3,:3]).mean().as_matrix(),
                       np.mean(np.array(transforms)[:,:3,3],axis=0))


def solve_handeye(board, samples, info, method='park'):
    train,validation=split_samples(samples);diversity=motion_diversity(train)
    if not diversity['sufficient']:raise ValueError('手眼旋转激励不足：至少跨 20°，且需要两个不同旋转轴；请补采改变朝向的姿态')
    k,d=camera_matrix(info)
    def observations(group):
        result=[]
        for s in group:
            T,e=pose(board,s['corners'],k,d)
            if e>1:raise ValueError(f'样本 {s["id"][:8]} 重投影误差 {e:.3f}px >1px，请检查角点/内参/棋盘规格')
            result.append(T)
        return result
    visual=observations(train);held=observations(validation);robot=[np.array(s['B_T_G']) for s in train]
    algorithms={'park':cv2.CALIB_HAND_EYE_PARK,'tsai':cv2.CALIB_HAND_EYE_TSAI,'horaud':cv2.CALIB_HAND_EYE_HORAUD}
    if method not in algorithms:raise ValueError('未知手眼算法')
    R,t=cv2.calibrateHandEye([T[:3,:3] for T in robot],[T[:3,3] for T in robot],
                            [T[:3,:3] for T in visual],[T[:3,3] for T in visual],method=algorithms[method])
    if not np.isfinite(R).all() or not np.isfinite(t).all() or abs(np.linalg.det(R)-1)>.001:
        raise ValueError('手眼求解退化，未生成有效刚体变换')
    X=homogeneous(R,t)
    if np.linalg.norm(t)>1:raise ValueError('相机安装平移超过 1m，检查长度单位、角点原点和 FK 参考系')
    estimates=[G@X@C for G,C in zip(robot,visual)];Y=mean_transform(estimates)
    def residual(group,visual):
        items=[]
        for s,C in zip(group,visual):
            y=np.array(s['B_T_G'])@X@C
            items.append({'id':s['id'],'position_mm':float(np.linalg.norm(y[:3,3]-Y[:3,3])*1000),'rotation_deg':angle(y,Y)})
        return {'max_position_mm':max(x['position_mm'] for x in items),'max_rotation_deg':max(x['rotation_deg'] for x in items),
                'rms_position_mm':float(np.sqrt(np.mean([x['position_mm']**2 for x in items]))),'per_view':items}
    a=residual(train,visual);b=residual(validation,held)
    passed=all(g['max_position_mm']<=5 and g['max_rotation_deg']<=1 for g in (a,b))
    from .handeye_quality import evaluate
    evaluation=evaluate(board,train,validation,visual,held,k,d,X,Y,method)
    passed=passed and not evaluation['review_required']
    return {'kind':'handeye','method':method,'status':'candidate_pass' if passed else 'needs_review',
            'quality_evaluation':evaluation,
            'G_T_C':X.tolist(),'B_T_board_training_mean':Y.tolist(),
            'translation_m':t.ravel().tolist(),'quaternion_xyzw':Rotation.from_matrix(R).as_quat().tolist(),
            'training':a,'validation':b,'diversity':diversity,
            'point_convention':'p_G = G_T_C @ p_C','translation_unit':'m',
            'criteria':'训练和独立验证的固定板位置最大分散≤5mm、旋转≤1°；算法对比/训练子集差异≤10mm、2°且无退化；需再用独立实物做任务空间验证'}


def depth_plane(depth, info, scale_m, roi, expected_mm=None):
    if not np.isfinite(scale_m) or not 1e-6<=scale_m<=.01:raise ValueError('深度尺度必须为每原始单位对应的米数，范围 1e-6～0.01')
    h,w=depth.shape;x0,y0,x1,y1=roi
    if not 0<=x0<x1<=1 or not 0<=y0<y1<=1:raise ValueError('ROI 必须为 0～1 之间的有效范围')
    yy,xx=np.mgrid[int(y0*h):int(y1*h),int(x0*w):int(x1*w)]
    z=depth[yy,xx].astype(float)*scale_m;valid=np.isfinite(z)&(z>.03)&(z<10)
    ratio=float(valid.mean())
    if valid.sum()<100:raise ValueError('ROI 有效深度不足 100 像素')
    k,d=camera_matrix(info);pixels=np.c_[xx[valid],yy[valid]].astype(np.float32)
    norm=cv2.undistortPoints(pixels.reshape(-1,1,2),k,d).reshape(-1,2)
    points=np.c_[norm*z[valid,None],z[valid]]
    # Robust first-pass trimming rejects clutter while reporting retained fraction.
    median=float(np.median(points[:,2]));keep=abs(points[:,2]-median)<max(.005,.03*median)
    subset=points[keep][::max(1,int(keep.sum()/10000))]
    if len(subset)<100:raise ValueError('ROI 不含足够一致的平面点，请对准平整目标')
    center=subset.mean(axis=0);_,_,vh=np.linalg.svd(subset-center,full_matrices=False);normal=vh[-1]
    if normal[2]<0:normal=-normal
    distances=(subset-center)@normal;tilt=float(np.degrees(np.arccos(np.clip(normal[2],-1,1))))
    return {'valid_fraction':ratio,'plane_retained_fraction':float(keep.mean()),'median_z_mm':median*1000,
            'depth_std_mm':float(np.std(points[keep,2])*1000),'plane_rms_mm':float(np.sqrt(np.mean(distances**2))*1000),
            'plane_tilt_deg':tilt,'expected_z_mm':expected_mm,
            'bias_mm':None if expected_mm is None else median*1000-expected_mm,
            'reference_valid':bool(tilt<5 and ratio>.9 and keep.mean()>.9),
            'note':'距离输入是相机光学轴方向 Z、从深度光心量起；该结果验证平面/尺度，不会重写立体或深度参数'}
