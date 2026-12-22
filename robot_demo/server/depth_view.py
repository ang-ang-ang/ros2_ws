"""RGB-D projection and display helpers. Display filling never changes measurements."""
from functools import lru_cache

import cv2
import numpy as np

from robot_demo.calibration.core import camera_matrix


@lru_cache(maxsize=4)
def depth_rays(width,height,intrinsics,distortion):
    """Calibration-dependent rays, reusable for every frame of the same stream."""
    v,u=np.indices((height,width),dtype=np.float32)
    k=np.asarray(intrinsics).reshape(3,3);d=np.asarray(distortion)
    rays=cv2.undistortPoints(np.stack((u,v),axis=-1).reshape(-1,1,2),k,d).reshape(height,width,2)
    rays.setflags(write=False)
    return rays


def project_optical(xyz,k,d):
    """OpenCV pinhole distortion without allocating its unused per-point Jacobian."""
    if len(d)>8:
        return cv2.projectPoints(xyz,np.zeros(3),np.zeros(3),k,d)[0].reshape(-1,2)
    x,y=(xyz[:,:2]/xyz[:,2,None]).T
    c=np.zeros(8);c[:len(d)]=d;k1,k2,p1,p2,k3,k4,k5,k6=c
    r2=x*x+y*y;r4=r2*r2;r6=r4*r2
    with np.errstate(divide='ignore',invalid='ignore',over='ignore'):
        radial=(1+k1*r2+k2*r4+k3*r6)/(1+k4*r2+k5*r4+k6*r6)
        xd=x*radial+2*p1*x*y+p2*(r2+2*x*x)
        yd=y*radial+p1*(r2+2*y*y)+2*p2*x*y
        return np.column_stack((k[0,0]*xd+k[0,2],k[1,1]*yd+k[1,2]))


def align_depth(depth_m,depth_info,color_info,color_T_depth):
    """Distorted RGB projection with a nearest-Z buffer; holes remain invalid."""
    kd,dd=camera_matrix(depth_info);kc,dc=camera_matrix(color_info)
    if depth_m.shape!=(depth_info['height'],depth_info['width']):raise ValueError('深度尺寸与内参不一致')
    mask=np.isfinite(depth_m)&(depth_m>.05)&(depth_m<8)
    w,h=color_info['width'],color_info['height'];out=np.full(h*w,np.inf,np.float32)
    if np.any(mask):
        rays=depth_rays(depth_info['width'],depth_info['height'],tuple(kd.ravel()),tuple(dd))[mask]
        z=depth_m[mask];xyz=np.column_stack((rays,np.ones(len(z))))*z[:,None]
        T=np.asarray(color_T_depth);xyz=xyz@T[:3,:3].T+T[:3,3];xyz=xyz[xyz[:,2]>.05]
        if len(xyz):
            uv=project_optical(xyz,kc,dc)
            good=np.isfinite(uv).all(axis=1)&(uv[:,0]>=-.5)&(uv[:,0]<=w-.5)&(uv[:,1]>=-.5)&(uv[:,1]<=h-.5)
            pixels=np.rint(uv[good]).astype(np.int32)
            inside=(pixels[:,0]>=0)&(pixels[:,0]<w)&(pixels[:,1]>=0)&(pixels[:,1]<h)
            np.minimum.at(out,pixels[inside,1]*w+pixels[inside,0],xyz[good,2][inside])
    out[~np.isfinite(out)]=0
    return out.reshape(h,w)


def fill_display_holes(depth,passes=2):
    """Only small, locally consistent holes. Never modify the original array."""
    result=np.where(np.isfinite(depth)&(depth>0),depth,0).astype(np.float32,copy=True)
    kernel=np.ones((3,3),np.uint8)
    for _ in range(passes):
        valid=result>0;count=cv2.boxFilter(valid.astype(np.float32),-1,(3,3),normalize=False,borderType=cv2.BORDER_CONSTANT)
        total=cv2.boxFilter(result,-1,(3,3),normalize=False,borderType=cv2.BORDER_CONSTANT)
        high=cv2.dilate(result,kernel,borderType=cv2.BORDER_CONSTANT,borderValue=0)
        low=cv2.erode(np.where(valid,result,np.inf),kernel,borderType=cv2.BORDER_CONSTANT,borderValue=float('inf'))
        mean=total/np.maximum(count,1)
        holes=(~valid)&(count>=3)&np.isfinite(low)&((high-low)<=np.maximum(.01,.01*mean))
        result[holes]=mean[holes]
    return result


def colorize_depth(depth,range_mode='3'):
    valid=np.isfinite(depth)&(depth>0)
    if range_mode=='auto' and np.any(valid):
        lo,hi=np.percentile(depth[valid][::8],[2,98])
        lo=max(0.,float(np.floor(lo*10)/10));hi=max(lo+.2,float(np.ceil(hi*10)/10))
    else:lo,hi=0.,3. if range_mode=='auto' else float(range_mode)
    normalized=np.uint8(np.clip((np.where(valid,depth,lo)-lo)/(hi-lo),0,1)*255)
    visual=cv2.applyColorMap(normalized,cv2.COLORMAP_TURBO);visual[~valid]=0
    return visual,[round(lo,3),round(hi,3)]
