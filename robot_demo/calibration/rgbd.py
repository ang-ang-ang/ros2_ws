"""Lossless paired evidence for later RGB/depth calibration cross-checks."""
import copy
import time

import cv2
import numpy as np

from .sources import validate_frame


def collect_pair(source,camera,color,board,max_skew_ms):
    validate_frame(color)
    depth=source.paired_depth(camera,color,board,max_skew_ms)
    validate_frame(depth)
    skew_ms=abs(depth.stamp-color.stamp)*1000
    if skew_ms>max_skew_ms+1e-3:
        raise ValueError(f'RGB—深度时间差 {skew_ms:.1f} ms，要求 ≤{max_skew_ms:g} ms；未保存本次样本')
    expected={'16UC1':np.dtype('uint16'),'32FC1':np.dtype('float32')}
    if depth.encoding not in expected or depth.image.ndim!=2 or depth.image.dtype!=expected[depth.encoding]:
        raise ValueError('配对深度必须为原始 16UC1 / uint16 或 32FC1 / float32 单通道数据')
    warnings=[]
    if depth.encoding=='32FC1':scale={'value':1.,'source':'ROS 32FC1: optical-axis depth in metres'}
    else:scale=copy.deepcopy(getattr(source,'depth_scales',{}).get(camera,{}))
    value=scale.get('value')
    if value is None or not np.isfinite(value) or not 1e-6<=value<=1:
        value=None;warnings.append('缺少经读取的深度尺度；原始值已保存，换算距离前须核对单位')
    registration=source.depth_registration(camera,color,depth)
    transform=registration.get('T_color_depth')
    if transform is not None:
        T=np.asarray(transform,dtype=float)
        if (T.shape!=(4,4) or not np.isfinite(T).all() or not np.allclose(T[3],[0,0,0,1])
            or not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-5)
            or not np.isclose(np.linalg.det(T[:3,:3]),1,atol=1e-5)):
            raise ValueError('深度到彩色的内部变换不是有效刚体变换')
        if registration.get('profile_size') and any(
            [f.info['width'],f.info['height']]!=registration['profile_size'] for f in (color,depth)):
            transform=None;warnings.append('SDK 内部外参对应的分辨率与当前图像不一致')
    if transform is None:warnings.append('缺少深度→彩色内部外参；不能直接用彩色角点像素索引原始深度图')
    valid_fraction=float(np.mean(np.isfinite(depth.image)&(depth.image>0)))
    if valid_fraction==0:warnings.append('本帧没有有效深度；原始无效值仍完整保留')

    def evidence(frame):
        return {'stamp':frame.stamp,'sequence':frame.sequence,'topic':frame.topic,'frame_id':frame.frame_id,
                'encoding':frame.encoding,'dtype':str(frame.image.dtype),
                'width':frame.image.shape[1],'height':frame.image.shape[0],
                'camera_info_stamp':frame.info_stamp,'camera_info':copy.deepcopy(frame.info),
                'received_age_ms':round((time.monotonic()-frame.received)*1000,3)}

    metadata={'schema_version':1,'status':'paired','backend':source.backend,
              'pairing':{'method':'nearest_acquisition_stamp','skew_ms':skew_ms,'max_skew_ms':max_skew_ms,
                         'hardware_synchronized':False,'timestamp_source':'image header acquisition stamp'},
              'color':evidence(color),'depth':evidence(depth),
              'registration':{'T_color_depth':transform,'source':registration.get('source'),
                              'from_frame':depth.frame_id,'to_frame':color.frame_id,
                              'point_convention':'p_color = T_color_depth @ p_depth','translation_unit':'m'},
              'cross_validation_ready':value is not None and transform is not None and valid_fraction>0,'warnings':warnings}
    metadata['depth'].update(scale_m_per_unit=value,scale_source=scale.get('source'),
                             geometry='rectified' if 'image_rect' in depth.topic else 'raw',
                             quantity='optical_axis_z',aligned_to_color=False,
                             invalid_values='0' if depth.encoding=='16UC1' else 'nonfinite or <=0',
                             valid_fraction=valid_fraction)
    return depth,metadata


def preview(image):
    """Display only: original zeros, NaNs, infinities and values remain on disk."""
    valid=np.isfinite(image)&(image>0)
    scaled=np.zeros(image.shape,np.uint8)
    if valid.any():
        lo,hi=np.percentile(image[valid],[2,98]);hi=max(float(hi),float(lo)+1e-6)
        scaled[valid]=np.clip((image[valid].astype(float)-lo)/(hi-lo)*255,0,255).astype(np.uint8)
    result=cv2.applyColorMap(scaled,cv2.COLORMAP_TURBO);result[~valid]=0
    return result


EXPORT_README="""RGB-D paired calibration evidence (schema 1)
session.json retains original sample names; rgbd_manifest.json gives ZIP paths.
images/: original colour PNGs. depth/: lossless uint16 PNG or float32 NPY,
plus per-pair JSON metadata. Load PNG with cv2.IMREAD_UNCHANGED and NPY with
numpy.load(..., allow_pickle=False). Never read depth from a preview JPEG.
Z_m = raw_depth * scale_m_per_unit; if scale is null, confirm device units first.
Depth is optical-axis Z, not Euclidean distance. Invalid values are preserved.
The depth and RGB pixels are in DIFFERENT optical frames and resolutions.
Use the stored depth CameraInfo and its raw/rectified geometry, then apply
p_color = T_color_depth @ p_depth before projection into RGB with its CameraInfo.
For rectified depth use R/P from CameraInfo and account for rectification when
transforming back to the original depth optical frame. Do not assume identity R.
Pairing is nearest acquisition timestamps within the recorded limit, not a
hardware synchronization guarantee. Keep the robot/board stationary when sampling.
Use the fitted colour intrinsics if assessing a new fit. For base-frame comparison,
compose the hand-eye G_T_C with the matching sample B_T_G. Depth has its own stamp;
only a colour-matched robot pose is saved, so moving-scene precision is not implied.
Report pixel error, depth/board plane residual and independent physical measurements
separately. These files do not establish absolute physical accuracy by themselves.
Historical RGB-only sessions are preserved; missing depth cannot be reconstructed.
MOCK images and parameters are simulations and must not be used on hardware.
"""
