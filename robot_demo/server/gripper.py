"""Model surface references in flange coordinates, separate from control TCP."""
import copy
import json
from pathlib import Path

import cv2
import numpy as np

from robot_demo.calibration.core import camera_matrix


class GripperReferences:
    def __init__(self,model):
        self.model=model
        self.config=json.loads((Path(__file__).resolve().parent.parent/'config/gripper_references.json').read_text())
        if self.config['urdf_sha256']!=model.urdf_sha256:raise ValueError('夹爪表面参考模型与当前 URDF 不匹配')

    def reference(self,part,key,custom_offset_mm=None):
        if part not in ('l','r'):raise ValueError('夹爪参考仅支持左右臂')
        if key=='custom':
            offset=np.asarray(custom_offset_mm,dtype=float)
            if offset.shape!=(3,) or not np.isfinite(offset).all() or np.max(np.abs(offset))>500:
                raise ValueError('自定义参考偏移必须是法兰局部 ±500 mm 内的 XYZ')
            return {'label':'自定义实物标记点（需实测偏移）','offset_mm':offset.tolist(),'surface_point':True,'virtual':False,'source':'operator_supplied_not_calibrated'}
        try:return copy.deepcopy(self.config['profiles'][part]['points'][key])
        except KeyError:raise ValueError('未知夹爪参考点') from None

    def at(self,positions,part,custom_offset_mm=None):
        mount={'l':'left','r':'right'}[part];T,_=self.model.fk(positions,mount)
        points=copy.deepcopy(self.config['profiles'][part]['points'])
        if custom_offset_mm is not None:points['custom']=self.reference(part,'custom',custom_offset_mm)
        for key,point in points.items():
            point['key']=key;point['base_xyz_mm']=(T[:3,3]*1000+T[:3,:3]@np.asarray(point['offset_mm'])).tolist()
        return {'part':part,'frame_id':'base_link','flange_frame':self.model.groups[mount]['ee_frame'],
                'flange_T':T.tolist(),'points':points,'model_reference_id':self.config['id'],
                'calibrated_tcp':False,'opening_compensated':False,'warning':self.config['warning']}

    def project(self,positions,B_T_C,info,aligned):
        C_T_B=np.linalg.inv(B_T_C);k,d=camera_matrix(info);result={}
        for part in ('l','r'):
            refs=self.at(positions,part)
            for p in refs['points'].values():
                xyz=(C_T_B@np.r_[np.asarray(p['base_xyz_mm'])/1000,1])[:3]
                p['camera_xyz_m']=xyz.tolist();p['in_image']=False;p['pixel']=None
                if xyz[2]>.05:
                    uv=cv2.projectPoints(xyz.reshape(1,3),np.zeros(3),np.zeros(3),k,d)[0].reshape(2)
                    p['pixel']=uv.tolist();u,v=np.rint(uv).astype(int)
                    p['in_image']=bool(0<=u<info['width'] and 0<=v<info['height'])
                    if p['in_image']:
                        z=float(aligned[v,u]);p['projected_depth_difference_mm']=(z-xyz[2])*1000 if z>0 else None
            result[part]=refs
        return result
