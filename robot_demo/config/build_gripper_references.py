"""Extract auditable surface references; this does not define or calibrate a TCP."""
from pathlib import Path
import hashlib,json,struct,xml.etree.ElementTree as ET
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[2]
GEOMETRY=ROOT/'huaqin_20260924/urdf/huaqin_20260924.urdf'
RUNTIME=ROOT/'robot_demo/models/f1.urdf'

def transform(j):
    o=j.find('origin');T=np.eye(4);T[:3,:3]=Rotation.from_euler('xyz',np.fromstring(o.get('rpy','0 0 0'),sep=' ')).as_matrix();T[:3,3]=np.fromstring(o.get('xyz','0 0 0'),sep=' ');return T

def build():
    tree=ET.parse(GEOMETRY).getroot();actual=ET.parse(RUNTIME).getroot();profiles={}
    for key,side in [('l','L'),('r','R')]:
        flange=f'AR10-10_08{side}-W4C1C15_flan_link';fj=next(j for j in tree.findall('joint') if j.find('child').get('link')==flange)
        F=transform(fj);points={};meshes=[]
        for finger in 'DU':
            link=f'{side}_{finger}_Claw_Link';j=next(j for j in tree.findall('joint') if j.find('child').get('link')==link)
            runtime=next(jj for jj in actual.findall('joint') if jj.get('name')==j.get('name'))
            assert j.get('type')==runtime.get('type')=='fixed' and np.allclose(transform(j),transform(runtime),atol=1e-9)
            assert j.find('parent').get('link')==fj.find('parent').get('link')
            visual=tree.find(f"link[@name='{link}']/visual");mesh=visual.find('geometry/mesh');path=GEOMETRY.parent/mesh.get('filename');raw=path.read_bytes();n=struct.unpack_from('<I',raw,80)[0]
            assert len(raw)==84+n*50
            dtype=np.dtype([('normal','<f4',(3,)),('v','<f4',(3,3)),('attr','<u2')]);tri=np.frombuffer(raw,dtype=dtype,count=n,offset=84)['v'].astype(float)
            scale=np.fromstring(mesh.get('scale','1 1 1'),sep=' ');V=transform(visual);M=np.linalg.inv(F)@transform(j)@V;tri=(tri*scale)@M[:3,:3].T+M[:3,3]
            end=float(tri[:,:,2].max());faces=tri[np.min(tri[:,:,2],axis=1)>end-1e-6];areas=np.linalg.norm(np.cross(faces[:,1]-faces[:,0],faces[:,2]-faces[:,0]),axis=1)/2
            centers=faces.mean(1);centroid=np.average(centers,axis=0,weights=areas);i=int(np.argmin(np.linalg.norm(centers-centroid,axis=1)));chosen=centers[i]
            points['finger_'+finger.lower()]={'label':f'夹指 {finger} 远端表面参考点（模型）','offset_mm':(chosen*1000).tolist(),'surface_point':True,'virtual':False,'link':link,
                'mesh_sha256':hashlib.sha256(raw).hexdigest(),'triangle_vertices_flange_mm':(faces[i]*1000).tolist(),'method':'centroid_of_end_face_triangle_nearest_area_centroid'}
            vertices=tri.reshape(-1,3)*1000
            meshes.append({'label':finger,'xz_outline_mm':cv2.convexHull(vertices[:,[0,2]].astype(np.float32)).reshape(-1,2).tolist(),'yz_outline_mm':cv2.convexHull(vertices[:,[1,2]].astype(np.float32)).reshape(-1,2).tolist()})
        mid=(np.asarray(points['finger_d']['offset_mm'])+points['finger_u']['offset_mm'])/2
        points['midpoint']={'label':'两表面参考点中点（虚拟，非深度表面）','offset_mm':mid.tolist(),'surface_point':False,'virtual':True}
        profiles[key]={'flange_frame':flange,'points':points,'outlines':meshes}
    result={'id':'f1_gripper_surface_refs_v1','urdf_sha256':hashlib.sha256(RUNTIME.read_bytes()).hexdigest(),'source_geometry_urdf':str(GEOMETRY.relative_to(ROOT)),
        'source_geometry_urdf_sha256':hashlib.sha256(GEOMETRY.read_bytes()).hexdigest(),'unit':'mm','calibrated_tcp':False,
        'warning':'夹指在 URDF 中是 fixed；参考点不随实际开口更新。模型点未经实物标定；虚拟中点不可直接取深度。','profiles':profiles}
    (ROOT/'robot_demo/config/gripper_references.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print({p:{k:v['offset_mm'] for k,v in d['points'].items()} for p,d in profiles.items()})

if __name__=='__main__':build()
