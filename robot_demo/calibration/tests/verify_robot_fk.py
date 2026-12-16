"""Read-only comparison of saved image-aligned FK against the vendor CalcFk service.

Run on the robot with ROS sourced, passing the directory containing pose_*.json.
Creates only a CalcFk client. Does not instantiate any control classes.
"""
import argparse
import json
from pathlib import Path

import numpy as np
import rclpy
from rosidl_runtime_py.utilities import get_service
from scipy.spatial.transform import Rotation


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('directory',type=Path)
    args=parser.parse_args()
    rclpy.init()
    node=rclpy.create_node('calibration_fk_readonly_comparison')
    typ=get_service('inex_ros2_interface/srv/CalcFk')
    client=node.create_client(typ,'/inex/calc_fk')
    report={}
    try:
        if not client.wait_for_service(timeout_sec=5):raise RuntimeError('CalcFk unavailable')
        for mount,part,dof in [('head',3,3),('left',1,7),('right',2,7)]:
            saved=json.loads((args.directory/f'pose_{mount}.json').read_text())
            req=typ.Request();req.part=part;req.use_measured=False;req.frame_mode=0
            req.joints=[saved['positions_rad'][f'{mount}_{i+1}'] for i in range(dof)]
            future=client.call_async(req)
            rclpy.spin_until_future_complete(node,future,timeout_sec=5)
            if not future.done():raise RuntimeError('CalcFk timed out')
            res=future.result()
            if res.code!=0:raise RuntimeError(str(res))
            pose=res.pose
            ref=np.eye(4);ref[:3,3]=pose[:3]
            ref[:3,:3]=Rotation.from_quat([pose[4],pose[5],pose[6],pose[3]]).as_matrix()
            actual=np.array(saved['B_T_G'])
            mm=float(np.linalg.norm(actual[:3,3]-ref[:3,3])*1000)
            deg=float(np.degrees(Rotation.from_matrix(actual[:3,:3].T@ref[:3,:3]).magnitude()))
            report[mount]={'position_error_mm':mm,'rotation_error_deg':deg,
                           'vendor_pose_xyz_qw_qx_qy_qz':list(pose),'passed':mm<.2 and deg<.05,
                           'note':'Vendor whole-base FK uses live upstream body; image-aligned offline FK uses saved full feedback.'}
        print(json.dumps(report,ensure_ascii=False,indent=2))
        if not all(x['passed'] for x in report.values()):raise SystemExit(1)
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
