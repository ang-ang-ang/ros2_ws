from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parent))
from wrist_camera_processes import owners


def process(root,pid,parent,args,state='S'):
    p=root/str(pid);p.mkdir()
    (p/'cmdline').write_bytes(b'\0'.join(a.encode() for a in args)+b'\0')
    (p/'stat').write_text(f'{pid} (camera name) {state} {parent} 0 0')


def test_recognizes_foreign_namespace_and_serial_prefix(tmp_path):
    process(tmp_path,1,0,['python3','ros2','launch','realsense2_camera','rs_launch.py','camera_name:=right_wrist','serial_no:=_260322274065'])
    assert owners('260322274065',tmp_path)==[{'pid':1,'camera_name':'right_wrist'}]
    assert not owners('260322276369',tmp_path)


def test_canonical_launch_and_child_count_as_one_owner(tmp_path):
    process(tmp_path,1,0,['ros2','launch','realsense2_camera','rs_launch.py','camera_name:=d405_260322274065',"serial_no:='260322274065'"])
    process(tmp_path,2,1,['/opt/realsense2_camera_node','__node:=d405_260322274065'])
    assert owners('260322274065',tmp_path)==[{'pid':1,'camera_name':'d405_260322274065'}]


def test_duplicate_launches_detected_zombies_ignored(tmp_path):
    for pid in (1,2,3):
        process(tmp_path,pid,0,['ros2','launch','realsense2_camera','rs_launch.py','camera_name:=left_wrist','serial_no:=260322276369'],state='Z' if pid==3 else 'S')
    assert [x['pid'] for x in owners('260322276369',tmp_path)]==[1,2]


def test_orphan_node_detected_from_params(tmp_path):
    params=tmp_path/'params.yaml';params.write_text("/**:\n  ros__parameters:\n    serial_no: '260322276369'\n")
    process(tmp_path,5,1,['/opt/realsense2_camera_node','__node:=left_wrist','--params-file',str(params)])
    assert owners('260322276369',tmp_path)==[{'pid':5,'camera_name':'left_wrist'}]
