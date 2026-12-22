"""Read-only ownership check before opening a D405; no ROS or SDK required."""
import argparse
import json
from pathlib import Path
import re


def owners(serial, proc_root=Path('/proc')):
    processes={}
    for p in proc_root.iterdir():
        if not p.name.isdigit():continue
        try:
            args=[v.decode(errors='replace') for v in (p/'cmdline').read_bytes().split(b'\0') if v]
            fields=(p/'stat').read_text().rsplit(')',1)[1].split()
            if fields[0]=='Z':continue
            processes[int(p.name)]={'pid':int(p.name),'parent':int(fields[1]),'args':args}
        except (OSError,ValueError,IndexError):continue
    found=[]
    for pid,item in processes.items():
        args=item['args'];launch='launch' in args and 'realsense2_camera' in args
        node=bool(args and args[0].endswith('/realsense2_camera_node'))
        if not (launch or node):continue
        camera=None;device=None
        for arg in args:
            if arg.startswith('serial_no:='):device=arg.split(':=',1)[1].strip("'\"_")
            if arg.startswith(('camera_name:=','__node:=')):camera=arg.split(':=',1)[1]
        if node:
            # A launch and its child node represent one owner, not two.
            ancestor=item['parent'];seen=set()
            while ancestor in processes and ancestor not in seen:
                seen.add(ancestor);parent=processes[ancestor]
                if 'launch' in parent['args'] and 'realsense2_camera' in parent['args']:break
                ancestor=parent['parent']
            else:ancestor=None
            if ancestor in processes and 'launch' in processes[ancestor]['args']:continue
            for index,arg in enumerate(args[:-1]):
                if arg!='--params-file':continue
                try:content=Path(args[index+1]).read_text()
                except OSError:continue
                match=re.search(r'^\s*serial_no:\s*([^\n#]+)',content,re.M)
                if match:device=match[1].strip().strip("'\"_")
        if device==serial:found.append({'pid':pid,'camera_name':camera})
    return sorted(found,key=lambda x:x['pid'])


def main():
    parser=argparse.ArgumentParser();parser.add_argument('serial');parser.add_argument('--proc-root',type=Path,default=Path('/proc'))
    args=parser.parse_args();found=owners(args.serial,args.proc_root)
    if not found:return 0
    if len(found)==1 and found[0]['camera_name']=='d405_'+args.serial:
        print(f'Camera {args.serial}: existing canonical driver PID {found[0]["pid"]}; reuse (check topic frames separately).')
        return 10
    print(f'Camera {args.serial}: already opened by {json.dumps(found)}. Refusing a second driver; reconcile the existing launch/namespace first.')
    return 20


if __name__=='__main__':raise SystemExit(main())
