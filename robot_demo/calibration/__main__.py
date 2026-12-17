import argparse
import os
from pathlib import Path
import secrets

import uvicorn
import yaml

from .core import RobotModel
from .server import create_app
from .sources import ROOT, MockSource, RosSource


def main():
    parser=argparse.ArgumentParser(description='iNex 相机标定工作台，默认模拟；自动流程需先预览并确认轨迹')
    parser.add_argument('--backend',choices=['mock','ros'],default='mock')
    parser.add_argument('--host',default='127.0.0.1');parser.add_argument('--port',type=int,default=8001)
    parser.add_argument('--token-file',type=Path,default=ROOT/'.api-token')
    parser.add_argument('--data-dir',type=Path)
    parser.add_argument('--control-url',default='http://127.0.0.1:8000',help='自动流程复用的机器人控制服务，仅同后端可用')
    parser.add_argument('--robot-model',type=Path,default=Path('/opt/inex/config/robot/robot_model.yaml'))
    parser.add_argument('--urdf',type=Path,default=Path('/opt/inex/config/robot/huaqin_20260924/urdf/huaqin_20260924.urdf'))
    parser.add_argument('--joint-map',type=Path,help='仅用于标定 FK 的反馈→URDF 符号配置，必须匹配 URDF SHA256')
    args=parser.parse_args()
    if not args.token_file.exists():
        args.token_file.parent.mkdir(parents=True,exist_ok=True)
        with os.fdopen(os.open(args.token_file,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600),'w') as f:f.write(secrets.token_urlsafe(32)+'\n')
    model=None
    if args.backend=='ros':model=RobotModel(args.urdf,yaml.safe_load(args.robot_model.read_text())['robot_model']['groups'],
                                          yaml.safe_load(args.joint_map.read_text()) if args.joint_map else None)
    directory=args.data_dir or ROOT/'calibration_data'/args.backend
    app=create_app(args.token_file.read_text().strip(),directory,RosSource if args.backend=='ros' else MockSource,model,control_url=args.control_url)
    print(f'标定页面：http://{args.host}:{args.port}/ | 后端：{args.backend} | 自动流程经预览确认后可运动',flush=True)
    print(f'数据目录：{directory.resolve()} | 复用 API 密钥文件：{args.token_file}',flush=True)
    uvicorn.run(app,host=args.host,port=args.port,workers=1,access_log=False,timeout_graceful_shutdown=5)


if __name__=='__main__':main()
