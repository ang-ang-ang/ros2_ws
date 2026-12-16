import argparse
import os
from pathlib import Path
import secrets

import uvicorn

from .app import create_app
from .settings import Settings


def main():
    parser = argparse.ArgumentParser(description='iNex FastAPI server: one process, one ROS control owner')
    parser.add_argument('--backend', choices=['mock', 'ros'], default='mock')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8000)
    parser.add_argument('--read-only', action='store_true')
    parser.add_argument('--max-step-deg', type=float, default=10.0)
    parser.add_argument('--token-file', type=Path, default=Path(__file__).resolve().parent.parent/'.api-token')
    args = parser.parse_args()
    args.token_file.parent.mkdir(parents=True, exist_ok=True)
    if not args.token_file.exists():
        fd = os.open(args.token_file, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, 'w') as f: f.write(secrets.token_urlsafe(32)+'\n')
    token = args.token_file.read_text().strip()
    settings = Settings(backend=args.backend, token=token, read_only=args.read_only, max_step_deg=args.max_step_deg)
    env_cameras = os.environ.get('INEX_CAMERAS_JSON')
    if env_cameras:
        import json
        settings.cameras = json.loads(env_cameras)
        settings.__post_init__()
    print(f'控制页：http://{args.host}:{args.port}/', flush=True)
    print(f'API 密钥文件：{args.token_file.resolve()}（页面首次连接时输入其内容）', flush=True)
    print(f'后端：{args.backend}；只读：{args.read_only}；启动不自动上电。', flush=True)
    # Never use --reload or multiple workers with a physical robot owner.
    uvicorn.run(create_app(settings), host=args.host, port=args.port, workers=1, access_log=False,
                timeout_graceful_shutdown=5)


if __name__ == '__main__': main()
