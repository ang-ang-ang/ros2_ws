from dataclasses import dataclass, field
import json
import os
from pathlib import Path


DEFAULT_CAMERAS = {
    'head': {'label': '头部相机', 'topic': '/camera/head/color/image_raw'},
    'wrist_a': {'label': '右腕相机（A）· 260322274065', 'topic': '/camera/d405_260322274065/color/image_raw'},
    'wrist_b': {'label': '左腕相机（B）· 260322276369', 'topic': '/camera/d405_260322276369/color/image_raw'},
}


@dataclass
class Settings:
    backend: str = 'mock'
    token: str = ''
    read_only: bool = False
    state_hz: float = 10.0
    camera_hz: float = 8.0
    lease_seconds: float = 5.0
    max_step_deg: float = 10.0
    waist_urdf: str = '/opt/inex/config/robot/huaqin_20260924/urdf/huaqin_20260924.urdf'
    cameras: dict = field(default_factory=lambda: {k: dict(v) for k, v in DEFAULT_CAMERAS.items()})
    head_extrinsics: str = field(default_factory=lambda: os.environ.get('INEX_HEAD_EXTRINSICS', str(Path(__file__).resolve().parent.parent/'config/head_extrinsics.yaml')))
    robot_groups: str = '/opt/inex/config/robot/robot_model.yaml'

    def __post_init__(self):
        if self.backend not in ('mock', 'ros'):
            raise ValueError('backend 必须是 mock 或 ros')
        if not self.token:
            raise ValueError('必须设置 API 密钥（INEX_API_TOKEN 或 INEX_TOKEN_FILE）')
        if not 0 < self.max_step_deg <= 10 or not 1 <= self.state_hz <= 30 or not 1 <= self.camera_hz <= 15:
            raise ValueError('步长上限 0～10°、状态频率 1～30 Hz、图像频率 1～15 Hz')
        if not 2 <= self.lease_seconds <= 30:
            raise ValueError('lease_seconds 必须为 2～30 秒')
        if set(self.cameras) != {'head', 'wrist_a', 'wrist_b'}:
            raise ValueError('必须配置 head、wrist_a、wrist_b 三路相机')
        for camera in self.cameras.values():
            if not isinstance(camera.get('label'), str) or not camera.get('topic', '').startswith('/'):
                raise ValueError('相机配置需要 label 和绝对 ROS topic')

    @classmethod
    def from_env(cls):
        token = os.environ.get('INEX_API_TOKEN', '')
        if not token and os.environ.get('INEX_TOKEN_FILE'):
            token = Path(os.environ['INEX_TOKEN_FILE']).read_text().strip()
        return cls(
            backend=os.environ.get('INEX_BACKEND', 'mock'), token=token,
            read_only=os.environ.get('INEX_READ_ONLY', '0') == '1',
            max_step_deg=float(os.environ.get('INEX_MAX_STEP_DEG', '10')),
            waist_urdf=os.environ.get('INEX_WAIST_URDF', '/opt/inex/config/robot/huaqin_20260924/urdf/huaqin_20260924.urdf'),
            cameras=json.loads(os.environ['INEX_CAMERAS_JSON']) if os.environ.get('INEX_CAMERAS_JSON') else {k: dict(v) for k, v in DEFAULT_CAMERAS.items()},
        )
