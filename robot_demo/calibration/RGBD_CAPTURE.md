# 标定时同时保存 RGB 与原始深度

新建头部、右腕 A 或左腕 B 的彩色内参 / 安装外参会话时，默认勾选“同时保存配对原始深度图”。手动采样和自动采样使用同一保存逻辑。独立“深度平面 / 尺度验证”模式仍采集单路深度。

## 页面操作

1. 核对序列号和棋盘规格，保留“同时保存配对原始深度图”，默认配对时间差上限 **80 ms**；可在建立会话前设置 **1～200 ms**。会话建立后该配置锁定。
2. 相机/手臂停稳后采集。程序在有界历史缓冲中按 RGB 和深度的采集时间戳选择最近深度，同时匹配深度 CameraInfo。缺深度、过期或时间差超限时，本组不落盘，也不增加样本计数。自动采样遇到同样错误会按现有流程停止，不跳过失败姿态继续运动。
3. “采集样本”显示配对状态和缺失参数；样本档案显示深度格式、有效比例和时间差。点击缩略图可对照彩色角点与深度伪彩，下载原始深度并查看全部配对元数据。
4. 导出完整 ZIP。原始深度无缩放、插值、对齐、填洞或伪彩转换。深度预览单独生成，黑色为无效值；预览色阶不能用于读数。

配对是软件时间戳筛选，不保证硬件同步。采集时应保持棋盘和机器人静止；适当收紧阈值可减少配对误差，不能消除两设备时钟误差。改变阈值须新建会话。

历史 RGB-only 会话继续可读、求解和导出，界面显示“未采集”深度，不会根据后来的图像补齐。要使用新功能，请新建 RGB-D 会话。

## 文件位置与格式

真机默认位置：

```text
/home/user/inex_fastapi_demo/robot_demo/calibration_data/ros/<会话ID>/
├── session.json
├── <样本ID>.png                     # 彩色原图
├── <样本ID>_thumb.jpg
├── depth/
│   ├── <样本ID>.png                 # ROS 16UC1：无损 uint16
│   ├── <样本ID>.json                # 成对参数与来源
│   └── ...                         # ROS 32FC1 使用 .npy 保留 float32 / NaN / Inf
└── result_<时间>.json
```

完整 ZIP 的彩色图片在 `images/`，深度及逐组 JSON 在 `depth/`。`rgbd_manifest.json` 为每个样本列出压缩包内的准确路径、当前训练/验证/排除分组和时间差。`RGBD_README.txt` 提供格式和坐标约定。`session.json` 中 `samples[i].rgbd` 与逐组 JSON 保存相同的采集证据：

- RGB / 深度的原始分辨率、编码、话题、序号、光学坐标系、采集时间戳和各自完整 CameraInfo。
- 实际配对时间差和该会话的允许上限。
- 深度尺度 `depth.scale_m_per_unit` 及来源；16UC1 使用本次读取的驱动/SDK 尺度，32FC1 按 ROS 米制值保存。读不到的尺度明确为 `null`。
- 原始深度的 `raw` / `rectified` 几何标识、无效值约定和有效比例。
- `registration.T_color_depth`：深度光学系到彩色光学系的内部变换，定义 `p_color = T_color_depth @ p_depth`，平移单位米。优先记录 ROS TF 的固定光学变换，D405 可回退到本次只读 SDK 查询的匹配 profile 外参；无法获得时保存 `null` 和警告，绝不假定为单位变换。
- `cross_validation_ready` 仅表示尺度、内部变换及有效深度齐备，不是精度通过结论。手眼会话另有原始关节、时间匹配和 `B_T_G`。

一组图像及元数据全部写入成功后才提交会话索引；失败时清除本次部分文件。旧样本不受影响。

## 用深度交叉验证参数

```python
import cv2
import numpy as np

raw = cv2.imread('depth/<样本ID>.png', cv2.IMREAD_UNCHANGED)
assert raw.dtype == np.uint16
# 32FC1 使用：raw = np.load('depth/<样本ID>.npy', allow_pickle=False)
valid = np.isfinite(raw) & (raw > 0)
z_m = raw.astype(np.float64) * scale_m_per_unit
```

`scale_m_per_unit` 从该组 JSON 读取，未知时先核实设备单位。Z 是光学轴向深度，不是到相机的欧氏距离。

交叉验证时，从深度图反投影到深度光学坐标系，经 `T_color_depth` 转到彩色光学系，再与彩色棋盘 PnP 平面或角点比较。两幅图像的像素并不直接对应；必须处理各自内参、畸变、视野差异和无效/遮挡区域。`image_rect_raw` 是已校正深度：需使用 CameraInfo 的 R/P 定义，并在转回原始深度光学系时处理 R；不能把非单位 R 忽略。

检查新内参拟合时，应使用待评估结果的彩色 K/D。检查机器人坐标时，对同一个手眼样本使用 `B_T_G @ G_T_C @ p_color`。`B_T_G` 匹配彩色时间戳，原始深度有自己的时间戳；这些数据不能代替运动状态下的完整时空标定。

建议分别报告彩色重投影误差、深度到棋盘平面的毫米残差、不同距离/倾角的误差和机器人任务坐标的独立实测误差。当前功能负责保存可追溯证据与预览，没有自动计算 RGB-D 精度通过结论。

## API 与验证

新建会话请求增加 `record_depth: true`、`rgbd_max_skew_ms: 80`。采集仍使用原有 `POST /api/sessions/{id}/capture`；自动采集无需另一个开关。新增只读接口：

| 接口 | 返回 |
|---|---|
| `GET /api/sessions/{id}/samples/{sample_id}/depth/raw` | 原始 PNG / NPY 附件 |
| `GET /api/sessions/{id}/samples/{sample_id}/depth/preview.png` | 独立生成的伪彩预览 |

```bash
.venv-robot-demo/bin/python -m pytest robot_demo/calibration/tests/test_rgbd_capture.py -q
```

更新代码后可用 `bash robot_demo/deploy_calibration.sh` 部署，脚本只重启 8001，保留 8000、历史会话、相机外参和现有 FK 映射。标定采样或求解正在执行时脚本会拒绝更新。部署不会启动自动采样或运动。
