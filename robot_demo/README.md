# iNex FastAPI 机器人控制 Demo

从开机到 ROS/相机检查、8000/8001 启动、电脑隧道和交接备份，统一见[工作区根目录 README](../README.md)。本文件侧重应用和 API；历史验证记录不代表服务当前在线。

新增 **RGB-D 选点 → base_link 三维坐标 → 末端 IK / 绝对及相对控制**，使用头部 J3 修正后的外参；入口仍为 8000 控制页。新版左右栏布局、统一接管、四宫格和日志见 [控制台操作说明](CONSOLE_GUIDE.md)；TCP 定义和接口见 [感知与末端控制说明](PERCEPTION_CONTROL.md)。

FastAPI 服务运行在机器人上，复用现有 iNex ROS 2 驱动；HTML 页面和 Python client 运行在电脑侧。支持 22 个有效关节角度、可调步长单轴控制、左右夹爪开闭（开口比例 0～100%）、四宫格实时感知（头部 RGB/深度、左右腕彩色）和状态消息接收。

使用说明：[机器人操作说明 V1.1.2](docs/iNex机器人操作说明_V1.1.2.md)；[相机参数检查与标定指南](docs/iNex相机参数检查与标定指南_20261216.md)。2026-12-16 已只读导出三台相机的 6 组内参及相机内部外参，重复导出工具见 [calibration/README.md](calibration/README.md)。

新增可直接启动的 [相机标定工作台 v1.1](calibration/README.md)：独立 FastAPI 服务位于 8001，提供三路原图、8 × 5 / 100 mm 棋盘采集、内参验证/拟合、左右腕和头部安装外参、深度平面/尺度验证及结果导出。电脑执行 `bash robot_demo/connect_calibration.sh` 后打开 `http://127.0.0.1:8001/`；机器人重启后执行 `bash robot_demo/run_calibration_robot.sh`。自动流程可通过 8000 独占控制租约移动头部或对应腕部，采集后自动求解；先预览具体轨迹，再在页面确认启动。

腕部外参支持[末端遥操采集](calibration/TELEOP_HANDEYE.md)：8000 末端模式负责调姿，8001 停稳后保存原图和实际 FK，显示数量/覆盖/视角提示并做数据与外参质量评估。右腕 A 对应右法兰，左腕 B 对应左法兰；两相机分别建立会话，建议各 24 训练 + 6 独立验证。两个页面放在独立可见窗口；手动标定页不申请控制租约。在线密钥为电脑 `.api-token-robot`，与离线 `.api-token` 区分。既有头部参数和标定会话保留。

```mermaid
flowchart LR
    Browser[HTML 控制页面] -->|HTTP 控制 / WebSocket 状态 / MJPEG| API[机器人 FastAPI 服务]
    Client[Python API 接收客户端] -->|HTTP / WebSocket| API
    API -->|rclpy 服务 / MoveTo action| Driver[iNex ROS 2 驱动]
    Driver --> Robot[22 轴机器人]
    Cameras[头部 + 两路腕相机] -->|ROS Image| API
```

## 当前实现

- 状态：左右臂各 7 轴、躯干 5 轴、头部 3 轴，按名称与实际轴数匹配，排除填充轴；角度统一为度。
- 关节控制：一次接管控制 → 点击对应 Jn 的 `− / ＋`，按需上电并保持已有分区，可同时保持双臂上电。可选“双臂上电准备”只上电、不移动；左右切换不反复上下电。网页角度步长 1～10°，默认 1°，快捷选项 1/2/5/10°；速度默认 1%。服务单次角度上限默认 10°，可用 `--max-step-deg` 调低。现有点控/IK 仍按驱动限制逐条执行，详见 [多分区电源与双臂控制](POWER_SESSION.md)。
- [手臂姿态复位](ARM_READY.md)：左栏可选择单臂或双臂回到“大臂下垂、小臂向前”的 URDF 准备位。先预览正侧面骨架和整条关节路径，再确认并一键执行；每段 ≤5° / 100 mm，双臂依次运动，实际到位后继续，完成后下电。保持当前腰部、头部和夹爪开口；没有环境/自碰撞规划。
- 腰部整体抬升：每次从当前高度额外升高 1～30 cm，默认 5 cm，快捷选项 1/5/10/20/30 cm；独立抬升速度 0.1～2%，默认 1%。可先点击“检查抬升路径”，只计算、不上电。执行前重新检查整条路径，再自动躯干上电、分成不超过 5 cm 的 PTP、结束下电；保持 J4/J5，监测躯干姿态及质心。
- 四宫格图像：头部 RGB/配准深度、D405 `260322274065`、D405 `260322276369`。现场已确认 A（260322274065）为右腕、B（260322276369）为左腕，网页按此显示。
- 状态默认 10 Hz；三路概览图像编码/转发上限 8 Hz，保留最新帧，不积压历史帧；头部概览最大宽度 960 像素。头部四宫格使用原始分辨率彩色图和配准深度，不使用概览缩略图测量；持续轮询，不在选点后暂停。配准不可用时降级显示原始流并禁用坐标选点。
- 单控制租约，不叠加运动命令；心跳每秒续约，5 秒无续约则停止并下电本会话分区。切后台/离开控制页主动释放，网络失败仍有超时清理。
- 继承原控制器的实时反馈、限位、模式、故障诊断、动作业务结果、到位误差检查和独立进程看门狗。普通 API 读取不会上电。
- 腰部面板显示的是 URDF 正解推算的躯干高度，基于机器人基座坐标，不是外部测距值。1～30 cm 是输入范围，实际可升高量受当前姿态、运动学和原软限位约束；完整请求任一段不合法则整次拒绝，不执行合法前缀。网页不执行超限最低停靠位自动恢复，原终端停靠恢复流程继续保留。
- 感知与末端：头部 RGB-D 选点输出 base_link XYZ；左右臂在末端模式中支持绝对/相对目标、分段 IK 路径预览和关节 PTP，明确显示起终点及每段目标。总目标 ≤300 mm，自动分为每段 ≤100 mm 分别求 IK，并以前段解作为后段起点；每段关节变化 ≤min(10°, 服务步长上限)，必要时继续细分，总姿态变化 ≤10°，速度 0.1～2%；全部分段通过预览后逐段等待反馈到位，再继续下一段。路径没有环境/自碰撞规划，TCP 不保证直线。
- 控制台已移除夹爪模型参考点/误差对比等调试面板，底层 API 保留；底部统一运行日志记录控制、IK 和失败原因，可筛选/导出。
- 夹爪开闭：左右夹爪可分别设置开口比例 0～100%（0 闭合，100 张开）；无需给手臂上电，首次设置会自动初始化夹爪（可能引起夹爪动作）。开口命令异步下发，不把缓存状态视作硬件到位确认。
- 网页尚未接入底盘和 ServoJ/ServoL；原终端手动夹爪/关节命令见 [robot_smoke](../robot_smoke/README.md)。

`POST /api/control/lease` 支持 `automatic_power: true` 与 `power_policy: "retain"`，新版网页启用后按需上电并保留本会话各分区。`power_policy` 缺省 `switch`，`automatic_power` 缺省 false，保持旧脚本/自动标定契约。接管本身不自动上电。真实电源与动作仍需现场验收，软件回归和只读联调不代表实物运动通过。在线登录使用 `.api-token-robot`，模拟使用 `.api-token`；两种 Cookie 已隔离。

## 1. 本机模拟运行

Python 3.11 或更新版本。模拟模式不需要 ROS，不连接硬件。

```bash
cd /home/test/ros2_ws
bash robot_demo/run_mock.sh --port 8010
```

浏览器打开 `http://127.0.0.1:8010/`，另一个终端读取访问密钥并填入页面：

```bash
cat robot_demo/.api-token
```

也可使用已安装好的本地开发环境：

```bash
.venv-robot-demo/bin/python -m robot_demo.server --backend mock --port 8010
```

模拟图像有明显 MOCK 字样；硬件连接失败会报错，不会自动切换为模拟数据。

## 2. 真机部署与启动

部署脚本复用 SSH 登录；不存储 SSH 密码。目标默认 `user@192.168.10.10`，可用 `INEX_SSH_TARGET` 覆盖。机器人端需要已有 ROS Jazzy、iNex interface、numpy、scipy、OpenCV、PyYAML，以及可创建 venv 的 Python 3.12。抬升默认使用该机型的 `/opt/inex/config/robot/huaqin_20260924/urdf/huaqin_20260924.urdf`，执行前与控制器 FK 交叉核对。换模型还需一致的关节分组、反馈映射、模型指纹和相机外参；仅修改 `INEX_WAIST_URDF` 不足以迁移整套功能。

更新前结束动作和自动采集、全部下电并释放控制，再停止需要替换的应用进程。`deploy_robot.sh` 上传代码/安装依赖，保留数据和 token，**不会检查控制租约或重启旧服务**；部署后按下述命令启动。相机与 iNex 驱动应已运行，检查步骤见根目录 README。

```bash
cd /home/test/ros2_ws
bash robot_demo/deploy_robot.sh
ssh -t user@192.168.10.10
```

进入机器人终端后：

v1.1.2 起，真机驱动还需要 [单点运动心跳桥接补丁](driver_patch/README.md)。厂家 SDK 的 `moveJoint` / `startJog` 会创建需要续期的运动 token；只有网页租约心跳不能维持这个 token。未安装桥接服务时，本程序会在上电前拒绝控制。此台机器人已按联调记录部署，其他安装环境须先应用补丁并重启 ROS 驱动。

```bash
cd /home/user/inex_fastapi_demo
bash robot_demo/run_robot.sh
# 首次联调也可只读启动：bash robot_demo/run_robot.sh --read-only
```

启动默认监听机器人 `127.0.0.1:8000`，通过 SSH 隧道访问。PC 另开终端：

```bash
cd /home/test/ros2_ws
bash robot_demo/connect_robot.sh
```

浏览器打开 `http://127.0.0.1:8000/`。本机查看并输入密钥：

```bash
cat robot_demo/.api-token-robot
```

密钥只作为 API 身份认证；“接管控制”仍是单独步骤。默认服务没有开机自启。退出机器人端服务会清理本会话上电分区。停止该服务后再使用原手动/腰腿脚本，两者使用同一进程锁，防止相互控制。

若明确需要局域网直连，可在可信局域网用 `--host 0.0.0.0`，访问 `http://192.168.10.10:8000/`，同样需要密钥。跨来源请求不开放；公网部署需自行提供 HTTPS 与网络访问限制。

## 3. Python client 接收 API 消息

客户端 CLI 默认只读取，不自动接管，不发送动作。连接 PC 上的 SSH 隧道：

```bash
cd /home/test/ros2_ws
.venv-robot-demo/bin/python -m robot_demo.client.receiver \
  --url http://127.0.0.1:8000 \
  --token-file robot_demo/.api-token-robot \
  --save-images robot_demo/captures
```

输出 JSON Lines，可用 `--count 20` 接收指定条数后退出；`--full` 输出完整状态。三路 JPEG 定期更新至 `head.jpg`、`wrist_a.jpg`、`wrist_b.jpg`。WebSocket 网络断开会退出并报错；不会自动重放控制命令。

如果要在自己的 Python 程序中控制，可以显式使用控制上下文；以下示例会产生实际运动，应先确认当前服务后端和现场条件：

```python
import asyncio
from pathlib import Path
from robot_demo.client.receiver import RobotClient

async def main():
    token = Path('robot_demo/.api-token-robot').read_text().strip()
    async with RobotClient('http://127.0.0.1:8000', token) as client:
        print(await client.state())
        async with client.control('my-python-controller'):
            await client.power_on('l')
            await client.jog('l', axis=7, delta_deg=0.5, speed_scale=0.01)
            await client.power_off()
        # 退出控制上下文会释放租约并请求停止/下电。

asyncio.run(main())
```

## 4. API 协议

交互式 API 文档：`/docs`；机器可读文档：`/openapi.json`。

Python/API 调用使用 `Authorization: Bearer <API_TOKEN>`；浏览器通过 `POST /api/session` 换取 HttpOnly、SameSite=Strict cookie。密钥不放在图像或 WebSocket URL 中。动作还必须带 `X-Control-Lease: <lease_id>`。

| 方法与路径 | 功能 |
| --- | --- |
| GET `/healthz` | 服务存活与机器人就绪情况，不触发硬件操作 |
| POST `/api/session` | 浏览器登录，JSON：`{"token":"..."}` |
| GET `/api/config` | 模式、频率、步长上限与相机标签/话题 |
| GET `/api/state` | 当前状态快照、所有有效关节、限位及控制状态 |
| WS `/ws/state` | 持续推送相同结构的状态消息 |
| POST `/api/control/lease` | 接管控制，JSON：`{"owner":"client-name"}`；返回租约 id |
| GET `/api/logs?after=0&limit=200` | 关键控制、IK、故障日志，返回 cursor/stream_id；需要认证 |
| POST `/api/control/heartbeat` | 续约；不会自动上电 |
| DELETE `/api/control/lease` | 释放控制并停止/下电本服务分区 |
| POST `/api/control/power-on` | JSON：`{"part":"l"}`；分区可选 l/r/b/h |
| POST `/api/control/power-off` | 下电本服务拥有的分区 |
| POST `/api/control/jog` | JSON：`{"part":"l","axis":7,"delta_deg":0.5,"speed_scale":0.01}` |
| POST `/api/control/gripper` | 设置左右夹爪开口比例，JSON：`{"part":"gl","opening":80}`；part 为 gl/gr，opening 0～100；首次使用自动初始化 |
| POST `/api/waist/preview` | 只读检查完整抬升路径，JSON：`{"height_cm":10}`；不要求控制租约 |
| POST `/api/control/lift` | 整体抬升，JSON：`{"height_cm":10,"speed_scale":0.01}`；需控制租约且所有分区下电 |
| GET `/api/waist/last-report` | 最近一次抬升的分段目标、实际反馈、误差与稳定等待结果；失败后也可查询 |
| POST `/api/control/stop` | 立即锁存停止请求，异步停止/下电；任一已认证观察端均可调用 |
| GET `/api/jobs/{id}` | 命令状态 queued/running/succeeded/failed、结果及错误 |
| GET `/api/cameras/{key}/snapshot.jpg` | 新鲜单帧 JPEG；无新鲜图像时 503 |
| GET `/api/cameras/{key}/stream.mjpg` | 连续 MJPEG；key 为 head/wrist_a/wrist_b |
| GET `/api/perception/head/frame` | 原分辨率头部 RGB、配准深度、快照 ID 和同步指标 |
| POST `/api/perception/head/point` | 图像像素 → 同帧相机/base_link 三维点，JSON：`{"frame_id":"...","u":640,"v":360}` |
| GET `/api/endpoint/state?part=l` | 当前实际法兰位姿、夹爪参考坐标及 SDK/URDF 核对，part 为 l/r；冻结图像时刻的参考由选点响应返回 |
| GET `/api/gripper/references` | 夹爪表面模型点、虚拟中点和来源 |
| POST `/api/endpoint/preview` | 绝对/相对目标的 IK 与路径预览；`ik_only:true` 只计算、禁止执行 |
| POST `/api/control/endpoint` | 执行有效预览，JSON：`{"plan_id":"...","confirmed":true,"speed_scale":0.01}`；需控制租约；统一接管模式自动准备对应手臂，旧客户端仍需显式上电 |
| GET `/api/endpoint/last-report` | 最近末端动作的反馈、实际到位检查与诊断 |

上电/下电/点动返回 HTTP 202 和 job，不代表动作完成。必须轮询 job 至 `succeeded`，或检查网页最终结果。STOP 的 202 只代表请求已接收，应继续检查 `control.stopping=false`、`powered_mask=0`；如果失败会显示 `last_error`。软件停止不能替代物理急停，夹爪也不在该停止功能的保证范围内。

整体抬升同样返回 202 和 job，客户端最长等待 6000 秒，底层单段等待按速度比例调整；10° 低速关节点动的等待上限为 900 秒，避免沿用原微动的 30 秒上限而提前中止。等待期间继续监测反馈、质心与控制心跳，停止按钮始终可用。WebSocket `waist` 提供模型高度、累计抬升量、请求量和已完成段数。新版网页统一接管后可直接抬升，服务自动确认原本服务分区下电；旧客户端缺省仍需先显式下电。无需手动给躯干上电。Python client 可用 `await client.preview_lift(10)` 和控制上下文内的 `await client.lift(10)`。

常见状态码：401 未认证；403 只读或跨来源；409 控制权冲突/已有命令；422 无效参数；503 反馈或图像未就绪。运动目标超限由底层拒绝，job 为 failed，并执行分区清理。禁止根据 HTTP 202 或 ROS action 外层成功状态单独判定到位。

v1.1.1 修复了 action 提前返回 `completed` 时的反馈判定：服务会持续等到关节误差 ≤0.3°、抬升高度误差 ≤2 mm，并在 0.4 秒窗口内编码器波动不超过 0.01°，才确认该段完成。等待期间继续检查模式、故障、质心、反馈时效和控制租约；不重发目标，也不放宽原到位误差。超时会报告实际角度/高度误差并取消剩余段。网页显示“等待实际反馈到位”或“到位稳定性检查”。

v1.1.2 补齐 ROS → 厂家 SDK 的单点运动心跳：运动 guard 每 200 ms 调用一次 `/inex/send_single_point_heartbeat`，由发起运动的同一 SDK client 使用厂家签发的 token 和递增序列号续期。只在本会话动作执行期间续发；停止时先关闭续发，再取消动作并停止/下电。租约失效、反馈过期、模式变化或控制器故障均会中断续发。驱动桥接没有自主保活定时器，也不修改厂家超时配置。实测旧故障的底层错误码为 `100040003`（单点运动心跳超时），在开始动作 1508 ms 后触发；持续等待到位只能揭示该故障，无法让已停下的动作继续。

2026-12-23 修正 MoveTo 失败被心跳 `code=1` 覆盖的问题：ROS goal 接收不代表 SDK 已接受运动，驱动会在独立线程中下发；控制层优先读取失败的动作结果，启动阶段最多 300 ms 等待 token，成功续期后 token 再丢失仍立即失败。点动、末端分段及抬升共用此处理。`code=1` 的一次实际原因是碰撞报警锁存导致 SDK 拒绝运动；需现场核实后通过厂家报警复位处理，软件不自动清报警或重发目标。

真机每次抬升的报告和关节采样轨迹自动写入机器人端 `robot_demo/artifacts/lifts/lift_*.json`；`/api/waist/last-report` 与失败 job 的 `result` 提供分段诊断。只有 `endpoint_verified=true` 的段才计为已完成；该诊断接口在服务重启后等待下一次抬升生成记录，历史记录保留在磁盘。

## 5. 相机配置

重启后如果缺少两路腕相机持续数据，先核对真实序列号和命名空间，确认设备没有被其他进程占用，再在机器人端运行已有脚本（不会移动机器人）：

```bash
bash /home/user/robot_smoke/start_discovered_cameras.sh
```

可在服务启动前设置 `INEX_CAMERAS_JSON` 为恰好含 `head`、`wrist_a`、`wrist_b` 的 JSON 对象。每项需要 `label` 与 `topic`。默认 A 为右腕、B 为左腕；也可替换为其他彩色 Image 话题。支持 rgb8、bgr8、rgba8、bgra8、mono8。

三路彩色 MJPEG 兼容原客户端，另有 `/api/cameras/head_depth/stream.mjpg` 原始深度预览；头部 RGB-D 由 `/api/perception/head/frame` 单独提供。选点还依赖匹配的 CameraInfo、depth→color 内部 TF、深度单位、完整关节反馈以及 `config/head_extrinsics.yaml`。标定页求解不会自动覆盖此配置，应用新外参见根目录 README 第 5.4 节。

## 6. 联调验证

API 自动化测试使用模拟后端，覆盖 22 轴映射、四分区运动、无租约拒绝、单控制权、非法数值、越界、无排队、停止与心跳失效。浏览器脚本只有在后端明确为 mock 时才点击运动按钮；真机只读取状态与三路图像。

```bash
.venv-robot-demo/bin/python -m pytest robot_demo/tests -q
.venv-robot-demo/bin/python robot_demo/tests/browser_smoke.py \
  --url http://127.0.0.1:8010 --token-file robot_demo/.api-token \
  --out robot_demo/artifacts/browser_mock
```

浏览器测试还需要开发依赖 `playwright` 和 Chromium：`pip install playwright pytest` 后执行 `python -m playwright install chromium`。本机已有 `.venv-robot-demo` 开发环境。

本次实际验证结果见 [VALIDATION.md](VALIDATION.md)。实际依赖版本见 `requirements-tested.txt`；部署运行时只安装 `requirements.txt`。

框架用法依据：[FastAPI WebSocket](https://fastapi.tiangolo.com/advanced/websockets/)、[Lifespan](https://fastapi.tiangolo.com/advanced/events/)、[StreamingResponse](https://fastapi.tiangolo.com/advanced/custom-response/)。
