# F1 机器人开发、控制与相机标定工作区

本仓库用于 F1 / iNex 机器人的 ROS 2 接入、全身关节控制、腰腿联动抬升、RGB-D 感知选点、手臂末端 IK 控制，以及头部和腕部相机标定。同时保存机型 URDF、网格资产、命令行联调工具和测试记录。

**交接基线：2026-12-18。** 默认网线直连：电脑 `192.168.10.20`，机器人 `192.168.10.10`。机器人运行硬件驱动和两个 FastAPI 服务，电脑运行浏览器、Python client 和 SSH 转发。本地默认目录为 `/home/test/ros2_ws`；下文区分“电脑端”和“机器人端”。

第一次接手，建议按 **网络连接 → 检查 ROS 与相机 → 启动 8000/8001 → 电脑建立转发 → 只读检查 → 小步控制 → 标定与感知验证** 的顺序操作。已有部署可从[开机与服务启动](#3-从开机到网页连接)开始；换电脑先读[网络与登录](#2-设备网络与登录信息)。

## 目录

- [1. 仓库结构与设备上的目录](#1-仓库结构与设备上的目录)
- [2. 设备、网络与登录信息](#2-设备网络与登录信息)
- [3. 从开机到网页连接](#3-从开机到网页连接)
- [4. 控制台操作](#4-控制台操作8000)
- [5. 相机标定工作台](#5-相机标定工作台8001)
- [6. API 与 Python client](#6-api-与-python-client)
- [7. 命令行工具与本地模拟](#7-命令行工具与本地模拟)
- [8. 开发、部署与验证](#8-开发部署与验证)
- [9. 数据、备份与交接清单](#9-数据备份与交接清单)
- [10. 常见故障](#10-常见故障)
- [11. 详细文档索引](#11-详细文档索引)

## 1. 仓库结构与设备上的目录

### 1.1 本地目录

| 目录或文件 | 主要功能与修改入口 |
| --- | --- |
| `robot_demo/` | 主要应用：FastAPI 控制服务、HTML 控制台、Python client、标定工作台及部署脚本 |
| `robot_demo/server/` | 8000 后端。`app.py` 定义 API；`backends.py` 接 ROS/mock；`control.py` 管租约、心跳和动作；`power_session.py` 管多分区保持上电与清理；`waist.py` 做抬升；`endpoint.py` 做末端 IK；`arm_reset.py` 做手臂准备位分段复位；`perception.py` 做 RGB-D 选点；`gripper.py` 计算夹爪参考点 |
| `robot_demo/static/` | 8000 网页。`index.html` 为页面；`app.js` 为状态/关节控制；`spatial.js` 为感知、末端与夹爪对比；CSS 为样式 |
| `robot_demo/client/receiver.py` | Python HTTP/WebSocket 客户端；命令行默认只接收状态和保存三路 JPEG |
| `robot_demo/calibration/` | 独立 8001 服务。`sources.py` 取图像/反馈；`engine.py` 管会话和求解；`core.py` 做数值计算；`automation.py` 管自动任务，`adaptive.py` 根据视觉反馈选择覆盖姿态；`server.py` 定义 API；`web/` 为页面 |
| `robot_demo/calibration/profiles/` | 反馈轴到 URDF 的标定运动学映射。`f1_head.yaml` 对头部 J3 反号，受 URDF SHA256 约束 |
| `robot_demo/config/` | 当前感知使用的 `head_extrinsics.yaml`、夹爪模型参考点 `gripper_references.json`、手臂准备位 `arm_ready_pose.json` 及参考点生成脚本 |
| `robot_demo/models/` | 应用自带的 F1/腰部 URDF 和关节分组配置；与真机运行模型核对后使用 |
| `robot_demo/driver_patch/` | ROS 驱动单点运动心跳桥接补丁；新装驱动时需核查，现有机器人已部署 |
| `robot_demo/systemd/` | **电脑端** SSH 隧道用户服务模板，不包含机器人 API 的开机自启配置 |
| `robot_demo/tests/`、`robot_demo/calibration/tests/` | 数值、API 和浏览器测试。浏览器运动测试限定 mock；部分标定测试依赖另行交接的历史样本 |
| `robot_demo/docs/` | 操作说明、相机参数指南及文档生成脚本。带日期的说明反映当时版本，当前流程以本 README 和专题说明为准 |
| `robot_demo/calibration_data/` | 标定会话、原图和求解结果；按 `ros/`、`mock/` 分开，**不进入 Git** |
| `robot_demo/artifacts/`、`robot_demo/captures/` | 验证证据、抬升/末端动作报告和 client 图像输出，**不进入 Git** |
| `robot_smoke/` | 独立 CLI：状态检查、手动关节/夹爪控制、腰腿抬升、相机启动。与 8000 共用硬件控制进程锁 |
| `robot_smoke/reports/`、`robot_smoke/artifacts/` | 历史验收报告、采样和运动诊断，内容大多被 Git 忽略，需单独备份 |
| `huaqin_20260924/urdf/`、`huaqin_20260924/meshes/` | 本地整机 URDF 与 STL，包括左右夹爪上下两片夹指网格 |
| `src/realsense-ros/` | 本地 RealSense ROS 驱动，以 Git 子模块条目记录。当前仓库没有配套 `.gitmodules`，新克隆需向维护者取得对应源码/版本，不能假定递归克隆就完整 |
| `build/`、`install/`、`log/` | 本地 ROS 工作区生成物，不是应用源码，不进入 Git |
| `.venv-robot-demo/` | 当前电脑 Python 开发环境，不进入 Git；新电脑需重建 |
| `iNex ROS2 使用手册_V1.1.0.pdf` | 厂家接口参考手册；实际支持情况还需结合驱动和联调记录 |

本地工作区与机器人端工作区是独立副本，修改不会自动同步。仅使用 SSH 网页控制时，电脑不需要先编译 `src/`，也不需要安装完整 ROS。

### 1.2 机器人端路径

以下路径均在 **SSH 登录机器人后** 访问：

| 机器人路径 | 用途 |
| --- | --- |
| `/home/user/inex_fastapi_demo` | 应用部署根目录，包含 `robot_demo/`、部分 `robot_smoke/` 工具和应用数据 |
| `/home/user/workspace/inex_ros` | iNex ROS 2 控制驱动、接口源码及编译结果；8000/8001 启动脚本加载此处 `install/setup.bash` |
| `/home/user/workspace/camera/ros2_ws` | 相机 ROS 2 源码和编译结果，包含腕部 RealSense 驱动 |
| `/home/user/workspace/camera/OrbbecSDK_ROS2` | 头部 Orbbec 相机驱动工作区 |
| `/home/user/workspace/f1` | 厂家启动脚本使用的另一工作区，勿与本应用混淆 |
| `/home/user/f1_rokae_teleop` | 仿真项目，包含 URDF 和配套资产 |
| `/home/user/robot_smoke` | 独立部署的 CLI、相机启动工具及部分历史记录 |
| `/opt/inex/config/robot/robot_model.yaml` | 控制器机型分组/有效轴数配置 |
| `/opt/inex/config/robot/huaqin_20260924/urdf/huaqin_20260924.urdf` | 真机整机 URDF，标定与末端运动学核对的模型来源 |

## 2. 设备、网络与登录信息

### 2.1 默认有线直连

| 项目 | 当前值 |
| --- | --- |
| 机器人 SSH | **`user@192.168.10.10`** |
| SSH 密码 | **`1`** |
| 电脑有线接口 / 地址 | `enp4s0` / `192.168.10.20/24` |
| 电脑 NetworkManager 配置 | `f1-wired`，自动连接，不设默认网关与 DNS；Wi-Fi 可继续上网 |
| 机器人调试有线接口 | `enP3p1s0f3` / `192.168.10.10/24` |
| 机器人内部网络 | `enP3p1s0f1` / `192.168.127.170/24`，原连接名 `agv-static`；ROS/DDS 依赖此网络，需保留 |
| 历史无线地址 | IDT 局域网下 `user@192.168.152.119`，密码 `1`；保留供历史记录对应，后续默认走有线 |

电脑端检查：

```bash
ip -br address
ip route get 192.168.10.10
ping -c 3 192.168.10.10
ssh user@192.168.10.10
```

预期路由经 `enp4s0`，源地址为 `192.168.10.20`。本电脑重应用持久化配置可执行 `bash robot_demo/configure_wired.sh`，按提示完成本机 sudo 认证。**脚本指定了 `enp4s0`，换电脑先用 `ip -br link` 核实并修改接口名**，再配置同网段地址。完整网络说明见 [WIRED_CONNECTION.md](robot_demo/WIRED_CONNECTION.md)。

### 2.2 SSH 与网页认证

SSH 密码用于登录 Linux；网页使用独立的 **API token**，不能在网页登录框里填 `1`。

| 凭据文件 | 所在设备与用途 |
| --- | --- |
| `/home/user/inex_fastapi_demo/robot_demo/.api-token` | 机器人端认证密钥，8000/8001 默认共用 |
| `robot_demo/.api-token-robot` | 电脑连接脚本从机器人下载的密钥副本 |
| `robot_demo/.api-token` | 电脑本地 mock 密钥，与真机密钥区分 |

本电脑已有 `ssh f1` 别名和专用 SSH 密钥。换电脑可先直接使用 `ssh user@192.168.10.10`；如需自动隧道，应在新电脑创建自己的 SSH 密钥，将公钥安装到机器人，并在 `~/.ssh/config` 配置 `Host f1`、`HostName 192.168.10.10`、`User user` 和相应 `IdentityFile`。不要复制旧电脑私钥到仓库。

## 3. 从开机到网页连接

### 3.1 服务分工和启动顺序

```mermaid
flowchart LR
    PC[电脑浏览器 / Python client] --> Tunnel[电脑 SSH 转发 8000 / 8001]
    Tunnel --> Control[机器人 8000 控制服务]
    Tunnel --> Calib[机器人 8001 标定服务]
    Calib -->|自动采集复用控制租约| Control
    Control --> Driver[iNex ROS 2 驱动]
    Driver --> Hardware[F1 机器人]
    Cameras[头部与两腕相机 ROS 驱动] --> Control
    Cameras --> Calib
```

| 层级 | 现有入口 | 自启情况 |
| --- | --- | --- |
| 机器人基础控制 / ROS 驱动 | 厂家 `inex.service`、`inex_ros.service` | 使用厂家原有配置，本仓库未重建 |
| 机器人相机 | 厂家 `f1_startup.service`；缺少有效腕流时使用相机辅助脚本 | 厂家原服务存在；辅助腕流不能假定重启后仍在 |
| 机器人控制 API / 页面 | `run_robot.sh`，8000 | **本仓库未配置自启，机器人重启后需启动** |
| 机器人标定 API / 页面 | `run_calibration_robot.sh`，8001 | **本仓库未配置自启，机器人重启后需启动** |
| 电脑 SSH 双端口转发 | `inex-f1-tunnel.service` 或两个 `connect_*.sh` | 本电脑已安装用户服务；新电脑需另行安装 |

**电脑隧道自动重连不等于机器人端 API 已启动。** `/tmp/` 中旧 PID 文件也不能当成持久服务配置。

### 3.2 步骤一：开机、连接并检查 ROS

按现场操作规程开机、连接网线，确认运动空间和急停条件。电脑 ping 通后 SSH 登录。在机器人上先检查已有进程，避免重复启动：

```bash
# 机器人端
systemctl status inex.service inex_ros.service f1_startup.service --no-pager
ip -br address
ss -ltnp '( sport = :8000 or sport = :8001 )'
source /opt/ros/jazzy/setup.bash
source /home/user/workspace/inex_ros/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 topic echo /inex/system_status --once
ros2 topic echo /inex/joint_states --once
ros2 service type /inex/send_single_point_heartbeat
```

预期系统状态和关节都有新反馈，运动心跳桥接服务可发现。`echo --once` 没有数据会一直等待，可按 Ctrl+C 退出排查。服务名存在仅说明发现了接口，不代表反馈链路正常。若 SSH 通而 ROS 全无数据，优先检查机器人内部 `192.168.127.170` 地址，见[故障表](#10-常见故障)。

若确认只是厂家控制服务未启动，且已结束所有控制/自动采集、机器人处于现场允许启动驱动的状态，可在机器人执行：

```bash
sudo systemctl start inex.service inex_ros.service
```

之后重新检查状态和反馈。若为 failed，先用 `journalctl -u inex_ros.service -n 100 --no-pager` 查看原因；不要反复重启正在控制机器人的驱动。

### 3.3 步骤二：检查并补齐三路相机

相机身份和应用期望话题如下，**A 是右腕，B 是左腕**。2026-12-22 已将真机开机脚本的腕相机入口统一到 `start_discovered_cameras.sh`，每个序列号只运行一套驱动：

| 页面名称 | 型号 / 序列号 | 彩色话题 | 深度话题 |
| --- | --- | --- | --- |
| 头部 | Gemini 335Lg / `CPBJ463000B6` | `/camera/head/color/image_raw` | `/camera/head/depth/image_raw` |
| 右腕 A | D405 / `260322274065` | `/camera/d405_260322274065/color/image_raw` | `/camera/d405_260322274065/depth/image_rect_raw` |
| 左腕 B | D405 / `260322276369` | `/camera/d405_260322276369/color/image_raw` | `/camera/d405_260322276369/depth/image_rect_raw` |

先在已加载 ROS 的机器人终端执行 `ros2 topic list`，并用 `ros2 topic hz <上表中的话题>` 确认有持续数据；检查后 Ctrl+C 退出。`f1_startup.service` 为 active 不保证序列号和命名空间正确，厂家旧腕相机配置曾使用其他序列号。

若厂家相机服务未运行，且确认没有手动相机进程占用设备，可先执行 `sudo systemctl start f1_startup.service`，再按真实序列号检查三路数据；不要同时启动多套进程。

若期望的两路腕流确实缺失，且没有其他进程占用对应设备，可运行：

```bash
# 机器人端；两路腕相机，后台运行，不产生机器人运动
bash /home/user/robot_smoke/start_discovered_cameras.sh
```

若此独立部署路径缺失，需从本仓库一起复制 `robot_smoke/start_discovered_cameras.sh` 和 `wrist_camera_processes.py`。它加载机器人相机工作区，按真实序列号启动彩色/深度流；脚本用进程及序列号检查已有驱动，识别其他命名空间下的同一设备，避免重复打开；已有同名驱动会复用，其他命名空间或重复驱动会明确拒绝继续启动。已有进程并不保证有新帧，仍需检查话题数据。

头部由厂家启动脚本运行。2026-12-23 已将真机 `/home/user/workspace/start_all.sh` 中的头部入口固定为 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`，与控制服务一致；其余 ROS 入口不变。仅当头部驱动未运行且设备未被占用时，可在单独机器人终端手动启动：

```bash
source /opt/ros/jazzy/setup.bash
source /home/user/workspace/camera/OrbbecSDK_ROS2/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch orbbec_camera head_gemini330.launch.py
```

不要对同一设备同时运行厂家进程和手动 launch。**先启动相机，再启动标定服务**，以便读取本次 SDK 深度单位和正常的图像时间戳。

### 3.4 步骤三：机器人端分别启动 8000 / 8001

若端口已有应用监听，先复用，不重复启动。否则打开两个 SSH 终端：

```bash
# 机器人终端 A：控制服务，保持运行
cd /home/user/inex_fastapi_demo
bash robot_demo/run_robot.sh
```

```bash
# 机器人终端 B：标定服务，保持运行
cd /home/user/inex_fastapi_demo
bash robot_demo/run_calibration_robot.sh
```

脚本加载 ROS Jazzy、iNex `install` 和 CycloneDDS，使用机器人 `robot_demo/.venv`。首次创建环境会安装依赖，需可访问软件源。机器人已有系统 OpenCV / SciPy / PyYAML / rclpy；**不要用电脑的 `opencv-python-headless` 安装流程覆盖机器人系统 OpenCV**。

默认监听机器人 `127.0.0.1:8000` 与 `127.0.0.1:8001`，通过隧道访问。首次只读联调可把控制命令改为 `bash robot_demo/run_robot.sh --read-only`，此时运动被禁用。两个服务各使用单进程，硬件服务不使用 `--reload` 或多 workers。

上述是前台启动，终端关闭会影响进程；长期托管需另配机器人端服务管理，不能依赖电脑的隧道 unit。不要在旧进程仍存活时再开第二个控制服务。

### 3.5 步骤四：电脑建立转发、登录

在电脑两个终端分别运行：

```bash
# 电脑终端 A
cd /home/test/ros2_ws
bash robot_demo/connect_robot.sh
```

```bash
# 电脑终端 B
cd /home/test/ros2_ws
bash robot_demo/connect_calibration.sh
```

脚本默认连接 `user@192.168.10.10`，获取真机 API token 并转发端口。前台隧道需保持终端运行；若本电脑 `inex-f1-tunnel.service` 已运行，脚本只更新密钥并显示地址，不重复绑定端口。

连接脚本会先通过 SSH 检查对应机器人端 `/healthz`，API 未运行时明确报错并给出启动命令，避免把“隧道在线”当成“网页服务已启动”。网址单独成行，点击/复制时不要包含中文分号等标点。

若终端中检查的是 `inex_ros.service` 或 `f1_startup.service`，那只说明控制驱动或相机服务运行，**还需确认本应用的 8000/8001 端口**。在机器人执行 `ss -ltnp '( sport = :8000 or sport = :8001 )'`；电脑执行 `curl --noproxy '*' http://127.0.0.1:8000/healthz`。只有 SSH 隧道监听、机器人端没有 API 监听时，浏览器会连接重置，隧道日志会出现 `connect failed: Connection refused`。机器人重启后，需按第 3.4 节重新启动两个应用服务；前台启动不要关闭终端。

| 电脑地址 | 用途 |
| --- | --- |
| <http://127.0.0.1:8000/> | 控制台：状态、全身关节、抬升、三路图像、RGB-D、末端 IK 和夹爪参考点 |
| <http://127.0.0.1:8001/> | 标定：内参、安装外参/手眼、深度验证、自动采样；新会话默认保存配对 RGB-D |
| <http://127.0.0.1:8000/docs> / <http://127.0.0.1:8001/docs> | 各自的交互式 API 文档 |

电脑执行 `cat robot_demo/.api-token-robot`，将内容填入网页登录框。先确认后端为 ROS 真机、22 个有效轴持续更新、三路彩色出图，且没有未结束任务。**页面能打开、健康接口返回成功、机器人反馈就绪，是三项不同检查。**

本电脑隧道状态：

```bash
systemctl --user status inex-f1-tunnel.service --no-pager
journalctl --user -u inex-f1-tunnel.service -n 30 --no-pager
```

新电脑可在配置好 `ssh f1` 免交互认证后，按 [有线说明](robot_demo/WIRED_CONNECTION.md) 安装 `robot_demo/systemd/inex-f1-tunnel.service`；也可一直使用前台连接脚本。

### 3.6 结束操作与关机

先等动作结束，或点击“停止并下电”，确认分区实际下电、无运行任务，再释放控制。自动标定先停止流程并确认停止完成。保存会话并导出测量记录后，再退出服务、断开隧道，按现场规程关机。断线后不会自动恢复已取消运动；重连要重新检查反馈、接管和预览。

## 4. 控制台操作（8000）

2026-12-23 已将头部 RGB-D 延迟和深度碎片显示修复部署到有线真机 8000。默认使用原生深度，配准在 RGB 选点时按需计算；可切换对齐补孔、原始空洞及自动/固定色阶。真机浏览器连续观察 30 秒，约 **8.02 新帧/s、处理耗时中位数 47 ms**，三模式选点均通过。已统一头部驱动与控制服务的 DDS 配置并固定到开机脚本；验证数据见 [头部显示修复记录](robot_demo/VALIDATION.md)。更新后用 `Ctrl+Shift+R` 刷新控制页。

### 4.1 布局、状态与统一接管

新版控制台把夹爪、22 轴状态/点动和腰部抬升收进左侧可滚动控制栏；工作区显式切换**关节控制 / 末端控制**，底部为运行日志。完整按钮说明、分区切换规则和排障见 [控制台操作说明](robot_demo/CONSOLE_GUIDE.md)。本版于 2026-12-22 部署到有线机器人 8000，完成真实图像、状态和不运动 SDK IK 联调；实机分区切换与运动验收仍待现场验证。

1. 等反馈正常，点击顶部“接管控制”。取得租约本身不上电；操作时按需准备目标分区。
2. 关节模式中设置 1～10° 步长（默认 1°）和速度，直接点击左侧对应关节 `− / ＋`。新版网页按需追加上电、保留已有分区；左右臂切换不再反复上下电。可选“双臂上电准备”一次准备两臂电源，不发送运动，两侧显示已上电。
3. 等当前动作完成再操作，不排队。末端模式仍显示全部关节状态，点动按钮禁用，切回关节模式可调整。
4. 结束点击同一按钮“已接管·释放控制”，或使用“停止并下电”，观察清理与实际上电反馈。

支持多个分区同时保持上电，仍按当前 ROS 驱动全局 BUSY 的约束逐条执行 PTP/IK；遥操的双臂 ServoJ 属于另一执行通道。外部上电、超限、反馈/模式/看门狗异常及下电未确认会阻止动作。网页每秒续约，默认租约 5 秒；切后台/离开主动释放并清理所有会话分区。旧 API 缺省保留单分区策略；新网页发送 `automatic_power:true,power_policy:"retain"`。详细原因、状态字段及停止清理见 [多分区电源与双臂控制](robot_demo/POWER_SESSION.md)。

### 4.2 夹爪与腰腿整体抬升

**手臂准备位复位**位于左栏夹爪下方：选择单臂或双臂，先预览当前起点到准备位的分段路径，再确认现场空间并一键执行。目标为大臂相对躯干下垂、小臂向前（左 `[90,90,-90,90,0,0,0]°`，右 `[-90,90,90,90,0,0,0]°`）；双臂依次运动，每段检查实际到位，结束下电。保持腰部、头部及夹爪开口；腰部倾斜会影响对地水平程度。定义、限位和首次使用说明见 [手臂准备位说明](robot_demo/ARM_READY.md)。

夹爪位于左栏最上方，分别选择左右与开口 0～100%，0 闭合、100 张开，再点击设置。无需手臂上电，首次设置可能初始化；异步下发成功不等于硬件到位。

整体抬升位于左栏最后。J1～J3 联动保持躯干姿态和 J4/J5；输入为**从当前姿态额外升高 1～30 cm**，默认 5 cm。可先“检查路径”，再执行。统一接管模式会自动确认其他本服务分区下电，再运行分段抬升，结束躯干下电，无需重复手动上电。

高度来自 `base_link` 下 URDF FK。速度 0.1～2%，每段不超过 5 cm；输入范围不保证任意姿态都能完成整个升高量。超限与到位超时仍取消后续段，不放宽门限。最低停靠位超限恢复保留原 CLI 专用流程，网页不绕过检查。报告见 `/api/waist/last-report`。

### 4.3 四路实时感知与头部选点

四宫格上排为头部 RGB / 配准深度，下排为左腕 B / 右腕 A。自动更新与重试，不需要点击刷新；不代表三台相机硬件同步。头部配准采用原始分辨率与 depth→color 内部变换，不能把原始深度按相同像素直接当彩色深度。

点击头部 RGB 或配准深度的实体表面内部，显示该图像采集时刻的 **base_link XYZ（mm）**、时间和像素，画面继续实时更新。坐标计算仍要求有效外参/内参、图像/关节时间匹配及停稳；否则看图但不输出点坐标。配准或外参不可用时降级为原始 RGB / 深度，明确标注不可选点。

选点可直接“填入末端目标”，默认叠加基座 Z +50 mm（展开工具设置可改）；填入不会执行动作，偏移也不是避障规划。选点结果和重要信息可通过底部日志导出，旧参考误差/夹爪模型对比面板已从主页面移除。

### 4.4 末端绝对 / 相对控制

1. 切换“末端控制”，选择左右臂。起点卡显示实际位姿；选择绝对 XYZ 或相对 ΔXYZ，单位 mm，相对参考可选基座或当前工具轴。
2. 默认保持方向；展开工具设置可填法兰局部 TCP 偏移或基座下绝对 RPY。默认零偏移控制 URDF 法兰原点，不是已标定的夹指尖；link7→法兰 110.5 mm 已计入 FK，不能重复填入。
3. 点击“① 规划 IK 路径”，查看起点、终点、三维/XY/XZ 路径和每段 XYZ、关节目标/变化。该步骤不上电或运动。
4. 审阅并勾选现场确认，接管后点击“② 执行路径”；按需自动给对应手臂上电，每段实际到位才继续。
5. 参数或任一分区反馈变化超过 0.2°、规划超过 45 秒需要重规划。失败取消剩余段，结束释放控制。

总目标 ≤300 mm，先分为每段 ≤100 mm 分别做 IK，以前段解作为下一段 seed；每段关节变化 ≤min(10°, 服务上限)，必要时继续细分，最多 64 段，总姿态变化 ≤10°。**全部分段预检通过后才执行**；实际分段数可能多于位移÷100 mm。

执行为关节 PTP，路径是插值 FK 示意，TCP 不保证直线，未提供环境/自碰撞规划。软件停止不能替代物理急停。原理、单位和历史验证见 [PERCEPTION_CONTROL.md](robot_demo/PERCEPTION_CONTROL.md)。

### 4.5 运行日志

底部持续显示关键控制信号、分区切换、IK 规划、分段到位及失败原因。支持 INFO/WARN/ERROR 筛选，DEBUG 展示额外 IK 细节；可展开任务详情并导出 JSON。服务端/页面各保留最近 500 条，服务重启或超容量会淘汰早期记录，重要任务应主动导出。只读日志 API 为 `/api/logs?after=0&limit=200`，需要原有认证。

## 5. 相机标定工作台（8001）

### 5.1 标定对象与准备

棋盘为 **横向 8 × 纵向 5 个内角点，方格边长 100 mm**，共 40 个角点；内角点数不同于格子数。每台相机分别建会话，核对序列号、分辨率、工作类型和棋盘规格，建立后配置锁定。

| 类型 | 采集条件 | 输出与用途 |
| --- | --- | --- |
| 彩色内参验证 / 拟合 | 可移动棋盘，覆盖图像四角、距离和倾角 | 验证 CameraInfo，或产生候选 K/D/R/P |
| 头部安装外参 | 棋盘和底盘固定，多方向移动头部 | `Head_link → head_color_optical_frame` 固定变换 |
| 左/右腕手眼 | 棋盘和底盘固定，对应手臂改变姿态 | 对应法兰 → 彩色光学系固定变换 |
| 深度平面 / 尺度 | 平整目标和独立距离基准，核对原始单位 | 噪声、平面误差、应用层尺度/偏置候选 |

棋盘有 180° 角点编号歧义。在固定物理内角点旁做标记，紫色原点必须始终对应它；程序不会自动识别贴纸，必要时反转角点顺序。手眼/安装外参采集中板或底盘移动了，应重新建会话。

### 5.2 手动采集、求解和导出

1. 检查完整检测 **40/40**、清晰无反光，并确认图像/反馈匹配及停稳。
2. 采训练样本，再切“独立验证”采不同姿态；验证图不参与拟合。内参建议 20～40 + 5～10 张，手眼建议 20～30 + 5～10 张，最低 12 + 3 张，另需满足覆盖和旋转激励。
3. 内参先验证现有参数，再决定是否拟合；手眼可用 Park 并比较其他方法。检查单张样本、独立验证和固定板残差。
4. 排除/改分组/反转原点后重新求解，旧结果会过期。
5. “导出” ZIP，保存原始 PNG、`session.json`、结果和候选 YAML。

**使用末端遥操作标定腕部：** 右腕 A 选右法兰，左腕 B 选左法兰。8001 安装外参会话的“遥操作采集助手”显示完整角点、24+6 建议数量、九宫格覆盖、棋盘倾角散点和补采建议。可在 8000 末端模式或外部遥操作程序中调姿，停稳后点击采集；手动采集不接管控制权。两个网页建议放在独立窗口并排显示，控制页切到后台标签仍会按原规则停止/释放。求解前检查同步/停稳和多轴激励，求解后增加算法对比、训练子集稳定性与独立验证评估，可导出质量 JSON。本版已适配有线真机，部署不清空原图/会话、不重启 8000；腕部多姿态数据与实物精度仍需现场验收。步骤、阈值及坐标方向见 [腕部遥操作外参标定](robot_demo/calibration/TELEOP_HANDEYE.md)，只读联调结果见 [标定验证记录](robot_demo/calibration/VALIDATION.md)。

`candidate_pass` 只是当前数据和阈值下的候选初筛；固定板一致性不等于绝对定位精度，仍需独立实物和任务距离验证。深度已知距离须从**深度光心沿光轴 Z**量到目标平面，不能以外壳或彩色镜头为基准。

### 5.3 自动采集与标定

1. 在控制台把对应分区调到能完整看到固定棋盘的起点，再全部下电、释放控制。
2. 标定页建立**空的**彩色内参或安装外参会话，核对棋盘/底盘固定和原点。
3. 选采样关节：头部 J1～J3，腕部为对应手臂 J5～J7。默认视觉反馈自适应覆盖，可选 3×3 / 4×4 网格，常用活动半径 30°、单步上限 4°、速度上限 3%、停稳等待 0.5 s、24 训练 + 6 验证。活动范围会与软限位求交；程序根据实际角点覆盖、中心和倾角动态选姿态，边缘或模型不确定时减速。
4. 点击“生成轨迹预览（不运动）”，审阅自适应活动范围、最大步长 / 速度和候选示意。旧固定扫描仍可选择，需审阅全部目标及中间轨迹。改变配置或起点后重新预览。
5. 确认工作空间和急停条件并勾选现场确认，再开始。8001 通过 8000 独占租约运动、停稳、保存实际反馈、采集并求解。
6. **保持发起任务的标定页在前台。切换窗口/标签、最小化、刷新或关闭可能使流程取消。** 异常/停止保留已采样本，不自动续跑，失败也不会自动返程。
7. 正常完成可经检查的路径返回起点，随后下电/释放并求解。覆盖、视角记忆及实际步骤随会话和 ZIP 保存，刷新不会恢复运动。提前取消且样本足够时，可点“用已采样本求解（不运动）”，仍需满足数量和多轴激励。

自动流程仍需人工固定棋盘、检查可见范围和审阅路径，没有环境/自碰撞规划。不能仅凭幅度输入合法直接启动。自适应使用步骤、覆盖指标、1% / 3% / 5% 速度档位及局限见 [ADAPTIVE_CAPTURE.md](robot_demo/calibration/ADAPTIVE_CAPTURE.md)。

### 5.4 当前头部外参与新结果应用

8000 当前使用 [head_extrinsics.yaml](robot_demo/config/head_extrinsics.yaml)，来源 **`head auto ex 1 · J3修正`**，会话 ID `d58a0d063f534b3793976a01f8bdddf3`，第 32 修订。25 训练 + 7 独立验证，Park 方法，验证最大分散约 1.576 mm / 0.124°；这不是实物绝对定位验收结果。早期 `head auto 4` 是历史数据，不应自动替代当前来源。

J1/J2 同号、J3 反号仅用于**标定/感知 FK 的反馈→URDF 映射**，不改变真机命令、反馈零点或软限位。映射绑定 URDF 指纹，换模型必须重核。

**8001 求解成功不会自动更新 8000 外参。** 应用新候选时：

1. 导出并备份原会话/原图，核对 ROS 真机、未过期、序列号和分辨率一致。
2. 核对 URDF、全身分组和映射版本，用独立验证及实物点检查。
3. 备份现有 `robot_demo/config/head_extrinsics.yaml`，按其完整结构更新安装矩阵、来源、CameraInfo、深度单位和运动学指纹。`candidate_handeye.yaml` 不一定含感知所需全部字段，不能直接覆盖完整配置。
4. 无控制租约、全部下电、无动作/自动采集时部署配置并重启 8000；检查 `/api/config` 感知就绪，再做同一物理点的多姿态测量。

变换方向为 `p_G = G_T_C × p_C`，基座点为 `B_T_G(q) × G_T_C × p_C`；G 是安装参考，C 是彩色光学系。配置矩阵的平移使用 **m**，页面输出再转为 mm。结果不会写 EEPROM 或自动发布 TF；接入已有 TF 树还需换算安装桥接，避免 optical child 被重复指定父帧。按钮和旧会话重建规则见 [WEB_EXTRINSICS.md](robot_demo/calibration/WEB_EXTRINSICS.md)。

## 6. API 与 Python client

8000/8001 均提供 `/docs` 和 `/openapi.json`。HTTP 使用 `Authorization: Bearer <API_TOKEN>`；网页登录用同源 HttpOnly Cookie。运动另需 `X-Control-Lease`，认证和控制权是两层机制。

| 服务 / 接口 | 用途 |
| --- | --- |
| 8000 `GET /healthz`、`GET /api/config` | 存活、后端和功能就绪原因；healthz 不要求认证 |
| 8000 `GET /api/state`、`WS /ws/state` | 全身状态、关节、限位、租约、上电和任务信息 |
| 8000 `/api/control/lease`、`/api/control/heartbeat` | 接管/释放与续约 |
| 8000 `/api/control/power-on`、`/power-off`、`/jog`、`/stop` | 上下电、点动、停止，后三项同样带 `/api/control` 前缀 |
| 8000 `POST /api/waist/preview`、`POST /api/control/lift` | 抬升预览与执行 |
| 8000 `GET /api/cameras/{key}/stream.mjpg` | 三路概览，key 为 head / wrist_a / wrist_b |
| 8000 `GET /api/perception/head/frame`、`POST /api/perception/head/point` | 配准 RGB-D 与像素反投影 |
| 8000 `GET /api/endpoint/state`、`POST /api/endpoint/preview`、`POST /api/control/endpoint` | 末端状态、IK/路径预览、执行 |
| 8000 `GET /api/gripper/references` | 模型参考点定义与来源 |
| 8000 `GET /api/jobs/{id}` | 控制任务最终状态和结果 |
| 8001 `GET /api/status`、`GET /api/live/{camera}` | 相机、模型、棋盘和时间匹配 |
| 8001 `/api/sessions`、`/{id}/capture`、`/{id}/solve`、`/{id}/export.zip` | 会话、采样、求解、导出，后三项带 `/api/sessions` 前缀 |
| 8001 `GET /api/jobs/{id}` | 标定求解状态，与 8000 任务独立 |

控制返回 HTTP 202 / job 表示已接收，不表示到位；必须等最终状态和反馈。停止同样是异步请求，需确认 `control.stopping=false`、实际分区下电及错误信息。字段以对应服务 OpenAPI 和专题文档为准。

电脑侧只读 client：

```bash
cd /home/test/ros2_ws
.venv-robot-demo/bin/python -m robot_demo.client.receiver \
  --url http://127.0.0.1:8000 \
  --token-file robot_demo/.api-token-robot \
  --count 20 --save-images robot_demo/captures
```

输出 JSON Lines，`--full` 显示完整状态；图像写入 `head.jpg`、`wrist_a.jpg`、`wrist_b.jpg`。默认不接管、不运动。二次开发可用 `RobotClient` 的状态、控制上下文、点动和抬升方法，新增接口可通过通用 request 调用，见 [应用 README](robot_demo/README.md)。

单位：网页/业务接口位置 **mm**、角度 **°**，腰部输入 **cm**；ROS 运动学内部通常 **m/rad**。JSON 四元数明确用 **xyzw**，SDK 原生可能为 wxyz，不能直接交换数组。`base_link` 是整机基座系，底盘移动后空间参考会变化。

## 7. 命令行工具与本地模拟

### 7.1 独立真机工具

电脑先做只读查询，无需停止网页服务：

```bash
bash robot_smoke/robot.sh status
bash robot_smoke/robot.sh joints
```

手动关节/夹爪和专用抬升使用硬件进程锁，**使用前先停止 8000 并结束自动标定**；手动菜单的 `--check` 也需遵守控制锁要求。

```bash
# 电脑端：启动菜单先读取，显式 on/动作命令才运动
bash robot_smoke/manual_control.sh
# 只做专用腰部路径预览，加 --execute 才实际执行
bash robot_smoke/waist_control.sh --height-cm 1
```

菜单 `l/r/h/b` 选分区、`j N` 选轴、`on/off` 上下电、`+1` 或 `=20` 相对/绝对角度；`gl/gr` 选夹爪，`init` 初始化可能动作，`open 80` 是开口百分比。夹爪反馈/停止能力有限，详见 [robot_smoke/README.md](robot_smoke/README.md)。

CLI 腰部工具目前单次最多 10 cm；网页腰部 1～30 cm，末端 300 mm，三者是不同入口的限制，不能混用。

### 7.2 不连接硬件的 mock 练习

新电脑需 Python 3.11+，先建本地环境；以下安装仅用于电脑：

```bash
cd /home/test/ros2_ws
python3 -m venv .venv-robot-demo
.venv-robot-demo/bin/python -m pip install -r robot_demo/calibration/requirements-local.txt
```

电脑两个终端分别启动：

```bash
bash robot_demo/run_mock.sh --port 8010
```

```bash
bash robot_demo/run_calibration_mock.sh --port 8011 --control-url http://127.0.0.1:8010
```

打开 <http://127.0.0.1:8010/> 和 <http://127.0.0.1:8011/>，密钥读取 `robot_demo/.api-token`。标定 mock 的 `--control-url` 必须对应 mock 控制端，不能沿用默认真机转发的 8000。页面和图像有 MOCK 标记，数据保存在 `calibration_data/mock/`；硬件连接失败不会自动退回 mock。

## 8. 开发、部署与验证

### 8.1 环境与机型依赖

机器人当前为 ROS 2 Jazzy、aarch64、系统 Python 3.12，使用 `rmw_cyclonedds_cpp`；应用 venv 继承系统 ROS/OpenCV 包。电脑开发环境为 `.venv-robot-demo`，可做无 ROS 的数值和 mock 测试。运行依赖见 `robot_demo/requirements.txt`，电脑图像依赖见 `calibration/requirements-local.txt`；`requirements-tested.txt` 是历史实测版本，不是完整系统镜像。

新装机器人还需 [单点运动心跳桥接](robot_demo/driver_patch/README.md)：`/inex/send_single_point_heartbeat` 必须由发起动作的同一个 SDK client 续期运动 token，网页租约不能替代。现有机器已安装，勿重复盲目打补丁；更换驱动版本先核对适配。

换机型须同时核对分组、有效轴、URDF、反馈映射、SDK FK、相机身份和安装外参。只修改一个 URDF 路径或放宽参数不能完成迁移。

### 8.2 部署入口与作用范围

部署前结束动作/自动采集、全部下电并释放控制，保留代码版本和配置备份。普通连接/部署脚本可用 `INEX_SSH_TARGET=user@其他IP` 覆盖默认有线目标。

| 电脑端脚本 | 用途及限制 |
| --- | --- |
| `bash robot_demo/deploy_robot.sh` | 上传应用并安装 venv 依赖，保留数据/token；**不会停止或重启旧控制进程，也不会替使用者检查租约**。更新前停相关服务，更新后按第 3 节启动 |
| `bash robot_demo/deploy_calibration.sh` | 更新并重启 8001，保留会话/原图和 8000；采集或求解中拒绝更新 |
| `python3 robot_demo/deploy_endpoint_segments.py` | 分段 IK 的完整更新，依赖 `ssh f1`、已运行的 8000/8001 和空闲/下电条件，含规划/执行/进度/网页的配套备份与回退；不是全新安装器。旧 `deploy_endpoint_limit.py` 已兼容转向此入口 |
| `robot_demo/config/build_gripper_references.py` | PC 从 URDF/STL 重建模型表面点；修改模型后需一致性核对，不是 TCP 实物标定 |

服务退出后再启动新进程，确保一个硬件控制实例。前端更新后 Ctrl+Shift+R 刷新。回退需恢复匹配的代码、配置、模型和映射；标定数据另行保留，不要为修服务清空样本。

### 8.3 开发验证

文档修改检查命令、链接和配置一致性；改控制逻辑则做相应离线/mock 测试。完整回归示例：

```bash
.venv-robot-demo/bin/python -m pip install pytest
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv-robot-demo/bin/python -m pytest \
  robot_demo/tests robot_demo/calibration/tests -q
.venv-robot-demo/bin/python -m pytest \
  robot_smoke/test_joint_control.py robot_smoke/test_waist_kinematics.py -q
```

**新克隆不一定有全部夹具。** 部分标定测试读取 Git 忽略的 `robot_demo/artifacts/camera_calibration_20261216/`（`robot.urdf`、`robot_model.yaml`）和 `robot_demo/artifacts/auto_cancel_28_samples_20261217/session.json`，需从维护者交接备份恢复，不能把缺文件当成算法失败。

浏览器测试另需 Playwright/Chromium，入口和证据见各目录 `VALIDATION.md`。模拟通过不等于实机动作或绝对精度通过。既有感知/末端联调含实机只读选点和 IK/FK 检查；新增末端能力的实机执行及实物精度应另行验收，不以 UI 或数值回代代替。

## 9. 数据、备份与交接清单

### 9.1 需要保留的数据

| 数据 | 位置与保留方式 |
| --- | --- |
| 实机原始标定会话 | 机器人 `/home/user/inex_fastapi_demo/robot_demo/calibration_data/ros/<会话ID>/`，含 session.json、原图和历次结果；网页导出 ZIP 后另存电脑 |
| 模拟会话 | 电脑 `robot_demo/calibration_data/mock/`，不得混用实机候选 |
| 当前生效感知配置 | `robot_demo/config/head_extrinsics.yaml`、`gripper_references.json`，连同模型/映射保存 |
| 动作与验证证据 | 机器人 `robot_demo/artifacts/lifts/`、`endpoint_moves/`；其余 artifacts 和 smoke 报告按来源归档 |
| 浏览器测量 | 选点/夹爪对比需手动导出 JSON，刷新丢失未导出记录 |
| 环境版本 | Git 提交及未提交差异、ROS/SDK/驱动版本、模型/YAML 指纹、相机身份、网络配置 |

**Git 仓库不是完整实验备份。** `calibration_data/`、`artifacts/`、大部分 smoke 报告、captures、token、venv、构建结果和 zip 均有忽略规则；克隆不会恢复它们。不要只交外参矩阵而遗漏原图、实际关节、时间戳、内参、映射和模型版本。

### 9.2 日志位置

- 8000/8001 前台日志在启动终端；部署工具后台启动时通常写机器人 `robot_demo/server.log`、`robot_demo/calibration_server.log`，按实际启动方式确认。
- 厂家服务：`journalctl -u inex_ros.service`、`journalctl -u f1_startup.service`；驱动日志还在 `/home/user/workspace/logs2/inex_ros_driver_*.log`。
- 厂家相机：`/home/user/workspace/logs2/head_camera.log`、`right_wrist.log`、`left_wrist.log`。
- 辅助腕相机：机器人 `/tmp/inex_smoke_20261215/d405_<序列号>.log/.pid`，重启可能清理。
- 电脑隧道：`journalctl --user -u inex-f1-tunnel.service`；CLI 看门狗：机器人 `/tmp/inex_manual_*/watchdog.log`。

### 9.3 交接检查单

- [ ] 仓库代码、未提交改动说明、RealSense 对应源码版本，以及单独的数据/测试夹具备份齐全。
- [ ] 接手电脑可配网、SSH、启动/连接两个服务，知道 token 来源并配置自己的 SSH 凭据。
- [ ] 已记录机器人内部网卡、厂家服务、ROS 工作区、心跳补丁和模型路径。
- [ ] 三台相机身份、A/B 左右、棋盘规格、当前外参及来源会话完整交接。
- [ ] 演示只读状态、三路图像、RGB-D、IK 预览、手动/自动标定和导出；运动演示按现场条件另行确认。
- [ ] 能区分“API 接收”“模型/IK 通过”“编码器到位”“实物精度验收”，知道后台取消和故障恢复步骤。
- [ ] 清楚当前未提供底盘控制、网页夹爪开合、通用避障规划、已标定 TCP 或正式绝对定位精度结论。

## 10. 常见故障

按“物理网络 → SSH → 驱动/相机 → API → 隧道/认证 → 功能门限”排查，避免放宽门限掩盖上游问题。

| 现象 | 检查与处理 |
| --- | --- |
| ping 不通、NO-CARRIER | 查开机、网线/端口，电脑是否 `192.168.10.20/24`，路由是否走有线；换电脑先核实接口名 |
| SSH 可用，8000/8001 连接失败 | 机器人 `ss -ltnp` 查监听，电脑查隧道；隧道不能代替 API 启动；检查端口是否被占用 |
| `run_robot.sh` 启动报“没有新鲜反馈：/inex/joint_states” | 先检查实际消息是否持续到达；`inex_ros.service` 显示 active、话题名存在都不能证明反馈正常。检查 `journalctl -k -b` 的 EtherCAT / SDO 错误和从站状态。2026-12-24 曾因从站 13（右臂 J5）SDO 初始化无响应、停在 PREOP，导致总线计数 69/72、无关节反馈而启动失败。先在全身下电和现场确认条件下处理总线，再启动 API；不伪造关节数据或放宽新鲜度检查 |
| 页面打开，状态和全部图像为空 | 确认 ROS 后端，查 system_status/joint_states；机器人内部须保留 `192.168.127.170/24`。若既有 agv-static 未激活且地址缺失，可在机器人执行 `nmcli connection up agv-static` 恢复原配置，勿改成调试网段 |
| 头部有图，两腕没图或频繁卡顿 | 核对序列号、命名空间及是否同一设备有两套驱动。2026-12-22 曾出现厂家 right_wrist/left_wrist 与辅助 d405_序列号同时打开设备，导致反复 USB 重连、无帧和巨量日志。每序列号只保留一套；用 tail 读日志末尾，勿全文加载大日志，恢复后实测帧率/断流再判断硬件 |
| 401 / 登录无效 | 用 `.api-token-robot`，不是 SSH 密码或 mock token；重新运行连接脚本取得当前密钥 |
| 看门狗已退出、无法接管 | 全部下电、无任务/自动采集后，退出旧 8000 再重启 run_robot.sh；刷新网页不能恢复已退出的看门狗，旧租约不会续用 |
| 点动报心跳 code=1，刚上电就停止 | 1 表示 SDK 没有活跃运动 token，不等于关节超限。2026-12-23 实例为控制器碰撞报警锁存 `0x6`，运动先被拒绝，心跳又覆盖了原始错误。新版优先显示 MoveTo 失败；在厂家界面核对报警、现场确认接触已解除后手动报警复位，再重新接管。反馈正常/无 fault_part_mask 不保证碰撞锁存已清除；不通过禁用碰撞检测或放宽限位恢复 |
| 开始动作后不动、到位超时 | 保留 job、反馈和动作报告，查运动心跳桥接、模式/故障。历史有 SDK 单点心跳超时，不能靠延长等待或放宽误差解决 |
| 当前反馈超限 / 预览限位余量不足 | 核对姿态、机型和轴；减小幅度或换起点。最低停靠位仅用已验证专用流程，不修改限位/零点 |
| 自动采样按钮不可用 | 检查空会话、完整棋盘、有效预览、现场确认、8000 在线和无其他租约；配置/起点变化需重预览 |
| 未采完就 cancelled | 发起页是否切后台/切窗口/刷新，或网络/心跳中断；样本保留，满足条件可只求解，不自动恢复运动 |
| 40/40 仍不能采样 / 选点 | 查时间差和停稳；系统校时后头部曾出现时间戳偏差。排查时间源，必要时停机条件下重启相关相机，不伪造时间戳 |
| 求解新外参，控制台仍是旧来源 | 8001 不自动应用到 8000，按第 5.4 节更新完整配置，空闲下电时重启控制服务 |
| 模型/CameraInfo/映射不匹配 | 核对序列号、分辨率、URDF SHA 和 J3 映射；旧样本须有完整原始关节才可重建到新会话，不直接混用 |
| 选点失败 / 夹爪差值异常 | 无效深度、边缘/反光、遮挡、过期或未停稳；确认 D/U 同一实体表面，M 不是表面，差值还含 CAD/开口误差 |
| 系统代理导致本地 API 异常 | loopback 应直连，可设置 `NO_PROXY=127.0.0.1,localhost`，Python 客户端检查代理设置 |
| 新克隆测试缺历史文件 | 从交接备份恢复第 8.3 节夹具，忽略目录中的数据不会随 Git 交付 |

## 11. 详细文档索引

| 文档 | 适用场景 |
| --- | --- |
| [应用 README](robot_demo/README.md) | 部署细节、API 和 Python client |
| [有线连接与服务恢复](robot_demo/WIRED_CONNECTION.md) | 固定 IP、自动隧道、内部网卡和看门狗 |
| [腕相机等待/卡顿排查（2026-12-22）](robot_demo/docs/腕部相机卡顿排查_20261222.md) | 重复驱动、metadata 占用、USB 重连、实际帧率/延迟和统一启动 |
| [感知与末端控制](robot_demo/PERCEPTION_CONTROL.md) | RGB-D、坐标、TCP、夹爪参考点、10 cm 分段 / 30 cm 总目标与精度验证 |
| [标定工作台](robot_demo/calibration/README.md) | 内参、手眼、深度完整流程和 API |
| [网页外参求解](robot_demo/calibration/WEB_EXTRINSICS.md) | 头部会话、J3 映射、新求解和旧会话重建 |
| [厂家参数只读导出](robot_demo/calibration/PARAMETER_EXPORT.md) | 已有内参、相机内部外参和导出文件 |
| [运动心跳桥接](robot_demo/driver_patch/README.md) | SDK token 和 ROS 桥接补丁 |
| [独立联调工具](robot_smoke/README.md) | CLI 关节、夹爪、抬升、最低位恢复和采样 |
| [历史操作说明 V1.1.2](robot_demo/docs/iNex机器人操作说明_V1.1.2.md) | 早期接口背景，新增功能/默认连接以当前说明为准 |
| [历史相机参数与标定指南](robot_demo/docs/iNex相机参数检查与标定指南_20261216.md) | 当时的厂家参数检查与标定设计依据 |
| [接口与功能验收报告（2026-12-15）](robot_smoke/reports/iNex机器人接口与功能验收报告_20261215.md) | 早期实测结果；新克隆缺文件时从交接报告备份取得 |
| [控制验证](robot_demo/VALIDATION.md)、[标定验证](robot_demo/calibration/VALIDATION.md)、[自动标定验证](robot_demo/calibration/AUTOMATION_VALIDATION.md) | 各阶段测试范围和局限，日期记录不能当实时在线状态 |
