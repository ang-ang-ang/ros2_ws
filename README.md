# F1 机器人开发与联调工作区

本项目用于 F1 机器人的 ROS 2 接入、状态读取、关节与夹爪控制、相机图像查看及标定，同时保存机器人 URDF 和网格资产。本地项目根目录为 `/home/test/ros2_ws`。

## 1. 机器人连接信息

| 项目 | 信息 |
| --- | --- |
| 机器人 | F1 |
| 网络环境 | **网线直连（默认）** |
| 电脑有线网卡 | `enp4s0` |
| 电脑有线 IP | `192.168.10.20/24`，不设默认网关 |
| 机器人 IP | `192.168.10.10` |
| SSH 用户名 | `user` |
| SSH 登录地址 | `user@192.168.10.10` |
| SSH 密码 | `1` |

电脑通过网线直连机器人；有线连接配置为 `f1-wired`，固定地址 `192.168.10.20/24`、自动连接，Wi-Fi 可继续用于上网。可以先检查连通性，再登录机器人：

```bash
ping -c 3 192.168.10.10
ssh user@192.168.10.10
```

如需在此电脑重新应用有线配置，执行 `bash robot_demo/configure_wired.sh`，按提示输入电脑管理员密码。配置脚本仅调整指定有线口，无需关闭 Wi-Fi。

出现 SSH 密码提示时输入 `1`。SSH 密码与下文网页使用的 API 访问密钥是两项不同的凭据。

## 2. 真机上的重要目录

以下路径均位于机器人上，需 SSH 登录后访问：

| 路径 | 用途 |
| --- | --- |
| `/home/user/workspace/camera/ros2_ws` | 真机 ROS 2 工作区，包含源码及编译结果 |
| `/home/user/f1_rokae_teleop` | 仿真相关项目，包含机器人 URDF 及配套资产 |
| `/home/user/inex_fastapi_demo` | 已部署的 FastAPI 机器人控制与相机标定程序 |
| `/home/user/robot_smoke` | 真机状态检查、手动控制及相机启动等联调工具 |

进入真机 ROS 2 工作区并加载编译后的环境：

```bash
# 在机器人 SSH 终端中执行
cd /home/user/workspace/camera/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# 查看当前运行的节点与话题
ros2 node list
ros2 topic list
```

查看仿真项目及模型资产：

```bash
# 在机器人 SSH 终端中执行
cd /home/user/f1_rokae_teleop
ls
```

具体启动方式以对应项目内的说明和 launch 文件为准。

## 3. 本地项目目录

| 目录 | 内容 |
| --- | --- |
| `src/` | 本地 ROS 2 源码，当前包含 RealSense ROS 驱动 |
| `build/`、`install/`、`log/` | 本地 ROS 2 工作区的构建、安装及日志目录 |
| `robot_demo/` | FastAPI server、Python client、HTML 机器人控制界面 |
| `robot_demo/calibration/` | 相机标定服务、网页、采集与求解代码 |
| `robot_demo/docs/` | 机器人操作说明、相机参数与标定指南 |
| `robot_smoke/` | 状态检查、手动关节与夹爪控制、腰部抬升工具及验收报告 |
| `huaqin_20260924/` | 本地机器人 URDF 与 STL 网格资产 |

本地 `/home/test/ros2_ws` 与真机 `/home/user/workspace/camera/ros2_ws` 是两台设备上的独立工作区，文件修改不会自动同步。

## 4. 网页控制与状态查看

控制服务和标定服务运行在机器人上，电脑通过 SSH 端口转发访问。

| 页面 | 电脑访问地址 | 功能 |
| --- | --- | --- |
| 机器人控制页 | <http://127.0.0.1:8000/> | 实时关节角度、状态、三路图像、关节步进和腰部整体抬升 |
| 相机标定页 | <http://127.0.0.1:8001/> | 棋盘采集、内参验证与拟合、安装外参/手眼、深度验证及自动采样 |

机器人端服务已运行时，在电脑的两个终端中分别执行：

```bash
# 电脑终端 1：控制页转发
cd /home/test/ros2_ws
bash robot_demo/connect_robot.sh
```

```bash
# 电脑终端 2：标定页转发
cd /home/test/ros2_ws
bash robot_demo/connect_calibration.sh
```

本电脑已安装 `inex-f1-tunnel.service` 用户服务，登录后自动建立两路有线转发并在断线后重试。该服务运行时，上述脚本会直接显示访问地址；其他电脑使用前台转发时，需保持终端运行。完整网络和服务配置见 [有线直连说明](robot_demo/WIRED_CONNECTION.md)。网页登录所需 API 密钥可在电脑终端查看：

```bash
cat /home/test/ros2_ws/robot_demo/.api-token-robot
```

机器人重启后，如果服务尚未运行，在两个机器人 SSH 终端中分别启动：

```bash
# 机器人终端 1：控制服务
cd /home/user/inex_fastapi_demo
bash robot_demo/run_robot.sh
```

```bash
# 机器人终端 2：标定服务
cd /home/user/inex_fastapi_demo
bash robot_demo/run_calibration_robot.sh
```

查看状态和图像不会自动上电；运动需要在页面接管控制或确认自动采样。自动采样需先通过轨迹预览，运行期间保持标定页在前台及网络连接稳定。心跳超时会停止并释放控制，不会自动恢复运动；关节起始姿态变化后应重新预览。

## 5. 相机与标定板

| 页面名称 | 相机 | 序列号 |
| --- | --- | --- |
| 头部相机 | Gemini 335Lg | `CPBJ463000B6` |
| 右腕相机（A） | RealSense D405 | `260322274065` |
| 左腕相机（B） | RealSense D405 | `260322276369` |

现有棋盘格标定板为 **8 × 5 个内角点，方格边长 100 mm**。内角点数量与格子数量不同，创建标定会话时按内角点填写。

## 6. 本地 URDF 与夹爪资产

整机模型描述为 [huaqin_20260924.urdf](huaqin_20260924/urdf/huaqin_20260924.urdf)，网格位于 [meshes/](huaqin_20260924/meshes/)。夹爪对应文件如下：

| 所属 | 两片夹指网格 |
| --- | --- |
| 右手 | [R_D_Claw_Link.STL](huaqin_20260924/meshes/R_D_Claw_Link.STL)、[R_U_Claw_Link.STL](huaqin_20260924/meshes/R_U_Claw_Link.STL) |
| 左手 | [L_D_Claw_Link.STL](huaqin_20260924/meshes/L_D_Claw_Link.STL)、[L_U_Claw_Link.STL](huaqin_20260924/meshes/L_U_Claw_Link.STL) |

本地这份 URDF 中的四个夹爪关节目前为 `fixed`；显示夹爪开合运动需要另外核实并配置运动关节。真机夹爪接口的手动控制说明见下方联调工具文档。

## 7. 详细文档

- [FastAPI 控制 Demo：部署、启动与 API](robot_demo/README.md)
- [机器人操作说明 V1.1.2](robot_demo/docs/iNex机器人操作说明_V1.1.2.md)
- [状态检查、手动关节/夹爪控制与腰部抬升](robot_smoke/README.md)
- [机器人接口与功能验收报告](robot_smoke/reports/iNex机器人接口与功能验收报告_20261215.md)
- [相机参数检查与标定指南](robot_demo/docs/iNex相机参数检查与标定指南_20261216.md)
- [相机标定工作台](robot_demo/calibration/README.md)
- [网页外参求解步骤与头部 J3 映射](robot_demo/calibration/WEB_EXTRINSICS.md)
- [感知选点、基座坐标与末端 IK 控制](robot_demo/PERCEPTION_CONTROL.md)
