# 只读相机参数导出

本目录工具读取当前 CameraInfo、TF 和 SDK 出厂内部外参，不启动运动、不写标定、不重置相机、不启动新的图像流。操作和标定方法见 `../docs/`。

在机器人上执行 ROS 导出：

```bash
source /opt/ros/jazzy/setup.bash
source /home/user/workspace/inex_ros/install/setup.bash
source /home/user/workspace/camera/ros2_ws/install/setup.bash
source /home/user/workspace/camera/OrbbecSDK_ROS2/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd /home/user/inex_fastapi_demo
/usr/bin/python3 robot_demo/calibration/export_camera_calibration.py \
  --out robot_demo/artifacts/camera_calibration_new --seconds 6
```

检查 `inventory.json` 中的 `camera_info` 与 `errors`。存在话题名不等于收到数据，导出空组或查询超时必须单独记录。CameraInfo YAML 保留原消息的 D 项数和 distortion_model；当前头部是 plumb_bob/8 项，不能假定所有下游都接受它。

已有 CLI 可只读导出多分辨率出厂参数：

```bash
rs-enumerate-devices -c > realsense_factory_calibration.txt
```

若需要完整精度 D405 深度光学系→彩色光学系外参，在本机当前静态 SDK 安装下，以下编译和运行方式已验证：

```bash
g++ -std=c++17 -I/usr/local/include \
  robot_demo/calibration/read_realsense_factory.cpp \
  -Wl,--start-group /usr/local/lib/librealsense2.a \
  /usr/local/lib/librsutils.a /usr/local/lib/librealsense-file.a \
  -Wl,--end-group -lusb-1.0 -ludev -pthread -ldl \
  -o /tmp/inex_read_realsense_factory
/tmp/inex_read_realsense_factory > realsense_extrinsics.json
```

该机 `pkg-config realsense2` 返回了与 aarch64 安装不匹配的库目录，直接使用它链接会失败；上面是已验证的实际库路径。其他 SDK 安装应使用其自身正确的 CMake/pkg-config 配置。程序查询 640×480@15 的 RGB8/Z16 profile；没有对应 profile 时明确失败。

结果 `R_row_major` 为行优先 3×3，`translation` 单位米，方向为 `p_color = R @ p_depth + t`。它是同一相机内部外参，不是相机相对机器人安装的手眼外参。

2026-12-16 基线归档见 `../artifacts/camera_calibration_20261216/`：6 组内参、两台 D405 内部外参、头部 TF、设备身份与模型备份。`internal_optical_extrinsics.json` 将头部 TF 组合成与 D405 同方向的光学系深度→彩色变换，文件记录了推导来源。原始记录一并保留供核对。
