# 厂家单点运动心跳的 ROS 桥接

此补丁用于当前 iNex ROS 2 Jazzy 工作区。补丁仅新增一个服务，现有服务/action 定义不变。驱动中 RequestComponent 与 ActionComponent 共享同一 `RobotClient`，因此能够使用 `moveJoint` / `startJog` 返回的 token 续发心跳。另建 SDK client 无法获得发起运动的 client 中保存的 token。

服务：`/inex/send_single_point_heartbeat`，类型：`inex_ros2_interface/srv/SendSinglePointHeartbeat`，空请求，响应 `int32 code`。0 表示 SDK 已发布心跳帧；1 表示没有活跃 token；5 表示发布失败。0 不代表运动已经到位。

桥接服务只发送一帧；没有后台保活，也不会发起动作、重新规划、上电、修改限位或延长厂家看门狗超时。Python 控制层在动作 guard 中按 200 ms 周期调用。STOP、过期租约或异常反馈中断续发。

安装前确保所有分区下电、没有动作执行；更新需要短暂重启 ROS 驱动。以下命令在机器人执行，路径按实际代码位置调整：

```bash
cd /home/user/workspace/inex_ros/src
patch --dry-run -p1 < /home/user/inex_fastapi_demo/robot_demo/driver_patch/single_point_heartbeat.patch
# 保留原始文件用于回退，再应用补丁。
cp inex_ros2_driver/src/components/request_component.cpp /tmp/inex_request_component.before_heartbeat.cpp
cp inex_ros2_interface/CMakeLists.txt /tmp/inex_interface_CMakeLists.before_heartbeat.txt
patch -p1 < /home/user/inex_fastapi_demo/robot_demo/driver_patch/single_point_heartbeat.patch
cp /home/user/inex_fastapi_demo/robot_demo/driver_patch/SendSinglePointHeartbeat.srv inex_ros2_interface/srv/
source /opt/ros/jazzy/setup.bash
source /home/user/workspace/inex_ros/install/setup.bash
cd /home/user/workspace/inex_ros
colcon build --packages-select inex_ros2_interface inex_ros2_driver --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
sudo systemctl restart inex_ros.service
```

已经应用过补丁的工作区不应重复应用。若 dry-run 报上下文不匹配，应检查驱动版本，不能强制覆盖其他修改。

重启后可在未上电、未提交任何动作时检查：

```bash
ros2 service call /inex/send_single_point_heartbeat inex_ros2_interface/srv/SendSinglePointHeartbeat '{}'
```

新启动且没有动作的 SDK client 应返回 `code: 1`，表示桥接可达但没有运动 token；该检查不产生运动。完整实机运动效果需要一次现场发起的抬升/关节动作及反馈报告确认。
