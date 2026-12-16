# FastAPI 控制 Demo 联调记录

日期：2026-12-16（Asia/Shanghai）。工作目录：`/home/test/ros2_ws/robot_demo`。

## v1.1.2：定位并修复厂家单点运动心跳缺失

使用方再次执行 5 cm 后，90 秒等待超时，最大关节误差 10.519°，实际模型升高仅 0.181 cm。4338 条轨迹显示：前约 1.5 秒运动，随后约 88 秒保持原位。底层日志确认同一动作的起点为 `05:51:56.812`，创建 `mask=0x1`、`timeout_ms=1500` 的单点心跳会话；`05:51:58.322` 报错 `code=100040003 1 1508 0`，`05:51:58.381` 转为停止。厂家 SDK 错误码头文件将 `100040003` 定义为 `SinglePointHeartbeatTimeout`。

据此更正上一轮归因：v1.1.1 的持续反馈检查解决了过早判定/清理的问题，但底层运动停止的直接原因是没有续发厂家运动心跳。ROS action 将规划器停止转 IDLE 返回成 completed，不能证明目标已到达。

修复新增 ROS `/inex/send_single_point_heartbeat` 服务，在原驱动共享的 SDK client 上调用 `sendSinglePointHeartbeat`，使用 SDK 管理的 token 和序列号。控制层仅在动作 guard 通过后每 200 ms 续发；STOP 先停止续发，之后取消/停止/下电。未安装桥接时在上电前拒绝动作。没有修改厂家 1500 ms 超时、原软限位、0.3° / 2 mm 到位阈值。

软件验证：45 项 API/控制测试通过，原工具 21 项回归通过。覆盖持续运动超出 1500 ms、缺失续发的原故障复现、续发周期、空闲不续发、租约/停止/反馈/模式/看门狗异常禁止续发、STOP RPC 失败仍先撤销续发，以及缺少桥接时上电前拒绝。真实 LiftRobot 分段控制循环使用模拟驱动进行验证，每段编码器运动 1.65 秒，只有连续续发后才能通过。验证结果与部署检查另存于 `artifacts/lift_stall_diagnosis/`；实机本轮只检查状态、服务和路径规划，未重新发送抬升动作，不能据此记为实机 5 cm 抬升通过。

实机部署检查：`inex_ros2_interface`、`inex_ros2_driver` 两包编译成功；全身下电且无动作时释放原空闲租约并重启 `inex_ros.service` 与 FastAPI。API 版本 1.1.2，状态 ready/healthy 均为 true，22 个关节及三路 JPEG 正常；额外 5 cm 预览 executable=true（模型高度约 66.045 → 71.045 cm）。新心跳服务在无运动 token 时返回预期 code=1，说明桥接可达；该空 token 检查不等同于持续运动中的 token 续期验收。更新后 powered_mask=0、leased=false。证据见 `deployment_checks.json`、`bridge_probe.txt`、`driver_build.txt`。

## v1.1.1：修复提前返回 completed 后过早下电

使用方实机执行额外 5 cm 时出现 `Segment endpoint did not reach tolerance; remaining segments cancelled`。故障后状态留存：模型升高约 0.183 cm，机器人已下电，控制器故障分区掩码为 0。原脚本在 action 成功后只等待 0.3 秒便进行一次到位判断，失败就清理；驱动源码 `blockedLoop` 同时存在未观察到 RUNNING、连续约 100 ms IDLE 便返回 completed 的分支。

修复在 action 业务成功后持续检查实际反馈，保持原 0.3° / 2 mm 阈值，并增加 0.4 秒稳定窗口（全轴波动 ≤0.01°）；共享单段截止时间，停止/故障/反馈过期仍立即中止。不重发目标，不放宽限位或到位容差。单关节点动同样使用该反馈检查。未通过检查的段不计入已完成。

增加每次真机抬升 JSON 报告和采样轨迹持久化，以及 `/api/waist/last-report` 查询。超时错误明确显示关节与高度误差，失败 job 也保留诊断。

本轮软件验证：33 项 API/到位测试通过，原工具 21 项回归通过。新增测试直接运行真实 `LiftRobot.lift` 控制循环，模拟 action 立即完成、编码器需 650 ms 才到位的驱动；确认每段真正到位并稳定后才发送下一段、最后才下电。另覆盖高度不达标、关节不达标、反馈抖动、停止中断、反馈过期、总截止时间、失败诊断及完成段计数。本轮未执行新的真机抬升动作。

证据：`artifacts/lift_endpoint_diagnosis/` 中的故障后快照、驱动完成判断源码、修复前服务日志与测试结果。

## v1.1：网页整体抬升与扩大角度步长

2026-12-16 更新并部署：网页关节角度步长改为 1～10°，默认 1°；新增腰部整体抬升 1～30 cm、路径预览、模型高度和分段进度。服务、CLI 默认单次关节上限调整为 10°。网页抬升自动完成躯干上下电，每段不超过 5 cm，实际执行前整条路径重算并校验；最低停靠位超限不自动恢复。

| 验证项目 | v1.1 结果 |
| --- | --- |
| API 自动化 | 共 23 项通过（原 14 项及新增 9 项）；新增 1/10/30 cm 预览、30 cm 六段执行、10° 点动、停止剩余段、后续超限整次拒绝、参数/分区冲突、停靠超限拒绝 |
| 原工具回归 | 21 项通过；原终端工具默认请求上限仍为 10 cm，原停靠恢复上限仍为 5 cm |
| 模拟浏览器 | 10° 点动、30 cm 路径预览及六段执行、自动下电、22 轴状态、三路图像、桌面/手机布局通过 |
| 真机浏览器 | 新增面板、1～10° 输入、1～30 cm 输入、1 cm 路径预览、模型高度、22 轴状态及三路图像通过；未执行实机动作 |
| 真机只读 API | 1 cm 规划通过，并与运行时 FK 核对；从当前姿态继续 30 cm 的规划返回 422，被拒绝；读取前后全部下电且无控制租约 |

真机当次模型躯干高度约 65.68 cm（相对基座坐标，不是对地测距），额外 1 cm 目标约 66.68 cm。1～30 cm 为输入范围，不保证任意当前姿态都有 30 cm 剩余行程。大幅实机升高、运动中停止及故障注入仍需现场验证。

证据：`artifacts/api_tests_v1.1.txt`、`artifacts/legacy_tests_v1.1.txt`、`artifacts/browser_mock_v1.1/`、`artifacts/browser_hardware_v1.1/`、`artifacts/hardware_v1.1/preview_results.json`。下面保留 v1.0 初次联调记录，其中 0.5°/2° 等为旧版本行为。

## v1.0 验证结论（历史记录）

FastAPI 服务、HTML 控制页、Python API 客户端已实现并完成联调。模拟后端完整验证点击控制链路；真机后端验证状态、WebSocket 和三路图像读取。真机本轮没有执行上电或关节动作，不能把模拟控制测试等同为新服务的全身实机运动验收。

| 项目 | 结果与覆盖 |
| --- | --- |
| API 自动化 | 14 项通过；无租约拒绝、单控制权、四分区模拟点动、非法参数/填充轴拒绝、不排队、停止中断、越界清理、心跳超时下电、只读模式 |
| 原控制工具回归 | 21 项 unittest 通过；本次仅增加模块导入兼容，保留直接 CLI 与独立看门狗执行方式 |
| 浏览器模拟后端 | 22 个关节行、三路动态图像、接管/上电/J7 +0.5°、步长切换 0.1° 并反向调整、停止/下电通过 |
| 真机状态读取 | backend=ros，ready=true，healthy=true；左臂 7 / 右臂 7 / 躯干 5 / 头部 3，共 22 个有效轴 |
| 真机 Python client | 收到 30 条连续 WebSocket 状态，短时接收频率约 9.75 Hz；CLI 另完成 10 条消息和三路 JPEG 保存 |
| 真机图像 | head、wrist_a、wrist_b 均有新鲜图像；三个 snapshot.jpg 和三个 MJPEG 流验证通过 |
| 真机浏览器 | 22 个关节实时显示，三路实际相机画面加载；未点击动作按钮 |
| 浏览器兼容检查 | Chromium；1500 px 桌面与 390 px 手机宽度均无横向溢出；无 JavaScript 运行错误 |
| 真机结束状态 | 读取前后 powered_mask=0；无本会话控制租约 |
| Shell 与 Python | 启动脚本 bash 语法检查、Python 模块编译通过 |

自动化环境：本机 Python 3.13，机器人 Python 3.12 / ROS 2 Jazzy。FastAPI 0.168.1、Uvicorn 0.57.0、WebSockets 16.1.1。API 测试有一条 Starlette 测试客户端弃用提示，不影响 14 项通过结果。

## 已处理的问题

1. ROS `setup.bash` 依赖可为空的环境变量，严格 shell 的 `set -u` 导致首次启动退出；改为仅在 source ROS 环境期间暂时关闭 `nounset`。
2. 非有限 JSON 数字校验错误不回显原值，避免 NaN/Infinity 错误响应本身无法编码。
3. 登录密钥比较支持 UTF-8，输入错误中文密钥正常返回 401。
4. 失败命令撤销控制租约并清理，避免清理未闭环时继续点动。
5. 空闲时监测本会话分区与模式被外部更改；正常上/下电转换期间不误判为外部接管。

## 真机运行位置

- 机器人：`/home/user/inex_fastapi_demo`，服务监听 `127.0.0.1:8000`。
- PC：SSH 转发至 `http://127.0.0.1:8000/`。
- 机器人日志：`/home/user/inex_fastapi_demo/robot_demo/server.log`。
- 当前后台服务 PID 文件：`/tmp/inex_fastapi_demo.pid`。服务未设置开机自启。
- PC 访问密钥：`robot_demo/.api-token-robot`；模拟环境密钥：`robot_demo/.api-token`。密钥均不包含在源码包中。
- 两路腕相机已通过现有 `start_discovered_cameras.sh` 启动；重启后如无图像需再次启动。

停止后台服务、改为前台运行时，可在机器人终端执行：

```bash
# 先核对 PID 对应的是本 demo 服务，再发送 SIGTERM。
ps -fp "$(cat /tmp/inex_fastapi_demo.pid)"
kill -TERM "$(cat /tmp/inex_fastapi_demo.pid)"
cd /home/user/inex_fastapi_demo
bash robot_demo/run_robot.sh
```

## 证据文件

| 路径（相对 robot_demo） | 内容 |
| --- | --- |
| `artifacts/api_tests.txt` | 14 项 API 测试结果 |
| `artifacts/browser_mock/browser_result.json` | 模拟浏览器测试摘要 |
| `artifacts/browser_mock/desktop.png`、`mobile.png` | 模拟界面截图 |
| `artifacts/browser_hardware/browser_result.json` | 真机只读浏览器测试摘要 |
| `artifacts/browser_hardware/desktop.png`、`mobile.png` | 三路真实图像及关节面板截图 |
| `artifacts/hardware/state.json` | 真机状态快照 |
| `artifacts/hardware/api_result.json` | WebSocket、JPEG、MJPEG 检查与读取前后上电掩码 |
| `artifacts/hardware/client_messages.jsonl` | Python CLI 接收消息 |
| `artifacts/hardware/images/` | 三路 JPEG 样本 |

## 仍需实机验证的范围

新服务下各关节动作、头部分区上电映射、运动中停止与网络故障、满载或大范围轨迹均未在本轮实机测试。双臂碰撞配置保持原样；相机左右腕实物映射仍以 A/B 标注。关节软限位由启动查询缓存供显示，实际动作前再查询校验；若运行时修改厂家限位配置，应重启服务刷新页面限位显示。
