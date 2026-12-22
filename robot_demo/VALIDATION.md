# FastAPI 控制 Demo 联调记录

日期：2026-12-16（Asia/Shanghai）。工作目录：`/home/test/ros2_ws/robot_demo`。

## 2026-12-22：头部延迟与碎片深度修复（已验证，按用户要求暂不部署）

本轮只读检查运行中的 8000，并在机器人独立进程用保存的真机数组做性能对比，未重启服务或发送控制写请求。检测到双臂被外部控制端上电（`powered_mask=3`，8000 无租约）；用户明确选择“暂不下电，先保留修复”，因此在线页面仍运行原版本。本地修复及部署文件清单已准备，等待将来全身下电、释放外部控制后启用。

根因：旧头部处理每帧重算深度射线并为约 36 万点调用 `projectPoints`，生成未使用的大量雅可比数据；RGB 与深度编码、端点状态读取和固定 400 ms 等待串行。实测旧响应约 806 KB、处理约 400 ms，加网页等待后约 1–2 新帧/s。原始深度为 848×480，投到 RGB 的 1280×720 网格时每点只写一个像素；原生有效率约 89.65%，对齐测量网格仅 39.60%，直接伪彩和 JPEG 产生碎片纹理。

修复内容：

- 深度射线按内参/分辨率缓存；4/5/8 参数模型使用与 OpenCV 等价的向量投影，12/14 参数仍回退 OpenCV；最近 Z 缓冲与未测得位置保持不变。
- 头部图像订阅只保留最新待处理消息，UI 以 8 Hz 为目标；缓存节流留调度余量，避免每隔一帧重复。端点状态轮询独立，不阻塞图像，网页不再请求已移除调试面板的夹爪参考详情。
- 默认原生深度（完整源网格），可选 RGB 对齐补孔显示、RGB 对齐原始空洞；自动或固定 0–1.5 / 3 / 5 m 色阶。补孔仅修小范围一致区域，缓存和测量仍保留未补孔数据。
- 原生深度选点显式使用深度像素/内参，先经内部 depth→color 再换到 base；RGB/对齐视图沿用彩色像素。不同空间不能混用。非有限深度拒绝或按原有严格邻域条件处理。
- 新增服务处理耗时、源年龄、实际新帧 FPS、保守帧龄及有效率。快照缓存增至 16 帧，仍保留过期、同步与停稳要求；未改标定、运动控制或到位门限。

机器人实际 OpenCV 4.6 / NumPy 1.26.4 对相同原始数组的对比：

| 项目 | 结果 |
| --- | --- |
| 旧配准耗时 | 254–292 ms |
| 新配准耗时（缓存预热后） | 77–79 ms；冷启动约 112 ms |
| 测量网格一致性 | 新旧数组逐像素完全一致 |
| 原生深度显示 JPEG | 约 40 KB；有效率 89.65% |
| 对齐补孔显示 JPEG | 约 108 KB；显示覆盖率 83.83%，测量有效率仍 39.60% |
| 同数据的原始对齐 JPEG（自动色阶） | 约 480 KB |

完整控制/标定回归 **192 项通过**，新增 11 项覆盖畸变投影等价、缓存失效、近表面 Z 缓冲、只补显示/不跨边缘、原生选点变换、参数错误、缓存刷新周期及非有限深度。调整最终缓存调度余量后，相关 11 项再次通过。

完整 MOCK 控制台浏览器回归通过。新增头部浏览器检查三模式、原生/对齐选点、动态色阶和 390 px 布局；人为让端点状态读取耗时 2 秒，头部仍约 **8.10 新帧/s**，无 JavaScript 错误、无控制写请求。此数字来自 MOCK，尚未测得新链路在真机浏览器上的最终帧率/延迟。

证据：`artifacts/head_view_20261222/robot_benchmark.json`、`before_raw.npz`、`native.jpg`、`aligned.jpg`、`aligned_raw.jpg`、`mock_console/report.json`、`browser_head/report.json`。图片来自保存的真实深度，只读对比未改变运行服务。

后续部署（确认所有分区下电、外部遥操和网页控制均已释放，8001 无自动任务/求解后）：

```bash
cd /home/test/ros2_ws
.venv-robot-demo/bin/python robot_demo/deploy_endpoint_segments.py \
  --out robot_demo/artifacts/head_view_20261222/deployment
# 更新后 Ctrl+Shift+R 刷新控制页；只读网页验收：
.venv-robot-demo/bin/python robot_demo/tests/browser_head_views.py \
  --backend ros --url http://127.0.0.1:8000 \
  --token-file robot_demo/.api-token-robot \
  --out robot_demo/artifacts/head_view_20261222/browser_online
```

部署脚本已增加 `perception.py` 和 `depth_view.py`，与 app/页面同步更新；保留闲置检查、备份和失败回滚。尚未执行上述部署命令。

## 2026-12-22：修复连续点动时 READY 被误判为未停稳

真机日志显示左臂 J7 于 15:56:20.362 完成点动，15:56:22.444 再次请求同一关节 −1°，4 ms 后在分区准备阶段失败，未进入运动下发。此前右臂完成末端动作后切换到左臂也触发同一检查。

核对机器人端 `inex_ros2_interface/msg/RobotSystemStatus.msg` 和 SDK `robot_manager_msgs.h`：`0=IDLE`、`1=READY`、`2=RUNNING`、`3=ERROR`；IDLE/READY 均表示没有运动会话。旧自动分区逻辑对所有命令要求 `state==0`，因此会拒绝正常上电待命的 READY。模拟后端此前在完成运动后回到 0，掩盖了该问题。

修复后，未持有上电分区时仍要求 IDLE；本服务持有正确上电掩码时接受 IDLE/READY，并要求 `session_phase==0`、反馈就绪且健康。同一分区直接复用已有上电状态，跨分区仍先下电并确认再上电。RUNNING、ERROR、未知状态/会话、反馈异常、外部上电和限位问题仍拒绝。分区检查增加结构化状态日志，反馈异常保留原始原因。

- 模拟后端同步使用 `0=未上电空闲`、`1=已上电待命`、`2=运动中`，状态接口新增真实/模拟一致的 `session_phase` 字段。
- 完整回归：`pytest robot_demo/tests robot_demo/calibration/tests -q`，**179 项通过**。新增 12 项，覆盖四分区连续点动且不重复上/下电、RUNNING→READY→IDLE、运动/故障/未知状态和活动会话拒绝，以及反馈错误原因保留；已有跨分区、末端、抬升、停止/租约失效检查继续通过。
- 证据和部署结果保存在 `artifacts/jog_diagnosis_20261222/`。本次排查与验证未发送真机上电或运动命令；机器人实物点动需由现场操作员继续验收。

## 2026-12-22：有线真机在线适配与部署

已将新版控制台、按需分区准备、分段 IK、深度预览和服务端日志部署到 `user@192.168.10.10` 的 `/home/user/inex_fastapi_demo`，在线地址为 http://127.0.0.1:8000/。部署前/后均核对 ROS 健康、全身下电、无租约/动作；没有重启 ROS 驱动或修改头部外参、零点和限位。8001 本轮未运行，也未启动标定服务。

部署脚本支持缺少旧 PID 文件的终端启动进程：从 8000 监听 PID 核实工作目录、模块和后台；8001 端口关闭时同时确认没有标定进程。保留停止前二次闲置检查、备份及失败回滚。备份记录在 `artifacts/console_online_20261222/deployment*.json`，机器人备份位于 `robot_demo/backups/console_*`。

线上适配额外修复了模拟/真机同主机不同端口的 Cookie 冲突（新 Cookie 按 backend 隔离、旧 Cookie 会话仍兼容）、初始请求 401 与用户登录同时发生的时序、认证失效后重新登录、WebSocket 重连，以及切换手臂后实时反馈尚未返回时规划起点卡未更新的问题。起点卡现在直接取本次规划记录的实际起点。

验证结果：

- Python 全套控制/标定回归 **167 项通过**；新增 3 项认证隔离检查。
- mock 浏览器完整操作回归通过；另验证延迟 401、认证过期重登、重连、实时位姿延迟时规划起点显示，无 JavaScript 错误。
- 同一浏览器上下文同时登录真机 8000、模拟 8019 及旧模拟 8018，三者互不覆盖真机登录；未发送控制请求。
- 真机浏览器验证 22 轴实际反馈、四路实时图像、RGB-D 同步选点、左右臂绝对/相对规划、分段目标/图形、越界拒绝、日志筛选导出和 390 px 两种模式布局；无 JavaScript 错误。
- 左右臂 SDK/URDF 当前 FK 差异分别约 0.047 mm / 0.0042°、0.003 mm / 0.0017°，通过既有 1 mm / 0.1° 核对。

真实 SDK IK 计算结果（仅规划）：

| 请求 | 段数 | 最大 FK 回代位置 / 旋转误差 |
| --- | --- | --- |
| 左臂相对 1 mm | 1 | 0.0156 mm / 0.00183° |
| 右臂相对 1 mm | 1 | 0.0189 mm / 0.00174° |
| 左臂相对 120 mm | 2 | 0.0301 mm / 0.00232° |
| 左臂绝对目标（Z +1 mm） | 1 | 0.0101 mm / 0.00124° |

120 mm 请求使用前段解作为下一段 seed，2 段均满足每段位移 ≤100 mm、每关节变化 ≤10°，没有放宽门限。上述误差为 IK/FK 数值一致性，不代表实物绝对定位精度。

真机浏览器测试仅允许登录和只读计算/选点请求，所有控制写请求均被测试拦截门禁禁止，实际无控制请求。全程未上电、未接管、未设置夹爪或执行运动；结束 `powered_mask=0`、`leased=false`。日志中有验证越界拒绝产生的预期 IK ERROR，不表示硬件故障。实机分区切换、执行到位和任务精度仍需现场验收。

证据：`artifacts/console_online_20261222/browser_report.json`、`online_joint.png`、`online_endpoint_plan.png`、`online_point_and_logs.png`、`online_mobile.png`、`online_runtime_log.json`、`auth_browser.json`、`cross_port_auth.json`。真机密钥使用电脑 `.api-token-robot`，与模拟 `.api-token` 不同；本记录不包含密钥内容。

## 2026-12-22：控制台重构与统一接管（离线）

本轮在机器人断联时本地实现，未 SSH、部署或执行真机动作。新版为左侧夹爪/关节/抬升栏、显式关节/末端模式、2×2 实时感知与底部运行日志。末端界面显示规划起终点、3D/XY/XZ 插值 FK 示意和逐段关节结果，移除旧夹爪模型对比及测量调试面板。

- `pytest robot_demo/tests robot_demo/calibration/tests -q`：**164 项通过**（控制侧 102、标定侧 62），仅有现有 Starlette TestClient 弃用提示。
- 新增 15 项控制台相关检查：一次接管跨左右臂/头部/腰部、从手臂转入抬升、未上电手臂执行已规划末端、错误目标不上电、外部上电拒绝、切换时停止/租约失效/下电失败阻断后续、认证日志、游标/淘汰/节流/多线程，以及深度大小端与行填充。
- `browser_console.py` 在本机 mock 通过：22 轴左栏、夹爪首/抬升尾、无手动上电按钮、同一租约调多个分区、夹爪与抬升、120 mm 末端请求自适应为 9 段并逐段到位、绝对方式与非法 IK 阻止执行、INFO/ERROR 日志筛选/JSON 导出、持续图像选点、原始 RGB/深度降级与恢复、390 px 布局；无 JavaScript 错误。
- 浏览器结束 `powered_mask=0`、无租约。证据位于 `artifacts/console_redesign_20261222/`：`report.json`、`joint_mode.png`、`joint_with_logs.png`、`endpoint_plan.png`、`mobile.png`、`runtime_log.json`。全部为模拟数据，目录不进入 Git。
- 检查增量部署文件清单已包含 `events.py`、`console-log.js`、两份样式和新操作文档；未执行部署脚本。旧客户端默认的显式上电契约与自动标定流程保持不变。

尚需恢复连接后验证真实分区切换、机械保持效果、实际相机帧率/延迟和任务空间精度。mock 通过不能记为真机运动验收通过。操作步骤见 [CONSOLE_GUIDE.md](CONSOLE_GUIDE.md)。

## 2026-12-18：分段 IK / PTP

末端执行恢复每段 100 mm 上限，300 mm 仅作为总请求预算。每段以前段 IK 解为 seed，关节增量过大时二分细化；全部分段校验后才可执行。每段起点重检、实际关节稳定到位及末端 ≤2 mm / 0.5° 验证后继续；失败取消后续段并下电。前端显示段数/进度，等待按段数累计。

- 完整回归：控制、感知、标定及 CLI 数值测试 **146 项通过**。覆盖 100/200/300 mm 分段、TCP/姿态插值、native IK seed 连续性、关节细分、后段不可达时整体拒绝，以及停止、租约失效、反馈偏离/非控制分区移动时取消后续。
- 浏览器 mock：使用实际 F1 URDF 从默认姿态预览相对 Y -120 mm，因关节步长细分为 **9 段**，全部执行/验证完成；进度正常、无 JavaScript 错误、手机宽度无横向溢出，释放后 powered_mask=0。模拟误差不代表实物精度。
- 真机有线 `192.168.10.10`：确认全部下电、无租约/任务/自动采集后，备份并重启 8000，8001 保持原进程（PID 46802）。新配置确认单段 100 mm、中间检查 120 mm、总请求 300 mm。
- 真机只读预览：左臂相对基座 X +1 mm 成功；X +300 mm 完整预览成功并细分 **7 段**，最大单段位移约 **50.0185 mm**、最大单段关节变化约 **9.5772°**。真实网页也显示 7 段和每段 100 mm / 10°，最大 IK 回代残差约 0.040 mm / 0.002°，无 JavaScript 错误。
- 本轮真机只发送状态/配置/图像读取与 IK 预览，**未上电、未执行分段实机运动**。结束健康、powered_mask=0、无控制租约，8001 无自动任务。实机动作与实物定位精度仍需另行验收。

代码入口：`tests/test_endpoint_segments.py`、`tests/browser_endpoint_segments.py`（仅允许 mock 运动）。证据位于 `artifacts/endpoint_segments_20261218/`：`browser_mock.json`、`real_readonly.json`、`browser_real_readonly.json`、路径截图、`deployment.json`。证据目录被 Git 忽略，应随交接数据另行备份。机器人回退备份：`/home/user/inex_fastapi_demo/robot_demo/backups/endpoint_segments_1797560407647781205`。

以下为历史版本记录。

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
