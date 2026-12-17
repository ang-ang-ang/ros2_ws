# F1 有线直连配置

## 固定地址

| 项目 | 当前配置 |
| --- | --- |
| 机器人 | `user@192.168.10.10`，SSH 密码 `1` |
| 电脑有线口 | `enp4s0` |
| 电脑地址 | `192.168.10.20/24` |
| NetworkManager 连接 | `f1-wired`，自动连接、优先级 100 |
| 默认网关与 DNS | 有线不设置，保留 Wi-Fi 上网 |
| SSH 快捷名 | `f1`，可执行 `ssh f1` |

## 应用持久化网络配置

```bash
cd /home/test/ros2_ws
bash robot_demo/configure_wired.sh
```

此步骤需要电脑管理员密码。脚本写入 `/etc/NetworkManager/conf.d/90-f1-wired.conf`，允许 NetworkManager 管理指定有线口；保留 Wi-Fi、Docker 和其他设备的原管理范围。然后固定 `f1-wired` 的地址并启用自动连接，同时关闭旧 `robot-eth` 配置的自动连接。只重载网络管理配置，不重启整个 NetworkManager。

验证：

```bash
nmcli -f GENERAL.STATE,GENERAL.CONNECTION device show enp4s0
nmcli -f connection.autoconnect,ipv4.method,ipv4.addresses,ipv4.never-default connection show f1-wired
ip route get 192.168.10.10
ping -c 3 192.168.10.10
```

预期有线口已连接到 `f1-wired`，地址为 `192.168.10.20/24`；访问机器人走 `dev enp4s0 src 192.168.10.20`。

## 网页后台转发服务

本电脑安装的 systemd 用户服务为 `inex-f1-tunnel.service`，在用户登录后自动启动，将本机 8000/8001 转发到机器人同名端口。网线断开或机器人关机时会重试；机器人上线后自动重连。该服务只建立 SSH 隧道，不启动机器人驱动或机器人端 API 服务，也不发送运动指令。

- 控制页：<http://127.0.0.1:8000/>
- 标定页：<http://127.0.0.1:8001/>
- 登录 API 密钥：本地 `robot_demo/.api-token-robot`。

```bash
systemctl --user status inex-f1-tunnel.service
systemctl --user restart inex-f1-tunnel.service
journalctl --user -u inex-f1-tunnel.service -n 30 --no-pager
```

服务文件源为 [systemd/inex-f1-tunnel.service](systemd/inex-f1-tunnel.service)，安装到 `~/.config/systemd/user/inex-f1-tunnel.service`。修改服务文件后重新安装并加载：

```bash
install -m 644 robot_demo/systemd/inex-f1-tunnel.service ~/.config/systemd/user/inex-f1-tunnel.service
systemctl --user daemon-reload
systemctl --user enable --now inex-f1-tunnel.service
```

当前电脑已生成专用于 F1 的 SSH 密钥 `~/.ssh/inex_f1_ed25519`，并将公钥安装到机器人 `user` 账户。SSH 快捷名和密钥路径写在 `~/.ssh/config`，密码没有保存到连接脚本或服务中。更换电脑时需要另行建立 SSH 密钥认证；不复制本机私钥到项目目录。

现有 `connect_robot.sh` 和 `connect_calibration.sh` 仍可使用；后台服务运行时，它们更新 API 密钥并显示网页地址，不重复绑定端口。所有连接、部署及手动控制入口默认使用 `192.168.10.10`；如有临时目标，可通过 `INEX_SSH_TARGET=user@其他IP` 覆盖。

SSH 复用套接字使用 `/tmp/inex-robot-ssh-%C`，按目标地址和用户区分，避免更改目标后复用旧无线连接。历史部署、验收和采集记录中的旧 IP 保留为当时的记录。

后台隧道重连不会恢复已取消的运动。自动标定仍需有效预览、现场确认和页面心跳。

## 网页可打开，但关节状态和全部图像都为空

2026-12-17 实测出现过此情况：电脑到机器人 `192.168.10.10` 的 SSH 和网页转发正常，但机器人内部网卡 `enP3p1s0f1` 丢失了 `192.168.127.170/24` 地址，原有 `agv-static` 配置未激活。ROS/DDS 进程仍有套接字绑定到这个内部地址，导致 `/inex/system_status` 和相机消息无法送达网页后端。

机器人上的两条有线网络用途不同，需同时保留：

| 机器人网卡 | 地址 | 用途 |
| --- | --- | --- |
| `enP3p1s0f3` | `192.168.10.10/24` | 电脑与机器人直连，SSH 和网页转发 |
| `enP3p1s0f1` | `192.168.127.170/24` | 原有内部网络，当前 ROS/DDS 进程使用此地址 |

在机器人 SSH 终端检查并恢复已有配置：

```bash
ip -br address
nmcli -f GENERAL.STATE,GENERAL.CONNECTION device show enP3p1s0f1
nmcli -f connection.interface-name,connection.autoconnect,ipv4.addresses connection show agv-static

# 仅当原配置未连接且上述内部地址缺失时，恢复原有连接
nmcli connection up agv-static
```

本次恢复原配置后，无需重启驱动或 API 服务，关节状态与三路图像即恢复。已核实 `agv-static` 的自动连接为 `yes`。不要把内部网卡改成电脑直连使用的 `192.168.10.x` 地址，也不要在排查时删除内部地址。

## 状态和图像正常，但提示“看门狗已退出”

独立看门狗在控制心跳/反馈长时间中断后可能已经退出；网络恢复不会自动重建已经退出的看门狗，也不会自动恢复原控制租约。此时需要重启机器人端 **8000 控制服务**，然后刷新控制网页并重新接管。重启前确认全部分区下电、没有运行中的命令或自动标定任务；8001 标定服务和已有采集数据不需要重启或删除。

如果 8000 在前台终端启动，在原终端按 Ctrl+C，退出后重新执行：

```bash
# 机器人端
cd /home/user/inex_fastapi_demo
bash robot_demo/run_robot.sh
```

不要在旧进程仍运行时启动第二个控制服务。2026-12-17 已补充控制服务健康检查：已创建的看门狗若退出，会将控制健康状态置为异常并阻止接管；仍可读取关节和图像。尚未创建看门狗是正常的下电初始状态，首次分区上电前会启动看门狗。

本次恢复已验证控制租约接管、心跳和释放，以及未上电看门狗持续存活和运动心跳桥接服务可发现；没有上电或执行关节运动。
