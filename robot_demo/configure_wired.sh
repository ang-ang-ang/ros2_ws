#!/usr/bin/env bash
# Persist the PC's F1 Ethernet configuration without changing the Wi-Fi gateway.
set -euo pipefail
if ((EUID != 0)); then
    exec sudo bash "${BASH_SOURCE[0]}" "$@"
fi
if (($#)); then
    echo 'Usage: bash robot_demo/configure_wired.sh' >&2
    exit 2
fi
test -d /sys/class/net/enp4s0
f1_nm_override=/etc/NetworkManager/conf.d/90-f1-wired.conf
if [[ -f "$f1_nm_override" ]]; then
    cp -a -- "$f1_nm_override" "$f1_nm_override.backup"
fi
# The distro default strictly unmanages Ethernet. Keep its other exclusions,
# and allow only this Ethernet interface in addition to the existing devices.
install -d -m 755 /etc/NetworkManager/conf.d
cat > "$f1_nm_override" <<'EOF'
[keyfile]
unmanaged-devices=*,except:type:wifi,except:type:gsm,except:type:cdma,except:interface-name:enp4s0
EOF
chmod 644 "$f1_nm_override"
if ! nmcli connection show f1-wired >/dev/null 2>&1; then
    nmcli connection add type ethernet ifname enp4s0 con-name f1-wired
fi
nmcli connection modify f1-wired \
    connection.interface-name enp4s0 \
    connection.autoconnect yes connection.autoconnect-priority 100 \
    ipv4.method manual ipv4.addresses 192.168.10.20/24 \
    ipv4.gateway '' ipv4.dns '' ipv4.routes '' \
    ipv4.never-default yes ipv4.ignore-auto-dns yes ipv4.dad-timeout 3000 \
    ipv6.method disabled
if nmcli connection show robot-eth >/dev/null 2>&1; then
    nmcli connection modify robot-eth connection.autoconnect no
fi
nmcli general reload conf
nmcli device set enp4s0 managed yes
nmcli --wait 20 connection up f1-wired
echo 'F1 有线配置已持久化：enp4s0 = 192.168.10.20/24，自动连接，不设置默认网关。'
ip -br address show enp4s0
ip route get 192.168.10.10
