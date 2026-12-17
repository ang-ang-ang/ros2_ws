#!/usr/bin/env bash
# Local entry point. Uploads only these controller files; uses the robot's Jazzy.
set -euo pipefail
manual_script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
manual_robot=${INEX_SSH_TARGET:-user@192.168.10.10}
manual_ssh=(-o ControlPath=/tmp/inex-robot-ssh-%C -o ControlMaster=auto -o ControlPersist=600 -o ConnectTimeout=8)
manual_args=()
while (($#)); do
    case "$1" in
        --check|--read-only) manual_args+=("$1"); shift ;;
        --speed|--max-step-deg)
            if (($# < 2)) || [[ ! $2 =~ ^[0-9]+([.][0-9]+)?$ ]]; then
                echo "$1 需要非负十进制数字参数" >&2; exit 2
            fi
            manual_args+=("$1" "$2"); shift 2 ;;
        -h|--help)
            echo 'Usage: bash robot_smoke/manual_control.sh [--read-only|--check] [--speed 0.02] [--max-step-deg 2]'
            exit 0 ;;
        *) echo "未知参数：$1" >&2; exit 2 ;;
    esac
done
ssh -n "${manual_ssh[@]}" "$manual_robot" 'mkdir -p /home/user/robot_smoke'
scp -q -o ControlPath=/tmp/inex-robot-ssh-%C \
    "$manual_script_dir/manual_joint_control.py" "$manual_script_dir/joint_control_core.py" \
    "$manual_robot:/home/user/robot_smoke/"
# Arguments above are allowlisted switches and validated decimals, then shell quoted.
manual_arg_string=''
if ((${#manual_args[@]})); then
    printf -v manual_arg_string ' %q' "${manual_args[@]}"
fi
manual_remote_command="source /opt/ros/jazzy/setup.bash; source /home/user/workspace/inex_ros/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; exec python3 /home/user/robot_smoke/manual_joint_control.py$manual_arg_string"
if [[ " ${manual_args[*]} " == *' --check '* ]]; then
    ssh "${manual_ssh[@]}" "$manual_robot" "$manual_remote_command"
else
    ssh -t "${manual_ssh[@]}" "$manual_robot" "$manual_remote_command"
fi
