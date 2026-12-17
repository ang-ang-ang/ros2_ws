#!/usr/bin/env bash
# Default: preview a 10 cm relative lift, split into <=5 cm PTP segments.
set -euo pipefail
waist_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
waist_robot=${INEX_SSH_TARGET:-user@192.168.10.10}
waist_ssh=(-o ControlPath=/tmp/inex-robot-ssh-%C -o ControlMaster=auto -o ControlPersist=600 -o ConnectTimeout=8)
waist_args=()
waist_execute=false
while (($#)); do
    case "$1" in
        --execute) waist_args+=(--execute); waist_execute=true; shift ;;
        --parked-recovery)
            waist_args+=(--parked-recovery --axis-jog-recovery --park-reference /home/user/robot_smoke/waist_park_reference.json)
            shift ;;
        --height-cm|--speed)
            if (($#<2)) || [[ ! $2 =~ ^[0-9]+([.][0-9]+)?$ ]]; then
                echo "$1 requires a decimal number" >&2; exit 2
            fi
            waist_args+=("$1" "$2"); shift 2 ;;
        -h|--help)
            echo 'Usage: bash robot_smoke/waist_control.sh [--height-cm 10] [--speed 0.01] [--execute] [--parked-recovery]'
            echo 'Default increment: 10 cm per run, internally split into <=5 cm segments. Use --height-cm 1 for fine adjustment.'
            echo 'Default is read-only planning. Parked recovery uses the previously operator-confirmed reference pose.'
            exit 0 ;;
        *) echo "Unknown argument: $1" >&2; exit 2 ;;
    esac
done
ssh -n "${waist_ssh[@]}" "$waist_robot" 'mkdir -p /home/user/robot_smoke'
scp -q -o ControlPath=/tmp/inex-robot-ssh-%C \
    "$waist_dir/raise_waist.py" "$waist_dir/waist_kinematics.py" \
    "$waist_dir/manual_joint_control.py" "$waist_dir/joint_control_core.py" \
    "$waist_robot:/home/user/robot_smoke/"
waist_arg_string=''
if ((${#waist_args[@]})); then
    printf -v waist_arg_string ' %q' "${waist_args[@]}"
fi
waist_command="source /opt/ros/jazzy/setup.bash; source /home/user/workspace/inex_ros/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; exec python3 -u /home/user/robot_smoke/raise_waist.py$waist_arg_string"
if $waist_execute; then
    # A terminal lets Ctrl+C signal the remote controller while keeping ROS
    # alive long enough to stop and power off. The watchdog is independent.
    ssh -t "${waist_ssh[@]}" "$waist_robot" "$waist_command"
else
    ssh "${waist_ssh[@]}" "$waist_robot" "$waist_command"
fi
