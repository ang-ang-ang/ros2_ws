#!/usr/bin/env bash
# SSH transport: no ROS installation or password storage needed on this computer.
set -euo pipefail
task_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
robot_address=${INEX_SSH_TARGET:-user@192.168.10.10}
robot_socket=/tmp/inex-robot-ssh-%C
ssh_options=(-o "ControlPath=$robot_socket" -o ControlMaster=auto -o ControlPersist=600 -o ConnectTimeout=8)
robot_env='source /opt/ros/jazzy/setup.bash; source /home/user/workspace/inex_ros/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp;'
case "${1:-capture}" in
    capture)
        ssh "${ssh_options[@]}" "$robot_address" 'mkdir -p /home/user/robot_smoke'
        scp -q -o "ControlPath=$robot_socket" "$task_dir/inspect_robot.py" "$robot_address:/home/user/robot_smoke/inspect_robot.py"
        capture_stamp=$(date +%Y%m%d_%H%M%S)
        capture_remote_dir="/home/user/robot_smoke/capture_$capture_stamp"
        ssh "${ssh_options[@]}" "$robot_address" "$robot_env python3 /home/user/robot_smoke/inspect_robot.py --out '$capture_remote_dir' --seconds 5"
        mkdir -p "$task_dir/artifacts"
        scp -q -r -o "ControlPath=$robot_socket" "$robot_address:$capture_remote_dir" "$task_dir/artifacts/"
        echo "Saved to $task_dir/artifacts/capture_$capture_stamp"
        ;;
    status)
        ssh "${ssh_options[@]}" "$robot_address" "$robot_env timeout 8 ros2 topic echo /inex/system_status --once 2>/dev/null"
        ;;
    joints)
        ssh "${ssh_options[@]}" "$robot_address" "$robot_env timeout 8 ros2 topic echo /inex/joint_states --once 2>/dev/null"
        ;;
    stop)
        ssh "${ssh_options[@]}" "$robot_address" "$robot_env timeout 8 ros2 service call /inex/stop_motion inex_ros2_interface/srv/StopMotion '{}' 2>/dev/null"
        ;;
    *)
        echo 'Usage: bash robot_smoke/robot.sh {capture|status|joints|stop}' >&2
        exit 2
        ;;
esac
