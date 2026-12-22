#!/usr/bin/env bash
# Robot only: A=right 260322274065, B=left 260322276369.
# One driver per physical camera, even when another launch uses different names.
set -euo pipefail
camera_script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
set +u
source /opt/ros/jazzy/setup.bash
source /home/user/workspace/camera/ros2_ws/install/setup.bash
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
camera_run_dir=/tmp/inex_smoke_20261215
mkdir -p "$camera_run_dir"
exec 9>"$camera_run_dir/start.lock"
flock -w 10 9 || { echo 'Another wrist camera startup is in progress' >&2; exit 1; }
for camera_serial in 260322274065 260322276369; do
    camera_status=0
    python3 "$camera_script_dir/wrist_camera_processes.py" "$camera_serial" || camera_status=$?
    if [[ $camera_status == 10 ]]; then continue; fi
    if [[ $camera_status != 0 ]]; then exit "$camera_status"; fi
    camera_pid_file="$camera_run_dir/d405_${camera_serial}.pid"
    camera_log="$camera_run_dir/d405_${camera_serial}.log"
    if [[ -f "$camera_log" ]]; then
        mv -- "$camera_log" "$camera_log.previous.$(date +%Y%m%d_%H%M%S_%N)"
    fi
    nohup ros2 launch realsense2_camera rs_launch.py \
        camera_namespace:=camera camera_name:="d405_${camera_serial}" \
        serial_no:="'$camera_serial'" initial_reset:=false \
        depth_module.depth_profile:=640,480,15 \
        depth_module.color_profile:=640,480,15 \
        enable_color:=true enable_depth:=true publish_tf:=false \
        pointcloud.enable:=false \
        > "$camera_log" 2>&1 < /dev/null 9>&- &
    camera_pid=$!
    echo "$camera_pid" > "$camera_pid_file"
    sleep 1
    kill -0 "$camera_pid" 2>/dev/null || { echo "Camera $camera_serial launch exited; see $camera_log" >&2; exit 1; }
    echo "Started camera $camera_serial, launch PID $camera_pid; check topic data to confirm readiness"
done
