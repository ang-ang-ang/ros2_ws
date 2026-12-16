#!/usr/bin/env bash
# Run on robot. Uses serial-number namespaces until physical wrist mapping is known.
set -e
source /opt/ros/jazzy/setup.bash
source /home/user/workspace/camera/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
camera_run_dir=/tmp/inex_smoke_20261215
mkdir -p "$camera_run_dir"
for camera_serial in 260322274065 260322276369; do
    camera_pid_file="$camera_run_dir/d405_${camera_serial}.pid"
    if [ -f "$camera_pid_file" ] && kill -0 "$(cat "$camera_pid_file")" 2>/dev/null; then
        echo "Camera $camera_serial already started by this script"
        continue
    fi
    nohup ros2 launch realsense2_camera rs_launch.py \
        camera_namespace:=camera camera_name:="d405_${camera_serial}" \
        serial_no:="'$camera_serial'" initial_reset:=false \
        depth_module.depth_profile:=640,480,15 \
        depth_module.color_profile:=640,480,15 \
        enable_color:=true enable_depth:=true publish_tf:=false \
        pointcloud.enable:=false \
        > "$camera_run_dir/d405_${camera_serial}.log" 2>&1 < /dev/null &
    echo $! > "$camera_pid_file"
    echo "Started camera $camera_serial, launch PID $(cat "$camera_pid_file")"
done
