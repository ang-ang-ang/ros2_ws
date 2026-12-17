#!/usr/bin/env bash
# Run this ON the robot. PC access normally uses an SSH port forward.
set -euo pipefail
demo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$demo_root"
# ROS setup scripts reference optional variables that are unset on fresh shells.
set +u
source /opt/ros/jazzy/setup.bash
source /home/user/workspace/inex_ros/install/setup.bash
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if [[ ! -x robot_demo/.venv/bin/python ]]; then
    /usr/bin/python3 -m venv --system-site-packages robot_demo/.venv
    robot_demo/.venv/bin/pip install -r robot_demo/requirements.txt
fi
exec robot_demo/.venv/bin/python -m robot_demo.server --backend ros "$@"
