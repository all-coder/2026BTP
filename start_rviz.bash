#!/usr/bin/env bash
set -e

# ensure docker has admin privileges
if [[ "${1:-}" != "--docker-group-active" ]]; then
    sudo usermod -aG docker "$USER"

    # Re-run this same script inside the docker group
    SCRIPT_PATH="$(realpath "$0")"
    exec sg docker -c "bash '$SCRIPT_PATH' --docker-group-active"
fi

source /opt/ros/jazzy/setup.bash
source ~/main/btp/2026BTP/install/setup.bash

# using cyclonedds instead of fastdds
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

ros2 launch dsr_bringup2 dsr_bringup2_moveit.launch.py \
  mode:=virtual \
  model:=m1013 \
  host:=127.0.0.1 \
  gui:=false
