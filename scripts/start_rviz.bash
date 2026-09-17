#!/usr/bin/env bash

source /opt/ros/jazzy/setup.bash
source ~/main/btp/2026BTP/install/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# ros2 launch dsr_bringup2 dsr_bringup2_moveit.launch.py \
#   mode:=real \
#   model:=m1013 \
#   host:=127.0.0.1 \
#   port:=12345

ros2 launch dsr_bringup2 dsr_bringup2_moveit.launch.py mode:=real model:=m1013 host:=192.168.137.100