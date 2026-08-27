#!/usr/bin/env bash

source /opt/ros/jazzy/setup.bash

colcon build --symlink-install \
  --packages-skip \
  kuka_arm \
  gazebo_grasp_plugin \
  kr210_claw_moveit \
  --cmake-args -DRCF_VER=3