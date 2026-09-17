source /opt/ros/jazzy/setup.bash

colcon build --packages-skip \
  kuka_arm \
  gazebo_grasp_plugin \
  kr210_claw_moveit \
  --cmake-args -DDRCF_VER=3