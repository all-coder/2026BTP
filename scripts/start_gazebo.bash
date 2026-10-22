source /opt/ros/jazzy/setup.bash
source ~/main/btp/2026BTP/install/setup.bash

# using cyclonedds instead of fastdds
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

ros2 launch dsr_bringup2 dsr_bringup2_gazebo.launch.py mode:=virtual host:=127.0.0.1 port:=12346 name:=dsr01 x:=0 y:=0