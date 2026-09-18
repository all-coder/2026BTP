#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
import DR_init
import numpy as np

# Import your custom math
from my_doosanscripts.Forward_Kinematics import FK

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m1013"
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

def main(args=None):
    rclpy.init(args=args)
    # Include the namespace to prevent network freezing
    node = rclpy.create_node('fk_mover_node', namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    
    from DSR_ROBOT2 import movej

    q_target_deg = np.array([0.0, 0.0, 90.0, 0.0, 90.0, 0.0])

    T_matrix, pos_xyz, _ = FK(np.deg2rad(q_target_deg))

    node.get_logger().info(f"Target Joint Angles: {q_target_deg.tolist()}")
    node.get_logger().info(f"Calculated End-Effector Position [X, Y, Z] (m): {pos_xyz}")
    node.get_logger().info(f"Calculated Transformation Matrix:\n{np.round(T_matrix, 4)}")

    # Moving to pose
    node.get_logger().info("Moving robot to target...")
    movej(q_target_deg.tolist(), v=30.0, a=30.0)

    node.get_logger().info("Movement complete!")
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()