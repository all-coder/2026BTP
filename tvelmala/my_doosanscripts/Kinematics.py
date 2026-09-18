#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
import DR_init
import numpy as np

from my_doosanscripts.Pieper_IK import ik_all
from my_doosanscripts.Forward_Kinematics import FK

# Standard Doosan setup (adjust robot model/IP as needed)
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m1013"
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# Doosan M1013 joint limits
JOINT_LIMITS_DEG = np.array([
    [-360.0, 360.0],
    [-360.0, 360.0],
    [-160.0, 160.0],
    [-360.0, 360.0],
    [-360.0, 360.0],
    [-360.0, 360.0],
])

# FK sanity check tolerance (m) before we allow movej to run
POS_TOL_M = 1e-3


def in_limits(q_deg):
    "True if every joint (deg) is within the M1013's range."
    return bool(np.all(q_deg >= JOINT_LIMITS_DEG[:, 0]) and
                np.all(q_deg <= JOINT_LIMITS_DEG[:, 1]))


def angle_diff_deg(a, b):
    """Shortest distance (deg) from angle b to angle a, e.g. -179 to 179
    is 2 degrees apart, not 358."""
    return (a - b + 180.0) % 360.0 - 180.0


def pick_closest_solution(solutions_rad, current_deg):
    "Among the IK branches, return the one closest to current_deg (deg)"
    best_q = None
    best_dist = None
    for q_rad in solutions_rad:
        q_deg = np.rad2deg(q_rad)
        if not in_limits(q_deg):
            continue
        dist = np.sum(angle_diff_deg(q_deg, current_deg) ** 2)
        if best_dist is None or dist < best_dist:
            best_dist = dist
            best_q = q_deg
    return best_q


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('ik_mover_node', namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    from DSR_ROBOT2 import movej, get_current_posj

    T_target = np.array([
        [1.0, 0.0, 0.0, 0.400],
        [0.0, 1.0, 0.0, 0.100],
        [0.0, 0.0, 1.0, 0.300],
        [0.0, 0.0, 0.0, 1.000]
    ])

    node.get_logger().info("Calculating IK...")
    solutions = ik_all(T_target)

    if not solutions:
        node.get_logger().error("Target is unreachable or in a singularity!")
        node.destroy_node()
        rclpy.shutdown()
        return

    current_deg = np.array(get_current_posj())
    best_solution_deg = pick_closest_solution(solutions, current_deg)

    if best_solution_deg is None:
        node.get_logger().error(
            "All IK branches violate joint limits for this target!")
        node.destroy_node()
        rclpy.shutdown()
        return

    # FK sanity check before commanding real hardware
    T_check, pos_check, _ = FK(np.deg2rad(best_solution_deg))
    pos_err = np.linalg.norm(pos_check - T_target[:3, 3])
    node.get_logger().info(
        f"FK check: requested pos={T_target[:3,3]}, "
        f"achieved pos={pos_check}, error={pos_err:.6f} m")

    if pos_err > POS_TOL_M:
        node.get_logger().error(
            f"FK check failed ({pos_err:.6f} m > {POS_TOL_M} m) - refusing to move.")
        node.destroy_node()
        rclpy.shutdown()
        return

    # Moving to pose
    node.get_logger().info(f"Moving to joint angles: {best_solution_deg}")
    movej(best_solution_deg.tolist(), v=15, a=30)

    node.get_logger().info("Movement complete!")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()