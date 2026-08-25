#!/usr/bin/env python3

# import required libraries
import argparse
import numpy as np
import sympy as sp
import rclpy
from dh_table.getEndEffector import EndEffectorReader
from dh_table.getMDH_M1013 import (
    T,
    theta1, theta2, theta3, theta4, theta5, theta6,
    d1, d2, d3, d4, d5, d6, a3,
)


# build the numerical dh transformation using the solved parameters
def build_model():
    # substitute the solved dh values into the imported transformation matrix
    T_solved = sp.simplify(T.subs({
        d1: 1.46481301778,
        d2: -0.0365930177804,
        d3: -0.0365930177804,
        d4: 0.0209797243112,
        d5: -0.0365930177804,
        d6: 0.00733783181539,
        a3: -0.0399084129182,
    }))

    # convert the symbolic transformation into a numerical function
    joints = (theta1, theta2, theta3, theta4, theta5, theta6)
    return sp.lambdify(joints, T_solved, modules="numpy")


# print one transformation matrix

def print_matrix(title, matrix):
    # print the matrix using a compact numeric format
    print(f"\n{title}:")
    for row in matrix:
        print(" ".join(f"{value: .9f}" for value in row))


# compare the dh transformation against the ros transformation

def compare_transforms(dh_matrix, ros_matrix):
    # calculate the elementwise transformation error
    error_matrix = dh_matrix - ros_matrix

    # calculate the position error
    position_error = dh_matrix[:3, 3] - ros_matrix[:3, 3]
    position_error_norm = np.linalg.norm(position_error)

    # calculate the rotation matrix error
    rotation_error = dh_matrix[:3, :3] - ros_matrix[:3, :3]
    rotation_error_norm = np.linalg.norm(rotation_error)

    # calculate the largest absolute matrix error
    max_error = np.max(np.abs(error_matrix))

    return error_matrix, position_error, position_error_norm, rotation_error_norm, max_error


# move the robot and verify the solved dh parameters

def main(args=None):
    # read the command line arguments
    parser = argparse.ArgumentParser()
    parser.add_argument("--samples", type=int, default=2)
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--end-effector-frame", default="link_6")
    parsed_args, ros_args = parser.parse_known_args()

    # check the requested number of verification poses
    if parsed_args.samples < 1:
        raise ValueError("samples must be at least 1")

    # build the solved dh transformation function
    T_func = build_model()

    # start ros and create the existing end effector reader
    rclpy.init(args=ros_args)
    node = EndEffectorReader(parsed_args.base_frame, parsed_args.end_effector_frame)

    # allow the tf listener to fill its buffer before the first lookup
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.1)

    # store the verification errors from every pose
    position_errors = []
    rotation_errors = []
    matrix_errors = []

    try:
        # verify the solved dh values at each random pose
        for sample_index in range(parsed_args.samples):
            print(f"\nverifying pose {sample_index + 1}/{parsed_args.samples}")

            # generate and publish the joint angles using the existing reader
            joint_angles = node.generate_random_joint_angles()
            node.move_robot(joint_angles, parsed_args.duration)
            node.wait_for_motion(parsed_args.duration + 0.5)

            # read the ros end effector transformation matrix
            ros_matrix = np.asarray(node.get_end_effector_matrix(), dtype=float)

            # calculate the dh transformation at the same joint angles
            dh_matrix = np.asarray(T_func(*joint_angles), dtype=float)

            # compare the two transformation matrices
            error_matrix, position_error, position_error_norm, rotation_error_norm, max_error = compare_transforms(
                dh_matrix,
                ros_matrix,
            )

            # print both transformations and their difference
            print_matrix("dh transformation matrix", dh_matrix)
            print_matrix("ros transformation matrix", ros_matrix)
            print_matrix("dh minus ros error matrix", error_matrix)

            # print the verification error for this pose
            print(f"\nposition error = {position_error}")
            print(f"position error norm = {position_error_norm:.12g}")
            print(f"rotation matrix error norm = {rotation_error_norm:.12g}")
            print(f"maximum absolute matrix error = {max_error:.12g}")

            # store the errors for the final summary
            position_errors.append(position_error_norm)
            rotation_errors.append(rotation_error_norm)
            matrix_errors.append(max_error)

        # print the overall verification summary
        print("\nverification summary")
        print(f"mean position error = {np.mean(position_errors):.12g}")
        print(f"maximum position error = {np.max(position_errors):.12g}")
        print(f"mean rotation matrix error = {np.mean(rotation_errors):.12g}")
        print(f"maximum absolute matrix error = {np.max(matrix_errors):.12g}")

    finally:
        # shut down ros cleanly
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()