#!/usr/bin/env python3

import argparse
import importlib
import math
import numpy as np
import rclpy

from utils.config import CONFIG
from utils.joint_controller import JointController
from m1013.m1013_mdh import (
    T as FK,
    theta1, theta2, theta3, theta4, theta5, theta6,
    d1, d2, a3, d4, d6,
)

# identified mdh constants in metres
MDH_VALUES = {
    parameter: CONFIG["mdh"]["parameters"][str(parameter)]
    for parameter in (d1, d2, a3, d4, d6)
}

JOINTS = [theta1, theta2, theta3, theta4, theta5, theta6]


# load ik solvers
def load_solver(name):
    module = importlib.import_module(f"inverse_kinematics.{name}")

    if not hasattr(module, "solve"):
        raise ValueError(f"{name}.py must contain solve(...)")

    return module.solve


# evaluate the symbolic forward kinematics from m1013_mdh.py
def forward_kinematics(q):
    values = dict(MDH_VALUES)
    values.update(dict(zip(JOINTS, q)))

    return np.array(FK.subs(values), dtype=float)


# convert a rotation matrix to roll-pitch-yaw in radians
def rotation_to_rpy(R):
    pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))

    if abs(math.cos(pitch)) > 1e-8:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        yaw = 0.0

    return np.array([roll, pitch, yaw])


# convert roll-pitch-yaw in degrees to a rotation matrix
# convention: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)
def rpy_to_rotation(rpy_deg):
    roll, pitch, yaw = np.radians(np.asarray(rpy_deg, dtype=float))

    cr = math.cos(roll)
    sr = math.sin(roll)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    cy = math.cos(yaw)
    sy = math.sin(yaw)

    return np.array([
        [
            cy * cp,
            cy * sp * sr - sy * cr,
            cy * sp * cr + sy * sr,
        ],
        [
            sy * cp,
            sy * sp * sr + cy * cr,
            sy * sp * cr - cy * sr,
        ],
        [
            -sp,
            cp * sr,
            cp * cr,
        ],
    ])


# return end-effector position [x, y, z]
def task(q):
    return forward_kinematics(q)[:3, 3]


# compute position error
def task_difference(desired, current):
    return np.asarray(desired, dtype=float) - np.asarray(current, dtype=float)


# move equivalent angles nearest to the reference joints
def nearest_equivalent(solution, reference):
    return [
        angle + 2.0 * math.pi * round((now - angle) / (2.0 * math.pi))
        for angle, now in zip(solution, reference)
    ]


# calculate the angle between two rotation matrices
def orientation_error(R_actual, R_calculated):
    R_error = R_actual.T @ R_calculated
    value = (np.trace(R_error) - 1.0) / 2.0
    return math.acos(float(np.clip(value, -1.0, 1.0)))


# print one six-joint vector in radians and degrees
def print_joints(name, q):
    print(f"{name} (rad):", [round(float(v), 6) for v in q])
    print(f"{name} (deg):", [round(math.degrees(float(v)), 3) for v in q])


# call the selected solver without changing the jacobian solver interface
def solve_target(name, solve, target, initial_q):
    if name == "pieper_ik":
        return solve(
            target,
            initial_q,
            MDH_VALUES[d1],
            MDH_VALUES[d2],
            MDH_VALUES[a3],
            MDH_VALUES[d4],
            MDH_VALUES[d6],
        )

    return solve(
        task,
        np.asarray(target, dtype=float)[:3],
        initial_q,
        task_difference,
    )


# verify fk -> ik using a randomly commanded robot pose
def verify_ik(node, solve, solver_name, duration):
    print("\n" + "=" * 72)
    print("IK VERIFICATION MODE")
    print("=" * 72)

    # save the starting robot joints for the ik reference
    start_q = node.get_joint_angles(timeout=2.0)
    print_joints("starting joints", start_q)

    # generate and command one random valid pose
    random_q = node.generate_random_joint_angles()
    print("\n[1] commanding random joint pose")
    print_joints("random command", random_q)

    node.move_robot(random_q, duration)
    node.wait_for_motion(duration + 0.5)

    # read the joints actually reached by the robot
    actual_q = node.get_joint_angles(timeout=2.0)
    print("\n[2] measured joints after motion")
    print_joints("actual joints", actual_q)

    # calculate the target pose from the measured joints using fk
    actual_T = forward_kinematics(actual_q)
    actual_position = task(actual_q)
    actual_rpy = rotation_to_rpy(actual_T[:3, :3])

    print("\n[3] forward kinematics target")
    print("position (m):", [round(float(v), 6) for v in actual_position])
    print("rpy (deg):", [round(float(v), 3) for v in np.degrees(actual_rpy)])
    print("transformation matrix:")
    for row in actual_T:
        print("  " + " ".join(f"{value: .6f}" for value in row))

    # solve the fk-generated target with the selected solver
    print("\n[4] solving inverse kinematics")
    print_joints("IK initial guess", start_q)

    target = actual_T if solver_name == "pieper_ik" else actual_position
    calculated_q, iterations, converged = solve_target(
        solver_name,
        solve,
        target,
        start_q,
    )

    calculated_q = nearest_equivalent(calculated_q, actual_q)

    print("solver converged:", converged)
    print("iterations:", iterations)
    print_joints("calculated joints", calculated_q)

    # calculate fk again from the ik result
    calculated_T = forward_kinematics(calculated_q)
    calculated_position = task(calculated_q)
    calculated_rpy = rotation_to_rpy(calculated_T[:3, :3])

    joint_error = np.asarray(calculated_q) - np.asarray(actual_q)
    position_error = calculated_position - actual_position
    rotation_error = orientation_error(
        actual_T[:3, :3],
        calculated_T[:3, :3],
    )

    print("\n[5] actual vs calculated comparison")
    print_joints("actual joints", actual_q)
    print_joints("calculated joints", calculated_q)
    print("joint error (rad):", [round(float(v), 6) for v in joint_error])
    print("joint error (deg):",
          [round(float(v), 3) for v in np.degrees(joint_error)])

    print("\nactual position (m):",
          [round(float(v), 6) for v in actual_position])
    print("calculated position (m):",
          [round(float(v), 6) for v in calculated_position])
    print("position error xyz (m):",
          [round(float(v), 9) for v in position_error])
    print("position error norm (m):",
          f"{np.linalg.norm(position_error):.9f}")

    print("\nactual rpy (deg):",
          [round(float(v), 3) for v in np.degrees(actual_rpy)])
    print("calculated rpy (deg):",
          [round(float(v), 3) for v in np.degrees(calculated_rpy)])
    print("orientation error (deg):",
          f"{math.degrees(rotation_error):.6f}")

    if solver_name != "pieper_ik":
        print("note: orientation difference is expected because orientation is not constrained")

    print("\n" + "=" * 72)
    print("VERIFICATION RESULT:",
          "PASS" if converged else "IK DID NOT CONVERGE")
    print("=" * 72)


def main(args=None):
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--solver",
        default="jacobian_ik",
        help="IK solver filename without .py; default: jacobian_ik",
    )

    mode = parser.add_mutually_exclusive_group(required=True)

    mode.add_argument(
        "--position",
        nargs=3,
        type=float,
        metavar=("X", "Y", "Z"),
        help="desired end-effector position in metres",
    )

    mode.add_argument(
        "--verify",
        action="store_true",
        help="verify FK -> IK using one random robot pose",
    )

    parser.add_argument(
        "--pose",
        nargs=3,
        type=float,
        metavar=("ROLL", "PITCH", "YAW"),
        help="optional desired end-effector RPY orientation in degrees",
    )

    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--base-frame", default=CONFIG["frames"]["base"])
    parser.add_argument("--end-effector-frame", default=CONFIG["frames"]["end_effector"])

    parsed, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = JointController(parsed.base_frame, parsed.end_effector_frame)

    try:
        # load the selected interchangeable ik solver
        solve = load_solver(parsed.solver)

        # run the random fk -> ik verification and stop
        if parsed.verify:
            verify_ik(node, solve, parsed.solver, parsed.duration)
            return

        # use measured joints as the initial ik state
        current_q = node.get_joint_angles(timeout=2.0)
        target = np.asarray(parsed.position, dtype=float)

        print("\nsolving inverse kinematics")
        print("solver:", parsed.solver)
        print("position (m):", parsed.position)

        if parsed.pose is not None:
            print("rpy (deg):", parsed.pose)

        print_joints("initial joints", current_q)

        # pieper solves the full 4x4 pose
        if parsed.solver == "pieper_ik":
            target_T = forward_kinematics(current_q)

            # requested position
            target_T[:3, 3] = target

            # requested orientation, if supplied;
            # otherwise preserve the current orientation
            if parsed.pose is not None:
                target_T[:3, :3] = rpy_to_rotation(parsed.pose)

            target = target_T

        elif parsed.pose is not None:
            print(
                "warning: --pose is ignored because "
                f"{parsed.solver} constrains position only"
            )

        # solve the requested target with the selected solver
        joint_target, iterations, converged = solve_target(
            parsed.solver,
            solve,
            target,
            current_q,
        )

        print("converged:", converged)
        print("iterations:", iterations)

        if not converged:
            raise RuntimeError("IK did not converge.")

        # choose equivalent angles nearest to the current robot state
        joint_target = nearest_equivalent(joint_target, current_q)
        print_joints("IK solution", joint_target)

        # move only after ik has successfully converged
        print("\nmoving robot to IK solution")
        node.move_robot(joint_target, parsed.duration)
        node.wait_for_motion(parsed.duration + 0.5)

        print("motion complete")

    except Exception as error:
        node.get_logger().error(str(error))

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
