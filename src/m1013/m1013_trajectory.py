#!/usr/bin/env python3

import argparse
import importlib
import math
import time
import numpy as np
import rclpy

from inverse_kinematics.pieper_ik import solve as solve_pieper
from m1013.m1013_mdh import d1, d2, a3, d4, d6
from m1013.m1013_inverse_kinematics import (
    MDH_VALUES,
    forward_kinematics,
    nearest_equivalent,
    print_joints,
    rpy_to_rotation,
)
from utils.m1013_joint_interface import M1013JointInterface


# load the selected trajectory planner
def load_planner(name):
    module = importlib.import_module(f"trajectory_planning.{name}")

    if not hasattr(module, "plan"):
        raise ValueError(f"{name}.py must contain plan(...)")

    return module.plan


# convert a rotation matrix to craig's angle-axis vector
def rotation_to_vector(rotation):
    value = (np.trace(rotation) - 1.0) / 2.0
    angle = math.acos(float(np.clip(value, -1.0, 1.0)))

    if angle < 1e-9:
        return np.zeros(3)

    if math.pi - angle < 1e-6:
        diagonal = np.maximum(0.0, (np.diag(rotation) + 1.0) / 2.0)
        axis = np.sqrt(diagonal)
        largest = int(np.argmax(axis))

        if axis[largest] < 1e-9:
            raise ValueError("could not determine the rotation axis.")

        if largest == 0:
            axis[1] = (rotation[0, 1] + rotation[1, 0]) / (4.0 * axis[0])
            axis[2] = (rotation[0, 2] + rotation[2, 0]) / (4.0 * axis[0])
        elif largest == 1:
            axis[0] = (rotation[0, 1] + rotation[1, 0]) / (4.0 * axis[1])
            axis[2] = (rotation[1, 2] + rotation[2, 1]) / (4.0 * axis[1])
        else:
            axis[0] = (rotation[0, 2] + rotation[2, 0]) / (4.0 * axis[2])
            axis[1] = (rotation[1, 2] + rotation[2, 1]) / (4.0 * axis[2])

        axis /= np.linalg.norm(axis)
    else:
        axis = np.array([
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ]) / (2.0 * math.sin(angle))

    return axis * angle


# convert craig's angle-axis vector to a rotation matrix
def vector_to_rotation(vector):
    vector = np.asarray(vector, dtype=float)
    angle = np.linalg.norm(vector)

    if angle < 1e-9:
        return np.eye(3)

    x, y, z = vector / angle
    skew = np.array([
        [0.0, -z, y],
        [z, 0.0, -x],
        [-y, x, 0.0],
    ])

    return (
        np.eye(3)
        + math.sin(angle) * skew
        + (1.0 - math.cos(angle)) * (skew @ skew)
    )


# choose the equivalent angle-axis vector nearest to the current one
def nearest_rotation_vector(vector, reference):
    angle = np.linalg.norm(vector)

    if angle < 1e-9:
        return np.zeros(3)

    axis = vector / angle
    candidates = [
        axis * (angle + 2.0 * math.pi * turns)
        for turns in range(-2, 3)
    ]

    return min(
        candidates,
        key=lambda candidate: np.linalg.norm(candidate - reference),
    )


# solve one full pose with the existing pieper solver
def solve_pose(target, reference):
    solution, iterations, converged = solve_pieper(
        target,
        reference,
        MDH_VALUES[d1],
        MDH_VALUES[d2],
        MDH_VALUES[a3],
        MDH_VALUES[d4],
        MDH_VALUES[d6],
    )

    if not converged:
        raise RuntimeError("pieper ik did not converge.")

    return np.asarray(nearest_equivalent(solution, reference), dtype=float)


# build the target pose while preserving an unspecified orientation
def target_pose(current_q, position, pose):
    target = np.array(forward_kinematics(current_q), copy=True)
    target[:3, 3] = np.asarray(position, dtype=float)

    if pose is not None:
        target[:3, :3] = rpy_to_rotation(pose)

    return target


# map a cartesian trajectory to a continuous sequence of ik solutions
def cartesian_path(plan, current_q, target, duration, dt):
    current = forward_kinematics(current_q)
    start_rotation = rotation_to_vector(current[:3, :3])
    goal_rotation = rotation_to_vector(target[:3, :3])
    goal_rotation = nearest_rotation_vector(goal_rotation, start_rotation)

    start = np.concatenate((current[:3, 3], start_rotation))
    goal = np.concatenate((target[:3, 3], goal_rotation))
    cartesian = plan(start, goal, duration, dt)

    t = np.asarray(cartesian["t"], dtype=float)
    samples = np.asarray(cartesian["q"], dtype=float)
    joint_samples = []
    reference = np.asarray(current_q, dtype=float)

    for index, sample in enumerate(samples):
        pose = np.eye(4)
        pose[:3, 3] = sample[:3]
        pose[:3, :3] = vector_to_rotation(sample[3:])

        try:
            reference = solve_pose(pose, reference)
        except RuntimeError as error:
            raise RuntimeError(
                f"cartesian path ik failed at sample {index}: {error}"
            ) from error

        joint_samples.append(reference)

    joint_samples = np.asarray(joint_samples, dtype=float)
    edge_order = 2 if len(t) > 2 else 1
    joint_velocity = np.gradient(
        joint_samples,
        t,
        axis=0,
        edge_order=edge_order,
    )
    joint_acceleration = np.gradient(
        joint_velocity,
        t,
        axis=0,
        edge_order=edge_order,
    )

    return {
        "t": t,
        "q": joint_samples,
        "qd": joint_velocity,
        "qdd": joint_acceleration,
    }


# validate planner output before sending any command
def validate_trajectory(node, trajectory):
    for name in ("t", "q", "qd", "qdd"):
        if name not in trajectory:
            raise ValueError(f"planner result is missing {name}.")

    t = np.asarray(trajectory["t"], dtype=float)
    q = np.asarray(trajectory["q"], dtype=float)
    qd = np.asarray(trajectory["qd"], dtype=float)
    qdd = np.asarray(trajectory["qdd"], dtype=float)

    if t.ndim != 1 or len(t) < 2 or np.any(np.diff(t) <= 0.0):
        raise ValueError("planner time samples must be strictly increasing.")

    if q.shape != (len(t), 6) or qd.shape != q.shape or qdd.shape != q.shape:
        raise ValueError("planner joint arrays must have shape (samples, 6).")

    if not all(np.all(np.isfinite(values)) for values in (t, q, qd, qdd)):
        raise ValueError("planner output must contain only finite values.")

    for sample in q:
        node.validate_joint_angles(sample)

    return {
        "t": t,
        "q": q,
        "qd": qd,
        "qdd": qdd,
    }


# send each planned sample at its scheduled time
def execute_trajectory(node, trajectory):
    t = trajectory["t"]
    q = trajectory["q"]
    qd = trajectory["qd"]
    qdd = trajectory["qdd"]
    start_time = time.monotonic()

    for index in range(1, len(t)):
        if not rclpy.ok():
            raise RuntimeError("ros shutdown interrupted trajectory execution.")

        deadline = start_time + t[index - 1]
        remaining = deadline - time.monotonic()

        if remaining > 0.0:
            time.sleep(remaining)

        sample_duration = t[index] - t[index - 1]
        node.send_joint_positions(
            q[index],
            qd[index],
            qdd[index],
            sample_duration,
        )
        rclpy.spin_once(node, timeout_sec=0.0)

    remaining = start_time + t[-1] - time.monotonic()

    if remaining > 0.0:
        time.sleep(remaining)


def main(args=None):
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--planner",
        default="lspb",
        help="trajectory planner filename without .py; default: lspb",
    )

    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument(
        "--joints",
        nargs=6,
        type=float,
        metavar=("J1", "J2", "J3", "J4", "J5", "J6"),
        help="six target joint angles in degrees",
    )
    mode.add_argument(
        "--position",
        nargs=3,
        type=float,
        metavar=("X", "Y", "Z"),
        help="desired end-effector position in metres",
    )

    parser.add_argument(
        "--pose",
        nargs=3,
        type=float,
        metavar=("ROLL", "PITCH", "YAW"),
        help="optional desired end-effector rpy orientation in degrees",
    )
    parser.add_argument(
        "--space",
        choices=("joint", "cartesian"),
        default="joint",
        help="generate in joint or cartesian space; default: joint",
    )
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--dt", type=float, default=0.02)
    parser.add_argument("--controller-name", default="/dsr_controller2")

    parsed, ros_args = parser.parse_known_args(args)

    if parsed.pose is not None and parsed.position is None:
        parser.error("--pose requires --position")

    if parsed.space == "cartesian" and parsed.position is None:
        parser.error("--space cartesian requires --position")

    rclpy.init(args=ros_args)
    node = M1013JointInterface(parsed.controller_name)
    motion_started = False

    try:
        plan = load_planner(parsed.planner)

        # read the current robot joints
        current_q = np.asarray(node.get_joint_angles(timeout=2.0), dtype=float)
        print_joints("current joints", current_q)

        if parsed.joints is not None:
            goal_q = np.radians(np.asarray(parsed.joints, dtype=float))
            trajectory = plan(
                current_q,
                goal_q,
                parsed.duration,
                parsed.dt,
            )
        else:
            target = target_pose(current_q, parsed.position, parsed.pose)

            if parsed.space == "cartesian":
                trajectory = cartesian_path(
                    plan,
                    current_q,
                    target,
                    parsed.duration,
                    parsed.dt,
                )
            else:
                goal_q = solve_pose(target, current_q)
                print_joints("ik solution", goal_q)
                trajectory = plan(
                    current_q,
                    goal_q,
                    parsed.duration,
                    parsed.dt,
                )

        trajectory = validate_trajectory(node, trajectory)
        print("planner:", parsed.planner)
        print("space:", parsed.space)
        print("samples:", len(trajectory["t"]))
        print("duration (s):", trajectory["t"][-1])

        motion_started = True
        execute_trajectory(node, trajectory)
        print("motion complete")

    except KeyboardInterrupt:
        node.get_logger().error("trajectory interrupted")

        if motion_started:
            node.stop()

    except Exception as error:
        node.get_logger().error(str(error))

        if motion_started:
            node.stop()

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
